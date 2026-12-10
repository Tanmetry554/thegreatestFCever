// =====================================================================
// FC_RC.h  —  FlySky iBUS receiver (FS-i6 + FS-iA6B / FS-iA10B), 10 channels
//
// iBUS (receiver "SERVO"/iBUS port, NOT the "SENS" port):
//   115200 baud, 8N1, not inverted. One 32-byte frame every ~7-8 ms:
//     [0]    0x20            frame length (32)
//     [1]    0x40            command: servo channels
//     [2..29] 14 channels, uint16 little-endian, microseconds (1000-2000 at 100 %)
//     [30..31] checksum, uint16 little-endian = 0xFFFF - sum of bytes 0..29
//   The FS-i6 10-channel mod fills slots 1-10; slots 11-14 are ignored here.
//
// iBUS has NO failsafe flag. What the receiver does when it loses the
// transmitter depends on its failsafe settings:
//   - it stops sending frames            -> caught by RC_SIGNAL_TIMEOUT_MS
//   - it sends the failsafe values you set -> caught if throttle's failsafe
//                                            value is below its normal range
//   - it keeps sending the LAST values     -> undetectable. FC_Calibration
//                                            menu 11 tests which one yours does.
//
// Also holds the receiver calibration record (its own EEPROM slot, separate
// from the sensor calibration, so neither invalidates the other).
// =====================================================================
#pragma once

#include <Arduino.h>
#include <EEPROM.h>
#include <stddef.h>
#include <string.h>

#include "FC_Common.h"

namespace fc {

constexpr uint8_t  RC_CHANNELS          = 10;
constexpr uint32_t IBUS_BAUD            = 115200;
constexpr uint32_t RC_SIGNAL_TIMEOUT_MS = 100;   // ~13 missed frames
constexpr uint16_t RC_VALID_MIN_US      = 800;   // a channel outside this = corrupt frame
constexpr uint16_t RC_VALID_MAX_US      = 2200;
// Fraction of half-travel around centre that reads 0. The FS-i6 yaw stick was
// measured springing back anywhere in 1484-1510 us (+/-16 us, ~3.4 % of half
// travel); 4 % (~20 us) keeps a released stick at exactly 0.
constexpr float    RC_STICK_DEADBAND    = 0.04f;

// =====================================================================
// iBUS DECODER
// =====================================================================
class IbusReceiver {
 public:
  // Teensy 4.1: Serial5 = RX pin 21 (TX pin 20 is driven but not needed).
  // A template because Serial5's concrete class differs between Teensyduino
  // versions (HardwareSerialIMXRT in current ones); addMemoryForRead() lives
  // there, not in the HardwareSerial base class.
  template <class SerialPort>
  void begin(SerialPort& port) {
    port_ = &port;
    port.begin(IBUS_BAUD);
    // The default 64-byte RX buffer holds only 2 frames (~15 ms). The OLED
    // update blocks for ~25 ms, so give it room for ~16 frames.
    port.addMemoryForRead(rxExtra_, sizeof(rxExtra_));
  }

  // Call as often as possible. Returns true if at least one new valid frame arrived.
  bool update() {
    if (!port_) return false;
    bool got = false;
    int n = port_->available();
    while (n-- > 0) {
      const int c = port_->read();
      if (c < 0) break;
      bytes_++;
      if (feed((uint8_t)c)) got = true;
    }
    return got;
  }

  // Throws away anything buffered (e.g. after a long blocking step) and resets the counters.
  void clear() {
    if (port_) {
      while (port_->available() > 0) port_->read();
    }
    pos_ = 0;
    bytes_ = frames_ = badFrames_ = 0;
    lastFrameMs_ = 0;
  }

  bool signalOk() const { return frames_ > 0 && millis() - lastFrameMs_ < RC_SIGNAL_TIMEOUT_MS; }
  uint16_t channel(uint8_t i) const { return i < RC_CHANNELS ? ch_[i] : 0; }
  const uint16_t* channels() const { return ch_; }
  uint32_t frames() const { return frames_; }
  uint32_t badFrames() const { return badFrames_; }
  uint32_t bytes() const { return bytes_; }
  uint32_t lastFrameMs() const { return lastFrameMs_; }

 private:
  static constexpr uint8_t FRAME_LEN = 0x20;
  static constexpr uint8_t CMD_SERVO = 0x40;

  bool feed(uint8_t b) {
    if (pos_ == 0) {
      if (b != FRAME_LEN) return false;
    } else if (pos_ == 1) {
      if (b != CMD_SERVO) {
        pos_ = (b == FRAME_LEN) ? 1 : 0;  // 0x20 could be the start of the real frame
        return false;
      }
    }
    buf_[pos_++] = b;
    if (pos_ < FRAME_LEN) return false;
    pos_ = 0;

    uint16_t sum = 0xFFFF;
    for (int i = 0; i < FRAME_LEN - 2; i++) sum -= buf_[i];
    const uint16_t rxSum = (uint16_t)(buf_[30] | (buf_[31] << 8));
    if (sum != rxSum) {
      badFrames_++;
      return false;
    }

    uint16_t ch[RC_CHANNELS];
    for (int i = 0; i < RC_CHANNELS; i++) {
      // The top nibble carries extra-channel bits on some receivers; mask it off.
      ch[i] = (uint16_t)((buf_[2 + 2 * i] | (buf_[3 + 2 * i] << 8)) & 0x0FFF);
      if (ch[i] < RC_VALID_MIN_US || ch[i] > RC_VALID_MAX_US) {
        badFrames_++;
        return false;
      }
    }
    memcpy(ch_, ch, sizeof(ch_));
    lastFrameMs_ = millis();
    frames_++;
    return true;
  }

  Stream* port_ = nullptr;
  uint8_t rxExtra_[512];
  uint8_t buf_[FRAME_LEN];
  uint8_t pos_ = 0;
  uint16_t ch_[RC_CHANNELS] = {1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000, 1000, 1000};
  uint32_t bytes_ = 0, frames_ = 0, badFrames_ = 0;
  uint32_t lastFrameMs_ = 0;
};

// =====================================================================
// RECEIVER CALIBRATION RECORD (EEPROM)
// =====================================================================
constexpr uint32_t RC_CAL_MAGIC          = 0x31435246UL;  // "FRC1"
constexpr uint16_t RC_CAL_VERSION        = 1;
constexpr int      RC_CAL_EEPROM_ADDRESS = 256;           // sensor record lives at 0
static_assert(sizeof(CalibrationData) <= (size_t)RC_CAL_EEPROM_ADDRESS, "sensor record overlaps the RC record");

constexpr uint8_t RC_NO_CHANNEL = 0xFF;

// Stick functions, in this order everywhere.
enum RcFunction : uint8_t { RC_ROLL = 0, RC_PITCH = 1, RC_THROTTLE = 2, RC_YAW = 3, RC_FUNCTIONS = 4 };

enum class RcFailsafe : uint8_t {
  UNTESTED     = 0,
  SIGNAL_STOPS = 1,  // receiver stops sending frames: detected by timeout
  THROTTLE_LOW = 2,  // receiver sends a throttle value below the normal range: detected by threshold
  HOLDS_LAST   = 3,  // receiver keeps sending the last values: NOT detectable, fix the transmitter setup
};

struct RcCalibration {
  uint32_t magic;
  uint16_t version;
  uint16_t length;

  uint8_t  map[RC_FUNCTIONS];       // channel index (0-based) of roll, pitch, throttle, yaw
  uint8_t  reversed[RC_FUNCTIONS];  // 1 = channel moves opposite to the convention below
  uint16_t minUs[RC_CHANNELS];
  uint16_t centerUs[RC_CHANNELS];
  uint16_t maxUs[RC_CHANNELS];
  uint8_t  armChannel;              // 0-based, RC_NO_CHANNEL = none
  uint8_t  armOnHigh;               // 1 = armed when above the threshold
  uint16_t armThresholdUs;
  uint8_t  failsafe;                // RcFailsafe
  uint8_t  reserved;
  uint16_t failsafeThrottleUs;      // THROTTLE_LOW: throttle beyond this (on its low side) = failsafe

  uint32_t crc;                     // CRC32 of every byte before this field. MUST stay last.
};
// Conventions (output +1): roll stick RIGHT, pitch stick FORWARD (away from you),
// yaw stick RIGHT, throttle UP (0..1).

inline void setRcCalibrationDefaults(RcCalibration& c) {
  memset(&c, 0, sizeof(c));
  // FlySky mode 2 default: CH1 roll, CH2 pitch, CH3 throttle, CH4 yaw.
  for (uint8_t i = 0; i < RC_FUNCTIONS; i++) c.map[i] = i;
  for (int i = 0; i < RC_CHANNELS; i++) {
    c.minUs[i] = 1000;
    c.centerUs[i] = 1500;
    c.maxUs[i] = 2000;
  }
  c.armChannel = RC_NO_CHANNEL;
  c.failsafe = (uint8_t)RcFailsafe::UNTESTED;
}

inline uint32_t rcCalibrationCrc(const RcCalibration& c) {
  return crc32(reinterpret_cast<const uint8_t*>(&c), offsetof(RcCalibration, crc));
}

inline bool rcCalibrationSane(const RcCalibration& c) {
  for (int f = 0; f < RC_FUNCTIONS; f++) {
    if (c.map[f] >= RC_CHANNELS) return false;
  }
  for (int i = 0; i < RC_CHANNELS; i++) {
    if (!(c.minUs[i] < c.maxUs[i]) || c.centerUs[i] < c.minUs[i] || c.centerUs[i] > c.maxUs[i]) return false;
  }
  return c.armChannel == RC_NO_CHANNEL || c.armChannel < RC_CHANNELS;
}

// On any failure `out` is set to defaults.
inline CalLoadResult loadRcCalibration(RcCalibration& out) {
  RcCalibration tmp;
  EEPROM.get(RC_CAL_EEPROM_ADDRESS, tmp);
  CalLoadResult r = CalLoadResult::OK;
  if (tmp.magic != RC_CAL_MAGIC) r = CalLoadResult::EMPTY;
  else if (tmp.version != RC_CAL_VERSION || tmp.length != sizeof(RcCalibration)) r = CalLoadResult::WRONG_VERSION;
  else if (tmp.crc != rcCalibrationCrc(tmp)) r = CalLoadResult::BAD_CRC;
  else if (!rcCalibrationSane(tmp)) r = CalLoadResult::BAD_VALUES;
  if (r == CalLoadResult::OK) out = tmp;
  else setRcCalibrationDefaults(out);
  return r;
}

inline bool saveRcCalibration(RcCalibration& c) {
  c.magic = RC_CAL_MAGIC;
  c.version = RC_CAL_VERSION;
  c.length = sizeof(RcCalibration);
  c.crc = rcCalibrationCrc(c);
  EEPROM.put(RC_CAL_EEPROM_ADDRESS, c);
  RcCalibration check;
  EEPROM.get(RC_CAL_EEPROM_ADDRESS, check);
  return memcmp(&check, &c, sizeof(RcCalibration)) == 0;
}

inline void eraseRcCalibration() {
  for (size_t i = 0; i < sizeof(RcCalibration); i++) {
    EEPROM.update(RC_CAL_EEPROM_ADDRESS + (int)i, 0xFF);
  }
}

inline const char* rcFailsafeText(uint8_t f) {
  switch ((RcFailsafe)f) {
    case RcFailsafe::UNTESTED:     return "NOT TESTED";
    case RcFailsafe::SIGNAL_STOPS: return "receiver stops sending (timeout)";
    case RcFailsafe::THROTTLE_LOW: return "throttle failsafe value (threshold)";
    case RcFailsafe::HOLDS_LAST:   return "HOLDS LAST VALUES (undetectable!)";
  }
  return "?";
}

inline bool rcFailsafeDetectable(const RcCalibration& c) {
  return c.failsafe == (uint8_t)RcFailsafe::SIGNAL_STOPS || c.failsafe == (uint8_t)RcFailsafe::THROTTLE_LOW;
}

// =====================================================================
// CHANNEL -> COMMAND
// =====================================================================
inline float rcStick(uint16_t us, uint16_t mn, uint16_t ctr, uint16_t mx, bool reversed) {
  float x;
  if (us >= ctr) x = (mx > ctr) ? (float)(us - ctr) / (float)(mx - ctr) : 0.0f;
  else x = (ctr > mn) ? -(float)(ctr - us) / (float)(ctr - mn) : 0.0f;
  if (reversed) x = -x;
  if (x > 1.0f) x = 1.0f;
  if (x < -1.0f) x = -1.0f;
  if (fabsf(x) < RC_STICK_DEADBAND) return 0.0f;
  return (x > 0 ? x - RC_STICK_DEADBAND : x + RC_STICK_DEADBAND) / (1.0f - RC_STICK_DEADBAND);
}

inline float rcThrottle(uint16_t us, uint16_t mn, uint16_t mx, bool reversed) {
  if (mx <= mn) return 0.0f;
  float t = (float)((int)us - (int)mn) / (float)(mx - mn);
  if (reversed) t = 1.0f - t;
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return t;
}

// 0, 1, 2 for a 2- or 3-position switch (thirds of its calibrated travel).
inline uint8_t rcSwitchPosition(uint16_t us, uint16_t mn, uint16_t mx) {
  const uint16_t third = (mx > mn) ? (uint16_t)((mx - mn) / 3) : 333;
  if (us < mn + third) return 0;
  if (us > mx - third) return 2;
  return 1;
}

// True if `us` on the throttle channel is past the stored failsafe threshold.
inline bool rcThrottleFailsafe(const RcCalibration& c, uint16_t us) {
  if (c.failsafe != (uint8_t)RcFailsafe::THROTTLE_LOW) return false;
  return c.reversed[RC_THROTTLE] ? (us > c.failsafeThrottleUs) : (us < c.failsafeThrottleUs);
}

struct RcCommands {
  bool signal = false;     // frames arriving
  bool failsafe = true;    // no signal, or the receiver reports its failsafe throttle
  bool calibrated = false; // receiver calibration loaded
  float roll = 0, pitch = 0, yaw = 0;  // -1..1, see conventions above
  float throttle = 0;                  // 0..1
  bool armSwitch = false;              // false if no arm switch is configured
};

inline RcCommands rcDecode(const IbusReceiver& rx, const RcCalibration& c, bool calibrated) {
  RcCommands o;
  o.calibrated = calibrated;
  o.signal = rx.signalOk();
  const uint16_t* ch = rx.channels();
  const uint8_t r = c.map[RC_ROLL], p = c.map[RC_PITCH], t = c.map[RC_THROTTLE], y = c.map[RC_YAW];
  o.failsafe = !o.signal || rcThrottleFailsafe(c, ch[t]);
  o.roll     = rcStick(ch[r], c.minUs[r], c.centerUs[r], c.maxUs[r], c.reversed[RC_ROLL]);
  o.pitch    = rcStick(ch[p], c.minUs[p], c.centerUs[p], c.maxUs[p], c.reversed[RC_PITCH]);
  o.yaw      = rcStick(ch[y], c.minUs[y], c.centerUs[y], c.maxUs[y], c.reversed[RC_YAW]);
  o.throttle = rcThrottle(ch[t], c.minUs[t], c.maxUs[t], c.reversed[RC_THROTTLE]);
  if (c.armChannel < RC_CHANNELS) {
    const uint16_t a = ch[c.armChannel];
    o.armSwitch = c.armOnHigh ? (a > c.armThresholdUs) : (a < c.armThresholdUs);
  }
  if (o.failsafe) {
    o.roll = o.pitch = o.yaw = o.throttle = 0.0f;
    o.armSwitch = false;
  }
  return o;
}

// =====================================================================
// PRINTING
// =====================================================================
inline void printRcCalibration(Print& out, const RcCalibration& c, bool valid) {
  static const char* const names[RC_FUNCTIONS] = {"Roll", "Pitch", "Throttle", "Yaw"};
  out.println(F("---- Receiver calibration (iBUS) ----"));
  if (!valid) {
    out.println(F("Not calibrated (FC_Calibration menu 11). Defaults: CH1 roll, CH2 pitch, CH3 throttle, CH4 yaw."));
  }
  for (int f = 0; f < RC_FUNCTIONS; f++) {
    const uint8_t ch = c.map[f];
    out.printf("%-8s CH%-2d %s  min %4u  centre %4u  max %4u\n", names[f], ch + 1,
               c.reversed[f] ? "REVERSED" : "normal  ", c.minUs[ch], c.centerUs[ch], c.maxUs[ch]);
  }
  if (c.armChannel < RC_CHANNELS) {
    out.printf("Arm      CH%-2d armed when %s %u us\n", c.armChannel + 1, c.armOnHigh ? "above" : "below",
               c.armThresholdUs);
  } else {
    out.println(F("Arm      no arm switch"));
  }
  out.printf("Failsafe %s", rcFailsafeText(c.failsafe));
  if (c.failsafe == (uint8_t)RcFailsafe::THROTTLE_LOW) out.printf(" (%s %u us)", c.reversed[RC_THROTTLE] ? ">" : "<", c.failsafeThrottleUs);
  out.println();
  out.print(F("All channels min/max:"));
  for (int i = 0; i < RC_CHANNELS; i++) out.printf(" %u-%u", c.minUs[i], c.maxUs[i]);
  out.println();
  out.println(F("-------------------------------------"));
}

}  // namespace fc
