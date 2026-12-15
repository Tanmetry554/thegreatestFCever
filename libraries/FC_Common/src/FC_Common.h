// =====================================================================
// FC_Common.h
// Shared by FC_Calibration.ino and FC_SensorTest.ino.
//
// Holds: pin map, battery divider constants, sensor orientation,
//        the EEPROM calibration record (with CRC), and the functions
//        that apply calibration to raw sensor readings.
//
// If you change CalibrationData in ANY way, bump CAL_VERSION.
// Old EEPROM contents are then rejected instead of being misread.
// =====================================================================
#pragma once

#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

namespace fc {

// =====================================================================
// HARDWARE MAP (Teensy 4.1)
// =====================================================================
// ESCs: SimonK, standard PWM 1000-2000 us @ 400 Hz on pins 1, 8, 14, 15 (motors 1-4, see FC_Motors.h)
// IMU : LSM6DSO on SPI (CS 34, INT1 22, shared SCK 13 / MOSI 11 / MISO 12)
// MAG : DFRobot SEN0694 on Wire (SDA 18 / SCL 19) @ 0x4A, magnetometer only
// Baro: SPI   (CS 10, MOSI 11, MISO 12, SCK 13), DPS310
// OLED: Wire2 (SDA 25 / SCL 24), SSD1306 @ 0x3C
// RC  : FlySky iBUS on Serial5 RX (pin 21), 115200 baud (see FC_RC.h)

constexpr uint8_t PIN_LED_R = 4;
constexpr uint8_t PIN_LED_G = 5;
constexpr uint8_t PIN_LED_B = 6;
constexpr bool    LED_COMMON_ANODE = false;

constexpr uint8_t PIN_BATTERY  = 23;   // A9
constexpr uint8_t PIN_BARO_CS  = 10;
constexpr uint8_t PIN_OLED_SDA = 25;
constexpr uint8_t PIN_OLED_SCL = 24;

constexpr uint8_t PIN_IMU_CS   = 34;   // LSM6DSO chip select
constexpr uint8_t PIN_IMU_INT1 = 22;   // LSM6DSO data-ready (no pull-up: must be low at power-up)

// ESC signal pins, motor 1..4. Each must have hardware PWM: on Teensy 4.1
// pins 16 and 17 do NOT (FC_Motors.h refuses to compile with them), which is
// why motor 4 moved from pin 17 (its DShot pin) to pin 15.
constexpr uint8_t PIN_ESC[4] = {1, 8, 14, 15};

// Motor layout: quad X, "props-out". Seen from above:
//   M1 front-left  CCW      M4 front-right CW
//   M2 rear-left   CW       M3 rear-right  CCW
// Diagonals spin the same way. For the future mixer: yaw right (nose clockwise
// seen from above) = speed up the CCW motors (M1, M3), slow the CW ones (M2, M4).
constexpr bool MOTOR_SPIN_CW[4] = {false, true, false, true};

// DFRobot SEN0694: now used for its magnetometer only.
constexpr uint8_t IMU_I2C_ADDRESS  = 0x4A;
// SEN0694 operating mode: false = normal, true = high performance.
constexpr bool    IMU_HIGH_PERFORMANCE = false;
// Wait between the SEN0694 magnetometer request and the read: the DFRobot
// library's 10 ms (~95 readings/s). (7 ms was measured for accel/gyro requests,
// not for the magnetometer, so it isn't used here.)
constexpr uint32_t MAG_READ_WAIT_US = 10000;
constexpr uint8_t OLED_I2C_ADDRESS = 0x3C;

// FlySky receiver iBUS "SERVO" port -> Teensy pin 21 (Serial5 RX). The sketches
// call rc.begin(Serial5); if you move it, use another free UART's RX pin
// (pins 1/8/14/15 carry ESC PWM, Serial6 is pins 24/25 = OLED, Serial8 RX is pin 34 = IMU CS).
constexpr uint8_t PIN_RC_RX = 21;

// =====================================================================
// BATTERY DIVIDER (68k top, 10k bottom)
// 12.6 V (full 3S) -> 1.615 V at the pin. Safe for the 3.3 V ADC.
// =====================================================================
constexpr float BATT_R1_OHM        = 68000.0f;
constexpr float BATT_R2_OHM        = 10000.0f;
constexpr float BATT_DIVIDER_RATIO = (BATT_R1_OHM + BATT_R2_OHM) / BATT_R2_OHM;  // 7.8
constexpr float ADC_VREF           = 3.3f;
constexpr int   ADC_BITS           = 12;
constexpr float ADC_MAX_COUNTS     = 4095.0f;
constexpr int   BATT_CELLS         = 3;
// Below this, assume no LiPo (USB power only). USB alone was measured putting
// ~5.6 V on this divider (back-fed through the 5 V supply), so 5 V was too low.
constexpr float BATT_PRESENT_V     = 8.0f;

// =====================================================================
// SENSOR ORIENTATION
// Check these with the "Live sensor check" in FC_Calibration.
// =====================================================================

// Accel and gyro come from the LSM6DSO. Its silkscreen shows X toward the top
// connector, Y left and Z out of the components side, so mounted components-up
// it is already Z-up (+1 g when level): no flip needed.

// Maps the DFRobot magnetometer's RAW axes onto the LSM6DSO's axes:
// output axis i = sign[i] * mag[map[i]].
// The SEN0694's Z points INTO its board, so with both boards components-up and
// their X arrows pointing the same way, the mapping is a 180 deg turn about X:
// (x, y, z) -> (x, -y, -z). If you mount them differently, measure it with
// FC_Calibration menu 9 and paste the two lines it prints here.
// The mag calibration is stored in RAW mag axes, so changing this does NOT
// require redoing the mag calibration.
constexpr uint8_t MAG_AXIS_MAP[3]  = {0, 1, 2};
constexpr int8_t  MAG_AXIS_SIGN[3] = {1, -1, -1};

// Rotation of the LSM6DSO board on the frame about Z, in 90-degree steps
// (0, 90, 180, 270). Its X arrow should point at the nose. If you change this
// you MUST redo the level calibration.
constexpr int BOARD_YAW_DEG = 0;

// =====================================================================
// LED
// =====================================================================
inline void ledInit() {
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);
}

inline void setRGB(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, (LED_COMMON_ANODE ? !r : r) ? HIGH : LOW);
  digitalWrite(PIN_LED_G, (LED_COMMON_ANODE ? !g : g) ? HIGH : LOW);
  digitalWrite(PIN_LED_B, (LED_COMMON_ANODE ? !b : b) ? HIGH : LOW);
}

// =====================================================================
// BATTERY ADC
// =====================================================================
inline void batteryInit() {
  analogReadResolution(ADC_BITS);
  analogReadAveraging(4);
  // Teensy 4.x pins have a "keeper" enabled by default. It loads a
  // high-impedance divider (~8.7k source here) and skews the reading.
  // INPUT_DISABLE turns off the digital input path for the pin.
  pinMode(PIN_BATTERY, INPUT_DISABLE);
}

// Battery voltage from the nominal resistor values, WITHOUT the calibration scale.
inline float readBatteryUncalibrated() {
  uint32_t total = 0;
  for (int i = 0; i < 8; i++) {
    total += analogRead(PIN_BATTERY);
  }
  const float counts = total / 8.0f;
  return (counts / ADC_MAX_COUNTS) * ADC_VREF * BATT_DIVIDER_RATIO;
}

// =====================================================================
// EEPROM CALIBRATION RECORD
// =====================================================================
constexpr uint32_t CAL_MAGIC          = 0x31434346UL;  // "FCC1"
constexpr uint16_t CAL_VERSION        = 1;
constexpr int      CAL_EEPROM_ADDRESS = 0;

enum CalFlag : uint32_t {
  CAL_GYRO    = 1UL << 0,
  CAL_ACCEL   = 1UL << 1,
  CAL_LEVEL   = 1UL << 2,
  CAL_MAG     = 1UL << 3,
  CAL_BATTERY = 1UL << 4,
  // Set when the gyro/accel/level sections were measured on the LSM6DSO. Older
  // records (measured on the SEN0694's accel/gyro) lack it, and those three
  // sections are then dropped; mag and battery calibration stay valid.
  CAL_IMU_LSM6DSO = 1UL << 5,
  // ESC throttle range taught (FC_Calibration menu 13). The range itself lives
  // in each ESC's own EEPROM; this flag only records that it was done.
  CAL_ESC     = 1UL << 6,
};

struct CalibrationData {
  uint32_t magic;
  uint16_t version;
  uint16_t length;
  uint32_t flags;             // which CalFlag sections are valid

  float gyroBias[3];          // deg/s, raw sensor axes
  float accelBias[3];         // g, raw sensor axes
  float accelScale[3];        // unitless
  float levelGravity[3];      // unit gravity vector measured with the quad level (after accel cal + board alignment)
  float magOffset[3];         // uT, raw mag axes (hard iron)
  float magScale[3];          // unitless, raw mag axes (diagonal soft iron)
  float magFieldStrength;     // uT, local field magnitude after calibration
  float magFitErrorPct;       // residual spread of |mag| after calibration, %
  float batteryScale;         // multiply the uncalibrated battery voltage by this

  uint32_t crc;               // CRC32 of every byte before this field. MUST stay last.
};

inline void setCalibrationDefaults(CalibrationData& c) {
  memset(&c, 0, sizeof(c));
  for (int i = 0; i < 3; i++) {
    c.accelScale[i] = 1.0f;
    c.magScale[i]   = 1.0f;
  }
  c.levelGravity[2] = 1.0f;
  c.batteryScale    = 1.0f;
}

inline uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
    }
  }
  return ~crc;
}

inline uint32_t calibrationCrc(const CalibrationData& c) {
  return crc32(reinterpret_cast<const uint8_t*>(&c), offsetof(CalibrationData, crc));
}

enum class CalLoadResult : uint8_t { OK, EMPTY, WRONG_VERSION, BAD_CRC, BAD_VALUES };

inline const char* calLoadResultText(CalLoadResult r) {
  switch (r) {
    case CalLoadResult::OK:            return "OK";
    case CalLoadResult::EMPTY:         return "EMPTY (never calibrated)";
    case CalLoadResult::WRONG_VERSION: return "WRONG VERSION (recalibrate)";
    case CalLoadResult::BAD_CRC:       return "CORRUPT (CRC mismatch)";
    case CalLoadResult::BAD_VALUES:    return "INVALID VALUES";
  }
  return "?";
}

inline bool calibrationValuesFinite(const CalibrationData& c) {
  const float* f = &c.gyroBias[0];
  const size_t count = (offsetof(CalibrationData, crc) - offsetof(CalibrationData, gyroBias)) / sizeof(float);
  for (size_t i = 0; i < count; i++) {
    if (!isfinite(f[i])) return false;
  }
  return true;
}

// On any failure `out` is set to defaults (no corrections applied).
inline CalLoadResult loadCalibration(CalibrationData& out) {
  CalibrationData tmp;
  EEPROM.get(CAL_EEPROM_ADDRESS, tmp);

  CalLoadResult result = CalLoadResult::OK;
  if (tmp.magic != CAL_MAGIC) {
    result = CalLoadResult::EMPTY;
  } else if (tmp.version != CAL_VERSION || tmp.length != sizeof(CalibrationData)) {
    result = CalLoadResult::WRONG_VERSION;
  } else if (tmp.crc != calibrationCrc(tmp)) {
    result = CalLoadResult::BAD_CRC;
  } else if (!calibrationValuesFinite(tmp)) {
    result = CalLoadResult::BAD_VALUES;
  }

  if (result == CalLoadResult::OK) {
    out = tmp;
  } else {
    setCalibrationDefaults(out);
  }
  return result;
}

// Clears gyro/accel/level if they were measured on the old IMU. Returns true if
// anything was cleared (the caller should tell the user to redo those steps).
inline bool dropOldImuCalibration(CalibrationData& c) {
  if (c.flags & CAL_IMU_LSM6DSO) return false;
  const uint32_t imuParts = CAL_GYRO | CAL_ACCEL | CAL_LEVEL;
  if (!(c.flags & imuParts)) return false;
  c.flags &= ~imuParts;
  for (int i = 0; i < 3; i++) {
    c.gyroBias[i] = 0.0f;
    c.accelBias[i] = 0.0f;
    c.accelScale[i] = 1.0f;
    c.levelGravity[i] = (i == 2) ? 1.0f : 0.0f;
  }
  return true;
}

// Writes the record and reads it back. EEPROM.put() only rewrites bytes
// that changed, so repeated saves don't wear the flash needlessly.
inline bool saveCalibration(CalibrationData& c) {
  c.magic   = CAL_MAGIC;
  c.version = CAL_VERSION;
  c.length  = sizeof(CalibrationData);
  c.crc     = calibrationCrc(c);
  EEPROM.put(CAL_EEPROM_ADDRESS, c);

  CalibrationData check;
  EEPROM.get(CAL_EEPROM_ADDRESS, check);
  return memcmp(&check, &c, sizeof(CalibrationData)) == 0;
}

inline void eraseCalibration() {
  for (size_t i = 0; i < sizeof(CalibrationData); i++) {
    EEPROM.update(CAL_EEPROM_ADDRESS + (int)i, 0xFF);
  }
}

// =====================================================================
// ROTATION HELPERS
// =====================================================================
struct Mat3 {
  float m[3][3];
};

inline Mat3 mat3Identity() {
  Mat3 r = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  return r;
}

inline void mat3Apply(const Mat3& R, float v[3]) {
  const float x = v[0], y = v[1], z = v[2];
  v[0] = R.m[0][0] * x + R.m[0][1] * y + R.m[0][2] * z;
  v[1] = R.m[1][0] * x + R.m[1][1] * y + R.m[1][2] * z;
  v[2] = R.m[2][0] * x + R.m[2][1] * y + R.m[2][2] * z;
}

// Smallest rotation that turns the measured gravity direction into +Z.
// Contains no yaw component, so it only corrects board tilt on the frame.
inline Mat3 rotationGravityToZ(const float gIn[3]) {
  const float n = sqrtf(gIn[0] * gIn[0] + gIn[1] * gIn[1] + gIn[2] * gIn[2]);
  if (n < 1e-6f) return mat3Identity();

  const float a[3] = {gIn[0] / n, gIn[1] / n, gIn[2] / n};
  // v = a x (0,0,1) = (a.y, -a.x, 0); c = a . (0,0,1) = a.z
  const float vx = a[1];
  const float vy = -a[0];
  const float s2 = vx * vx + vy * vy;
  const float c  = a[2];
  if (s2 < 1e-12f || c <= 0.0f) return mat3Identity();  // already level, or nonsense (upside down)

  const float k = (1.0f - c) / s2;
  // R = I + [v]x + k * (v v^T - |v|^2 I),   vz = 0
  Mat3 R;
  R.m[0][0] = 1.0f + k * (vx * vx - s2);
  R.m[0][1] = k * vx * vy;
  R.m[0][2] = vy;
  R.m[1][0] = k * vx * vy;
  R.m[1][1] = 1.0f + k * (vy * vy - s2);
  R.m[1][2] = -vx;
  R.m[2][0] = -vy;
  R.m[2][1] = vx;
  R.m[2][2] = 1.0f - k * s2;
  return R;
}

// IMU axes -> frame axes: rotation about Z in 90 deg steps.
inline void applyBoardAlignment(float v[3]) {
  const float x = v[0], y = v[1];
  switch (BOARD_YAW_DEG) {
    case 90:  v[0] =  y; v[1] = -x; break;
    case 180: v[0] = -x; v[1] = -y; break;
    case 270: v[0] = -y; v[1] =  x; break;
    default: break;
  }
}

inline void remapMagAxes(float v[3]) {
  const float in[3] = {v[0], v[1], v[2]};
  for (int i = 0; i < 3; i++) {
    v[i] = MAG_AXIS_SIGN[i] * in[MAG_AXIS_MAP[i]];
  }
}

// =====================================================================
// SENSOR CORRECTION PIPELINE
//   accel: LSM6DSO raw -> (raw - bias) * scale -> board yaw -> level
//   gyro : LSM6DSO raw -> raw - bias           -> board yaw -> level
//   mag  : SEN0694 raw -> (raw - off) * scale  -> mag axis map (onto LSM6DSO axes) -> board yaw -> level
// =====================================================================
class SensorCorrection {
 public:
  void begin(const CalibrationData& c) {
    cal_ = c;
    level_ = (c.flags & CAL_LEVEL) ? rotationGravityToZ(c.levelGravity) : mat3Identity();
    for (int i = 0; i < 3; i++) {
      gyroBias_[i] = (c.flags & CAL_GYRO) ? c.gyroBias[i] : 0.0f;
    }
  }

  // Override the stored gyro bias (e.g. with a fresh measurement at boot).
  void setGyroBias(const float b[3]) {
    for (int i = 0; i < 3; i++) gyroBias_[i] = b[i];
  }
  const float* gyroBias() const { return gyroBias_; }

  void accelNoLevel(float v[3]) const {
    if (cal_.flags & CAL_ACCEL) {
      for (int i = 0; i < 3; i++) v[i] = (v[i] - cal_.accelBias[i]) * cal_.accelScale[i];
    }
    applyBoardAlignment(v);
  }

  void accel(float v[3]) const {
    accelNoLevel(v);
    mat3Apply(level_, v);
  }

  void gyro(float v[3]) const {
    for (int i = 0; i < 3; i++) v[i] -= gyroBias_[i];
    applyBoardAlignment(v);
    mat3Apply(level_, v);
  }

  void mag(float v[3]) const {
    if (cal_.flags & CAL_MAG) {
      for (int i = 0; i < 3; i++) v[i] = (v[i] - cal_.magOffset[i]) * cal_.magScale[i];
    }
    remapMagAxes(v);
    applyBoardAlignment(v);
    mat3Apply(level_, v);
  }

  float battery(float uncalibratedVolts) const {
    return uncalibratedVolts * ((cal_.flags & CAL_BATTERY) ? cal_.batteryScale : 1.0f);
  }

  bool has(uint32_t flag) const { return (cal_.flags & flag) != 0; }
  const CalibrationData& data() const { return cal_; }

 private:
  CalibrationData cal_{};
  Mat3 level_ = mat3Identity();
  float gyroBias_[3] = {0, 0, 0};
};

// =====================================================================
// PRINTING
// =====================================================================
inline void printCalibration(Print& out, const CalibrationData& c) {
  out.println(F("---- Stored calibration ----"));
  out.printf("IMU sections measured on: %s\n", (c.flags & CAL_IMU_LSM6DSO) ? "LSM6DSO" : "(none / old IMU)");
  out.printf("Gyro    [%s] bias dps : %+.3f %+.3f %+.3f\n",
             (c.flags & CAL_GYRO) ? "OK" : "--", c.gyroBias[0], c.gyroBias[1], c.gyroBias[2]);
  out.printf("Accel   [%s] bias g   : %+.4f %+.4f %+.4f\n",
             (c.flags & CAL_ACCEL) ? "OK" : "--", c.accelBias[0], c.accelBias[1], c.accelBias[2]);
  out.printf("             scale    : %.4f %.4f %.4f\n",
             c.accelScale[0], c.accelScale[1], c.accelScale[2]);
  {
    const float gz = c.levelGravity[2];
    const float tilt = (gz > -1.0f && gz < 1.0f) ? acosf(gz) * 57.29578f : 0.0f;
    out.printf("Level   [%s] gravity  : %+.4f %+.4f %+.4f  (board tilt %.2f deg)\n",
               (c.flags & CAL_LEVEL) ? "OK" : "--",
               c.levelGravity[0], c.levelGravity[1], c.levelGravity[2], tilt);
  }
  out.printf("Mag     [%s] offset uT: %+.2f %+.2f %+.2f\n",
             (c.flags & CAL_MAG) ? "OK" : "--", c.magOffset[0], c.magOffset[1], c.magOffset[2]);
  out.printf("             scale    : %.4f %.4f %.4f\n", c.magScale[0], c.magScale[1], c.magScale[2]);
  out.printf("             field %.1f uT, fit error %.2f %%\n", c.magFieldStrength, c.magFitErrorPct);
  out.printf("Battery [%s] scale    : %.4f\n", (c.flags & CAL_BATTERY) ? "OK" : "--", c.batteryScale);
  out.printf("ESCs    [%s] throttle range 1000-2000 us taught\n", (c.flags & CAL_ESC) ? "OK" : "--");
  out.println(F("----------------------------"));
}

}  // namespace fc
