// =====================================================================
// FC_LSM6DSO.h  —  LSM6DSO accel/gyro over SPI with data-ready on INT1
//
// Configuration (verified on hardware with FC_LSM6DSO_Test):
//   SPI mode 0 (same as the DPS310 sharing the bus), 10 MHz if reliable
//   accel + gyro 1.66 kHz (this chip measured ~1697 Hz), +/-16 g, +/-2000 dps
//   gyro LPF1 ~221 Hz, BDU on, I2C and I3C off, pulsed gyro data-ready on INT1
// Datasheet: ST DS12140 rev 2.
//
// Axes: as printed on the SmartElex board (X to the top connector, Y left,
// Z out of the components side). Units: accel g, gyro deg/s, temperature C.
// =====================================================================
#pragma once

#include <Arduino.h>
#include <SPI.h>

namespace fc {

class Lsm6dso {
 public:
  enum class Status : uint8_t { OK, NO_ANSWER, SDO_STUCK_HIGH, WRONG_ID, CONFIG_FAILED };

  static const char* statusText(Status s) {
    switch (s) {
      case Status::OK:             return "OK";
      case Status::NO_ANSWER:      return "no answer (WHO_AM_I 0x00): check wiring / CS / SDO short to GND";
      case Status::SDO_STUCK_HIGH: return "SDO stuck high (WHO_AM_I 0xFF): address jumper not cut?";
      case Status::WRONG_ID:       return "unexpected WHO_AM_I: loose or swapped wires";
      case Status::CONFIG_FAILED:  return "a setting did not read back correctly";
    }
    return "?";
  }

  // SPI.begin() must have been called. Other devices on the bus must be deselected.
  Status begin(SPIClass& spi, uint8_t csPin, uint8_t int1Pin) {
    spi_ = &spi;
    cs_ = csPin;
    int1_ = int1Pin;
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    pinMode(int1_, INPUT);  // no pull-up: INT1 must be low at power-up
    delay(50);              // turn-on time 35 ms

    hz_ = 1000000;
    whoAmI_ = read8(REG_WHO_AM_I);
    if (whoAmI_ == 0x00) return Status::NO_ANSWER;
    if (whoAmI_ == 0xFF) return Status::SDO_STUCK_HIGH;
    if (whoAmI_ != WHO_AM_I_VALUE) return Status::WRONG_ID;

    const uint32_t speeds[] = {10000000, 4000000, 1000000};
    for (uint32_t hz : speeds) {
      hz_ = hz;
      bool ok = true;
      for (int i = 0; i < 200 && ok; i++) ok = (read8(REG_WHO_AM_I) == WHO_AM_I_VALUE);
      if (ok) break;
    }

    write8(REG_CTRL3_C, 0x01);  // software reset
    const uint32_t t0 = millis();
    while ((read8(REG_CTRL3_C) & 0x01) && millis() - t0 < 100) {
    }
    delay(10);

    bool ok = true;
    ok &= writeVerify(REG_CTRL3_C, 0x44);   // BDU, IF_INC
    ok &= writeVerify(REG_CTRL4_C, 0x0E);   // DRDY_MASK, I2C_disable, LPF1_SEL_G
    ok &= writeVerify(REG_CTRL9_XL, 0xE2);  // I3C_disable (default DEN bits kept)
    ok &= writeVerify(REG_CTRL6_C, 0x01);   // gyro LPF1 FTYPE=001 (~221 Hz at 1.66 kHz)
    ok &= writeVerify(REG_CTRL1_XL, 0x84);  // accel 1.66 kHz, +/-16 g
    ok &= writeVerify(REG_CTRL2_G, 0x8C);   // gyro 1.66 kHz, +/-2000 dps
    ok &= writeVerify(REG_COUNTER_BDR_REG1, 0x80);  // pulsed data-ready (75 us)
    ok &= writeVerify(REG_INT1_CTRL, 0x02);         // gyro data-ready on INT1
    if (!ok) return Status::CONFIG_FAILED;

    attachInterrupt(digitalPinToInterrupt(int1_), isr, RISING);
    uint8_t dump[14];
    readBurst(REG_OUT_TEMP_L, dump, sizeof(dump));  // clear pending data
    delay(50);
    polling_ = (isrCount_ == 0);  // INT1 not seen: fall back to polling STATUS_REG
    noInterrupts();
    served_ = isrCount_;
    interrupts();
    return Status::OK;
  }

  // True when a new sample was read into a/g (g, deg/s) and tempC.
  // Call often; reads at most one sample per call.
  bool readIfReady(float a[3], float g[3], float* tempC) {
    if (polling_) {
      if (!(read8(REG_STATUS) & 0x02)) return false;
    } else {
      const uint32_t count = isrCount_;  // 32-bit read is atomic on the Teensy 4
      if (count == served_) return false;
      if (count - served_ > 1) missed_ += count - served_ - 1;
      served_ = count;
    }
    readSample(a, g, tempC);
    samples_++;
    return true;
  }

  // Blocking read of the next sample (calibration use). False on timeout.
  bool readNext(float a[3], float g[3], float* tempC, uint32_t timeoutMs = 20) {
    const uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
      if (readIfReady(a, g, tempC)) return true;
    }
    return false;
  }

  uint32_t spiHz() const { return hz_; }
  uint8_t whoAmI() const { return whoAmI_; }
  bool polling() const { return polling_; }
  uint32_t samples() const { return samples_; }
  uint32_t missed() const { return missed_; }
  uint32_t lastReadUs() const { return lastReadUs_; }

 private:
  static constexpr uint8_t REG_COUNTER_BDR_REG1 = 0x0B;
  static constexpr uint8_t REG_INT1_CTRL = 0x0D;
  static constexpr uint8_t REG_WHO_AM_I = 0x0F;
  static constexpr uint8_t REG_CTRL1_XL = 0x10;
  static constexpr uint8_t REG_CTRL2_G = 0x11;
  static constexpr uint8_t REG_CTRL3_C = 0x12;
  static constexpr uint8_t REG_CTRL4_C = 0x13;
  static constexpr uint8_t REG_CTRL6_C = 0x15;
  static constexpr uint8_t REG_CTRL9_XL = 0x18;
  static constexpr uint8_t REG_STATUS = 0x1E;
  static constexpr uint8_t REG_OUT_TEMP_L = 0x20;
  static constexpr uint8_t WHO_AM_I_VALUE = 0x6C;
  static constexpr float GYRO_DPS_PER_LSB = 0.070f;
  static constexpr float ACCEL_G_PER_LSB = 0.000488f;

  static void isr() { isrCount_++; }

  void readBurst(uint8_t reg, uint8_t* buf, uint8_t len) {
    spi_->beginTransaction(SPISettings(hz_, MSBFIRST, SPI_MODE0));
    digitalWrite(cs_, LOW);
    spi_->transfer(0x80 | reg);
    for (uint8_t i = 0; i < len; i++) buf[i] = spi_->transfer(0x00);
    digitalWrite(cs_, HIGH);
    spi_->endTransaction();
  }

  uint8_t read8(uint8_t reg) {
    uint8_t v = 0;
    readBurst(reg, &v, 1);
    return v;
  }

  void write8(uint8_t reg, uint8_t val) {
    spi_->beginTransaction(SPISettings(hz_, MSBFIRST, SPI_MODE0));
    digitalWrite(cs_, LOW);
    spi_->transfer(reg & 0x7F);
    spi_->transfer(val);
    digitalWrite(cs_, HIGH);
    spi_->endTransaction();
  }

  bool writeVerify(uint8_t reg, uint8_t val) {
    write8(reg, val);
    delayMicroseconds(50);
    return read8(reg) == val;
  }

  void readSample(float a[3], float g[3], float* tempC) {
    uint8_t b[14];
    const uint32_t t0 = micros();
    readBurst(REG_OUT_TEMP_L, b, sizeof(b));  // temp, gyro XYZ, accel XYZ
    lastReadUs_ = micros() - t0;
    for (int i = 0; i < 3; i++) {
      g[i] = (int16_t)(b[2 + 2 * i] | (b[3 + 2 * i] << 8)) * GYRO_DPS_PER_LSB;
      a[i] = (int16_t)(b[8 + 2 * i] | (b[9 + 2 * i] << 8)) * ACCEL_G_PER_LSB;
    }
    if (tempC) *tempC = 25.0f + (int16_t)(b[0] | (b[1] << 8)) / 256.0f;
  }

  SPIClass* spi_ = nullptr;
  uint8_t cs_ = 0, int1_ = 0, whoAmI_ = 0;
  uint32_t hz_ = 1000000;
  bool polling_ = false;
  uint32_t served_ = 0, missed_ = 0, samples_ = 0, lastReadUs_ = 0;

  inline static volatile uint32_t isrCount_ = 0;
};

}  // namespace fc
