// =====================================================================
// FC_Sen0694Fast.h
// Faster reads for the DFRobot SEN0694 (BMI323 + BMM350) over I2C.
//
// The module has its own microcontroller. The DFRobot library writes the
// register address, waits delay(10) for the module firmware, then reads.
// It does this separately for accel+gyro and for mag, so a 9-DOF read
// costs two waits (~20 ms) and blocks the whole loop.
//
// This reader:
//  - reads accel, gyro and mag in ONE 24-byte transaction (registers
//    0x0010..0x001B are contiguous), so 9-DOF costs one wait;
//  - is split into start() / poll(), so the wait does not block the loop;
//  - has a configurable wait. 10 ms is the library value; 7 ms was measured
//    as the shortest that still gives fresh, valid data (MAG_READ_WAIT_US).
//
// IMPORTANT: the module's firmware only refreshes the sensor whose registers
// are requested. A burst from 0x0010 refreshes accel/gyro but NOT the mag
// block, which then stays stale (all zeros after power-up). For the
// magnetometer use setMagOnly(true): requests start at 0x0016, like the
// DFRobot library's own magnetometer read.
//
// Use the DFRobot library for begin()/configuration, then this for data.
// =====================================================================
#pragma once

#include <Arduino.h>
#include <Wire.h>

namespace fc {

class Sen0694Fast {
 public:
  static constexpr uint16_t REG_DATA_START = 0x0010;  // accel X (I2C register map)
  static constexpr uint8_t  DATA_BYTES     = 24;      // accel 3x int16, gyro 3x int16, mag 3x int32
  static constexpr uint16_t REG_MAG_START  = 0x0016;  // mag X low word
  static constexpr uint8_t  MAG_BYTES      = 12;      // mag 3x int32 (0.01 uT)

  Sen0694Fast(TwoWire& wire, uint8_t addr) : wire_(wire), addr_(addr) {}

  void setWaitUs(uint32_t us) { waitUs_ = us; }
  // true: read only the magnetometer (the only way to get fresh mag data).
  void setMagOnly(bool on) { magOnly_ = on; }
  uint32_t waitUs() const { return waitUs_; }

  // Must match the ranges configured on the module.
  void setRanges(float accelRangeG, float gyroRangeDps) {
    accelScale_ = accelRangeG / 32768.0f;
    gyroScale_  = gyroRangeDps / 32768.0f;
  }

  // Phase 1: send the register address. Returns false on an I2C error.
  bool start() {
    const uint16_t reg = magOnly_ ? REG_MAG_START : REG_DATA_START;
    wire_.beginTransmission(addr_);
    wire_.write((uint8_t)(reg & 0xFF));
    wire_.write((uint8_t)(reg >> 8));
    pending_ = (wire_.endTransmission() == 0);
    startUs_ = micros();
    return pending_;
  }

  bool pending() const { return pending_; }
  bool ready() const { return pending_ && (micros() - startUs_ >= waitUs_); }

  // Phase 2: once ready(), fetch and decode. a = g, g = dps, m = uT.
  bool finish(float a[3], float g[3], float m[3]) {
    pending_ = false;
    if (magOnly_) {
      for (int i = 0; i < 3; i++) a[i] = g[i] = 0.0f;
      if (wire_.requestFrom(addr_, MAG_BYTES) != MAG_BYTES || wire_.available() < MAG_BYTES) {
        while (wire_.available()) wire_.read();
        return false;
      }
      uint8_t b[MAG_BYTES];
      for (uint8_t i = 0; i < MAG_BYTES; i++) b[i] = (uint8_t)wire_.read();
      for (int i = 0; i < 3; i++) {
        const uint8_t* p = &b[4 * i];
        m[i] = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)) * 0.01f;
      }
      return true;
    }
    if (wire_.requestFrom(addr_, DATA_BYTES) != DATA_BYTES || wire_.available() < DATA_BYTES) {
      while (wire_.available()) wire_.read();
      return false;
    }
    uint8_t b[DATA_BYTES];
    for (uint8_t i = 0; i < DATA_BYTES; i++) b[i] = (uint8_t)wire_.read();

    for (int i = 0; i < 3; i++) {
      const int16_t ra = (int16_t)((uint16_t)b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));
      const int16_t rg = (int16_t)((uint16_t)b[6 + 2 * i] | ((uint16_t)b[6 + 2 * i + 1] << 8));
      const uint8_t* p = &b[12 + 4 * i];
      const int32_t rm = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
      a[i] = ra * accelScale_;
      g[i] = rg * gyroScale_;
      m[i] = rm * 0.01f;  // module reports 0.01 uT units
    }
    return true;
  }

  // Blocking convenience: start, wait, finish.
  bool read(float a[3], float g[3], float m[3]) {
    if (!start()) return false;
    while (!ready()) {
    }
    return finish(a, g, m);
  }

 private:
  TwoWire& wire_;
  uint8_t addr_;
  uint32_t waitUs_ = 10000;
  uint32_t startUs_ = 0;
  bool pending_ = false;
  bool magOnly_ = false;
  float accelScale_ = 8.0f / 32768.0f;
  float gyroScale_ = 2000.0f / 32768.0f;
};

}  // namespace fc
