// =====================================================================
// FC_Motors.h
// Standard PWM ("servo pulse") output for the four SimonK ESCs.
//
// Pulse width 1000 us = stop, 2000 us = full throttle, sent at ESC_PWM_HZ.
// The pulses come from the Teensy's hardware PWM timers, so they keep
// going on their own: nothing has to be "serviced" from the loop.
//
// That is also the one danger of PWM compared with DShot: if the sketch
// hangs, the timers keep sending the LAST pulse width and the motors keep
// spinning. PwmMotors therefore has a software watchdog: call kick() every
// loop and watchdogIsr() from an IntervalTimer. If the loop stops kicking
// for MOTOR_WATCHDOG_MS while any motor is above stop, the ISR drops every
// output to the stop pulse and latches tripped().
//
// Command units used by the sketches: 0..MOTOR_CMD_MAX (0..1000 = 0..100 %
// of the calibrated range). Pulse = ESC_MIN_US + command.
// =====================================================================
#pragma once

#include <Arduino.h>
#include "FC_Common.h"

namespace fc {

constexpr uint32_t ESC_PWM_HZ       = 400;   // SimonK accepts any rate with >= ~5 us low time
constexpr uint8_t  ESC_PWM_RES_BITS = 15;    // analogWrite resolution (global on Teensy)
constexpr uint16_t ESC_MIN_US       = 1000;  // stop (low point taught by FC_Calibration menu 13)
constexpr uint16_t ESC_MAX_US       = 2000;  // full (high point taught by FC_Calibration menu 13)
constexpr int16_t  MOTOR_CMD_MAX    = ESC_MAX_US - ESC_MIN_US;  // 1000
constexpr uint32_t MOTOR_WATCHDOG_MS = 100;

static_assert(1000000UL / ESC_PWM_HZ >= ESC_MAX_US + 100, "PWM period too short for a 2000 us pulse");

// Teensy 4.1 pins with hardware PWM (PJRC pin table). 16 and 17 have none.
constexpr bool teensy41HasPwm(uint8_t p) {
  return p <= 15 || p == 18 || p == 19 || (p >= 22 && p <= 25) || p == 28 || p == 29 || p == 33 ||
         p == 36 || p == 37 || (p >= 42 && p <= 47) || p == 51 || p == 54;
}

// Pins already used by something else on this board.
constexpr bool pinUsedElsewhere(uint8_t p) {
  return p == PIN_LED_R || p == PIN_LED_G || p == PIN_LED_B || p == PIN_BATTERY || p == PIN_BARO_CS ||
         p == 11 || p == 12 || p == 13 ||      // SPI MOSI/MISO/SCK
         p == 18 || p == 19 ||                 // Wire (SEN0694)
         p == PIN_OLED_SDA || p == PIN_OLED_SCL || p == PIN_IMU_CS || p == PIN_IMU_INT1 || p == PIN_RC_RX;
}

static_assert(teensy41HasPwm(PIN_ESC[0]) && teensy41HasPwm(PIN_ESC[1]) && teensy41HasPwm(PIN_ESC[2]) &&
                  teensy41HasPwm(PIN_ESC[3]),
              "An ESC pin has no hardware PWM on Teensy 4.1 (pins 16 and 17 have none). See PIN_ESC in FC_Common.h.");
static_assert(!pinUsedElsewhere(PIN_ESC[0]) && !pinUsedElsewhere(PIN_ESC[1]) && !pinUsedElsewhere(PIN_ESC[2]) &&
                  !pinUsedElsewhere(PIN_ESC[3]),
              "An ESC pin is already used by another device. See PIN_ESC in FC_Common.h.");

class PwmMotors {
 public:
  // Pins driven LOW: no pulses at all. A SimonK ESC that sees no signal
  // never arms. FC_Calibration uses this until ESC calibration starts.
  void beginNoSignal() {
    noInterrupts();
    for (int i = 0; i < 4; i++) {
      pinMode(PIN_ESC[i], OUTPUT);
      digitalWrite(PIN_ESC[i], LOW);
      us_[i] = 0;
    }
    pwmOn_ = false;
    interrupts();
  }

  // Starts the PWM, by default at the stop pulse (1000 us). ESC calibration
  // starts it at ESC_MAX_US instead, so the very first pulse is full throttle.
  void begin(uint16_t initialUs = ESC_MIN_US) {
    initialUs = constrain(initialUs, ESC_MIN_US, ESC_MAX_US);
    analogWriteResolution(ESC_PWM_RES_BITS);
    for (int i = 0; i < 4; i++) analogWriteFrequency(PIN_ESC[i], ESC_PWM_HZ);
    noInterrupts();
    for (int i = 0; i < 4; i++) writePin(i, initialUs);
    pwmOn_ = true;
    tripped_ = false;
    lastKickMs_ = millis();
    interrupts();
  }

  // Back to "no signal" (pins low). SimonK stops a spinning motor ~1 s after
  // the signal disappears, so use stop() to stop motors; this is for the end
  // of an ESC calibration that was cancelled.
  void noSignal() { beginNoSignal(); }

  // Throttle commands 0..MOTOR_CMD_MAX, one per motor.
  void setCommands(const int16_t cmd[4]) {
    uint16_t us[4];
    for (int i = 0; i < 4; i++) {
      const int16_t c = constrain(cmd[i], (int16_t)0, MOTOR_CMD_MAX);
      us[i] = (uint16_t)(ESC_MIN_US + c);
    }
    setPulses(us);
  }

  // Raw pulse widths. Clamped to ESC_MIN_US..ESC_MAX_US. While the watchdog
  // is tripped, everything is forced to the stop pulse until clearTrip().
  // Does nothing before begin().
  void setPulses(const uint16_t us[4]) {
    if (!pwmOn_) return;
    noInterrupts();  // the watchdog ISR also writes these registers
    for (int i = 0; i < 4; i++) {
      uint16_t u = constrain(us[i], ESC_MIN_US, ESC_MAX_US);
      if (tripped_) u = ESC_MIN_US;
      if (u != us_[i]) writePin(i, u);
    }
    interrupts();
  }

  void setAllUs(uint16_t us) {
    const uint16_t v[4] = {us, us, us, us};
    setPulses(v);
  }

  void stop() { setAllUs(ESC_MIN_US); }

  uint16_t pulseUs(int i) const { return us_[i]; }
  bool running() const { return pwmOn_; }
  bool anyAboveStop() const {
    for (int i = 0; i < 4; i++) {
      if (us_[i] > ESC_MIN_US) return true;
    }
    return false;
  }

  // ---- watchdog ----
  void kick() { lastKickMs_ = millis(); }
  bool tripped() const { return tripped_; }
  void clearTrip() {
    noInterrupts();
    tripped_ = false;
    lastKickMs_ = millis();
    interrupts();
  }
  // Call from an IntervalTimer (e.g. every 10 ms).
  void watchdogIsr() {
    if (!pwmOn_ || !anyAboveStop()) return;
    if (millis() - lastKickMs_ < MOTOR_WATCHDOG_MS) return;
    for (int i = 0; i < 4; i++) writePin(i, ESC_MIN_US);
    tripped_ = true;
  }

  // analogWrite value for a pulse width.
  static uint32_t dutyFor(uint16_t us) {
    return (uint32_t)(((uint64_t)us * ESC_PWM_HZ * (1UL << ESC_PWM_RES_BITS) + 500000ULL) / 1000000ULL);
  }

 private:
  void writePin(int i, uint16_t us) {
    analogWrite(PIN_ESC[i], (int)dutyFor(us));
    us_[i] = us;
  }

  volatile uint16_t us_[4] = {0, 0, 0, 0};
  volatile bool pwmOn_ = false;
  volatile bool tripped_ = false;
  volatile uint32_t lastKickMs_ = 0;
};

}  // namespace fc
