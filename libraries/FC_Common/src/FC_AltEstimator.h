// =====================================================================
// FC_AltEstimator.h
// Altitude + vertical speed from barometer and accelerometer.
//
// How flight controllers do it: a barometer alone is noisy (~cm-level
// sensor noise, plus air movement) and lags if you filter it hard.
// An accelerometer reacts instantly but drifts if integrated. So FCs
// integrate the earth-frame vertical acceleration and let the baro
// pull the estimate back:
//  - INAV navigation_pos_estimator.c: accel integration corrected by baro
//    position/velocity residuals, plus an accelerometer bias estimate.
//  - ArduPilot AP_InertialNav (pre-EKF): 3rd-order complementary filter,
//    gains k1 = 3/tau, k2 = 3/tau^2, k3 = 1/tau^3 on the baro error.
//  - PX4 / ArduPilot today: EKF, same idea, bigger state.
//
// This is the 3rd-order complementary filter. States:
//   z    altitude (m, up positive, relative to the baro zero)
//   vz   vertical speed (m/s)
//   bias vertical accelerometer bias correction (m/s^2)
// tau (s) sets the crossover: smaller trusts the baro more (noisier,
// less drift), larger trusts the accel more (smoother, slower to correct).
// =====================================================================
#pragma once

#include <math.h>

namespace fc {

class AltEstimator {
 public:
  explicit AltEstimator(float tauSeconds = 3.0f) { setTimeConstant(tauSeconds); }

  void setTimeConstant(float tau) {
    tau_ = tau;
    k1_ = 3.0f / tau;
    k2_ = 3.0f / (tau * tau);
    k3_ = 1.0f / (tau * tau * tau);
  }

  void reset(float altitude = 0.0f) {
    z_ = altitude;
    vz_ = 0.0f;
    bias_ = 0.0f;
    baroAlt_ = altitude;
    haveBaro_ = false;
  }

  // New baro altitude (m). Held until the next one.
  void setBaro(float altitude) {
    baroAlt_ = altitude;
    haveBaro_ = true;
  }

  // Call every IMU sample. accZ = vertical acceleration (m/s^2, up positive,
  // gravity removed), dt in seconds.
  void update(float accZ, float dt) {
    if (!haveBaro_ || dt <= 0.0f) return;

    // Correction from the baro error
    const float err = baroAlt_ - z_;
    bias_ += err * k3_ * dt;
    vz_   += err * k2_ * dt;
    z_    += err * k1_ * dt;

    // Prediction from the accelerometer
    const float a = accZ + bias_;
    z_  += vz_ * dt + 0.5f * a * dt * dt;
    vz_ += a * dt;

    // Keep a runaway bias from wrecking the estimate (|bias| > ~0.2 g is not physical here)
    if (bias_ > 2.0f) bias_ = 2.0f;
    if (bias_ < -2.0f) bias_ = -2.0f;
  }

  float altitude() const { return z_; }
  float verticalSpeed() const { return vz_; }
  float accelBias() const { return bias_; }
  float timeConstant() const { return tau_; }

 private:
  float tau_ = 3.0f, k1_ = 1.0f, k2_ = 0.33f, k3_ = 0.037f;
  float z_ = 0.0f, vz_ = 0.0f, bias_ = 0.0f;
  float baroAlt_ = 0.0f;
  bool haveBaro_ = false;
};

// Vertical acceleration (m/s^2, up positive, gravity removed) from a
// corrected accel reading in g and the AHRS up vector.
inline float verticalAccel(const float accelG[3], const float up[3]) {
  const float fz = accelG[0] * up[0] + accelG[1] * up[1] + accelG[2] * up[2];  // g
  return (fz - 1.0f) * 9.80665f;
}

// Standard atmosphere: altitude (m) of pressure p relative to reference p0 (same units).
inline float pressureToAltitude(float p, float p0) {
  return 44330.0f * (1.0f - powf(p / p0, 0.1903f));
}

}  // namespace fc
