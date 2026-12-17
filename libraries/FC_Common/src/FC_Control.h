// =====================================================================
// FC_Control.h
// Building blocks of the flight controller: low-pass filters, the rate PID,
// stick rate curves, the quad-X mixer and the at-rest gyro calibrator.
//
// Units used throughout:
//   rates     deg/s, body axes of the FC (X forward, Y left, Z up):
//             +X = roll right (left side up), +Y = nose down, +Z = nose left
//   angles    deg, same signs (Madgwick rollDeg / pitchDeg)
//   outputs   fractions of full motor range (0..1 throttle, +/- corrections)
// =====================================================================
#pragma once

#include <math.h>
#include <stdint.h>

#include "FC_Common.h"

namespace fc {

constexpr float FC_PI = 3.14159265f;

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// =====================================================================
// FILTERS
// =====================================================================

// First-order low-pass.
class Pt1Lpf {
 public:
  void init(float cutoffHz, float sampleHz) {
    if (cutoffHz <= 0.0f || sampleHz <= 0.0f) {
      k_ = 1.0f;  // pass-through
      return;
    }
    const float rc = 1.0f / (2.0f * FC_PI * cutoffHz);
    const float dt = 1.0f / sampleHz;
    k_ = dt / (rc + dt);
  }
  float apply(float x) {
    y_ += k_ * (x - y_);
    return y_;
  }
  void reset(float v = 0.0f) { y_ = v; }
  float value() const { return y_; }

 private:
  float k_ = 1.0f;
  float y_ = 0.0f;
};

// Second-order Butterworth low-pass (RBJ cookbook, Q = 0.7071),
// transposed direct form II. A cutoff at or above 0.45 x sample rate
// makes it a pass-through.
class BiquadLpf {
 public:
  void init(float cutoffHz, float sampleHz) {
    if (cutoffHz <= 0.0f || sampleHz <= 0.0f || cutoffHz >= 0.45f * sampleHz) {
      b0_ = 1.0f;
      b1_ = b2_ = a1_ = a2_ = 0.0f;
      return;
    }
    const float w0 = 2.0f * FC_PI * cutoffHz / sampleHz;
    const float sn = sinf(w0), cs = cosf(w0);
    const float alpha = sn / (2.0f * 0.70710678f);
    const float a0 = 1.0f + alpha;
    b0_ = (1.0f - cs) * 0.5f / a0;
    b1_ = (1.0f - cs) / a0;
    b2_ = b0_;
    a1_ = -2.0f * cs / a0;
    a2_ = (1.0f - alpha) / a0;
  }
  float apply(float x) {
    const float y = b0_ * x + s1_;
    s1_ = b1_ * x - a1_ * y + s2_;
    s2_ = b2_ * x - a2_ * y;
    return y;
  }
  // Settles the filter as if it had seen `v` forever (no start-up transient).
  void reset(float v = 0.0f) {
    s2_ = (b2_ - a2_) * v;
    s1_ = (1.0f - b0_) * v;
  }

 private:
  float b0_ = 1.0f, b1_ = 0.0f, b2_ = 0.0f, a1_ = 0.0f, a2_ = 0.0f;
  float s1_ = 0.0f, s2_ = 0.0f;
};

// =====================================================================
// RATE PID (one axis)
// =====================================================================
struct PidGains {
  float kp;        // output per deg/s of rate error
  float ki;        // output per deg of accumulated rate error (per deg/s per s)
  float kd;        // output per deg/s^2 (D on the measured rate, not the error)
  float iLimit;    // |I| clamp, output units
  float outLimit;  // |P+I+D| clamp, output units
};

class RatePid {
 public:
  void setGains(const PidGains& g) { g_ = g; }
  const PidGains& gains() const { return g_; }
  void initDterm(float cutoffHz, float sampleHz) { dLpf_.init(cutoffHz, sampleHz); }

  void reset() {
    i_ = p_ = d_ = out_ = 0.0f;
    havePrev_ = false;
    dLpf_.reset(0.0f);
  }

  // `saturated`: the mixer could not deliver last step's output. The I-term
  // is then only allowed to shrink (conditional-integration anti-windup).
  // `integrate` false holds the I-term at zero (e.g. still on the ground).
  float update(float setpoint, float measured, float dt, bool saturated, bool integrate = true) {
    const float err = setpoint - measured;
    p_ = g_.kp * err;

    const bool growing = (err > 0.0f && i_ >= 0.0f) || (err < 0.0f && i_ <= 0.0f);
    if (!integrate) {
      i_ = 0.0f;
    } else if (!(saturated && growing)) {
      i_ = clampf(i_ + g_.ki * err * dt, -g_.iLimit, g_.iLimit);
    }

    // D on measurement: no kick when the setpoint jumps.
    float rateOfChange = 0.0f;
    if (havePrev_ && dt > 0.0f) rateOfChange = (measured - prev_) / dt;
    prev_ = measured;
    havePrev_ = true;
    d_ = -g_.kd * dLpf_.apply(rateOfChange);

    out_ = clampf(p_ + i_ + d_, -g_.outLimit, g_.outLimit);
    return out_;
  }

  float p() const { return p_; }
  float i() const { return i_; }
  float d() const { return d_; }
  float out() const { return out_; }

 private:
  PidGains g_{0, 0, 0, 0, 0};
  BiquadLpf dLpf_;
  float i_ = 0.0f, p_ = 0.0f, d_ = 0.0f, out_ = 0.0f;
  float prev_ = 0.0f;
  bool havePrev_ = false;
};

// =====================================================================
// STICK CURVES
// =====================================================================
// stick -1..1 -> rate deg/s. expo 0 = linear, 1 = pure cubic (soft centre).
inline float stickToRate(float stick, float maxRateDps, float expo) {
  stick = clampf(stick, -1.0f, 1.0f);
  return maxRateDps * (stick * (1.0f - expo) + stick * stick * stick * expo);
}

// =====================================================================
// QUAD-X MIXER
// Motor order (FC_Common.h): M1 front-left, M2 rear-left, M3 rear-right,
// M4 front-right. Spin directions from MOTOR_SPIN_CW.
// =====================================================================
constexpr float MIX_ROLL[4]  = {+1.0f, +1.0f, -1.0f, -1.0f};  // + roll right: left side (M1, M2) up
constexpr float MIX_PITCH[4] = {-1.0f, +1.0f, +1.0f, -1.0f};  // + nose down: rear (M2, M3) up
// + nose left (CCW seen from above): speed up the CW-spinning motors, whose
// drag twists the frame CCW.
constexpr float mixYawFactor(int i) { return MOTOR_SPIN_CW[i] ? +1.0f : -1.0f; }

struct MixerOutput {
  float motor[4];
  bool saturated;  // corrections had to be scaled down to fit
};

// throttle: 0..1 collective. roll/pitch/yaw: corrections (output units).
// Every motor ends up in [idle, maxOut]. If the corrections need more spread
// than (maxOut - idle), they are scaled down together (attitude keeps its
// direction, loses magnitude) and `saturated` is set. Then the collective is
// shifted as little as possible so the whole set fits: near full throttle it
// is lowered, near idle it is raised.
inline MixerOutput mixQuadX(float throttle, float roll, float pitch, float yaw, float idle, float maxOut) {
  MixerOutput o;
  o.saturated = false;
  float d[4];
  float lo = 1e9f, hi = -1e9f;
  for (int i = 0; i < 4; i++) {
    d[i] = MIX_ROLL[i] * roll + MIX_PITCH[i] * pitch + mixYawFactor(i) * yaw;
    if (d[i] < lo) lo = d[i];
    if (d[i] > hi) hi = d[i];
  }
  const float span = hi - lo;
  const float room = maxOut - idle;
  if (span > room && span > 0.0f) {
    const float s = room / span;
    for (int i = 0; i < 4; i++) d[i] *= s;
    lo *= s;
    hi *= s;
    o.saturated = true;
  }
  float t = throttle;
  if (t + hi > maxOut) t = maxOut - hi;
  if (t + lo < idle) t = idle - lo;
  for (int i = 0; i < 4; i++) o.motor[i] = clampf(t + d[i], idle, maxOut);
  return o;
}

// =====================================================================
// HEADING
// Angles in degrees, counter-clockwise positive seen from above (same as
// Madgwick yaw), 0 = magnetic north.
// =====================================================================
inline float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Compass heading from a calibrated magnetometer reading in FC axes
// (X forward, Y left, Z up), levelled with the current roll and pitch.
inline float tiltCompensatedHeading(const float m[3], float rollDeg, float pitchDeg) {
  const float d = FC_PI / 180.0f;
  const float cr = cosf(rollDeg * d), sr = sinf(rollDeg * d);
  const float cp = cosf(pitchDeg * d), sp = sinf(pitchDeg * d);
  // m_level = Ry(pitch) * Rx(roll) * m
  const float y1 = m[1] * cr - m[2] * sr;
  const float z1 = m[1] * sr + m[2] * cr;
  const float xl = m[0] * cp + z1 * sp;
  const float yl = y1;
  // North seen at angle -heading in the levelled body frame.
  return atan2f(-yl, xl) * (180.0f / FC_PI);
}

// Heading = gyro-integrated yaw (instant, but drifts slowly with gyro bias)
// + an offset that is pulled slowly towards the compass (absolute, but noisy
// and bent by motor currents). Without compass updates it is gyro-only.
// The correction is a PI loop: it also learns the gyro's drift rate (e.g. as
// the gyro warms up), so a steady drift leaves no lasting heading error.
class HeadingEstimator {
 public:
  void reset() {
    offset_ = 0.0f;
    drift_ = 0.0f;
    haveMag_ = false;
  }
  // Every sample, with the attitude filter's yaw.
  float update(float gyroYawDeg) {
    heading_ = wrap180(gyroYawDeg + offset_);
    return heading_;
  }
  // With each trustworthy compass heading. tauS: correction time constant;
  // maxRateDps caps how fast the correction may turn the heading. allowSnap:
  // the first reading may set the heading at once (only safe on the ground).
  void addMag(float magHeadingDeg, float gyroYawDeg, float dt, float tauS, float maxRateDps, bool allowSnap) {
    const float target = wrap180(magHeadingDeg - gyroYawDeg);
    if (!haveMag_ && allowSnap) {
      offset_ = target;
      haveMag_ = true;
      return;
    }
    if (tauS <= 0.0f) tauS = 0.01f;
    const float err = wrap180(target - offset_);
    // Critically damped PI with time constant tauS.
    drift_ = clampf(drift_ + err / (tauS * tauS) * dt, -MAX_DRIFT_DPS, MAX_DRIFT_DPS);
    const float step = clampf((2.0f / tauS) * err * dt + drift_ * dt, -maxRateDps * dt, maxRateDps * dt);
    offset_ = wrap180(offset_ + step);
  }
  float driftDps() const { return drift_; }
  float heading() const { return heading_; }
  bool hasMag() const { return haveMag_; }

 private:
  static constexpr float MAX_DRIFT_DPS = 1.0f;  // a gyro drifting faster than this is broken
  float offset_ = 0.0f;
  float drift_ = 0.0f;  // learned gyro yaw drift, deg/s
  float heading_ = 0.0f;
  bool haveMag_ = false;
};

// =====================================================================
// GYRO BIAS AT REST (non-blocking)
// Feed raw gyro (deg/s) and raw accel (g) samples. Reports DONE with the
// mean gyro as bias once `samplesNeeded` arrive with the board still, or
// MOVED (and starts over) if the noise says it was moved.
// =====================================================================
class GyroBiasCalibrator {
 public:
  enum Result : uint8_t { COLLECTING, DONE, MOVED };

  void start(uint32_t samplesNeeded, float maxGyroStdDps, float maxAccelStdG) {
    need_ = samplesNeeded;
    maxG_ = maxGyroStdDps;
    maxA_ = maxAccelStdG;
    restart();
  }
  void restart() {
    n_ = 0;
    for (int i = 0; i < 3; i++) mean_[i] = m2_[i] = 0.0;
    aMean_ = aM2_ = 0.0;
  }

  Result add(const float g[3], const float a[3]) {
    n_++;
    for (int i = 0; i < 3; i++) {
      const double d = g[i] - mean_[i];
      mean_[i] += d / n_;
      m2_[i] += d * (g[i] - mean_[i]);
    }
    const double an = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
    const double d = an - aMean_;
    aMean_ += d / n_;
    aM2_ += d * (an - aMean_);
    if (n_ < need_) return COLLECTING;

    bool still = sqrt(aM2_ / (n_ - 1)) <= maxA_;
    for (int i = 0; i < 3; i++) still = still && sqrt(m2_[i] / (n_ - 1)) <= maxG_;
    if (!still) {
      restart();
      return MOVED;
    }
    for (int i = 0; i < 3; i++) bias_[i] = (float)mean_[i];
    return DONE;
  }

  const float* bias() const { return bias_; }
  uint32_t samples() const { return n_; }

 private:
  uint32_t need_ = 1, n_ = 0;
  float maxG_ = 0.5f, maxA_ = 0.02f;
  double mean_[3] = {0, 0, 0}, m2_[3] = {0, 0, 0};
  double aMean_ = 0, aM2_ = 0;
  float bias_[3] = {0, 0, 0};
};

}  // namespace fc
