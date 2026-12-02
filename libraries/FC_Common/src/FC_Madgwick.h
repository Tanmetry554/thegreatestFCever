// =====================================================================
// FC_Madgwick.h
// Madgwick AHRS (S. Madgwick, 2010) with a MEASURED dt per update.
//
// The stock Arduino MadgwickAHRS library integrates with a fixed
// 1/sampleFrequency. If the real loop rate differs from what you
// passed to begin(), every gyro integration step is scaled wrong.
// This version takes dt each call instead.
//
// Inputs: gyro in deg/s, accel and mag in any consistent unit
// (they are normalised internally). Accel convention: the axis that
// points UP reads +1 g.
// =====================================================================
#pragma once

#include <math.h>

namespace fc {

class Madgwick {
 public:
  void reset() {
    q0_ = 1.0f;
    q1_ = q2_ = q3_ = 0.0f;
  }

  void setBeta(float beta) { beta_ = beta; }
  float beta() const { return beta_; }

  void update(float gx, float gy, float gz,
              float ax, float ay, float az,
              float mx, float my, float mz, float dt) {
    if (mx == 0.0f && my == 0.0f && mz == 0.0f) {
      updateIMU(gx, gy, gz, ax, ay, az, dt);
      return;
    }

    gx *= DEG2RAD;
    gy *= DEG2RAD;
    gz *= DEG2RAD;

    float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;

    float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    if (!(ax == 0.0f && ay == 0.0f && az == 0.0f)) {
      float recipNorm = invSqrt(ax * ax + ay * ay + az * az);
      ax *= recipNorm;
      ay *= recipNorm;
      az *= recipNorm;

      recipNorm = invSqrt(mx * mx + my * my + mz * mz);
      mx *= recipNorm;
      my *= recipNorm;
      mz *= recipNorm;

      const float _2q0mx = 2.0f * q0 * mx;
      const float _2q0my = 2.0f * q0 * my;
      const float _2q0mz = 2.0f * q0 * mz;
      const float _2q1mx = 2.0f * q1 * mx;
      const float _2q0 = 2.0f * q0;
      const float _2q1 = 2.0f * q1;
      const float _2q2 = 2.0f * q2;
      const float _2q3 = 2.0f * q3;
      const float _2q0q2 = 2.0f * q0 * q2;
      const float _2q2q3 = 2.0f * q2 * q3;
      const float q0q0 = q0 * q0;
      const float q0q1 = q0 * q1;
      const float q0q2 = q0 * q2;
      const float q0q3 = q0 * q3;
      const float q1q1 = q1 * q1;
      const float q1q2 = q1 * q2;
      const float q1q3 = q1 * q3;
      const float q2q2 = q2 * q2;
      const float q2q3 = q2 * q3;
      const float q3q3 = q3 * q3;

      // Reference direction of Earth's magnetic field
      const float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 +
                       _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
      const float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 +
                       my * q2q2 + _2q2 * mz * q3 - my * q3q3;
      const float _2bx = sqrtf(hx * hx + hy * hy);
      const float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 +
                         _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
      const float _4bx = 2.0f * _2bx;
      const float _4bz = 2.0f * _2bz;

      // Gradient descent corrective step
      float s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) -
                 _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                 (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                 _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
      float s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) -
                 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) +
                 _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                 (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                 (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
      float s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) -
                 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) +
                 (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                 (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                 (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
      float s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) +
                 (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
                 (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
                 _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

      const float sNorm = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
      if (sNorm > 0.0f) {
        recipNorm = invSqrt(sNorm);
        qDot1 -= beta_ * s0 * recipNorm;
        qDot2 -= beta_ * s1 * recipNorm;
        qDot3 -= beta_ * s2 * recipNorm;
        qDot4 -= beta_ * s3 * recipNorm;
      }
    }

    integrate(qDot1, qDot2, qDot3, qDot4, dt);
  }

  void updateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    gx *= DEG2RAD;
    gy *= DEG2RAD;
    gz *= DEG2RAD;

    const float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;

    float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    if (!(ax == 0.0f && ay == 0.0f && az == 0.0f)) {
      const float recipNorm = invSqrt(ax * ax + ay * ay + az * az);
      ax *= recipNorm;
      ay *= recipNorm;
      az *= recipNorm;

      const float _2q0 = 2.0f * q0;
      const float _2q1 = 2.0f * q1;
      const float _2q2 = 2.0f * q2;
      const float _2q3 = 2.0f * q3;
      const float _4q0 = 4.0f * q0;
      const float _4q1 = 4.0f * q1;
      const float _4q2 = 4.0f * q2;
      const float _8q1 = 8.0f * q1;
      const float _8q2 = 8.0f * q2;
      const float q0q0 = q0 * q0;
      const float q1q1 = q1 * q1;
      const float q2q2 = q2 * q2;
      const float q3q3 = q3 * q3;

      const float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
      const float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 +
                       _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
      const float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 +
                       _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
      const float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

      const float sNorm = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
      if (sNorm > 0.0f) {
        const float rn = invSqrt(sNorm);
        qDot1 -= beta_ * s0 * rn;
        qDot2 -= beta_ * s1 * rn;
        qDot3 -= beta_ * s2 * rn;
        qDot4 -= beta_ * s3 * rn;
      }
    }

    integrate(qDot1, qDot2, qDot3, qDot4, dt);
  }

  // Earth "up" expressed in sensor axes (unit vector). This is the same
  // gravity-direction estimate the filter's accel correction uses, so
  // dot(accel, up) is the vertical specific force (1 g at rest).
  void upVector(float up[3]) const {
    up[0] = 2.0f * (q1_ * q3_ - q0_ * q2_);
    up[1] = 2.0f * (q0_ * q1_ + q2_ * q3_);
    up[2] = q0_ * q0_ - q1_ * q1_ - q2_ * q2_ + q3_ * q3_;
  }

  float rollDeg() const {
    return atan2f(q0_ * q1_ + q2_ * q3_, 0.5f - q1_ * q1_ - q2_ * q2_) * RAD2DEG;
  }

  float pitchDeg() const {
    float s = -2.0f * (q1_ * q3_ - q0_ * q2_);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    return asinf(s) * RAD2DEG;
  }

  // -180 .. +180
  float yawDeg() const {
    return atan2f(q1_ * q2_ + q0_ * q3_, 0.5f - q2_ * q2_ - q3_ * q3_) * RAD2DEG;
  }

  // 0 .. 360
  float headingDeg() const {
    float y = yawDeg();
    return (y < 0.0f) ? y + 360.0f : y;
  }

 private:
  static constexpr float DEG2RAD = 0.0174532925f;
  static constexpr float RAD2DEG = 57.2957795f;

  static float invSqrt(float x) { return 1.0f / sqrtf(x); }

  void integrate(float d0, float d1, float d2, float d3, float dt) {
    q0_ += d0 * dt;
    q1_ += d1 * dt;
    q2_ += d2 * dt;
    q3_ += d3 * dt;
    const float n = q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_;
    if (n <= 0.0f || !isfinite(n)) {
      reset();
      return;
    }
    const float r = invSqrt(n);
    q0_ *= r;
    q1_ *= r;
    q2_ *= r;
    q3_ *= r;
  }

  float beta_ = 0.1f;
  float q0_ = 1.0f, q1_ = 0.0f, q2_ = 0.0f, q3_ = 0.0f;
};

}  // namespace fc
