// =====================================================================
// FC_Calibration.ino  —  Teensy 4.1 / F330 sensor calibration tool
//
// Serial Monitor: 115200 baud, line ending = "Newline" (or "Both NL & CR").
//
// Calibrates and stores in EEPROM (shared format in FC_Common.h):
//   1. Gyro bias
//   2. Accelerometer 6-point (offset + scale per axis)
//   3. Level trim (sensor board tilt relative to the frame)
//   4. Magnetometer (hard iron + diagonal soft iron, ellipsoid fit)
//   5. Battery voltage scale (needs a multimeter)
//  11. Receiver (FlySky iBUS on Serial5 / pin 21): stick mapping, ranges,
//      arm switch, and what the receiver does on signal loss (failsafe).
//      Stored in its own EEPROM record (FC_RC.h).
//  13. ESC throttle calibration (SimonK, PWM): teaches all four ESCs
//      1000 us = stop, 2000 us = full. The range is stored in the ESCs;
//      the FC only records that it was done (CAL_ESC flag).
//
// Each step saves immediately when it succeeds. A failed step leaves
// the previously stored values untouched.
//
// ESC signal pins stay LOW (no signal) except during menu 13, which turns
// the signal off again when it ends. With a LiPo plugged in, the ESCs
// therefore don't arm here and may beep periodically. That is expected.
// =====================================================================

#include <Arduino.h>
#include <Wire.h>

#define IMU_COMM_I2C
#include "DFRobot_Multi_DOF_IMU.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <FC_Common.h>
#include <FC_Madgwick.h>
#include <FC_Sen0694Fast.h>
#include <FC_LSM6DSO.h>
#include <FC_RC.h>
#include <FC_Motors.h>
#include <SPI.h>

using namespace fc;

// =====================================================================
// SETTINGS
// =====================================================================
constexpr float STILL_GYRO_STD_DPS = 0.5f;    // max gyro noise (1 sigma) to count as "still". SEN0694 measured
                                              // 0.09-0.14 dps at rest once the +/-2000 dps range is applied.
constexpr float STILL_ACCEL_STD_G  = 0.02f;   // max accel noise (1 sigma) to count as "still"

constexpr uint32_t GYRO_SAMPLE_MS  = 3000;
// The module delivers ~90 accel/gyro reads per second over I2C (library limit).
constexpr uint32_t MIN_SAMPLES     = 30;
constexpr uint32_t ACCEL_SAMPLE_MS = 2000;
constexpr uint32_t LEVEL_SAMPLE_MS = 2000;

constexpr float ACCEL_AXIS_MIN_G       = 0.80f;  // dominant axis must read at least this
constexpr float ACCEL_AXIS_MAX_OTHER_G = 0.10f;  // other axes below this (~6 deg misalignment -> <0.6% error)
constexpr float LEVEL_MAX_TILT_DEG     = 15.0f;

constexpr uint32_t MAG_MAX_DURATION_MS = 60000;
constexpr uint32_t MAG_MIN_DURATION_MS = 15000;
constexpr uint32_t MAG_SAMPLE_MS       = 20;     // 50 Hz
constexpr int      MAG_MAX_SAMPLES     = 3000;
constexpr float    MAG_MAX_VALID_UT    = 300.0f; // reject glitches
constexpr float    MAG_COVERAGE_RATIO  = 1.5f;   // per-axis span must reach 1.5 x radius (2.0 = perfect)
constexpr float    MAG_WARN_FIT_PCT    = 5.0f;

constexpr float BATTERY_SCALE_MIN = 0.85f;
constexpr float BATTERY_SCALE_MAX = 1.15f;

constexpr uint16_t RC_MOVE_MIN_US     = 250;   // a stick/switch move must change its channel this much
constexpr uint16_t RC_MIN_STICK_SPAN  = 600;   // stick channels must sweep at least this (max - min)
constexpr uint16_t RC_CENTRE_WARN_US  = 30;    // warn if a stick's rest is this far from mid-travel
constexpr uint16_t RC_SHORT_SPAN_US   = 900;   // warn if a stick spans less than this
constexpr uint16_t RC_CROSS_MAX_US    = 150;   // while holding one stick, others may drift this much
constexpr uint16_t RC_FAILSAFE_MARGIN = 30;    // failsafe throttle must be this far below the normal minimum

constexpr float    ESC_BACKFEED_V      = 1.5f;   // LiPo rail above this with the LiPo out = fed from USB
constexpr uint32_t ESC_UNPLUGGED_MS    = 3000;   // LiPo out this long before the full signal (ESC caps drain)
constexpr uint32_t ESC_PLUG_TIMEOUT_MS = 60000;  // wait this long for the LiPo to be plugged / unplugged
constexpr uint32_t ESC_HIGH_MAX_MS     = 15000;  // full-throttle signal drops to stop by itself after this
constexpr uint32_t ESC_LIPO_LOST_MS    = 300;    // rail below BATT_PRESENT_V this long = LiPo pulled
constexpr uint32_t ESC_STOP_HOLD_MS    = 4000;   // stop pulse held at least this long (SimonK saves, arms)

// =====================================================================
// HARDWARE
// =====================================================================
DFRobot_Multi_DOF_IMU_I2C imu(DFRobot_Multi_DOF_IMU::eSensorModel9DOF, &Wire, IMU_I2C_ADDRESS);
DFRobot_Multi_DOF_IMU::sSensorData_t rawAccel, rawGyro, rawMag;
Sen0694Fast fastMag(Wire, IMU_I2C_ADDRESS);  // SEN0694: magnetometer only
Lsm6dso lsm;                                 // accel + gyro
IbusReceiver rc;                             // FlySky iBUS on Serial5 (pin 21)
PwmMotors escs;                              // SimonK ESCs on pins 1, 8, 14, 15 (no signal until menu 13)
bool escSignalUsed = false;                  // menu 13 has sent ESC pulses since boot

// Declared here (default argument lives only here) so it can be called before its definition.
bool configureImu(bool highPerf = IMU_HIGH_PERFORMANCE);

Adafruit_SSD1306 display(128, 64, &Wire2, -1, 400000UL, 400000UL);

bool lsmOk  = false;
bool magOk  = false;
bool oledOk = false;

CalibrationData  cal;
SensorCorrection corr;
RcCalibration    rcCal;
bool             rcCalOk = false;

static float magSamples[MAG_MAX_SAMPLES][3];  // 36 KB, fine on Teensy 4.1

// =====================================================================
// SMALL HELPERS
// =====================================================================
struct Welford3 {
  double mean[3];
  double m2[3];
  uint32_t n;

  void reset() {
    for (int i = 0; i < 3; i++) mean[i] = m2[i] = 0.0;
    n = 0;
  }
  void add(const float v[3]) {
    n++;
    for (int i = 0; i < 3; i++) {
      const double d = v[i] - mean[i];
      mean[i] += d / n;
      m2[i] += d * (v[i] - mean[i]);
    }
  }
  float stddev(int i) const { return (n > 1) ? (float)sqrt(m2[i] / (n - 1)) : 0.0f; }
  float maxStd() const {
    float m = stddev(0);
    if (stddev(1) > m) m = stddev(1);
    if (stddev(2) > m) m = stddev(2);
    return m;
  }
  void meanTo(float out[3]) const {
    for (int i = 0; i < 3; i++) out[i] = (float)mean[i];
  }
};

void oledShow(const char* l1, const char* l2 = "", const char* l3 = "", const char* l4 = "") {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("FC CALIBRATION"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  display.setCursor(0, 14);
  display.println(l1);
  display.setCursor(0, 26);
  display.println(l2);
  display.setCursor(0, 38);
  display.println(l3);
  display.setCursor(0, 50);
  display.println(l4);
  display.display();
}

// Accel + gyro: the next LSM6DSO sample (raw axes, g and deg/s), ~1.7 kHz.
bool readImu6(float a[3], float g[3]) {
  return lsmOk && lsm.readNext(a, g, nullptr);
}

// Magnetometer: one blocking SEN0694 read (~7 ms), raw module axes, uT.
bool readMagRaw(float m[3]) {
  if (!magOk) return false;
  float a[3], g[3];
  if (fastMag.pending()) {
    while (!fastMag.ready()) {
    }
    fastMag.finish(a, g, m);
  }
  return fastMag.read(a, g, m);
}

// Magnetometer in the background, for loops that also read the fast IMU.
// Returns true when a new raw reading was stored in m.
bool pollMagRaw(float m[3]) {
  if (!magOk) return false;
  if (!fastMag.pending()) {
    fastMag.start();
    return false;
  }
  if (!fastMag.ready()) return false;
  float a[3], g[3];
  const bool ok = fastMag.finish(a, g, m);
  fastMag.start();
  return ok;
}

// Samples raw LSM6DSO accel + gyro (~1.7 kHz) for `ms`.
bool sampleImu(uint32_t ms, Welford3& a, Welford3& g) {
  a.reset();
  g.reset();
  uint32_t attempts = 0;
  const uint32_t start = millis();
  while (millis() - start < ms) {
    float av[3], gv[3];
    attempts++;
    if (!readImu6(av, gv)) continue;
    a.add(av);
    g.add(gv);
  }
  const float seconds = ms / 1000.0f;
  Serial.printf("IMU: %lu good reads of %lu attempts in %.1f s (%.0f Hz)\n",
                (unsigned long)a.n, (unsigned long)attempts, seconds, a.n / seconds);
  return a.n >= MIN_SAMPLES;
}

bool isStill(const Welford3& a, const Welford3& g) {
  return a.maxStd() < STILL_ACCEL_STD_G && g.maxStd() < STILL_GYRO_STD_DPS;
}

// ---- Serial line input ------------------------------------------------
static bool lastCharWasCR = false;

// Blocks until a line arrives. Returns its length (0 = Enter only).
size_t readLine(char* buf, size_t len) {
  size_t i = 0;
  for (;;) {
    while (!Serial.available()) {
      rc.update();  // keep the receiver's serial buffer drained
      yield();
    }
    const char c = (char)Serial.read();
    if (c == '\n' && lastCharWasCR && i == 0) {  // LF of a CRLF pair
      lastCharWasCR = false;
      continue;
    }
    lastCharWasCR = (c == '\r');
    if (c == '\r' || c == '\n') {
      buf[i] = '\0';
      while (i > 0 && buf[i - 1] == ' ') buf[--i] = '\0';
      return i;
    }
    if (i + 1 < len) buf[i++] = c;
  }
}

// Returns false if the user typed q (cancel).
bool waitForEnter() {
  char buf[16];
  readLine(buf, sizeof(buf));
  return !(buf[0] == 'q' || buf[0] == 'Q');
}

bool askYesNo() {
  char buf[16];
  readLine(buf, sizeof(buf));
  return buf[0] == 'y' || buf[0] == 'Y';
}

void flushInput() {
  delay(20);
  while (Serial.available()) Serial.read();
  lastCharWasCR = false;
}

bool saveAndReport(const char* what) {
  cal.flags |= CAL_IMU_LSM6DSO;  // gyro/accel/level in this record belong to the LSM6DSO
  if (saveCalibration(cal)) {
    corr.begin(cal);
    Serial.printf(">> %s saved to EEPROM.\n", what);
    setRGB(false, true, false);
    oledShow(what, "SAVED");
    return true;
  }
  Serial.println(F(">> EEPROM write/verify FAILED."));
  setRGB(true, false, false);
  oledShow(what, "EEPROM FAILED");
  return false;
}

void fail(const char* msg) {
  Serial.print(F(">> FAILED: "));
  Serial.println(msg);
  setRGB(true, false, false);
  oledShow("FAILED", msg);
}

bool requireImu() {
  if (lsmOk) return true;
  Serial.println(F("LSM6DSO not working. Check its SPI wiring (CS 34, INT1 22); FC_LSM6DSO_Test diagnoses it."));
  return false;
}

bool requireMag() {
  if (magOk) return true;
  Serial.println(F("SEN0694 magnetometer not detected. Check Wire pins 18/19 and the DIP switches."));
  return false;
}

// =====================================================================
// 1. GYRO BIAS
// =====================================================================
void calibrateGyro() {
  if (!requireImu()) return;
  Serial.println(F("\n[1] GYRO BIAS"));
  Serial.println(F("Put the quad on a solid surface and don't touch it or the table."));
  Serial.println(F("Press Enter to start (q = cancel)."));
  oledShow("Gyro: keep still", "Enter = start");
  if (!waitForEnter()) return;

  delay(1000);  // let hand-induced vibration die out
  setRGB(false, false, true);
  oledShow("Gyro: sampling...", "DON'T TOUCH");
  Welford3 a, g;
  if (!sampleImu(GYRO_SAMPLE_MS, a, g)) {
    fail("Too few IMU reads");
    return;
  }
  Serial.printf("Gyro std: %.3f %.3f %.3f dps, accel std: %.4f g\n",
                g.stddev(0), g.stddev(1), g.stddev(2), a.maxStd());
  if (!isStill(a, g)) {
    fail("Movement detected, retry");
    return;
  }

  float bias[3];
  g.meanTo(bias);
  Serial.printf("Gyro bias: %+.3f %+.3f %+.3f dps\n", bias[0], bias[1], bias[2]);
  if (fabsf(bias[0]) > 10 || fabsf(bias[1]) > 10 || fabsf(bias[2]) > 10) {
    Serial.println(F("Warning: bias above 10 dps is unusually large for a BMI323."));
  }
  memcpy(cal.gyroBias, bias, sizeof(bias));
  cal.flags |= CAL_GYRO;
  saveAndReport("Gyro bias");
  Serial.println(F("Note: FC_SensorTest re-measures gyro bias at every boot (bias drifts with"));
  Serial.println(F("temperature). This stored value is only the fallback if the quad is moving at boot."));
}

// =====================================================================
// 2. ACCELEROMETER 6-POINT
// =====================================================================
void calibrateAccel() {
  if (!requireImu()) return;
  Serial.println(F("\n[2] ACCELEROMETER 6-POINT"));
  Serial.println(F("You'll hold the board (or whole quad) with each axis pointing straight UP, then DOWN."));
  Serial.println(F("Do it in any order; the code detects which side is up. Push it against"));
  Serial.println(F("a square box edge or wall for accuracy, and keep it still while it samples."));

  const char* axisName = "XYZ";
  float posG[3] = {0, 0, 0}, negG[3] = {0, 0, 0};
  bool havePos[3] = {false, false, false}, haveNeg[3] = {false, false, false};

  for (;;) {
    int done = 0;
    Serial.print(F("\nCaptured: "));
    for (int i = 0; i < 3; i++) {
      Serial.printf("+%c[%s] -%c[%s] ", axisName[i], havePos[i] ? "x" : " ",
                    axisName[i], haveNeg[i] ? "x" : " ");
      done += havePos[i] + haveNeg[i];
    }
    Serial.println();
    if (done == 6) break;

    char status[22];
    snprintf(status, sizeof(status), "%d/6 captured", done);
    oledShow("Accel 6-point", status, "Axis UP, still", "Enter = capture");
    Serial.println(F("Place it with one axis pointing UP, hold still, press Enter (q = cancel)."));
    if (!waitForEnter()) {
      Serial.println(F("Accel calibration cancelled, nothing saved."));
      return;
    }

    delay(500);
    setRGB(false, false, true);
    Welford3 a, g;
    if (!sampleImu(ACCEL_SAMPLE_MS, a, g)) {
      fail("Too few IMU reads");
      continue;
    }
    setRGB(false, false, false);
    if (!isStill(a, g)) {
      Serial.printf("Moved during capture (accel std %.4f g, gyro std %.2f dps). Retry.\n",
                    a.maxStd(), g.maxStd());
      continue;
    }

    float mean[3];
    a.meanTo(mean);
    int axis = 0;
    for (int i = 1; i < 3; i++) {
      if (fabsf(mean[i]) > fabsf(mean[axis])) axis = i;
    }
    float other = 0;
    for (int i = 0; i < 3; i++) {
      if (i != axis && fabsf(mean[i]) > other) other = fabsf(mean[i]);
    }
    if (fabsf(mean[axis]) < ACCEL_AXIS_MIN_G || other > ACCEL_AXIS_MAX_OTHER_G) {
      Serial.printf("Not aligned with an axis (x=%+.3f y=%+.3f z=%+.3f). Straighten it and retry.\n",
                    mean[0], mean[1], mean[2]);
      continue;
    }

    const bool positive = mean[axis] > 0;
    if ((positive && havePos[axis]) || (!positive && haveNeg[axis])) {
      Serial.printf("%c%c was already captured; replacing it with this one.\n",
                    positive ? '+' : '-', axisName[axis]);
    }
    if (positive) {
      posG[axis] = mean[axis];
      havePos[axis] = true;
    } else {
      negG[axis] = mean[axis];
      haveNeg[axis] = true;
    }
    Serial.printf("Captured %c%c: %+.4f g (others %+.3f %+.3f %+.3f)\n",
                  mean[axis] > 0 ? '+' : '-', axisName[axis], mean[axis], mean[0], mean[1], mean[2]);
  }

  float bias[3], scale[3];
  for (int i = 0; i < 3; i++) {
    bias[i]  = 0.5f * (posG[i] + negG[i]);
    scale[i] = 2.0f / (posG[i] - negG[i]);
  }
  Serial.printf("Bias : %+.4f %+.4f %+.4f g\n", bias[0], bias[1], bias[2]);
  Serial.printf("Scale: %.4f %.4f %.4f\n", scale[0], scale[1], scale[2]);

  for (int i = 0; i < 3; i++) {
    if (fabsf(bias[i]) > 0.15f || scale[i] < 0.90f || scale[i] > 1.10f) {
      fail("Result out of range (bad capture?)");
      return;
    }
  }

  memcpy(cal.accelBias, bias, sizeof(bias));
  memcpy(cal.accelScale, scale, sizeof(scale));
  cal.flags |= CAL_ACCEL;
  if (cal.flags & CAL_LEVEL) {
    cal.flags &= ~CAL_LEVEL;
    Serial.println(F("Level trim cleared (it depends on the accel calibration). Redo step 3."));
  }
  saveAndReport("Accel 6-point");
}

// =====================================================================
// 3. LEVEL TRIM
// =====================================================================
void calibrateLevel() {
  if (!requireImu()) return;
  Serial.println(F("\n[3] LEVEL TRIM"));
  if (!(cal.flags & CAL_ACCEL)) {
    Serial.println(F("Warning: accelerometer not calibrated yet. Do step 2 first for a correct result."));
    Serial.println(F("Continue anyway? (y/n)"));
    if (!askYesNo()) return;
  }
  Serial.println(F("Mount the board on the frame in its final position. Put the assembled quad"));
  Serial.println(F("on a surface that a spirit level says is level. Press Enter (q = cancel)."));
  oledShow("Level trim", "Quad on level", "surface", "Enter = start");
  if (!waitForEnter()) return;

  delay(1000);
  setRGB(false, false, true);
  Welford3 a, g;
  if (!sampleImu(LEVEL_SAMPLE_MS, a, g)) {
    fail("Too few IMU reads");
    return;
  }
  if (!isStill(a, g)) {
    fail("Movement detected, retry");
    return;
  }

  float grav[3];
  a.meanTo(grav);
  corr.accelNoLevel(grav);  // affine correction commutes with averaging
  const float n = sqrtf(grav[0] * grav[0] + grav[1] * grav[1] + grav[2] * grav[2]);
  if (n < 0.5f) {
    fail("Accel magnitude invalid");
    return;
  }
  for (int i = 0; i < 3; i++) grav[i] /= n;

  const float tiltDeg = acosf(grav[2] > 1.0f ? 1.0f : grav[2]) * 57.29578f;
  Serial.printf("Gravity (unit): %+.4f %+.4f %+.4f, |a| = %.4f g, board tilt = %.2f deg\n",
                grav[0], grav[1], grav[2], n, tiltDeg);
  if (grav[2] <= 0.0f) {
    Serial.println(F("Gravity points along -Z after board alignment. If the quad really is level,"));
    Serial.println(F("the LSM6DSO is mounted components-DOWN; it must face components-up (Z out of the top)."));
    fail("Board reads upside down");
    return;
  }
  if (tiltDeg > LEVEL_MAX_TILT_DEG) {
    fail("Tilt > 15 deg. Level the quad.");
    return;
  }

  memcpy(cal.levelGravity, grav, sizeof(grav));
  cal.flags |= CAL_LEVEL;
  saveAndReport("Level trim");
}

// =====================================================================
// 4. MAGNETOMETER
// =====================================================================

// Solves A x = b (n x n, n <= 6) in place. Partial pivoting.
bool solveLinear(double A[6][6], double b[6], int n) {
  for (int col = 0; col < n; col++) {
    int piv = col;
    for (int r = col + 1; r < n; r++) {
      if (fabs(A[r][col]) > fabs(A[piv][col])) piv = r;
    }
    if (fabs(A[piv][col]) < 1e-12) return false;
    if (piv != col) {
      for (int k = 0; k < n; k++) {
        const double t = A[col][k];
        A[col][k] = A[piv][k];
        A[piv][k] = t;
      }
      const double t = b[col];
      b[col] = b[piv];
      b[piv] = t;
    }
    for (int r = col + 1; r < n; r++) {
      const double f = A[r][col] / A[col][col];
      for (int k = col; k < n; k++) A[r][k] -= f * A[col][k];
      b[r] -= f * b[col];
    }
  }
  for (int r = n - 1; r >= 0; r--) {
    double s = b[r];
    for (int k = r + 1; k < n; k++) s -= A[r][k] * b[k];
    b[r] = s / A[r][r];
  }
  return true;
}

// Least-squares fit of an axis-aligned ellipsoid:
//   A x^2 + B y^2 + C z^2 + D x + E y + F z = 1
// Data is shifted by `center0` first for numerical conditioning.
bool fitEllipsoid(const float (*s)[3], int n, const float center0[3],
                  float offset[3], float radii[3]) {
  double N[6][6] = {};
  double rhs[6] = {};
  for (int i = 0; i < n; i++) {
    const double x = s[i][0] - center0[0];
    const double y = s[i][1] - center0[1];
    const double z = s[i][2] - center0[2];
    const double row[6] = {x * x, y * y, z * z, x, y, z};
    for (int r = 0; r < 6; r++) {
      rhs[r] += row[r];
      for (int c = 0; c < 6; c++) N[r][c] += row[r] * row[c];
    }
  }
  if (!solveLinear(N, rhs, 6)) return false;

  const double A = rhs[0], B = rhs[1], C = rhs[2], D = rhs[3], E = rhs[4], F = rhs[5];
  if (A <= 0 || B <= 0 || C <= 0) return false;

  const double x0 = -D / (2 * A), y0 = -E / (2 * B), z0 = -F / (2 * C);
  const double G = 1 + A * x0 * x0 + B * y0 * y0 + C * z0 * z0;
  if (G <= 0) return false;

  offset[0] = (float)(x0 + center0[0]);
  offset[1] = (float)(y0 + center0[1]);
  offset[2] = (float)(z0 + center0[2]);
  radii[0] = (float)sqrt(G / A);
  radii[1] = (float)sqrt(G / B);
  radii[2] = (float)sqrt(G / C);
  return true;
}

void calibrateMag() {
  if (!requireMag()) return;
  Serial.println(F("\n[4] MAGNETOMETER"));
  Serial.println(F("Do this with the sensor mounted in its final place on the assembled quad,"));
  Serial.println(F("LiPo strapped in (its wiring and the PDB are part of what you're calibrating),"));
  Serial.println(F("at least 1 m from steel, laptops, speakers and power supplies."));
  Serial.println(F("Slowly rotate the quad through EVERY orientation: full yaw turns while level,"));
  Serial.println(F("then nose down/up, on each side, upside down. Takes 15-60 s."));
  Serial.println(F("Press Enter to start. Press Enter again to finish early (after 15 s)."));
  oledShow("Mag calibration", "Enter = start");
  if (!waitForEnter()) return;
  flushInput();

  int n = 0;
  uint32_t magTries = 0, magZero = 0, magDup = 0;
  float mn[3] = {1e9f, 1e9f, 1e9f}, mx[3] = {-1e9f, -1e9f, -1e9f};
  float prev[3] = {0, 0, 0};
  const uint32_t start = millis();
  uint32_t lastSample = 0, lastReport = 0;
  bool stopRequested = false;
  setRGB(false, false, true);

  while (n < MAG_MAX_SAMPLES && millis() - start < MAG_MAX_DURATION_MS && !stopRequested) {
    const uint32_t now = millis();

    if (Serial.available()) {
      flushInput();
      if (now - start >= MAG_MIN_DURATION_MS) {
        stopRequested = true;
      } else {
        Serial.println(F("Keep going, minimum 15 s."));
      }
    }

    if (now - lastSample >= MAG_SAMPLE_MS) {
      lastSample = now;
      float m[3];
      magTries++;
      if (readMagRaw(m)) {
        const float norm = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
        const bool duplicate = (m[0] == prev[0] && m[1] == prev[1] && m[2] == prev[2]);
        if (norm <= 1.0f) magZero++;
        if (duplicate) magDup++;
        if (norm > 1.0f && norm < MAG_MAX_VALID_UT && !duplicate) {
          for (int i = 0; i < 3; i++) {
            magSamples[n][i] = m[i];
            prev[i] = m[i];
            if (m[i] < mn[i]) mn[i] = m[i];
            if (m[i] > mx[i]) mx[i] = m[i];
          }
          n++;
        }
      }
    }

    if (now - lastReport >= 1000) {
      lastReport = now;
      Serial.printf("t=%2lus  samples=%4d  span X=%5.1f Y=%5.1f Z=%5.1f uT\n",
                    (unsigned long)((now - start) / 1000), n,
                    n ? mx[0] - mn[0] : 0.0f, n ? mx[1] - mn[1] : 0.0f, n ? mx[2] - mn[2] : 0.0f);
      char l2[32], l3[32];
      snprintf(l2, sizeof(l2), "t=%lus n=%d", (unsigned long)((now - start) / 1000), n);
      snprintf(l3, sizeof(l3), "%.0f %.0f %.0f uT",
               n ? mx[0] - mn[0] : 0.0f, n ? mx[1] - mn[1] : 0.0f, n ? mx[2] - mn[2] : 0.0f);
      oledShow("Mag: ROTATE ALL", l2, l3, "Enter = finish");
    }
  }
  setRGB(false, false, false);

  if (n < 300) {
    Serial.printf("Mag reads: %lu tried, %lu all-zero, %lu identical to the previous one.\n",
                  (unsigned long)magTries, (unsigned long)magZero, (unsigned long)magDup);
    if (magTries > 0 && magZero + magDup >= magTries / 2) {
      Serial.println(F("The magnetometer isn't updating (zero or repeated readings). Paste this output back."));
    }
    fail("Too few mag samples");
    return;
  }

  const float center0[3] = {0.5f * (mn[0] + mx[0]), 0.5f * (mn[1] + mx[1]), 0.5f * (mn[2] + mx[2])};
  float offset[3], radii[3];
  if (!fitEllipsoid(magSamples, n, center0, offset, radii)) {
    fail("Ellipsoid fit failed. Rotate more.");
    return;
  }

  const float rAvg = (radii[0] + radii[1] + radii[2]) / 3.0f;
  float scale[3];
  for (int i = 0; i < 3; i++) scale[i] = rAvg / radii[i];

  // Coverage: did each axis get swung through most of its range?
  bool coverageOk = true;
  for (int i = 0; i < 3; i++) {
    const float span = mx[i] - mn[i];
    if (span < MAG_COVERAGE_RATIO * radii[i]) coverageOk = false;
  }

  // Residual: spread of |calibrated field| over all samples
  double sum = 0, sum2 = 0;
  for (int k = 0; k < n; k++) {
    float c[3];
    for (int i = 0; i < 3; i++) c[i] = (magSamples[k][i] - offset[i]) * scale[i];
    const double r = sqrt((double)c[0] * c[0] + (double)c[1] * c[1] + (double)c[2] * c[2]);
    sum += r;
    sum2 += r * r;
  }
  const double meanR = sum / n;
  const double stdR = sqrt(fmax(0.0, sum2 / n - meanR * meanR));
  const float fitPct = (float)(100.0 * stdR / meanR);

  Serial.printf("Samples: %d\n", n);
  Serial.printf("Offset (hard iron): %+.2f %+.2f %+.2f uT\n", offset[0], offset[1], offset[2]);
  Serial.printf("Radii             : %.2f %.2f %.2f uT\n", radii[0], radii[1], radii[2]);
  Serial.printf("Scale (soft iron) : %.4f %.4f %.4f\n", scale[0], scale[1], scale[2]);
  Serial.printf("Field strength    : %.1f uT (Earth: roughly 25-65 uT)\n", meanR);
  Serial.printf("Fit error         : %.2f %%\n", fitPct);

  if (meanR < 15.0 || meanR > 100.0) {
    fail("Field strength implausible");
    return;
  }
  for (int i = 0; i < 3; i++) {
    if (scale[i] < 0.7f || scale[i] > 1.4f) {
      fail("Scale out of range");
      return;
    }
  }

  bool warn = false;
  if (!coverageOk) {
    Serial.println(F("WARNING: incomplete coverage. Some orientations were not reached."));
    warn = true;
  }
  if (fitPct > MAG_WARN_FIT_PCT) {
    Serial.println(F("WARNING: large fit error. Metal nearby, moving cables, or bad coverage."));
    warn = true;
  }
  if (warn) {
    Serial.println(F("Save anyway? (y/n)"));
    if (!askYesNo()) {
      Serial.println(F("Not saved."));
      return;
    }
  }

  memcpy(cal.magOffset, offset, sizeof(offset));
  memcpy(cal.magScale, scale, sizeof(scale));
  cal.magFieldStrength = (float)meanR;
  cal.magFitErrorPct = fitPct;
  cal.flags |= CAL_MAG;
  saveAndReport("Magnetometer");
}

// =====================================================================
// 5. BATTERY
// =====================================================================
void calibrateBattery() {
  Serial.println(F("\n[5] BATTERY VOLTAGE"));
  Serial.println(F("Connect the LiPo. You need a multimeter on the LiPo main leads (or XT60)."));

  float sum = 0;
  for (int i = 0; i < 20; i++) {
    sum += readBatteryUncalibrated();
    delay(25);
  }
  const float raw = sum / 20.0f;
  Serial.printf("Uncalibrated reading: %.3f V (currently stored scale %.4f -> %.3f V)\n",
                raw, cal.batteryScale, corr.battery(raw));
  if (raw < BATT_PRESENT_V) {
    fail("No LiPo detected on the divider");
    return;
  }

  Serial.println(F("Type the multimeter reading in volts (e.g. 11.87) and press Enter, q = cancel:"));
  oledShow("Battery cal", "Type multimeter V", "in Serial Monitor");
  char buf[24];
  readLine(buf, sizeof(buf));
  if (buf[0] == 'q' || buf[0] == 'Q' || buf[0] == '\0') return;

  char* end = nullptr;
  const float actual = strtof(buf, &end);
  if (end == buf || actual < 6.0f || actual > 13.5f) {
    fail("Not a valid 3S voltage");
    return;
  }

  // Re-read so the comparison uses a reading taken at the same time as the meter
  sum = 0;
  for (int i = 0; i < 20; i++) {
    sum += readBatteryUncalibrated();
    delay(25);
  }
  const float raw2 = sum / 20.0f;
  const float scale = actual / raw2;
  Serial.printf("Uncalibrated %.3f V vs meter %.3f V -> scale %.4f\n", raw2, actual, scale);
  if (scale < BATTERY_SCALE_MIN || scale > BATTERY_SCALE_MAX) {
    fail("Scale off by >15%. Check divider wiring/resistors.");
    return;
  }

  cal.batteryScale = scale;
  cal.flags |= CAL_BATTERY;
  saveAndReport("Battery scale");
}

// =====================================================================
// 6. LIVE CHECK
// =====================================================================
void liveCheck() {
  if (!requireImu()) return;
  Serial.println(F("\n[6] LIVE CHECK. Send any key to stop."));
  Serial.println(F("Expect, with calibration applied:"));
  Serial.println(F(" - Level: A = 0, 0, +1.000 g. The axis pointing UP reads +1 g."));
  Serial.println(F(" - Still: G within about +/-0.2 dps. Turning counter-clockwise seen from above: Gz positive."));
  Serial.println(F(" - |M| stays within a few % of the stored field strength in every orientation."));
  Serial.println(F(" - Yawing while level: Mx/My swing, Mz stays roughly constant. If Mz swings instead,"));
  Serial.println(F("   the mag axes don't match the IMU axes: run menu 9 (mag alignment)."));
  Serial.println(F(" - Roll/pitch match the physical tilt; yaw stays put when you only tilt."));
  delay(1500);
  flushInput();

  Madgwick f;
  f.reset();
  f.setBeta(2.0f);
  const uint32_t start = millis();
  uint32_t lastUs = micros(), lastPrint = 0;
  const bool useMag = corr.has(CAL_MAG) && magOk;
  bool magSeen = false;
  float a[3] = {0, 0, 1}, g[3] = {0, 0, 0}, m[3] = {0, 0, 0};

  while (!Serial.available()) {
    float nm[3];
    if (pollMagRaw(nm)) {
      memcpy(m, nm, sizeof(m));
      corr.mag(m);
      magSeen = true;
    }
    float na[3], ng[3];
    if (lsm.readIfReady(na, ng, nullptr)) {
      const uint32_t nowUs = micros();
      float dt = (nowUs - lastUs) * 1e-6f;
      lastUs = nowUs;
      if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / 1700.0f;
      memcpy(a, na, sizeof(a));
      memcpy(g, ng, sizeof(g));
      corr.accel(a);
      corr.gyro(g);
      if (millis() - start > 2000) f.setBeta(0.1f);
      if (useMag && magSeen) {
        f.update(g[0], g[1], g[2], a[0], a[1], a[2], m[0], m[1], m[2], dt);
      } else {
        f.updateIMU(g[0], g[1], g[2], a[0], a[1], a[2], dt);
      }
    }

    if (millis() - lastPrint >= 150) {
      lastPrint = millis();
      const float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      const float mnorm = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
      const float dev = (useMag && cal.magFieldStrength > 0)
                            ? 100.0f * (mnorm - cal.magFieldStrength) / cal.magFieldStrength
                            : 0.0f;
      Serial.printf("A %+.3f %+.3f %+.3f |%.3f|  G %+6.2f %+6.2f %+6.2f  "
                    "M %+6.1f %+6.1f %+6.1f |%5.1f|%+4.0f%%  R %+6.1f P %+6.1f Y %5.1f  Bat %.2fV\n",
                    a[0], a[1], a[2], an, g[0], g[1], g[2], m[0], m[1], m[2], mnorm, dev,
                    f.rollDeg(), f.pitchDeg(), f.headingDeg(), corr.battery(readBatteryUncalibrated()));
    }
  }
  flushInput();
}

// =====================================================================
// 10. GYRO SCALE CHECK (diagnostic, nothing is saved)
// =====================================================================
void gyroScaleCheck() {
  if (!requireImu()) return;
  Serial.println(F("\n[10] GYRO SCALE CHECK"));
  Serial.println(F("Put the quad flat on the table, pushed against a straight edge (box, book, wall)."));
  Serial.println(F("Press Enter and DON'T MOVE IT until '>>> Now turn' appears (2 s). Then SLOWLY turn"));
  Serial.println(F("it exactly one full turn (360 deg) flat on the table, ONE direction only, over ~5 s."));
  Serial.println(F("Push it back against the same edge and press Enter. (q = cancel)"));
  oledShow("Gyro scale check", "Enter, still 2 s,", "turn 360 deg,", "Enter");
  if (!waitForEnter()) return;

  Serial.println(F("Keep still..."));
  delay(500);
  Welford3 a, g;
  if (!sampleImu(2000, a, g)) {
    fail("Too few IMU reads");
    return;
  }
  Serial.printf("Gyro noise at rest (1 sigma): %.2f %.2f %.2f dps\n", g.stddev(0), g.stddev(1), g.stddev(2));
  // A flat turn on a table barely changes the accelerometer, so the gyro must be checked too.
  if (a.maxStd() > STILL_ACCEL_STD_G || g.maxStd() > STILL_GYRO_STD_DPS) {
    fail("Moved before '>>> Now turn'. Retry.");
    return;
  }
  float bias[3];
  g.meanTo(bias);
  Serial.printf("Bias: %+.2f %+.2f %+.2f dps\n", bias[0], bias[1], bias[2]);
  float up0[3];
  a.meanTo(up0);
  {
    const float n0 = sqrtf(up0[0] * up0[0] + up0[1] * up0[1] + up0[2] * up0[2]);
    for (int i = 0; i < 3; i++) up0[i] /= n0;
  }

  Serial.println(F(">>> Now turn it one full turn, then press Enter. <<<"));
  oledShow("TURN 360 deg", "then Enter");
  setRGB(false, false, true);
  flushInput();

  // Integrate all three axes (after board alignment) so a mismatch between
  // gyro and accel axes shows up as the turn landing on X or Y instead of Z.
  // The calibrated magnetometer gives an independent measurement of the real turn.
  const bool useMag = corr.has(CAL_MAG) && magOk;
  float magYaw = 0, lastMagAngle = 0;
  bool haveMagRef = false;
  float angle[3] = {0, 0, 0}, peak[3] = {0, 0, 0};
  float maxTiltDeg = 0;  // how far the quad tipped away from its starting attitude
  uint32_t lastUs = micros(), n = 0, lastPrint = millis();
  while (!Serial.available()) {
    if (millis() - lastPrint >= 500) {
      lastPrint = millis();
      Serial.printf("  gyro X %+7.1f  Y %+7.1f  Z %+7.1f deg", angle[0], angle[1], angle[2]);
      if (useMag) Serial.printf("   | mag yaw %+7.1f deg", magYaw);
      Serial.printf("   | max tilt %4.0f deg\n", maxTiltDeg);
    }
    float mv[3];
    if (useMag && pollMagRaw(mv)) {
      corr.mag(mv);
      // The field seen in the body turns opposite to the body: body yaw = -(field angle change).
      const float ang = atan2f(mv[1], mv[0]) * 57.29578f;
      if (haveMagRef) {
        float d = ang - lastMagAngle;
        while (d > 180.0f) d -= 360.0f;
        while (d < -180.0f) d += 360.0f;
        magYaw -= d;
      }
      lastMagAngle = ang;
      haveMagRef = true;
    }
    float av[3], gv[3];
    if (!lsm.readIfReady(av, gv, nullptr)) continue;
    {
      const float an = sqrtf(av[0] * av[0] + av[1] * av[1] + av[2] * av[2]);
      if (an > 0.5f) {
        float c = (av[0] * up0[0] + av[1] * up0[1] + av[2] * up0[2]) / an;
        c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
        const float tilt = acosf(c) * 57.29578f;
        if (tilt > maxTiltDeg) maxTiltDeg = tilt;
      }
    }
    const uint32_t nowUs = micros();
    const float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    for (int i = 0; i < 3; i++) gv[i] -= bias[i];
    applyBoardAlignment(gv);
    for (int i = 0; i < 3; i++) {
      angle[i] += gv[i] * dt;
      if (fabsf(gv[i]) > peak[i]) peak[i] = fabsf(gv[i]);
    }
    n++;
  }
  flushInput();
  setRGB(false, false, false);

  Serial.printf("Integrated over %lu samples (frame axes, Z = up):\n", (unsigned long)n);
  Serial.printf("  gyro X %+8.1f deg  (peak %4.0f dps)\n", angle[0], peak[0]);
  Serial.printf("  gyro Y %+8.1f deg  (peak %4.0f dps)\n", angle[1], peak[1]);
  Serial.printf("  gyro Z %+8.1f deg  (peak %4.0f dps)\n", angle[2], peak[2]);

  // Reference for the real turn: the magnetometer if calibrated, else the nominal 360.
  float reference = 360.0f;
  bool signKnown = false;
  if (useMag) {
    Serial.printf("  magnetometer says it turned %+.1f deg about vertical\n", magYaw);
    if (fabsf(magYaw) > 90.0f) {
      reference = magYaw;
      signKnown = true;
    } else {
      Serial.println(F("  (mag turn under 90 deg: not usable as reference, using 360)"));
    }
  } else {
    Serial.println(F("  (mag not calibrated: assuming exactly 360 deg)"));
  }

  Serial.printf("  max tilt during the turn: %.0f deg (a flat turn stays under ~15)\n", maxTiltDeg);
  int best = 0;
  for (int i = 1; i < 3; i++) {
    if (fabsf(angle[i]) > fabsf(angle[best])) best = i;
  }
  const char* axisName = "XYZ";
  if (maxTiltDeg > 30.0f) {
    Serial.printf(">> NOT A FLAT TURN: the quad tipped up to %.0f deg, so this can't test yaw.\n", maxTiltDeg);
    Serial.printf("   The gyro saw the biggest rotation about its %c axis (%+.0f deg).\n", axisName[best], angle[best]);
    Serial.println(F("   Keep it sitting on the table the whole time and slide/spin it around, like turning a plate."));
    oledShow("NOT FLAT", "spin it on the", "table like a plate");
    setRGB(true, true, false);
    Serial.println(F("   Paste this output back."));
    return;
  }
  const float ratio = signKnown ? angle[best] / reference : fabsf(angle[best]) / fabsf(reference);
  const float maxPeak = fmaxf(peak[0], fmaxf(peak[1], peak[2]));
  if (maxPeak > 1900.0f) {
    Serial.println(F("Peak rate hit the top of the range: the sensor saturated. Turn more slowly and repeat."));
  }
  if (fabsf(angle[best]) < 90.0f) {
    Serial.println(F(">> No gyro axis integrated anywhere near the real turn. The gyro is not tracking yaw."));
    oledShow("Gyro: no axis", "tracked the turn");
    setRGB(true, false, false);
  } else if (best != 2) {
    Serial.printf(">> The yaw turn landed on gyro %c (%.2fx), not Z.\n", axisName[best], ratio);
    Serial.println(F("   Accel and gyro come from the same chip, so this means the turn wasn't flat or"));
    Serial.println(F("   BOARD_YAW_DEG in FC_Common.h doesn't match how the LSM6DSO is mounted."));
    oledShow("Yaw on wrong", "gyro axis", "see Serial");
    setRGB(true, false, false);
  } else if (signKnown && ratio < 0) {
    Serial.printf(">> Yaw is on gyro Z but with the WRONG SIGN (%.2fx).\n", ratio);
    oledShow("Gyro Z sign", "WRONG");
    setRGB(true, false, false);
  } else if (fabsf(ratio) > 0.95f && fabsf(ratio) < 1.05f) {
    Serial.printf(">> Gyro Z tracks yaw correctly (%.2fx).\n", ratio);
    oledShow("Gyro yaw OK");
    setRGB(false, true, false);
    return;
  } else {
    Serial.printf(">> Yaw is on gyro Z but reads %.2fx the real rotation.\n", fabsf(ratio));
    oledShow("Gyro scale WRONG", "see Serial");
    setRGB(true, false, false);
  }
  Serial.println(F("   Paste this output back."));
}

// =====================================================================
// 9. MAG ALIGNMENT (prints constants for FC_Common.h, nothing saved)
// =====================================================================
// The magnetometer is on a different board from the LSM6DSO, so its axes must be
// mapped onto the LSM6DSO's. While the quad is rotated, the gyro tracks how the
// body turned; the Earth's field is fixed in the room, so with the right mapping
// every mag reading, rotated back into the starting orientation, points the same
// way. All 24 proper axis mappings are scored and the most consistent one wins.
constexpr int ALIGN_MAX_SAMPLES = 1500;
static float alignR[ALIGN_MAX_SAMPLES][9];  // body -> start rotation at each mag sample
static float alignM[ALIGN_MAX_SAMPLES][3];  // calibrated mag in RAW module axes

void quatToMatrix(const float q[4], float R[9]) {
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z);     R[2] = 2 * (x * z + w * y);
  R[3] = 2 * (x * y + w * z);     R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x);
  R[6] = 2 * (x * z - w * y);     R[7] = 2 * (y * z + w * x);     R[8] = 1 - 2 * (x * x + y * y);
}

// q <- q * exp(w*dt/2); w in rad/s, body axes.
void quatIntegrate(float q[4], const float w[3], float dt) {
  const float wn = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  if (wn < 1e-9f) return;
  const float half = 0.5f * wn * dt;
  const float s = sinf(half) / wn, c = cosf(half);
  const float d[4] = {c, w[0] * s, w[1] * s, w[2] * s};
  const float r[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3],
                      q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                      q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1],
                      q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
  const float n = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
  for (int i = 0; i < 4; i++) q[i] = r[i] / n;
}

// Spread of the field direction (rotated into the start frame) for one mapping:
// out[i] = sign[i] * m[map[i]]. 0 = perfectly constant.
float alignmentError(int count, const int map[3], const int sign[3]) {
  double sum[3] = {0, 0, 0}, sumSq = 0;
  for (int k = 0; k < count; k++) {
    float pm[3];
    for (int i = 0; i < 3; i++) pm[i] = sign[i] * alignM[k][map[i]];
    const float* R = alignR[k];
    const float v[3] = {R[0] * pm[0] + R[1] * pm[1] + R[2] * pm[2],
                        R[3] * pm[0] + R[4] * pm[1] + R[5] * pm[2],
                        R[6] * pm[0] + R[7] * pm[1] + R[8] * pm[2]};
    for (int i = 0; i < 3; i++) {
      sum[i] += v[i];
      sumSq += (double)v[i] * v[i];
    }
  }
  const double meanSq = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]) / ((double)count * count);
  const double var = sumSq / count - meanSq;
  return (float)sqrt(fmax(0.0, var) / fmax(1e-9, sumSq / count));
}

void magAlignment() {
  if (!requireImu() || !requireMag()) return;
  Serial.println(F("\n[9] MAG ALIGNMENT"));
  if (!corr.has(CAL_MAG)) {
    Serial.println(F("Do the magnetometer calibration (menu 4) first: without it the readings are"));
    Serial.println(F("dominated by offsets and the alignment can't be measured."));
    return;
  }
  Serial.println(F("Measures how the magnetometer's axes line up with the LSM6DSO's."));
  Serial.println(F("Away from metal and laptops. Press Enter and keep the quad STILL until"));
  Serial.println(F("'>>> Now rotate' appears (2 s). Then slowly rotate it through many orientations:"));
  Serial.println(F("roll it, pitch it, yaw it, tip it over, for 15-30 s. Press Enter to finish."));
  oledShow("Mag alignment", "Enter, still 2 s,", "then rotate", "in all directions");
  if (!waitForEnter()) return;

  delay(500);
  Welford3 a, g;
  if (!sampleImu(2000, a, g)) {
    fail("Too few IMU reads");
    return;
  }
  if (!isStill(a, g)) {
    fail("Moved before '>>> Now rotate'. Retry.");
    return;
  }
  float bias[3];
  g.meanTo(bias);

  Serial.println(F(">>> Now rotate it in all directions, then press Enter. <<<"));
  oledShow("ROTATE in all", "directions", "then Enter");
  setRGB(false, false, true);
  flushInput();

  float q[4] = {1, 0, 0, 0};
  int count = 0;
  float maxAngleDeg = 0;
  uint32_t lastUs = micros(), lastPrint = millis();
  const uint32_t start = millis();
  while (!Serial.available() && count < ALIGN_MAX_SAMPLES && millis() - start < 40000) {
    float av[3], gv[3], mv[3];
    if (lsm.readIfReady(av, gv, nullptr)) {
      const uint32_t nowUs = micros();
      float dt = (nowUs - lastUs) * 1e-6f;
      lastUs = nowUs;
      if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / 1700.0f;
      float w[3];
      for (int i = 0; i < 3; i++) w[i] = (gv[i] - bias[i]) * 0.0174533f;
      quatIntegrate(q, w, dt);
    }
    if (pollMagRaw(mv)) {
      // offset/scale only, in RAW module axes (the mapping is what we're measuring)
      for (int i = 0; i < 3; i++) mv[i] = (mv[i] - cal.magOffset[i]) * cal.magScale[i];
      quatToMatrix(q, alignR[count]);
      memcpy(alignM[count], mv, sizeof(mv));
      count++;
      const float ang = 2.0f * acosf(fminf(1.0f, fabsf(q[0]))) * 57.29578f;
      if (ang > maxAngleDeg) maxAngleDeg = ang;
    }
    if (millis() - lastPrint >= 1000) {
      lastPrint = millis();
      Serial.printf("  t=%2lus  mag samples %d  largest rotation so far %3.0f deg\n",
                    (unsigned long)((millis() - start) / 1000), count, maxAngleDeg);
    }
  }
  flushInput();
  setRGB(false, false, false);

  if (count < 300) {
    fail("Too few samples: rotate for at least 15 s");
    return;
  }

  // Score all 24 proper signed permutations (determinant +1).
  const int perms[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  const int parity[6] = {1, -1, -1, 1, 1, -1};
  float bestErr = 1e9f, secondErr = 1e9f;
  int bestMap[3] = {0, 1, 2}, bestSign[3] = {1, 1, 1};
  for (int p = 0; p < 6; p++) {
    for (int sbits = 0; sbits < 8; sbits++) {
      const int sign[3] = {(sbits & 1) ? -1 : 1, (sbits & 2) ? -1 : 1, (sbits & 4) ? -1 : 1};
      if (parity[p] * sign[0] * sign[1] * sign[2] != 1) continue;  // mirrored: not a rotation
      const float e = alignmentError(count, perms[p], sign);
      if (e < bestErr) {
        secondErr = bestErr;
        bestErr = e;
        memcpy(bestMap, perms[p], sizeof(bestMap));
        memcpy(bestSign, sign, sizeof(bestSign));
      } else if (e < secondErr) {
        secondErr = e;
      }
    }
  }

  Serial.printf("Samples: %d, largest rotation: %.0f deg\n", count, maxAngleDeg);
  Serial.printf("Best mapping: field spread %.1f %%   next best: %.1f %%\n", 100 * bestErr, 100 * secondErr);
  if (maxAngleDeg < 60.0f || secondErr < 2.0f * bestErr) {
    Serial.println(F(">> Not conclusive: the best and next-best mappings are too close."));
    Serial.println(F("   Rotate more, about several different axes (roll, pitch AND yaw), and retry."));
    oledShow("Not conclusive", "rotate more", "in all directions");
    setRGB(true, true, false);
    return;
  }
  if (bestErr > 0.15f) {
    Serial.println(F("Warning: even the best mapping leaves >15% spread. Metal nearby, poor mag"));
    Serial.println(F("calibration, or very fast motion. Consider redoing menu 4, then this."));
  }

  bool current = true;
  for (int i = 0; i < 3; i++) {
    if (bestMap[i] != MAG_AXIS_MAP[i] || bestSign[i] != MAG_AXIS_SIGN[i]) current = false;
  }
  if (current) {
    Serial.println(F(">> The mapping already in FC_Common.h is correct. Nothing to change."));
    oledShow("Mag alignment OK");
    setRGB(false, true, false);
    return;
  }
  Serial.println(F(">> The mag mapping in FC_Common.h is WRONG for this mounting."));
  Serial.println(F("Replace these two lines in FC_Common.h, re-flash, and run this again to confirm:"));
  Serial.printf("constexpr uint8_t MAG_AXIS_MAP[3]  = {%d, %d, %d};\n", bestMap[0], bestMap[1], bestMap[2]);
  Serial.printf("constexpr int8_t  MAG_AXIS_SIGN[3] = {%d, %d, %d};\n", bestSign[0], bestSign[1], bestSign[2]);
  Serial.println(F("(The mag calibration itself does not need redoing.)"));
  oledShow("Mag mapping", "needs change", "see Serial");
  setRGB(true, true, false);
}

// =====================================================================
// 11. RECEIVER (FlySky iBUS on Serial5, pin 21)
// =====================================================================
const char* const RC_FN_NAMES[RC_FUNCTIONS] = {"Roll", "Pitch", "Throttle", "Yaw"};

// Waits for a line while servicing the receiver. If lo/hi are given, every
// frame widens them (per-channel min/max). Returns the line length.
size_t rcWaitLine(char* buf, size_t len, uint16_t* lo, uint16_t* hi) {
  for (;;) {
    if (rc.update() && lo && hi) {
      for (int i = 0; i < RC_CHANNELS; i++) {
        const uint16_t v = rc.channel(i);
        if (v < lo[i]) lo[i] = v;
        if (v > hi[i]) hi[i] = v;
      }
    }
    if (Serial.available()) return readLine(buf, len);
    yield();
  }
}

// Enter = true, q = false (cancel).
bool rcWaitEnter() {
  char buf[16];
  rcWaitLine(buf, sizeof(buf), nullptr, nullptr);
  return !(buf[0] == 'q' || buf[0] == 'Q');
}

// Averages every channel over `ms`. False if the signal was lost.
bool rcAverage(uint32_t ms, uint16_t out[RC_CHANNELS]) {
  uint32_t sum[RC_CHANNELS] = {0};
  uint32_t n = 0;
  const uint32_t start = millis();
  while (millis() - start < ms) {
    if (rc.update()) {
      n++;
      for (int i = 0; i < RC_CHANNELS; i++) sum[i] += rc.channel(i);
    }
  }
  if (n < 3 || !rc.signalOk()) return false;
  for (int i = 0; i < RC_CHANNELS; i++) out[i] = (uint16_t)((sum[i] + n / 2) / n);
  return true;
}

void printChannels(const char* label, const uint16_t v[RC_CHANNELS]) {
  Serial.print(label);
  for (int i = 0; i < RC_CHANNELS; i++) Serial.printf(" %4u", v[i]);
  Serial.println();
}

// Waits up to 1 s for frames; explains what is wrong if none arrive.
bool requireRc() {
  rc.clear();
  const uint32_t start = millis();
  while (millis() - start < 1000 && !rc.signalOk()) rc.update();
  if (rc.signalOk()) return true;
  Serial.println(F("No iBUS signal from the receiver."));
  if (rc.bytes() == 0) {
    Serial.println(F("  Nothing at all arrives on Teensy pin 21 (Serial5 RX). Check:"));
    Serial.println(F("  - signal wire from the receiver's iBUS SERVO port (not SENS) to pin 21"));
    Serial.println(F("  - receiver GND to Teensy GND, receiver powered from 5 V"));
    Serial.println(F("  - transmitter ON and bound: the receiver LED must be SOLID, not blinking"));
    Serial.println(F("  - transmitter: SYSTEM > RX setup > Output mode > Serial = i-BUS"));
  } else if (rc.frames() == 0) {
    Serial.printf("  %lu bytes arrived but no valid iBUS frame (%lu with bad checksum).\n",
                  (unsigned long)rc.bytes(), (unsigned long)rc.badFrames());
    Serial.println(F("  Wrong receiver port (SENS or PPM), S.BUS selected instead of i-BUS, or a loose wire."));
  } else {
    Serial.println(F("  Frames arrived, then stopped: transmitter off, out of range, or binding lost."));
  }
  return false;
}

void rcCalibration() {
  Serial.println(F("\n[11] RECEIVER (FlySky iBUS, 10 channels)"));
  Serial.println(F("Nothing spins in this tool. Transmitter ON, receiver bound (solid LED)."));
  Serial.println(F("Remove any mixes on the transmitter first. q = cancel at any prompt."));
  oledShow("RC setup", "checking signal");
  if (!requireRc()) {
    fail("No receiver signal");
    return;
  }

  RcCalibration c;
  setRcCalibrationDefaults(c);
  uint16_t neutral[RC_CHANNELS];

  // ---- 1. rest position -------------------------------------------------
  Serial.println(F("\nStep 1/5: THROTTLE fully DOWN, every switch in its OFF position (usually up / away"));
  Serial.println(F("from you), then take your fingers OFF both sticks so they spring to centre."));
  Serial.println(F("Don't touch the knobs. Press Enter."));
  oledShow("RC 1/5: rest", "sticks centred", "throttle DOWN", "switches OFF");
  if (!rcWaitEnter()) return;
  if (!rcAverage(500, neutral)) {
    fail("Receiver signal lost");
    return;
  }
  printChannels("  rest     CH1-10:", neutral);

  // ---- 2. full travel ---------------------------------------------------
  Serial.println(F("\nStep 2/5: move BOTH sticks around the edges of their travel (full circles) 3-4 times,"));
  Serial.println(F("flip every switch through all its positions, turn both knobs fully both ways. Press Enter."));
  oledShow("RC 2/5: ranges", "circle both sticks", "flip all switches", "then Enter");
  uint16_t lo[RC_CHANNELS], hi[RC_CHANNELS];
  memcpy(lo, neutral, sizeof(lo));
  memcpy(hi, neutral, sizeof(hi));
  {
    char buf[16];
    rcWaitLine(buf, sizeof(buf), lo, hi);
    if (buf[0] == 'q' || buf[0] == 'Q') return;
  }
  printChannels("  min      CH1-10:", lo);
  printChannels("  max      CH1-10:", hi);

  // ---- 3. which channel is which stick ---------------------------------
  struct Prompt {
    RcFunction fn;
    const char* text;
    const char* oled;
  };
  const Prompt prompts[4] = {
      {RC_THROTTLE, "THROTTLE fully UP (mode 2: left stick up)", "throttle UP"},
      {RC_ROLL, "ROLL fully RIGHT, throttle back down (mode 2: right stick right)", "roll RIGHT"},
      {RC_PITCH, "PITCH fully FORWARD, away from you (mode 2: right stick up)", "pitch FORWARD"},
      {RC_YAW, "YAW fully RIGHT, throttle down (mode 2: left stick right)", "yaw RIGHT"},
  };
  bool used[RC_CHANNELS] = {false};
  for (int k = 0; k < 4; k++) {
    const Prompt& p = prompts[k];
    Serial.printf("\nStep 3/5 (%d of 4): hold %s and press Enter.\n", k + 1, p.text);
    oledShow("RC 3/5: sticks", p.oled, "hold, then Enter");
    if (!rcWaitEnter()) return;
    uint16_t pos[RC_CHANNELS];
    if (!rcAverage(300, pos)) {
      fail("Receiver signal lost");
      return;
    }
    int best = -1, bestD = 0, second = -1, secondD = 0;
    for (int i = 0; i < RC_CHANNELS; i++) {
      if (used[i]) continue;
      const int d = abs((int)pos[i] - (int)neutral[i]);
      if (d > bestD) {
        second = best;
        secondD = bestD;
        best = i;
        bestD = d;
      } else if (d > secondD) {
        second = i;
        secondD = d;
      }
    }
    if (best < 0 || bestD < RC_MOVE_MIN_US) {
      Serial.printf("  No channel moved more than %u us. Hold the stick at the very end of its travel.\n",
                    RC_MOVE_MIN_US);
      fail("Stick not detected");
      return;
    }
    // Holding one stick shouldn't move another channel much; a transmitter mix does.
    if (second >= 0 && secondD > RC_CROSS_MAX_US && secondD > bestD / 4) {
      Serial.printf("  CH%d and CH%d both moved (%d / %d us): a mix is active on the transmitter,\n",
                    best + 1, second + 1, bestD, secondD);
      Serial.println(F("  or you moved two sticks. Remove the mix and retry."));
      fail("Two channels moved");
      return;
    }
    used[best] = true;
    c.map[p.fn] = (uint8_t)best;
    c.reversed[p.fn] = pos[best] < neutral[best] ? 1 : 0;
    // A stick held at the end of its travel is a better end point than a sweep that may cut corners.
    if (pos[best] < lo[best]) lo[best] = pos[best];
    if (pos[best] > hi[best]) hi[best] = pos[best];
    Serial.printf("  -> %s = CH%d%s (held at %u us)\n", RC_FN_NAMES[p.fn], best + 1,
                  c.reversed[p.fn] ? ", reversed: handled" : "", pos[best]);
  }

  // ---- ranges and centres ------------------------------------------------
  for (int i = 0; i < RC_CHANNELS; i++) {
    if (hi[i] - lo[i] < 100) {  // never moved (unassigned channel): keep nominal limits
      c.minUs[i] = 1000;
      c.maxUs[i] = 2000;
    } else {
      c.minUs[i] = lo[i];
      c.maxUs[i] = hi[i];
    }
    c.centerUs[i] = constrain(neutral[i], c.minUs[i], c.maxUs[i]);
  }
  for (int f = 0; f < RC_FUNCTIONS; f++) {
    const uint8_t ch = c.map[f];
    if (c.maxUs[ch] - c.minUs[ch] < RC_MIN_STICK_SPAN) {
      Serial.printf("  %s (CH%d) only moved %u us in step 2. Move it to both ends.\n", RC_FN_NAMES[f], ch + 1,
                    c.maxUs[ch] - c.minUs[ch]);
      fail("Stick range too small");
      return;
    }
  }
  for (int f = 0; f < RC_FUNCTIONS; f++) {
    const uint8_t ch = c.map[f];
    if (c.maxUs[ch] - c.minUs[ch] < RC_SHORT_SPAN_US) {
      Serial.printf("  ! %s (CH%d) only spans %u-%u us (a full stick is normally ~1000 us of travel).\n",
                    RC_FN_NAMES[f], ch + 1, c.minUs[ch], c.maxUs[ch]);
      Serial.println(F("    Saved as measured, so full stick = 100 %. If you did reach the ends, check the"));
      Serial.println(F("    transmitter: End points for that channel, and SYSTEM > Sticks adjust."));
    }
  }
  for (int f = 0; f < RC_FUNCTIONS; f++) {
    if (f == RC_THROTTLE) continue;
    const uint8_t ch = c.map[f];
    const int mid = (c.minUs[ch] + c.maxUs[ch]) / 2;
    const int off = (int)c.centerUs[ch] - mid;
    if (abs(off) > RC_CENTRE_WARN_US) {
      Serial.printf("  ! %s (CH%d) rest %u us is %+d us from the middle of its travel (%d us).\n",
                    RC_FN_NAMES[f], ch + 1, c.centerUs[ch], off, mid);
      Serial.println(F("    Was a finger on that stick in step 1? Centred, it would read off-zero. If so, run 11 again."));
    }
  }
  const uint8_t thr = c.map[RC_THROTTLE];
  c.centerUs[thr] = (uint16_t)((c.minUs[thr] + c.maxUs[thr]) / 2);
  const RcFunction centred[3] = {RC_ROLL, RC_PITCH, RC_YAW};
  for (int k = 0; k < 3; k++) {
    const RcFunction f = centred[k];
    const uint8_t ch = c.map[f];
    if (neutral[ch] - c.minUs[ch] < 150 || c.maxUs[ch] - neutral[ch] < 150) {
      Serial.printf("  %s (CH%d) wasn't centred in step 1 (rest %u, range %u-%u). Check its trim.\n",
                    RC_FN_NAMES[f], ch + 1, neutral[ch], c.minUs[ch], c.maxUs[ch]);
      fail("Stick not centred at rest");
      return;
    }
  }
  {
    const uint16_t lowEnd = c.reversed[RC_THROTTLE] ? c.maxUs[thr] : c.minUs[thr];
    if (abs((int)neutral[thr] - (int)lowEnd) > 50) {
      Serial.printf("  Throttle (CH%d) wasn't fully down in step 1 (rest %u, low end %u).\n", thr + 1,
                    neutral[thr], lowEnd);
      fail("Throttle not down at rest");
      return;
    }
  }

  // ---- 4. arm switch -------------------------------------------------------
  Serial.println(F("\nStep 4/5: flip the switch you want as the ARM switch to ARMED and press Enter."));
  Serial.println(F("(s = no arm switch. Without one, FC_SensorTest's RC throttle test is disabled.)"));
  oledShow("RC 4/5: arm switch", "flip it to ARMED", "Enter (s = none)");
  {
    char buf[16];
    rcWaitLine(buf, sizeof(buf), nullptr, nullptr);
    if (buf[0] == 'q' || buf[0] == 'Q') return;
    if (buf[0] == 's' || buf[0] == 'S') {
      c.armChannel = RC_NO_CHANNEL;
      Serial.println(F("  -> no arm switch"));
    } else {
      uint16_t pos[RC_CHANNELS];
      if (!rcAverage(300, pos)) {
        fail("Receiver signal lost");
        return;
      }
      int best = -1, bestD = 0;
      for (int i = 0; i < RC_CHANNELS; i++) {
        if (used[i]) continue;
        const int d = abs((int)pos[i] - (int)neutral[i]);
        if (d > bestD) {
          best = i;
          bestD = d;
        }
      }
      if (best < 0 || bestD < RC_MOVE_MIN_US) {
        Serial.println(F("  No switch channel changed. Is that switch assigned to a channel (CH5-CH10)"));
        Serial.println(F("  on the transmitter? FS-i6: FUNCTIONS SETUP > Aux. channels."));
        fail("Arm switch not detected");
        return;
      }
      c.armChannel = (uint8_t)best;
      c.armOnHigh = pos[best] > neutral[best] ? 1 : 0;
      // 3/4 of the way to ARMED, so a 3-position switch's middle position counts as OFF.
      c.armThresholdUs = (uint16_t)((neutral[best] + 3 * (int)pos[best]) / 4);
      Serial.printf("  -> ARM = CH%d (off %u us, armed %u us)\n", best + 1, neutral[best], pos[best]);

      Serial.println(F("Flip it back to OFF and press Enter."));
      oledShow("RC 4/5: arm switch", "back to OFF", "then Enter");
      if (!rcWaitEnter()) return;
      uint16_t off[RC_CHANNELS];
      if (!rcAverage(300, off)) {
        fail("Receiver signal lost");
        return;
      }
      const bool stillArmed = c.armOnHigh ? off[best] > c.armThresholdUs : off[best] < c.armThresholdUs;
      if (stillArmed) {
        fail("Arm switch still reads ARMED");
        return;
      }
    }
  }

  // ---- 5. failsafe ---------------------------------------------------------
  Serial.println(F("\nStep 5/5: FAILSAFE. Throttle fully DOWN, arm switch OFF."));
  Serial.println(F("Switch the TRANSMITTER OFF, wait 3 seconds, then press Enter."));
  oledShow("RC 5/5: failsafe", "TX OFF, wait 3 s", "then Enter");
  if (!rcWaitEnter()) return;
  {
    const uint32_t t = millis();
    while (millis() - t < 300) rc.update();
  }
  const uint16_t lowEnd = c.reversed[RC_THROTTLE] ? c.maxUs[thr] : c.minUs[thr];
  if (!rc.signalOk()) {
    c.failsafe = (uint8_t)RcFailsafe::SIGNAL_STOPS;
    Serial.println(F("  -> The receiver STOPS sending frames when it loses the transmitter."));
    Serial.printf("     The FC detects that after %lu ms. Good.\n", (unsigned long)RC_SIGNAL_TIMEOUT_MS);
  } else {
    const uint16_t us = rc.channel(thr);
    const bool beyond = c.reversed[RC_THROTTLE] ? (us > c.maxUs[thr] + RC_FAILSAFE_MARGIN)
                                                : (us + RC_FAILSAFE_MARGIN < c.minUs[thr]);
    if (beyond) {
      c.failsafe = (uint8_t)RcFailsafe::THROTTLE_LOW;
      c.failsafeThrottleUs = (uint16_t)((us + lowEnd) / 2);
      Serial.printf("  -> Frames continue with throttle at %u us, beyond its normal low end (%u us).\n", us, lowEnd);
      Serial.printf("     The FC treats throttle %s %u us as failsafe. Good.\n",
                    c.reversed[RC_THROTTLE] ? "above" : "below", c.failsafeThrottleUs);
    } else {
      c.failsafe = (uint8_t)RcFailsafe::HOLDS_LAST;
      Serial.printf("  -> DANGER: frames continue and throttle reads %u us (normal range %u-%u).\n", us,
                    c.minUs[thr], c.maxUs[thr]);
      Serial.println(F("     The FC can't tell signal loss from normal flying. If you didn't actually"));
      Serial.println(F("     switch the transmitter off, run 11 again. Otherwise set a throttle failsafe"));
      Serial.println(F("     BELOW the normal low end on the FS-i6:"));
      Serial.println(F("     1. FUNCTIONS SETUP > End points > CH3: set the LOW side to 120%."));
      Serial.println(F("     2. FUNCTIONS SETUP > Failsafe > CH3: turn it On, hold throttle fully down,"));
      Serial.println(F("        long-press CANCEL to save."));
      Serial.println(F("     3. End points > CH3: set the low side back to 100%."));
      Serial.println(F("     Then run 11 again. Until then the RC throttle test in FC_SensorTest is disabled."));
    }
  }

  Serial.println(F("Switch the transmitter back ON and press Enter."));
  oledShow("RC 5/5: failsafe", "TX back ON", "then Enter");
  if (!rcWaitEnter()) return;
  {
    const uint32_t t = millis();
    bool back = false;
    while (millis() - t < 5000 && !back) {
      rc.update();
      back = rc.signalOk() && !rcThrottleFailsafe(c, rc.channel(thr));
    }
    if (!back) {
      Serial.println(F("  ! Signal didn't come back within 5 s (saving anyway; check with menu 12)."));
    }
  }

  rcCal = c;
  if (saveRcCalibration(rcCal)) {
    rcCalOk = true;
    Serial.println(F(">> Receiver calibration saved to EEPROM."));
    setRGB(false, true, false);
    oledShow("Receiver", "SAVED");
  } else {
    rcCalOk = false;
    Serial.println(F(">> EEPROM write/verify FAILED."));
    setRGB(true, false, false);
  }
  printRcCalibration(Serial, rcCal, rcCalOk);
}

// =====================================================================
// 12. RECEIVER MONITOR
// =====================================================================
void rcMonitor() {
  Serial.println(F("\n[12] RECEIVER MONITOR. Send any key to stop."));
  if (!rcCalOk) Serial.println(F("Receiver not calibrated (menu 11): sticks below assume CH1-4 = R, P, T, Y."));
  Serial.println(F("Columns: frame rate, state, CH1-CH10 in us, then sticks: roll/pitch/yaw -1..+1, throttle %."));
  delay(300);
  flushInput();
  rc.clear();

  uint32_t lastPrint = millis(), lastOled = 0, rateStart = millis(), rateFrames = 0;  // first line after frames arrive
  float hz = 0;
  while (!Serial.available()) {
    rc.update();
    const uint32_t now = millis();
    if (now - rateStart >= 1000) {
      hz = (rc.frames() - rateFrames) * 1000.0f / (now - rateStart);
      rateFrames = rc.frames();
      rateStart = now;
    }
    if (now - lastPrint < 200) {
      yield();
      continue;
    }
    lastPrint = now;
    const RcCommands cmd = rcDecode(rc, rcCal, rcCalOk);
    const char* state = !cmd.signal ? "NO SIGNAL" : (cmd.failsafe ? "FAILSAFE " : "OK       ");
    Serial.printf("%3.0f Hz %s|", hz, state);
    for (int i = 0; i < RC_CHANNELS; i++) Serial.printf(" %4u", rc.channel(i));
    Serial.printf(" | R%+5.2f P%+5.2f Y%+5.2f T%3.0f%%", cmd.roll, cmd.pitch, cmd.yaw, cmd.throttle * 100.0f);
    if (rcCal.armChannel < RC_CHANNELS) Serial.printf(" ARM %s", cmd.armSwitch ? "ON " : "off");
    Serial.printf("  bad %lu\n", (unsigned long)rc.badFrames());

    if (now - lastOled >= 500) {
      lastOled = now;
      char l1[22], l2[22], l3[22];
      snprintf(l1, sizeof(l1), "%s %3.0fHz", cmd.signal ? (cmd.failsafe ? "FAILSAFE" : "RC OK") : "NO SIGNAL", hz);
      snprintf(l2, sizeof(l2), "R%+5.2f P%+5.2f", cmd.roll, cmd.pitch);
      snprintf(l3, sizeof(l3), "Y%+5.2f T%3.0f%%", cmd.yaw, cmd.throttle * 100.0f);
      oledShow(l1, l2, l3, cmd.armSwitch ? "ARMED switch ON" : "arm switch off");
    }
  }
  flushInput();
}

// =====================================================================
// 13. ESC THROTTLE CALIBRATION (SimonK, PWM)
// =====================================================================
float readRailV() { return corr.battery(readBatteryUncalibrated()); }

// Non-blocking: true once a full line (Enter, with or without text) arrived.
bool serialLineReceived() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' && lastCharWasCR) {  // LF of a CRLF pair
      lastCharWasCR = false;
      continue;
    }
    lastCharWasCR = (c == '\r');
    if (c == '\r' || c == '\n') return true;
  }
  return false;
}

void escCalibrationTips() {
  Serial.println(F("If it did not work:"));
  Serial.println(F(" - No startup tune at all: that ESC gets no LiPo power."));
  Serial.println(F(" - Tune but no FULL beep: the ESC did not see the signal. Check its signal wire, and its"));
  Serial.println(F("   signal GROUND to a Teensy GND. Or it browned out on USB back-feed (README)."));
  Serial.println(F(" - Motor spun instead: that ESC was already armed. Power-cycle everything, retry."));
  Serial.println(F(" - Only some ESCs beeped: check those signal pins (1, 8, 14, 15)."));
}

void escCalibration() {
  Serial.println(F("\n[13] ESC THROTTLE CALIBRATION (SimonK, PWM 1000-2000 us)"));
  if (escSignalUsed) {
    fail("ESC signal already used this boot");
    Serial.println(F("Unplug the LiPo AND USB, wait 5 s, reconnect USB, then run 13 again."));
    return;
  }
  Serial.println(F("Teaches all four ESCs that 1000 us = stop and 2000 us = full throttle."));
  Serial.println(F("Before you start:"));
  Serial.println(F(" - PROPELLERS OFF. The ESCs get a FULL-THROTTLE signal during this."));
  Serial.println(F(" - ESC signal wires on pins 1, 8, 14, 15 (motor 4 moved from 17 to 15: pin 17 has no PWM)."));
  Serial.println(F(" - Teensy on USB. LiPo UNPLUGGED."));
  Serial.println(F("Sequence: signal goes to FULL -> you plug in the LiPo -> ESCs play the startup tune and"));
  Serial.println(F("beep to confirm FULL -> you press Enter -> signal goes to STOP -> ESCs beep to confirm"));
  Serial.println(F("STOP and save. Enter at any point drops the signal (to STOP, or off before the LiPo is in)."));
  Serial.println(F("Type ESC and press Enter to start, anything else cancels:"));
  oledShow("ESC calibration", "PROPS OFF", "Type ESC to start");
  char buf[16];
  readLine(buf, sizeof(buf));
  if (strcmp(buf, "ESC") != 0) {
    Serial.println(F("Cancelled."));
    return;
  }

  // 1. LiPo must be out long enough for the ESCs to power down.
  if (readRailV() >= BATT_PRESENT_V) {
    Serial.println(F("LiPo detected. Unplug it now (keep USB in). Enter = cancel."));
    oledShow("ESC calibration", "Unplug the LiPo");
  }
  {
    const uint32_t t0 = millis();
    uint32_t outSince = 0;
    for (;;) {
      rc.update();
      if (serialLineReceived()) {
        Serial.println(F("Cancelled."));
        return;
      }
      if (readRailV() < BATT_PRESENT_V) {
        if (outSince == 0) outSince = millis();
        if (millis() - outSince >= ESC_UNPLUGGED_MS) break;
      } else {
        outSince = 0;
      }
      if (millis() - t0 > ESC_PLUG_TIMEOUT_MS) {
        fail("LiPo still connected");
        return;
      }
      delay(20);
    }
  }

  // 2. USB back-feed: the ESC chips might already be running.
  const float rail = readRailV();
  Serial.printf("ESC power rail with the LiPo out: %.2f V\n", rail);
  if (rail > ESC_BACKFEED_V) {
    Serial.println(F("WARNING: USB is feeding voltage into the ESC power rail. The ESC chips may be"));
    Serial.println(F("running from USB right now. That is only safe if they have had NO throttle signal"));
    Serial.println(F("since USB was plugged in: an ESC that already armed takes the full signal as FULL"));
    Serial.println(F("POWER the moment the LiPo goes in. It can also make the calibration fail (SimonK"));
    Serial.println(F("skips it after a brown-out reset). Permanent fix: see the README (VUSB-VIN pad /"));
    Serial.println(F("BEC red wires)."));
    Serial.println(F("Has USB been unplugged and plugged back in since FC_SensorTest last ran? (y/n)"));
    if (!askYesNo()) {
      Serial.println(F("Unplug USB, wait 5 s, plug it back in and run 13 again. Nothing was sent."));
      return;
    }
  }

  // 3. Full-throttle signal, then the LiPo.
  flushInput();
  escSignalUsed = true;
  escs.begin(ESC_MAX_US);
  setRGB(true, false, true);
  Serial.println(F("\nSignal: 2000 us (FULL) on all four ESCs."));
  Serial.println(F(">>> Plug in the LiPo now. <<<   (Enter = cancel, signal off)"));
  oledShow("ESC cal: FULL", "Plug in the LiPo", "Enter = cancel");
  {
    const uint32_t t0 = millis();
    uint32_t inSince = 0;
    for (;;) {
      rc.update();
      if (serialLineReceived()) {
        escs.noSignal();
        Serial.println(F("Cancelled. Signal off."));
        return;
      }
      if (readRailV() >= BATT_PRESENT_V) {
        if (inSince == 0) inSince = millis();
        if (millis() - inSince >= 200) break;
      } else {
        inSince = 0;
      }
      if (millis() - t0 > ESC_PLUG_TIMEOUT_MS) {
        escs.noSignal();
        fail("No LiPo within 60 s. Signal off.");
        return;
      }
      delay(5);
    }
  }

  // 4. ESCs power up seeing full throttle: wait for the user to hear the FULL beep.
  Serial.printf("LiPo in (%.2f V). Listen: startup tune, then the FULL confirmation\n", readRailV());
  Serial.println(F("(SimonK: one beep; some clones: beep-beep). Press Enter AS SOON AS you hear it."));
  Serial.println(F("If a motor SPINS instead, press Enter immediately."));
  oledShow("ESC cal: FULL", "Wait for the beep", "then press Enter");
  bool timedOut = false;
  {
    const uint32_t t0 = millis();
    uint32_t lowSince = 0;
    for (;;) {
      rc.update();
      if (serialLineReceived()) break;
      if (millis() - t0 > ESC_HIGH_MAX_MS) {
        timedOut = true;
        break;
      }
      if (readRailV() < BATT_PRESENT_V) {
        if (lowSince == 0) lowSince = millis();
        if (millis() - lowSince >= ESC_LIPO_LOST_MS) {
          escs.noSignal();
          fail("LiPo disconnected. Signal off.");
          return;
        }
      } else {
        lowSince = 0;
      }
      delay(2);
    }
  }

  // 5. Stop pulse: the ESCs store it as the low point and arm.
  escs.setAllUs(ESC_MIN_US);
  const uint32_t stopStartMs = millis();
  setRGB(false, false, true);
  if (timedOut) Serial.println(F("No Enter within 15 s: dropped to STOP anyway."));
  Serial.println(F("\nSignal: 1000 us (STOP). Listen: the STOP confirmation (SimonK: two beeps),"));
  Serial.println(F("then the arming beep."));
  oledShow("ESC cal: STOP", "Listen for beeps", "Both heard? y/n");
  flushInput();
  Serial.println(F("Did ALL FOUR ESCs beep for both FULL and STOP, and no motor spun? (y/n)"));
  if (askYesNo()) {
    cal.flags |= CAL_ESC;
    saveAndReport("ESC calibration");
  } else {
    fail("ESC calibration not confirmed");
    escCalibrationTips();
  }
  // Give SimonK time to write the low point to its EEPROM, then turn the signal
  // off: nothing here needs armed ESCs, and an armed ESC kept alive by USB
  // back-feed after the LiPo is pulled was seen spinning the motors.
  while (millis() - stopStartMs < ESC_STOP_HOLD_MS) {
    rc.update();
    delay(10);
  }
  escs.noSignal();
  Serial.println(F("ESC signal is OFF now. With no signal the ESCs cannot drive a motor (they may beep now and then)."));
  Serial.println(F("To run 13 again, unplug the LiPo AND USB first."));
}

// =====================================================================
// MENU
// =====================================================================
void printMenu() {
  Serial.println();
  Serial.println(F("========== FC CALIBRATION =========="));
  Serial.printf(" 1  Gyro bias          [%s]\n", corr.has(CAL_GYRO) ? "done" : "    ");
  Serial.printf(" 2  Accel 6-point      [%s]\n", corr.has(CAL_ACCEL) ? "done" : "    ");
  Serial.printf(" 3  Level trim         [%s]\n", corr.has(CAL_LEVEL) ? "done" : "    ");
  Serial.printf(" 4  Magnetometer       [%s]\n", corr.has(CAL_MAG) ? "done" : "    ");
  Serial.printf(" 5  Battery voltage    [%s]\n", corr.has(CAL_BATTERY) ? "done" : "    ");
  Serial.println(F(" 6  Live sensor check"));
  Serial.println(F(" 7  Show stored calibration"));
  Serial.println(F(" 8  Erase calibration"));
  Serial.println(F(" 9  Mag alignment (measures MAG_AXIS_MAP)"));
  Serial.println(F("10  Gyro scale check (diagnostic)"));
  Serial.printf("11  Receiver (iBUS)    [%s]%s\n", rcCalOk ? "done" : "    ",
                (rcCalOk && !rcFailsafeDetectable(rcCal)) ? "  ! failsafe not detectable" : "");
  Serial.println(F("12  Receiver monitor"));
  Serial.printf("13  ESC calibration    [%s]  PROPS OFF\n", corr.has(CAL_ESC) ? "done" : "    ");
  Serial.println(F(" Recommended order: 2, 3, 1, 4, 9, 5, 11, 13, then 6 and 12 to verify."));
  Serial.println(F("===================================="));
  Serial.print(F("> "));

  char l2[22];
  snprintf(l2, sizeof(l2), "G%c A%c L%c M%c B%c",
           corr.has(CAL_GYRO) ? '+' : '-', corr.has(CAL_ACCEL) ? '+' : '-',
           corr.has(CAL_LEVEL) ? '+' : '-', corr.has(CAL_MAG) ? '+' : '-',
           corr.has(CAL_BATTERY) ? '+' : '-');
  oledShow("Menu on Serial", l2, lsmOk ? "IMU OK" : "IMU MISSING", magOk ? "MAG OK" : "MAG MISSING");
}

// The module's own firmware applies config writes; the library sends them
// back-to-back with no wait and my old code ignored the results. Give each
// write time, retry failures, and report what happened.
bool configureImu(bool highPerf) {
  bool modeOk = false, accelOk = false, gyroOk = false;
  // Ranges are always re-applied after a mode change: a mode write appears to reset them.
  for (int i = 0; i < 3 && !modeOk; i++) {
    modeOk = imu.setSensorMode(highPerf ? DFRobot_Multi_DOF_IMU::eHighPerformanceMode
                                        : DFRobot_Multi_DOF_IMU::eNormalMode);
    delay(100);
  }
  for (int i = 0; i < 3 && !accelOk; i++) {
    accelOk = imu.setAccelRange(DFRobot_Multi_DOF_IMU::eAccelRange8G);
    delay(50);
  }
  for (int i = 0; i < 3 && !gyroOk; i++) {
    gyroOk = imu.setGyroRange(DFRobot_Multi_DOF_IMU::eGyroRange2000DPS);
    delay(50);
  }
  Serial.printf("SEN0694 config: %s mode %s\n", highPerf ? "high-performance" : "normal",
                (modeOk && accelOk && gyroOk) ? "OK" : "FAILED");
  return modeOk && accelOk && gyroOk;
}

// SEN0694 on Wire: magnetometer only.
bool initMagModule() {
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  for (int attempt = 0; attempt < 5; attempt++) {
    if (imu.begin()) {
      delay(50);
      configureImu();
      fastMag.setRanges(8.0f, 2000.0f);
      fastMag.setWaitUs(MAG_READ_WAIT_US);
      fastMag.setMagOnly(true);  // only a request at the mag registers refreshes the mag
      return true;
    }
    delay(200);
  }
  return false;
}

void setup() {
  escs.beginNoSignal();  // ESC pins low: no signal, the ESCs cannot arm
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 4000) {
  }

  ledInit();
  setRGB(false, false, false);
  batteryInit();

  Wire2.setSDA(PIN_OLED_SDA);
  Wire2.setSCL(PIN_OLED_SCL);
  Wire2.begin();
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);

  magOk = initMagModule();

  // SPI bus: LSM6DSO + DPS310. The DPS310 isn't used here; keep it deselected.
  pinMode(PIN_BARO_CS, OUTPUT);
  digitalWrite(PIN_BARO_CS, HIGH);
  SPI.begin();
  const Lsm6dso::Status lsmStatus = lsm.begin(SPI, PIN_IMU_CS, PIN_IMU_INT1);
  lsmOk = (lsmStatus == Lsm6dso::Status::OK);

  const CalLoadResult r = loadCalibration(cal);
  const bool droppedOldImu = dropOldImuCalibration(cal);
  corr.begin(cal);

  const CalLoadResult rcLoad = loadRcCalibration(rcCal);
  rcCalOk = (rcLoad == CalLoadResult::OK);
  rc.begin(Serial5);
  {
    const uint32_t t = millis();
    while (millis() - t < 300 && !rc.signalOk()) rc.update();
  }

  Serial.println(F("\nTeensy 4.1 F330 calibration tool"));
  if (lsmOk) {
    Serial.printf("IMU : LSM6DSO OK (SPI %lu MHz, data-ready %s)\n", (unsigned long)(lsm.spiHz() / 1000000),
                  lsm.polling() ? "NOT on INT1, polling" : "on INT1");
  } else {
    Serial.printf("IMU : LSM6DSO NOT working: %s\n", Lsm6dso::statusText(lsmStatus));
  }
  Serial.printf("MAG : SEN0694 %s\n", magOk ? "OK" : "NOT DETECTED");
  Serial.printf("RC  : iBUS on pin 21 %s\n", rc.signalOk() ? "OK" : (rc.bytes() ? "bytes but no valid frames" : "no signal"));
  Serial.printf("OLED: %s\n", oledOk ? "OK" : "NOT DETECTED");
  Serial.printf("EEPROM calibration: %s\n", calLoadResultText(r));
  Serial.printf("EEPROM receiver calibration: %s\n", calLoadResultText(rcLoad));
  if (r != CalLoadResult::OK && r != CalLoadResult::EMPTY) {
    Serial.println(F("Stored data was rejected; starting from defaults."));
  }
  if (droppedOldImu) {
    Serial.println(F("Gyro/accel/level were measured on the old IMU and have been cleared."));
    Serial.println(F("Redo 2, 3, 1 for the LSM6DSO. The mag and battery calibration are kept."));
  }
  printMenu();
}

void loop() {
  char buf[16];
  readLine(buf, sizeof(buf));
  setRGB(false, false, false);

  if (strcmp(buf, "10") == 0) {
    gyroScaleCheck();
    printMenu();
    return;
  }
  if (strcmp(buf, "11") == 0) {
    rcCalibration();
    printMenu();
    return;
  }
  if (strcmp(buf, "12") == 0) {
    rcMonitor();
    printMenu();
    return;
  }
  if (strcmp(buf, "13") == 0) {
    escCalibration();
    printMenu();
    return;
  }
  switch (buf[0]) {
    case '1': calibrateGyro(); break;
    case '2': calibrateAccel(); break;
    case '3': calibrateLevel(); break;
    case '4': calibrateMag(); break;
    case '5': calibrateBattery(); break;
    case '6': liveCheck(); break;
    case '9': magAlignment(); break;
    case '7':
      printCalibration(Serial, cal);
      printRcCalibration(Serial, rcCal, rcCalOk);
      break;
    case '8': {
      Serial.println(F("Type ERASE to wipe all stored calibration (sensors, receiver, ESC flag):"));
      char conf[16];
      readLine(conf, sizeof(conf));
      if (strcmp(conf, "ERASE") == 0) {
        eraseCalibration();
        setCalibrationDefaults(cal);
        corr.begin(cal);
        eraseRcCalibration();
        setRcCalibrationDefaults(rcCal);
        rcCalOk = false;
        Serial.println(F(">> Calibration erased."));
      } else {
        Serial.println(F("Not erased."));
      }
      break;
    }
    case '\0': break;
    default: Serial.println(F("Unknown option.")); break;
  }
  printMenu();
}
