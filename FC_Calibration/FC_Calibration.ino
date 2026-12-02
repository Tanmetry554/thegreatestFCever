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
//
// Each step saves immediately when it succeeds. A failed step leaves
// the previously stored values untouched.
//
// No DShot output here. With a LiPo plugged in, the ESCs get no signal
// and will beep periodically. That is expected.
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

// =====================================================================
// HARDWARE
// =====================================================================
DFRobot_Multi_DOF_IMU_I2C imu(DFRobot_Multi_DOF_IMU::eSensorModel9DOF, &Wire, IMU_I2C_ADDRESS);
DFRobot_Multi_DOF_IMU::sSensorData_t rawAccel, rawGyro, rawMag;
Sen0694Fast fastImu(Wire, IMU_I2C_ADDRESS);  // menu 11 only

// Declared here (default argument lives only here) so it can be called before its definition.
bool configureImu(bool highPerf = IMU_HIGH_PERFORMANCE);

Adafruit_SSD1306 display(128, 64, &Wire2, -1, 400000UL, 400000UL);

bool imuOk  = false;
bool oledOk = false;

CalibrationData  cal;
SensorCorrection corr;

static float magSamples[MAG_MAX_SAMPLES][3];  // 36 KB, fine on Teensy 4.1

// =====================================================================
// SMALL HELPERS
// =====================================================================
// Result of one wait setting in the menu 11 speed test. Defined up here because the
// Arduino IDE inserts auto-generated function prototypes above the first function,
// and a prototype returning this type needs the type to exist already.
struct SpeedResult {
  uint32_t waitUs;
  float readsPerS, freshPerS, failPct;
  uint32_t bad;
  float accelMean, accelStd, gyroStd, magMean;
};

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

bool readImuRaw(float a[3], float g[3], float m[3]) {
  if (!imu.get9dofData(&rawAccel, &rawGyro, &rawMag)) return false;
  a[0] = rawAccel.x; a[1] = rawAccel.y; a[2] = rawAccel.z;
  g[0] = rawGyro.x;  g[1] = rawGyro.y;  g[2] = rawGyro.z;
  m[0] = rawMag.x;   m[1] = rawMag.y;   m[2] = rawMag.z;
  return true;
}

// Accel + gyro only. The DFRobot library has a delay(10) inside every I2C
// register read, so this takes ~10 ms; get9dofData() does two reads (~20 ms).
bool readImu6(float a[3], float g[3]) {
  if (!imu.get6dofData(&rawAccel, &rawGyro)) return false;
  a[0] = rawAccel.x; a[1] = rawAccel.y; a[2] = rawAccel.z;
  g[0] = rawGyro.x;  g[1] = rawGyro.y;  g[2] = rawGyro.z;
  return true;
}

// Samples raw accel + gyro as fast as the library allows (~90 Hz) for `ms`.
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
    while (!Serial.available()) yield();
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
  if (imuOk) return true;
  Serial.println(F("IMU not detected. Check Wire pins 18/19 and the DIP switches."));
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
    Serial.println(F("flip BOARD_FLIP_180_X in FC_Common.h (true for components-up, false for components-down)."));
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
  if (!requireImu()) return;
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
      float a[3], g[3], m[3];
      if (readImuRaw(a, g, m)) {
        const float norm = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
        const bool duplicate = (m[0] == prev[0] && m[1] == prev[1] && m[2] == prev[2]);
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
      char l2[22], l3[22];
      snprintf(l2, sizeof(l2), "t=%lus n=%d", (unsigned long)((now - start) / 1000), n);
      snprintf(l3, sizeof(l3), "%.0f %.0f %.0f uT",
               n ? mx[0] - mn[0] : 0.0f, n ? mx[1] - mn[1] : 0.0f, n ? mx[2] - mn[2] : 0.0f);
      oledShow("Mag: ROTATE ALL", l2, l3, "Enter = finish");
    }
  }
  setRGB(false, false, false);

  if (n < 300) {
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
  Serial.println(F("   the mag axes don't match the IMU axes: fix MAG_AXIS_MAP / MAG_AXIS_SIGN in FC_Common.h."));
  Serial.println(F(" - Roll/pitch match the physical tilt; yaw stays put when you only tilt."));
  delay(1500);
  flushInput();

  Madgwick f;
  f.reset();
  f.setBeta(2.0f);
  const uint32_t start = millis();
  uint32_t lastUs = micros(), lastPrint = 0;
  const bool useMag = corr.has(CAL_MAG);
  float a[3] = {0, 0, 1}, g[3] = {0, 0, 0}, m[3] = {0, 0, 0};

  while (!Serial.available()) {
    const uint32_t nowUs = micros();
    if (nowUs - lastUs >= 1000) {
      const float dt = (nowUs - lastUs) * 1e-6f;
      lastUs = nowUs;
      if (readImuRaw(a, g, m)) {
        corr.accel(a);
        corr.gyro(g);
        corr.mag(m);
        if (millis() - start > 2000) f.setBeta(0.1f);
        if (useMag) {
          f.update(g[0], g[1], g[2], a[0], a[1], a[2], m[0], m[1], m[2], dt);
        } else {
          f.updateIMU(g[0], g[1], g[2], a[0], a[1], a[2], dt);
        }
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
// 9. GYRO SCALE CHECK (diagnostic, nothing is saved)
// =====================================================================
void gyroScaleCheck() {
  if (!requireImu()) return;
  Serial.println(F("\n[9] GYRO SCALE CHECK"));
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
  const bool useMag = corr.has(CAL_MAG);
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
    float av[3], gv[3], mv[3];
    bool ok;
    const bool magSample = useMag && (n % 5 == 0);
    if (magSample) {
      ok = readImuRaw(av, gv, mv);
    } else {
      ok = readImu6(av, gv);
    }
    if (!ok) continue;
    {
      const float an = sqrtf(av[0] * av[0] + av[1] * av[1] + av[2] * av[2]);
      if (an > 0.5f) {
        float c = (av[0] * up0[0] + av[1] * up0[1] + av[2] * up0[2]) / an;
        c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
        const float tilt = acosf(c) * 57.29578f;
        if (tilt > maxTiltDeg) maxTiltDeg = tilt;
      }
    }
    if (magSample) {
      corr.mag(mv);
      // The field seen in the body turns opposite to the body: body yaw = -(field angle change).
      const float a = atan2f(mv[1], mv[0]) * 57.29578f;
      if (haveMagRef) {
        float d = a - lastMagAngle;
        while (d > 180.0f) d -= 360.0f;
        while (d < -180.0f) d += 360.0f;
        magYaw -= d;
      }
      lastMagAngle = a;
      haveMagRef = true;
    }
    const uint32_t nowUs = micros();
    const float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    for (int i = 0; i < 3; i++) gv[i] -= bias[i];
    remapGyroAxes(gv);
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
    Serial.println(F("   If menu 10 mapped that axis to roll/pitch, the gyro is inconsistent (not a simple axis swap)."));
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
// 10. GYRO AXIS MAPPING (prints constants for FC_Common.h, nothing saved)
// =====================================================================
// Accel with the 6-point calibration applied, in RAW accel axes (no board alignment).
void accelCalibratedRaw(const float in[3], float out[3]) {
  const CalibrationData& c = corr.data();
  for (int i = 0; i < 3; i++) {
    out[i] = (c.flags & CAL_ACCEL) ? (in[i] - c.accelBias[i]) * c.accelScale[i] : in[i];
  }
}

int dominantAxis(const float v[3], float* fraction) {
  int idx = 0;
  for (int i = 1; i < 3; i++) {
    if (fabsf(v[i]) > fabsf(v[idx])) idx = i;
  }
  const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  *fraction = (n > 0) ? fabsf(v[idx]) / n : 0;
  return idx;
}

// One ~90 deg tilt. trueRot = rotation the accelerometer saw (raw accel axes, deg),
// gyroRot = what the gyro integrated (raw gyro axes, deg).
bool measureTilt(const char* what, float trueRot[3], float gyroRot[3]) {
  Serial.printf("\n%s\n", what);
  Serial.println(F("Put the quad FLAT, hands off, press Enter (q = cancel)."));
  oledShow("Axis map:", "flat, hands off", "Enter");
  if (!waitForEnter()) return false;
  delay(300);

  Welford3 a, g;
  if (!sampleImu(1500, a, g)) {
    fail("Too few IMU reads");
    return false;
  }
  if (a.maxStd() > STILL_ACCEL_STD_G || g.maxStd() > STILL_GYRO_STD_DPS) {
    fail("Moved while it should be still");
    return false;
  }
  float tmp[3], g0[3], bias[3];
  a.meanTo(tmp);
  accelCalibratedRaw(tmp, g0);
  g.meanTo(bias);

  Serial.println(F(">>> Tilt it 90 deg now, HOLD IT STILL in the new position, press Enter. <<<"));
  oledShow("TILT 90 deg", "hold still", "then Enter");
  setRGB(false, false, true);
  flushInput();
  float w[3] = {0, 0, 0};
  uint32_t lastUs = micros();
  while (!Serial.available()) {
    float av[3], gv[3];
    if (!readImu6(av, gv)) continue;
    const uint32_t nowUs = micros();
    const float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    for (int i = 0; i < 3; i++) w[i] += (gv[i] - bias[i]) * dt;
  }
  flushInput();
  setRGB(false, false, false);

  Welford3 a1, g1s;
  if (!sampleImu(1000, a1, g1s)) {
    fail("Too few IMU reads");
    return false;
  }
  if (a1.maxStd() > STILL_ACCEL_STD_G) {
    fail("Not held still after the tilt");
    return false;
  }
  float g1[3];
  a1.meanTo(tmp);
  accelCalibratedRaw(tmp, g1);

  // The "up" vector seen in the body turns by -theta about the body rotation axis u,
  // so g0 x g1 = -sin(theta) u.
  const float c[3] = {g0[1] * g1[2] - g0[2] * g1[1], g0[2] * g1[0] - g0[0] * g1[2], g0[0] * g1[1] - g0[1] * g1[0]};
  const float sn = sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
  const float cs = g0[0] * g1[0] + g0[1] * g1[1] + g0[2] * g1[2];
  const float angleDeg = atan2f(sn, cs) * 57.29578f;
  Serial.printf("Accel: tilted %.1f deg\n", angleDeg);
  if (angleDeg < 60.0f || angleDeg > 120.0f) {
    fail("Tilt was not about 90 deg");
    return false;
  }
  for (int i = 0; i < 3; i++) {
    trueRot[i] = -c[i] / sn * angleDeg;
    gyroRot[i] = w[i];
  }
  Serial.printf("  rotation seen by accel (accel axes): X %+6.1f  Y %+6.1f  Z %+6.1f deg\n", trueRot[0], trueRot[1], trueRot[2]);
  Serial.printf("  rotation seen by gyro  (gyro axes) : X %+6.1f  Y %+6.1f  Z %+6.1f deg\n", gyroRot[0], gyroRot[1], gyroRot[2]);
  return true;
}

void gyroAxisMapping() {
  if (!requireImu()) return;
  Serial.println(F("\n[10] GYRO AXIS MAPPING"));
  Serial.println(F("Two 90 deg tilts. The accelerometer measures how the quad really rotated and the"));
  Serial.println(F("gyro measures what it thinks happened; comparing them gives the gyro axis mapping."));
  Serial.println(F("Tip it over an edge so it rotates about one axis only. Any direction is fine."));
  if (!(cal.flags & CAL_ACCEL)) {
    Serial.println(F("(Accel not calibrated; using raw accel. Still fine for this.)"));
  }

  float r[2][3], w[2][3];
  if (!measureTilt("STEP 1 of 2 (roll): tip it 90 deg onto its LEFT or RIGHT side.", r[0], w[0])) return;
  if (!measureTilt("STEP 2 of 2 (pitch): tip it 90 deg NOSE UP or NOSE DOWN.", r[1], w[1])) return;

  int map[3] = {-1, -1, -1};
  int sign[3] = {0, 0, 0};
  bool gyroUsed[3] = {false, false, false};
  const char* axisName = "XYZ";
  for (int k = 0; k < 2; k++) {
    float fr, fw;
    const int i = dominantAxis(r[k], &fr);
    const int j = dominantAxis(w[k], &fw);
    if (fr < 0.85f || fw < 0.85f) {
      fail("Not a single-axis tilt. Tip straight over an edge.");
      return;
    }
    if (map[i] != -1) {
      fail("Both tilts were about the same axis. Do one roll and one pitch.");
      return;
    }
    if (gyroUsed[j]) {
      fail("Both tilts landed on the same gyro axis. Gyro data is inconsistent.");
      return;
    }
    map[i] = j;
    gyroUsed[j] = true;
    sign[i] = (r[k][i] * w[k][j] > 0) ? 1 : -1;
    Serial.printf("Accel axis %c <- %sgyro %c   (gyro/accel magnitude %.2f)\n",
                  axisName[i], sign[i] > 0 ? "+" : "-", axisName[j], fabsf(w[k][j]) / fabsf(r[k][i]));
  }

  // Third axis: the one left over on each side. Its sign makes the mapping a proper
  // rotation (determinant +1); a physical gyro can't be mirrored relative to the accel.
  int i3 = 0, j3 = 0;
  while (map[i3] != -1) i3++;
  while (gyroUsed[j3]) j3++;
  map[i3] = j3;
  int inversions = 0;
  for (int x = 0; x < 3; x++) {
    for (int y = x + 1; y < 3; y++) {
      if (map[x] > map[y]) inversions++;
    }
  }
  const int parity = (inversions % 2 == 0) ? 1 : -1;
  int others = 1;
  for (int i = 0; i < 3; i++) {
    if (i != i3) others *= sign[i];
  }
  sign[i3] = parity * others;
  Serial.printf("Accel axis %c <- %sgyro %c   (derived: proper rotation)\n", axisName[i3], sign[i3] > 0 ? "+" : "-", axisName[j3]);

  const bool identity = map[0] == 0 && map[1] == 1 && map[2] == 2 && sign[0] == 1 && sign[1] == 1 && sign[2] == 1;
  bool current = true;
  for (int i = 0; i < 3; i++) {
    if (map[i] != GYRO_AXIS_MAP[i] || sign[i] != GYRO_AXIS_SIGN[i]) current = false;
  }
  Serial.println();
  if (current) {
    Serial.println(F(">> The mapping already in FC_Common.h matches. Nothing to change."));
    oledShow("Gyro axes OK");
    setRGB(false, true, false);
    return;
  }
  Serial.println(identity ? F(">> Gyro axes match the accel axes (identity mapping).")
                          : F(">> Gyro axes do NOT match the accel axes."));
  Serial.println(F("Put these two lines in FC_Common.h (replacing the existing ones):"));
  Serial.printf("constexpr uint8_t GYRO_AXIS_MAP[3]  = {%d, %d, %d};\n", map[0], map[1], map[2]);
  Serial.printf("constexpr int8_t  GYRO_AXIS_SIGN[3] = {%d, %d, %d};\n", sign[0], sign[1], sign[2]);
  Serial.println(F("Then re-flash and run menu 9: a flat turn should land on Z at ~1.00x."));
  oledShow("Axis map done", "see Serial");
  setRGB(false, true, false);
}

// =====================================================================
// 11. IMU READ SPEED TEST (diagnostic, nothing is saved)
// =====================================================================
SpeedResult runSpeedStep(uint32_t waitUs, uint32_t ms) {
  fastImu.setWaitUs(waitUs);
  SpeedResult r = {waitUs, 0, 0, 0, 0, 0, 0, 0, 0};
  Welford3 g;
  g.reset();
  double aSum = 0, aSq = 0, mSum = 0;
  uint32_t attempts = 0, ok = 0, fresh = 0;
  float prev[6] = {NAN, NAN, NAN, NAN, NAN, NAN};
  const uint32_t start = millis();
  while (millis() - start < ms) {
    float a[3], gv[3], m[3];
    attempts++;
    if (!fastImu.read(a, gv, m)) continue;
    ok++;
    const float cur[6] = {a[0], a[1], a[2], gv[0], gv[1], gv[2]};
    bool same = true;
    for (int i = 0; i < 6; i++) {
      if (cur[i] != prev[i]) same = false;
      prev[i] = cur[i];
    }
    if (!same) fresh++;
    const float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    const float mn = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    const float gmax = fmaxf(fabsf(gv[0]), fmaxf(fabsf(gv[1]), fabsf(gv[2])));
    if (an < 0.8f || an > 1.2f || gmax > 30.0f || mn < 5.0f || mn > 300.0f) r.bad++;
    aSum += an;
    aSq += (double)an * an;
    mSum += mn;
    g.add(gv);
  }
  const float sec = ms / 1000.0f;
  r.readsPerS = ok / sec;
  r.freshPerS = fresh / sec;
  r.failPct = attempts ? 100.0f * (attempts - ok) / attempts : 100.0f;
  if (ok) {
    r.accelMean = aSum / ok;
    r.accelStd = sqrt(fmax(0.0, aSq / ok - (aSum / ok) * (aSum / ok)));
    r.magMean = mSum / ok;
    r.gyroStd = g.maxStd();
  }
  return r;
}

// Sweeps the module wait in the current sensor mode and picks the best one.
void sweepWaits(bool hp, uint32_t& outWait, float& outFresh, float& outGyroStd) {
  const uint32_t waits[] = {10000, 7000, 5000, 3000, 2000, 1000, 500, 200, 0};
  const int nWaits = sizeof(waits) / sizeof(waits[0]);
  SpeedResult res[nWaits];
  Serial.println(F("\n wait_us  reads/s  fresh/s  fail%   bad   |a| mean   |a| std  gyro std   |m| mean"));
  setRGB(false, false, true);
  for (int k = 0; k < nWaits; k++) {
    char l2[22];
    snprintf(l2, sizeof(l2), "wait %lu us", (unsigned long)waits[k]);
    oledShow(hp ? "IMU speed: HP" : "IMU speed: normal", l2, "hands off");
    res[k] = runSpeedStep(waits[k], 2500);
    const SpeedResult& r = res[k];
    Serial.printf("%8lu %8.0f %8.0f %6.1f %5lu %10.4f %9.4f %9.3f %10.1f\n", (unsigned long)r.waitUs, r.readsPerS,
                  r.freshPerS, r.failPct, (unsigned long)r.bad, r.accelMean, r.accelStd, r.gyroStd, r.magMean);
  }
  setRGB(false, false, false);

  // 3) A wait is VALID if its data matches the 10 ms baseline: no failed reads, no
  //    out-of-range values, same mean, no extra noise (half-updated data shows up as
  //    extra gyro noise). Stop at the first invalid wait: shorter ones are worse.
  //    Repeated (stale) samples are harmless and only lower fresh/s, so they don't stop the sweep.
  const SpeedResult& base = res[0];
  bool good[nWaits];
  good[0] = true;
  for (int k = 1; k < nWaits; k++) {
    const SpeedResult& r = res[k];
    good[k] = r.failPct == 0.0f && r.bad == 0 &&
              fabsf(r.accelMean - base.accelMean) < 0.01f &&
              r.accelStd < 2.0f * base.accelStd + 0.002f &&
              r.gyroStd < 2.0f * base.gyroStd + 0.05f &&
              fabsf(r.magMean - base.magMean) < 0.05f * base.magMean;
    if (!good[k]) {
      for (int j = k + 1; j < nWaits; j++) good[j] = false;
      break;
    }
  }
  // Among the good waits, take the longest one that still gives >= 95% of the best
  // fresh rate: shorter waits that only re-read the same sample just load the bus.
  float bestFresh = 0;
  for (int k = 0; k < nWaits; k++) {
    if (good[k] && res[k].freshPerS > bestFresh) bestFresh = res[k].freshPerS;
  }
  int pick = 0;
  for (int k = 0; k < nWaits; k++) {
    if (good[k] && res[k].freshPerS >= 0.95f * bestFresh) {
      pick = k;
      break;
    }
  }
  outWait = res[pick].waitUs;
  outFresh = res[pick].freshPerS;
  outGyroStd = res[pick].gyroStd;
}

void imuSpeedTest() {
  if (!requireImu()) return;
  Serial.println(F("\n[11] IMU READ SPEED TEST"));
  Serial.println(F("The module needs a wait between the register request and the read; the DFRobot"));
  Serial.println(F("library uses 10 ms. This tries shorter waits with ONE 24-byte read for accel+gyro+mag"));
  Serial.println(F("and checks the data stays valid and fresh. Put the quad on the table, hands off,"));
  Serial.println(F("for ~50 s (both sensor modes). Press Enter (q = cancel)."));
  oledShow("IMU speed test", "hands off ~50 s", "Enter");
  if (!waitForEnter()) return;
  delay(500);
  fastImu.setRanges(8.0f, 2000.0f);

  // 1) The single burst read must match the library's two separate reads.
  float la[3], lg[3], lm[3], fa[3], fg[3], fm[3];
  fastImu.setWaitUs(10000);
  if (!readImuRaw(la, lg, lm) || !fastImu.read(fa, fg, fm)) {
    fail("IMU read error");
    return;
  }
  Serial.printf("Library read : A %+.3f %+.3f %+.3f  M %+.1f %+.1f %+.1f\n", la[0], la[1], la[2], lm[0], lm[1], lm[2]);
  Serial.printf("Burst read   : A %+.3f %+.3f %+.3f  M %+.1f %+.1f %+.1f\n", fa[0], fa[1], fa[2], fm[0], fm[1], fm[2]);
  bool match = true;
  for (int i = 0; i < 3; i++) {
    if (fabsf(la[i] - fa[i]) > 0.05f || fabsf(lm[i] - fm[i]) > 3.0f) match = false;
  }
  if (!match) {
    fail("Burst read doesn't match library");
    Serial.println(F("The module doesn't support reading accel+gyro+mag in one transaction. Keep the library reads."));
    return;
  }
  Serial.println(F("Burst read matches the library."));

  // 2) Sweep the wait in normal mode, then in high-performance mode.
  uint32_t modeWait[2] = {10000, 10000};
  float modeFresh[2] = {0, 0}, modeGyroStd[2] = {0, 0};
  for (int mode = 0; mode < 2; mode++) {
    const bool hp = (mode == 1);
    Serial.printf("\n=== %s mode ===\n", hp ? "HIGH-PERFORMANCE" : "NORMAL");
    configureImu(hp);
    delay(300);
    sweepWaits(hp, modeWait[mode], modeFresh[mode], modeGyroStd[mode]);
  }
  configureImu(IMU_HIGH_PERFORMANCE);  // back to the configured mode
  fastImu.setWaitUs(10000);

  const int best = (modeFresh[1] > 1.1f * modeFresh[0]) ? 1 : 0;
  Serial.println();
  Serial.printf("Normal mode          : wait %5lu us -> ~%.0f fresh samples/s, gyro noise %.3f dps\n",
                (unsigned long)modeWait[0], modeFresh[0], modeGyroStd[0]);
  Serial.printf("High-performance mode: wait %5lu us -> ~%.0f fresh samples/s, gyro noise %.3f dps\n",
                (unsigned long)modeWait[1], modeFresh[1], modeGyroStd[1]);
  Serial.println(F("'fresh/s' counts samples that differ from the previous one; repeats mean the module"));
  Serial.println(F("returned the same data again, so reads/s above fresh/s adds nothing."));
  Serial.println(F(">> Recommended settings:"));
  Serial.printf("   FC_Common.h     : constexpr bool     IMU_HIGH_PERFORMANCE = %s;\n", best ? "true" : "false");
  Serial.printf("   FC_SensorTest.ino: constexpr uint32_t IMU_READ_WAIT_US  = %lu;\n", (unsigned long)modeWait[best]);
  if (best == 1) Serial.println(F("   After switching mode, redo menu 1 (gyro bias)."));
  char l2[22];
  snprintf(l2, sizeof(l2), "%s %lu us", best ? "HP" : "normal", (unsigned long)modeWait[best]);
  oledShow("Speed test done", l2, "see Serial");
  setRGB(false, true, false);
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
  Serial.println(F(" 9  Gyro scale check (diagnostic)"));
  Serial.println(F("10  Gyro axis mapping (diagnostic)"));
  Serial.println(F("11  IMU read speed test (diagnostic)"));
  Serial.println(F(" Recommended order: 2, 3, 1, 4, 5, then 6 to verify."));
  Serial.println(F("===================================="));
  Serial.print(F("> "));

  char l2[22];
  snprintf(l2, sizeof(l2), "G%c A%c L%c M%c B%c",
           corr.has(CAL_GYRO) ? '+' : '-', corr.has(CAL_ACCEL) ? '+' : '-',
           corr.has(CAL_LEVEL) ? '+' : '-', corr.has(CAL_MAG) ? '+' : '-',
           corr.has(CAL_BATTERY) ? '+' : '-');
  oledShow("Menu on Serial", l2, imuOk ? "IMU OK" : "IMU MISSING");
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
  Serial.printf("IMU config: %s mode %s, accel +/-8 g %s, gyro +/-2000 dps %s\n",
                highPerf ? "high-performance" : "normal", modeOk ? "OK" : "FAILED", accelOk ? "OK" : "FAILED", gyroOk ? "OK" : "FAILED");
  return modeOk && accelOk && gyroOk;
}

bool initImu() {
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  for (int attempt = 0; attempt < 5; attempt++) {
    if (imu.begin()) {
      delay(50);
      configureImu();
      return true;
    }
    delay(200);
  }
  return false;
}

void setup() {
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

  imuOk = initImu();

  const CalLoadResult r = loadCalibration(cal);
  corr.begin(cal);

  Serial.println(F("\nTeensy 4.1 F330 calibration tool"));
  Serial.printf("IMU : %s\n", imuOk ? "OK" : "NOT DETECTED");
  Serial.printf("OLED: %s\n", oledOk ? "OK" : "NOT DETECTED");
  Serial.printf("EEPROM calibration: %s\n", calLoadResultText(r));
  if (r != CalLoadResult::OK && r != CalLoadResult::EMPTY) {
    Serial.println(F("Stored data was rejected; starting from defaults."));
  }
  printMenu();
}

void loop() {
  char buf[16];
  readLine(buf, sizeof(buf));
  setRGB(false, false, false);

  if (strcmp(buf, "10") == 0) {
    gyroAxisMapping();
    printMenu();
    return;
  }
  if (strcmp(buf, "11") == 0) {
    imuSpeedTest();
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
    case '9': gyroScaleCheck(); break;
    case '7': printCalibration(Serial, cal); break;
    case '8': {
      Serial.println(F("Type ERASE to wipe all stored calibration:"));
      char conf[16];
      readLine(conf, sizeof(conf));
      if (strcmp(conf, "ERASE") == 0) {
        eraseCalibration();
        setCalibrationDefaults(cal);
        corr.begin(cal);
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
