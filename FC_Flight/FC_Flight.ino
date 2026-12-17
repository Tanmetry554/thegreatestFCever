// =====================================================================
// FC_Flight.ino  —  Teensy 4.1 / F330 flight controller
//
// Airframe: quad X, props-out (seen from above):
//   M1 front-left  CCW  (pin 1)      M4 front-right CW   (pin 15)
//   M2 rear-left   CW   (pin 8)      M3 rear-right  CCW  (pin 14)
// ESCs: SimonK, PWM 1000-2000 us @ 400 Hz. IMU: LSM6DSO on SPI (~1.7 kHz,
// the control loop runs on every sample). Receiver: FlySky iBUS on pin 21.
// Magnetometer: DFRobot SEN0694 on Wire, used for HEADING mode. The DPS310
// barometer is not used (no altitude hold).
//
// Needs, from FC_Calibration: 2 accel, 3 level, 11 receiver (with an ARM
// switch and a detectable failsafe), 13 ESC calibration. The gyro bias is
// measured at every power-up: keep the quad still until the LED stops
// blinking blue (~2 s, longer if it gets bumped).
//
// FLIGHT MODES, CH5 (3-position switch):
//   low  (~1000 us)  ANGLE    self-level. Sticks set the tilt, max 30 deg.
//                             Centre the sticks and it levels itself.
//   mid  (~1500 us)  HEADING  ANGLE + heading hold: with the yaw stick centred
//                             it keeps the nose where it is and turns back if
//                             anything rotates it. Yaw stick turns it; on
//                             release it locks where the turn stops.
//   high (~2000 us)  ACRO     sticks set rotation rates, no self-level.
// In ANGLE and ACRO yaw is rate-controlled (stick centred = stop rotating,
// slow drift possible). Throttle is direct (no altitude hold).
// Heading = gyro (instant) slowly corrected by the compass (absolute), so it
// works without the magnetometer too, only with slow drift.
//
// ARMING: LiPo connected for 4 s, throttle fully down, CH5 in ANGLE or HEADING, quad
// level and still, then flip the ARM switch ON. The props spin at idle as
// soon as it arms. If anything blocks arming, the reason is printed and
// shown on the OLED; flip the ARM switch OFF and ON again to retry.
//
// DISARMING (motors stop at once):
//   - ARM switch OFF
//   - any key in the Serial Monitor (bench safety)
//   - receiver failsafe: with the throttle down at once, otherwise after
//     1 s of holding level at the last throttle (it then falls: no land mode)
//   - crash: tilted past 80 deg or rolling/pitching faster than 400 deg/s,
//     for 0.5 s in ANGLE or HEADING (never in ACRO)
//   - throttle never raised within 10 s of arming
//   - IMU stops, LiPo disconnected, or the loop stalls (watchdog)
//
// Serial Monitor (115200, Newline): h = help, s = calibration,
// g = redo gyro bias (disarmed). Status prints once a second while
// disarmed and 10 times a second while armed.
//
// THE PID GAINS ARE STARTING VALUES, NOT TUNED FOR YOUR QUAD. Read the
// tuning steps in the README before the first flight, and do the first
// spin-up with the props OFF.
// =====================================================================

#include <Arduino.h>
#include <IntervalTimer.h>
#include <SPI.h>
#include <Wire.h>

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define IMU_COMM_I2C
#include "DFRobot_Multi_DOF_IMU.h"

#include <FC_Common.h>
#include <FC_Madgwick.h>
#include <FC_LSM6DSO.h>
#include <FC_Sen0694Fast.h>
#include <FC_RC.h>
#include <FC_Motors.h>
#include <FC_Control.h>

using namespace fc;

// =====================================================================
// USER SETTINGS
// =====================================================================

// ---- Flight modes (CH5) ----
enum class FlightMode : uint8_t { ANGLE, HEADING, ACRO };
constexpr uint8_t    MODE_CHANNEL = 4;  // CH5 (0-based index)
constexpr FlightMode MODE_FOR_SWITCH[3] = {FlightMode::ANGLE, FlightMode::HEADING, FlightMode::ACRO};
constexpr bool       ARM_ONLY_SELF_LEVEL = true;  // arm only in ANGLE or HEADING, never ACRO

// ---- Stick response ----
constexpr float ANGLE_MAX_DEG      = 30.0f;   // full-stick tilt in ANGLE and HEADING
constexpr float ANGLE_LEVEL_GAIN   = 4.0f;    // deg/s of rotation asked per deg of tilt error
constexpr float ANGLE_MAX_RATE_DPS = 150.0f;  // self-levelling never asks for more than this
constexpr float ACRO_MAX_RATE_DPS  = 200.0f;  // roll/pitch at full stick in ACRO
constexpr float ACRO_EXPO          = 0.3f;    // 0 = linear, 1 = very soft centre
constexpr float YAW_MAX_RATE_DPS   = 150.0f;
constexpr float YAW_EXPO           = 0.2f;

// ---- Heading hold (HEADING mode) ----
constexpr float    HEADING_GAIN          = 3.0f;    // deg/s of yaw asked per deg of heading error
constexpr float    HEADING_MAX_RATE_DPS  = 90.0f;   // correction never yaws faster than this
constexpr float    HEADING_LOCK_RATE_DPS = 10.0f;   // after a yaw input: lock once it turns slower than this
constexpr uint32_t HEADING_LOCK_MAX_MS   = 500;     // ... or after this long anyway

// ---- Magnetometer (heading source) ----
constexpr bool     USE_MAG               = true;    // false: heading from the gyro only (drifts slowly)
constexpr bool     USE_MAG_WHILE_ARMED   = true;    // false: compass sets heading on the ground only
constexpr float    MAG_TAU_GROUND_S      = 0.5f;    // disarmed: follow the compass quickly
constexpr float    MAG_TAU_FLIGHT_S      = 10.0f;   // armed: only remove slow gyro drift
constexpr float    MAG_MAX_CORR_DPS      = 3.0f;    // armed: compass may turn the heading at most this fast
constexpr float    MAG_FIELD_TOL         = 0.15f;   // reject readings whose |m| is >15 % off the calibrated field
constexpr float    MAG_MAX_TILT_DEG      = 35.0f;   // tilt compensation is poor beyond this
constexpr uint32_t MAG_FROZEN_COUNT      = 20;      // identical readings in a row = magnetometer stuck

// ---- Rate PID (output = fraction of the full motor range) ----
//                              kp        ki       kd         I limit  out limit
constexpr PidGains PID_ROLL  = {0.00080f, 0.0060f, 0.000030f, 0.15f,   0.50f};
constexpr PidGains PID_PITCH = {0.00080f, 0.0060f, 0.000030f, 0.15f,   0.50f};
constexpr PidGains PID_YAW   = {0.00300f, 0.0040f, 0.0f,      0.15f,   0.25f};

// ---- Filters and attitude ----
constexpr float    GYRO_LPF_HZ       = 80.0f;   // 2nd order, gyro used by the PIDs
constexpr float    DTERM_LPF_HZ      = 40.0f;   // 2nd order, on the D-term only
constexpr float    ACCEL_LPF_HZ      = 15.0f;   // 1st order, accel used by the attitude filter
constexpr float    AHRS_BETA_STARTUP = 2.0f;    // fast convergence right after the gyro calibration
constexpr uint32_t AHRS_STARTUP_MS   = 2000;
constexpr float    AHRS_BETA_GROUND  = 0.50f;   // disarmed and still: re-level fast (e.g. after a crash)
constexpr float    AHRS_BETA_FLIGHT  = 0.02f;   // armed: trust the gyro (the accel is fooled by acceleration)
constexpr float    ACCEL_TRUST_G     = 0.15f;   // accel corrects attitude only while | |a| - 1 g | < this

// ---- Motors ----
constexpr float MOTOR_IDLE   = 0.08f;  // armed, throttle down: 1080 us. All 4 must spin reliably here.
constexpr float MOTOR_MAX    = 1.00f;
constexpr float THROTTLE_LOW = 0.05f;  // stick below this = "throttle down": idle, no corrections
// Lift-off detection. The I-terms stay at zero until the quad is airborne: on
// the ground it cannot rotate, so any tilt or rate error (a sloped spot, a
// slightly off level calibration) would otherwise integrate the whole time the
// throttle creeps up, and throw the quad sideways the moment it lifts.
constexpr float    AIRBORNE_MIN_THROTTLE  = 0.25f;  // stick
constexpr float    AIRBORNE_LIFT_G        = 1.06f;  // vertical specific force: thrust > weight, climbing
constexpr uint32_t AIRBORNE_LIFT_MS       = 60;
constexpr float    AIRBORNE_SURE_THROTTLE = 0.70f;  // stick: certainly flying (or trying hard to)

// ---- Safety ----
constexpr float    ARM_MAX_TILT_DEG  = 25.0f;
constexpr float    ARM_MAX_GYRO_DPS  = 15.0f;
constexpr float    ARM_MAX_ATT_ERR_DEG = 3.0f;   // attitude estimate vs accelerometer tilt
constexpr uint32_t IMU_LOST_ARM_MS   = 60;       // disarmed: longer than one OLED refresh (~25 ms)
constexpr float    ARM_MIN_BATTERY_V = 10.5f;    // 3.5 V/cell, resting
constexpr uint32_t ESC_ARM_TIME_MS   = 4000;     // LiPo in this long before arming (SimonK tune + arm beep)
constexpr uint32_t FAILSAFE_HOLD_MS  = 1000;     // level at the last throttle this long, then motors off
constexpr float    CRASH_ANGLE_DEG   = 80.0f;
constexpr float    CRASH_RATE_DPS    = 400.0f;   // roll/pitch rate ANGLE never asks for (max 150)
constexpr uint32_t CRASH_TIME_MS     = 500;      // ANGLE / HEADING
constexpr uint32_t AUTO_DISARM_MS    = 10000;    // armed but throttle never raised
constexpr uint32_t IMU_LOST_MS       = 20;
constexpr float    MIN_IMU_RATE_HZ   = 1000.0f;
constexpr float    BATT_WARN_V       = 10.2f;    // 3.4 V/cell under load: LED warning
constexpr float    BATT_CRITICAL_V   = 9.9f;     // 3.3 V/cell under load: land now

// ---- Gyro bias at power-up ----
constexpr uint32_t GYRO_CAL_SAMPLES   = 3400;    // ~2 s at 1.7 kHz
constexpr float    GYRO_CAL_STD_DPS   = 0.5f;
constexpr float    GYRO_CAL_ACC_STD_G = 0.02f;

// ---- Scheduling ----
constexpr uint32_t ESC_WATCHDOG_US     = 10000;
constexpr uint32_t BATTERY_PERIOD_MS   = 100;
constexpr uint32_t LED_PERIOD_MS       = 50;
constexpr uint32_t OLED_PERIOD_MS      = 300;   // disarmed only: one refresh blocks ~25 ms
constexpr uint32_t STATUS_PERIOD_MS    = 1000;  // disarmed
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;   // armed
constexpr float    NOMINAL_IMU_HZ      = 1666.0f;

// =====================================================================
// HARDWARE
// =====================================================================
Lsm6dso lsm;
IbusReceiver rc;
DFRobot_Multi_DOF_IMU_I2C magModule(DFRobot_Multi_DOF_IMU::eSensorModel9DOF, &Wire, IMU_I2C_ADDRESS);
Sen0694Fast fastMag(Wire, IMU_I2C_ADDRESS);  // SEN0694: magnetometer only
PwmMotors escs;
IntervalTimer escWatchdogTimer;
Adafruit_SSD1306 display(128, 64, &Wire2, -1, 400000UL, 400000UL);

// =====================================================================
// STATE
// =====================================================================
CalibrationData  calData;
CalLoadResult    calLoad = CalLoadResult::EMPTY;
SensorCorrection corr;
RcCalibration    rcCal;
CalLoadResult    rcLoad = CalLoadResult::EMPTY;
bool             rcCalOk = false;
RcCommands       rcCmd;

Madgwick           ahrs;
HeadingEstimator   headingEst;
RatePid            pid[3];       // roll, pitch, yaw
BiquadLpf          gyroLpf[3];
Pt1Lpf             accLpf[3];
Pt1Lpf             gyroNormLpf;
GyroBiasCalibrator gyroCal;

bool oledOk = false;

struct ImuState {
  bool ok = false;
  bool gyroCalDone = false;
  bool movedReported = false;
  uint32_t calStartUs = 0, calStartCount = 0;
  float sampleHz = NOMINAL_IMU_HZ;
  float gyro[3] = {0, 0, 0};   // calibrated, deg/s
  float gyroF[3] = {0, 0, 0};  // + low-pass (what the PIDs see)
  float acc[3] = {0, 0, 1};    // calibrated + low-pass, g
  float gyroNorm = 0;          // low-passed |gyro|, deg/s
  float roll = 0, pitch = 0;
  bool accUsed = false;
  float heading = 0;           // deg, CCW positive, 0 = magnetic north (gyro + compass)
  float tempC = 0;
  uint32_t lastSampleUs = 0, lastSampleMs = 0;
  uint32_t ahrsStartMs = 0;
  uint32_t samplesWindow = 0, missedAtWindow = 0;
  float rateHz = 0;
  uint32_t missedPerSec = 0;
} imu;

struct FlightState {
  bool armed = false;
  FlightMode mode = FlightMode::ANGLE;        // selected by CH5
  FlightMode activeMode = FlightMode::ANGLE;  // what is flying (ANGLE during failsafe)
  bool armSwitchSeenOff = false;              // arming needs an OFF -> ON flip
  uint32_t armedAtMs = 0;
  bool throttleLeftLow = false;
  bool failsafe = false;
  uint32_t failsafeStartMs = 0;
  float lastGoodThrottle = 0;
  bool tilted = false;
  uint32_t tiltedSinceMs = 0;
  bool mixSaturated = false;
  bool airborne = false;                      // I-terms integrate only once lifted off
  bool headingLocked = false;                 // HEADING mode: holding headingTarget
  float headingTarget = 0;
  uint32_t yawStickMs = 0;                    // last time the yaw stick was off centre
  bool lifting = false;
  uint32_t liftSinceMs = 0;
  float stick[4] = {0, 0, 0, 0};              // roll, pitch, yaw, throttle actually used
  float rateSp[3] = {0, 0, 0};
  float pidOut[3] = {0, 0, 0};
  float motor[4] = {0, 0, 0, 0};
  char event[40] = "";
  uint32_t eventMs = 0;
} fl;

struct MagState {
  bool available = false;      // SEN0694 answered at boot
  bool calibrated = false;     // FC_Calibration menu 4 done
  float raw[3] = {0, 0, 0};    // uT, SEN0694 axes
  float heading = 0;           // tilt-compensated compass heading, deg
  bool used = false;           // last reading passed the checks and corrected the heading
  const char* rejectWhy = "";
  uint32_t lastMs = 0, lastUsedMs = 0, sameCount = 0, errors = 0;
  uint32_t samplesWindow = 0;
  float rateHz = 0;
} mag;

struct BatteryState {
  float volts = 0;
  float voltsSlow = 0;       // ~1 s average, for the warnings
  bool present = false;
  uint32_t presentSinceMs = 0;
} batt;

// Used before their definitions (the Arduino IDE would generate these too).
void flightControl(float dt);
void disarm(const char* reason);

uint32_t lastBatteryMs = 0, lastLedMs = 0, lastOledMs = 0, lastStatusMs = 0, lastTelemetryMs = 0;
uint32_t windowStartMs = 0;
uint32_t lastLoopUs = 0, loopUsMaxWindow = 0, loopUsMax = 0, ctrlUsMaxWindow = 0, ctrlUsMax = 0;

// =====================================================================
// SMALL HELPERS
// =====================================================================
bool serialCanWrite(int bytes) { return Serial && Serial.availableForWrite() >= bytes; }

// Heading as a compass bearing (0-360, clockwise, like a phone) for display.
float bearing(float headingCcwDeg) {
  float b = -headingCcwDeg;
  while (b < 0.0f) b += 360.0f;
  while (b >= 360.0f) b -= 360.0f;
  return b;
}

const char* modeName(FlightMode m) {
  switch (m) {
    case FlightMode::ANGLE:   return "ANGLE";
    case FlightMode::HEADING: return "HEADING";
    case FlightMode::ACRO:    return "ACRO";
  }
  return "?";
}

void setEvent(const char* text) {
  strncpy(fl.event, text, sizeof(fl.event) - 1);
  fl.event[sizeof(fl.event) - 1] = '\0';
  fl.eventMs = millis();
}

// IntervalTimer ISR: forces the stop pulse if the loop stops running.
void escWatchdogIsr() { escs.watchdogIsr(); }

void outputMotors() {
  int16_t cmd[4];
  for (int i = 0; i < 4; i++) cmd[i] = fl.armed ? (int16_t)lroundf(fl.motor[i] * MOTOR_CMD_MAX) : 0;
  escs.setCommands(cmd);  // no-op while there is no LiPo (no ESC signal)
}

void resetControl() {
  for (int i = 0; i < 3; i++) {
    pid[i].reset();
    fl.rateSp[i] = 0;
    fl.pidOut[i] = 0;
  }
  fl.mixSaturated = false;
}

// =====================================================================
// SENSORS
// =====================================================================
void initFilters(float sampleHz) {
  const PidGains gains[3] = {PID_ROLL, PID_PITCH, PID_YAW};
  for (int i = 0; i < 3; i++) {
    gyroLpf[i].init(GYRO_LPF_HZ, sampleHz);
    gyroLpf[i].reset(0.0f);
    accLpf[i].init(ACCEL_LPF_HZ, sampleHz);
    accLpf[i].reset(i == 2 ? 1.0f : 0.0f);
    pid[i].setGains(gains[i]);
    pid[i].initDterm(DTERM_LPF_HZ, sampleHz);
    pid[i].reset();
  }
  gyroNormLpf.init(3.0f, sampleHz);
  gyroNormLpf.reset(0.0f);
}

void resetAhrs() {
  ahrs.reset();
  headingEst.reset();
  ahrs.setBeta(AHRS_BETA_STARTUP);
  imu.ahrsStartMs = millis();
}

void startGyroCal() {
  imu.gyroCalDone = false;
  imu.movedReported = false;
  imu.calStartCount = lsm.samples() + lsm.missed();
  imu.calStartUs = micros();
  gyroCal.start(GYRO_CAL_SAMPLES, GYRO_CAL_STD_DPS, GYRO_CAL_ACC_STD_G);
  setEvent("Gyro cal: keep still");
}

// Raw (uncorrected) sample while the gyro bias is being measured.
void runGyroCal(const float a[3], const float g[3], uint32_t tUs) {
  switch (gyroCal.add(g, a)) {
    case GyroBiasCalibrator::COLLECTING:
      return;
    case GyroBiasCalibrator::MOVED:
      if (!imu.movedReported) {
        Serial.println(F("Gyro calibration: the quad moved. Keep it still; retrying..."));
        imu.movedReported = true;
      }
      imu.calStartCount = lsm.samples() + lsm.missed();
      imu.calStartUs = tUs;
      return;
    case GyroBiasCalibrator::DONE: {
      // Exact sample rate from the data-ready count (includes samples the loop missed).
      const uint32_t count = lsm.samples() + lsm.missed() - imu.calStartCount;
      const float hz = (tUs != imu.calStartUs) ? count * 1e6f / (float)(tUs - imu.calStartUs) : 0.0f;
      imu.sampleHz = (hz > 500.0f && hz < 3000.0f) ? hz : NOMINAL_IMU_HZ;
      initFilters(imu.sampleHz);
      corr.setGyroBias(gyroCal.bias());
      imu.gyroCalDone = true;
      resetAhrs();
      const float* b = gyroCal.bias();
      Serial.printf("Gyro bias %+.3f %+.3f %+.3f dps, IMU %.0f Hz. Attitude settling (%lu ms)...\n", b[0], b[1], b[2],
                    imu.sampleHz, (unsigned long)AHRS_STARTUP_MS);
      setEvent("Gyro OK");
      return;
    }
  }
}

// ---- Magnetometer (SEN0694 on Wire) ----
// The module needs its config writes spaced out; retry each.
void configureMagModule() {
  for (int i = 0; i < 3 && !magModule.setSensorMode(IMU_HIGH_PERFORMANCE ? DFRobot_Multi_DOF_IMU::eHighPerformanceMode
                                                                      : DFRobot_Multi_DOF_IMU::eNormalMode); i++) delay(100);
  delay(100);
  for (int i = 0; i < 3 && !magModule.setAccelRange(DFRobot_Multi_DOF_IMU::eAccelRange8G); i++) delay(50);
  for (int i = 0; i < 3 && !magModule.setGyroRange(DFRobot_Multi_DOF_IMU::eGyroRange2000DPS); i++) delay(50);
}

bool initMag() {
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  bool ok = false;
  for (int attempt = 0; attempt < 5 && !ok; attempt++) {
    ok = magModule.begin();
    if (!ok) delay(200);
  }
  if (!ok) return false;
  delay(50);
  configureMagModule();
  fastMag.setRanges(8.0f, 2000.0f);
  fastMag.setWaitUs(MAG_READ_WAIT_US);
  fastMag.setMagOnly(true);  // only a request at the mag registers refreshes the mag
  Wire.setClock(1000000);    // shorter I2C reads = less time out of the control loop
  delay(20);
  float a[3], g[3], m[3];
  bool fastOk = true;
  for (int i = 0; i < 10 && fastOk; i++) fastOk = fastMag.read(a, g, m);
  if (!fastOk) Wire.setClock(400000);
  return true;
}

// A new compass reading: check it, then let it correct the heading.
void onMagSample(const float m[3], uint32_t nowMs) {
  const bool same = (m[0] == mag.raw[0] && m[1] == mag.raw[1] && m[2] == mag.raw[2]);
  mag.sameCount = same ? mag.sameCount + 1 : 0;
  memcpy(mag.raw, m, sizeof(mag.raw));
  const float dt = mag.lastMs ? (nowMs - mag.lastMs) * 1e-3f : 0.0f;
  mag.lastMs = nowMs;
  mag.samplesWindow++;

  float v[3] = {m[0], m[1], m[2]};
  corr.mag(v);  // calibrated, in FC axes
  mag.heading = tiltCompensatedHeading(v, imu.roll, imu.pitch);

  mag.used = false;
  if (!USE_MAG) { mag.rejectWhy = "off (USE_MAG)"; return; }
  if (!mag.calibrated) { mag.rejectWhy = "not calibrated"; return; }
  if (!imu.gyroCalDone) { mag.rejectWhy = "gyro cal"; return; }
  if (fl.armed && !USE_MAG_WHILE_ARMED) { mag.rejectWhy = "off while armed"; return; }
  if (mag.sameCount >= MAG_FROZEN_COUNT) { mag.rejectWhy = "frozen"; return; }
  const float field = corr.data().magFieldStrength;
  const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (field <= 0.0f || fabsf(n - field) > MAG_FIELD_TOL * field) { mag.rejectWhy = "field disturbed"; return; }
  if (fabsf(imu.roll) > MAG_MAX_TILT_DEG || fabsf(imu.pitch) > MAG_MAX_TILT_DEG) { mag.rejectWhy = "too tilted"; return; }
  if (dt <= 0.0f || dt > 0.5f) return;  // first reading, or after a gap: just record the time
  const bool armed = fl.armed;
  headingEst.addMag(mag.heading, ahrs.yawDeg(), dt, armed ? MAG_TAU_FLIGHT_S : MAG_TAU_GROUND_S,
                    armed ? MAG_MAX_CORR_DPS : 1000.0f, !armed);
  mag.used = true;
  mag.rejectWhy = "";
  mag.lastUsedMs = nowMs;
}

// Non-blocking: starts a read, collects it MAG_READ_WAIT_US later (~95 Hz).
// Each step is one short I2C transaction (~0.1-0.3 ms).
void serviceMag() {
  if (!mag.available) return;
  if (!fastMag.pending()) {
    if (!fastMag.start()) mag.errors++;
    return;
  }
  if (!fastMag.ready()) return;
  float a[3], g[3], m[3];
  if (fastMag.finish(a, g, m)) onMagSample(m, millis());
  else mag.errors++;
  fastMag.start();
}

// Called on every LSM6DSO sample (~1.7 kHz).
void onImuSample(float a[3], float g[3], uint32_t tUs) {
  const uint32_t c0 = micros();
  imu.samplesWindow++;
  const float dtRaw = (tUs - imu.lastSampleUs) * 1e-6f;
  imu.lastSampleUs = tUs;
  imu.lastSampleMs = millis();

  if (!imu.gyroCalDone) {
    runGyroCal(a, g, tUs);
    return;
  }

  corr.accel(a);
  corr.gyro(g);
  for (int i = 0; i < 3; i++) {
    imu.gyro[i] = g[i];
    imu.gyroF[i] = gyroLpf[i].apply(g[i]);
    imu.acc[i] = accLpf[i].apply(a[i]);
  }
  imu.gyroNorm = gyroNormLpf.apply(sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]));

  // Attitude. The gyro is integrated unfiltered (no lag); the low-passed
  // accel only corrects it while it reads close to 1 g, i.e. while it mostly
  // measures gravity and not manoeuvres or bumps.
  const float nominalDt = 1.0f / imu.sampleHz;
  const float ahrsDt = (dtRaw > 0.0f && dtRaw < 0.05f) ? dtRaw : nominalDt;
  if (millis() - imu.ahrsStartMs >= AHRS_STARTUP_MS) {
    // Disarmed and still, the accelerometer measures pure gravity: let it pull
    // the estimate in fast. Disarmed but moving (carried), or armed: trust the gyro.
    const bool still = imu.gyroNorm < 5.0f;
    ahrs.setBeta((!fl.armed && still) ? AHRS_BETA_GROUND : AHRS_BETA_FLIGHT);
  }
  const float an = sqrtf(imu.acc[0] * imu.acc[0] + imu.acc[1] * imu.acc[1] + imu.acc[2] * imu.acc[2]);
  imu.accUsed = fabsf(an - 1.0f) < ACCEL_TRUST_G;
  if (imu.accUsed) ahrs.updateIMU(g[0], g[1], g[2], imu.acc[0], imu.acc[1], imu.acc[2], ahrsDt);
  else ahrs.updateIMU(g[0], g[1], g[2], 0.0f, 0.0f, 0.0f, ahrsDt);
  imu.roll = ahrs.rollDeg();
  imu.pitch = ahrs.pitchDeg();
  imu.heading = headingEst.update(ahrs.yawDeg());

  flightControl(clampf(dtRaw, 0.5f * nominalDt, 2.0f * nominalDt));

  const uint32_t c = micros() - c0;
  if (c > ctrlUsMaxWindow) ctrlUsMaxWindow = c;
}

// =====================================================================
// RECEIVER
// =====================================================================
// CH5 must not also be the ARM switch or a stick.
const char* modeChannelProblem() {
  if (!rcCalOk) return nullptr;
  if (rcCal.armChannel == MODE_CHANNEL) return "ARM switch is on CH5 (mode)";
  for (int f = 0; f < RC_FUNCTIONS; f++) {
    if (rcCal.map[f] == MODE_CHANNEL) return "CH5 (mode) is a stick channel";
  }
  return nullptr;
}

void updateModeSwitch() {
  if (!rcCalOk || rcCmd.failsafe || modeChannelProblem()) return;  // keep the last mode
  const uint8_t pos = rcSwitchPosition(rc.channel(MODE_CHANNEL), rcCal.minUs[MODE_CHANNEL], rcCal.maxUs[MODE_CHANNEL]);
  const FlightMode m = MODE_FOR_SWITCH[pos];
  if (m != fl.mode) {
    fl.mode = m;
    if (serialCanWrite(40)) Serial.printf("Mode: %s\n", modeName(m));
  }
}

// =====================================================================
// FLIGHT CONTROL (every IMU sample)
// =====================================================================
// Yaw rate setpoint (deg/s, + = nose LEFT). In HEADING mode a centred yaw
// stick holds a heading; elsewhere the stick sets the rate.
float yawSetpoint(FlightMode mode, float yawStick, float throttleStick, uint32_t now) {
  const float stickRate = -stickToRate(yawStick, YAW_MAX_RATE_DPS, YAW_EXPO);  // stick right = nose right
  if (mode != FlightMode::HEADING || throttleStick < THROTTLE_LOW) {
    fl.headingLocked = false;  // re-lock on the current heading when HEADING resumes
    return stickRate;
  }
  if (yawStick != 0.0f) {  // the stick has a deadband: exactly 0 = centred
    fl.headingLocked = false;
    fl.yawStickMs = now;
    return stickRate;
  }
  if (!fl.headingLocked) {
    // Let the turn stop first, then hold the heading where it stopped
    // (locking at the moment of release would pull the nose back).
    if (fabsf(imu.gyroF[2]) < HEADING_LOCK_RATE_DPS || now - fl.yawStickMs >= HEADING_LOCK_MAX_MS) {
      fl.headingTarget = imu.heading;
      fl.headingLocked = true;
    } else {
      return 0.0f;
    }
  }
  return clampf(HEADING_GAIN * wrap180(fl.headingTarget - imu.heading), -HEADING_MAX_RATE_DPS, HEADING_MAX_RATE_DPS);
}

// Lift-off: the accelerometer reads 1 g while the ground holds the quad, and
// more once thrust exceeds the weight and it starts to climb.
void updateAirborne(float throttleStick, uint32_t now) {
  if (throttleStick >= AIRBORNE_SURE_THROTTLE) {
    fl.airborne = true;
  } else if (throttleStick >= AIRBORNE_MIN_THROTTLE) {
    float up[3];
    ahrs.upVector(up);
    const float vertG = imu.acc[0] * up[0] + imu.acc[1] * up[1] + imu.acc[2] * up[2];
    if (vertG >= AIRBORNE_LIFT_G) {
      if (!fl.lifting) {
        fl.lifting = true;
        fl.liftSinceMs = now;
      } else if (now - fl.liftSinceMs >= AIRBORNE_LIFT_MS) {
        fl.airborne = true;
      }
    } else {
      fl.lifting = false;
    }
  } else {
    fl.lifting = false;
  }
  if (fl.airborne && serialCanWrite(40)) Serial.println(F("Airborne: I-terms active."));
}
void flightControl(float dt) {
  if (!fl.armed) {
    outputMotors();
    return;
  }
  const uint32_t now = millis();

  // ---- Receiver failsafe ----
  if (rcCmd.failsafe) {
    if (!fl.failsafe) {
      fl.failsafe = true;
      fl.failsafeStartMs = now;
      if (fl.lastGoodThrottle < THROTTLE_LOW) {
        disarm("Failsafe (throttle was down)");
        return;
      }
      setEvent("FAILSAFE: levelling");
      if (serialCanWrite(80)) Serial.println(F("\n*** FAILSAFE: RC lost. Holding level, motors off in 1 s ***"));
    } else if (now - fl.failsafeStartMs >= FAILSAFE_HOLD_MS) {
      disarm("Failsafe: RC lost");
      return;
    }
  } else if (fl.failsafe) {
    fl.failsafe = false;
    setEvent("RC back");
    if (serialCanWrite(40)) Serial.println(F("RC signal back."));
  }

  float rS, pS, yS, tS;
  FlightMode mode;
  if (fl.failsafe) {
    rS = pS = yS = 0.0f;
    tS = fl.lastGoodThrottle;
    mode = FlightMode::ANGLE;
  } else {
    rS = rcCmd.roll;
    pS = rcCmd.pitch;
    yS = rcCmd.yaw;
    tS = rcCmd.throttle;
    fl.lastGoodThrottle = tS;
    mode = fl.mode;
  }
  fl.activeMode = mode;
  fl.stick[0] = rS;
  fl.stick[1] = pS;
  fl.stick[2] = yS;
  fl.stick[3] = tS;

  // ---- Crash / flipped ----
  // Only while it should be self-levelling: ANGLE and HEADING never tilt past
  // 30 deg. ACRO may legitimately be upside down (flips).
  const bool shouldBeLevel = mode != FlightMode::ACRO;
  const uint32_t crashMs = CRASH_TIME_MS;
  // Tilted past 80 deg, or tumbling (a continuous spin never stays past 80 deg
  // for long, but it never stops rotating fast either).
  const bool overTilted = fabsf(imu.roll) > CRASH_ANGLE_DEG || fabsf(imu.pitch) > CRASH_ANGLE_DEG;
  const bool tumbling = fmaxf(fabsf(imu.gyroF[0]), fabsf(imu.gyroF[1])) > CRASH_RATE_DPS;
  if (shouldBeLevel && (overTilted || tumbling)) {
    if (!fl.tilted) {
      fl.tilted = true;
      fl.tiltedSinceMs = now;
    } else if (now - fl.tiltedSinceMs >= crashMs) {
      disarm(overTilted ? "Crash: tilted past 80 deg" : "Crash: tumbling");
      return;
    }
  } else {
    fl.tilted = false;
  }

  // ---- Armed but never took off ----
  if (tS >= THROTTLE_LOW) {
    fl.throttleLeftLow = true;
  } else if (!fl.throttleLeftLow && now - fl.armedAtMs >= AUTO_DISARM_MS) {
    disarm("Auto-disarm: throttle not raised");
    return;
  }

  // ---- Setpoints (deg/s, FC axes: +roll right, +nose down, +nose LEFT) ----
  const float yawRate = yawSetpoint(mode, yS, tS, now);
  const float acroRoll = stickToRate(rS, ACRO_MAX_RATE_DPS, ACRO_EXPO);
  const float acroPitch = stickToRate(pS, ACRO_MAX_RATE_DPS, ACRO_EXPO);
  float rollRate, pitchRate;
  if (mode == FlightMode::ACRO) {
    rollRate = acroRoll;
    pitchRate = acroPitch;
  } else {
    // Stick right = tilt right (+roll), stick forward = nose down (+pitch).
    const float levelRoll =
        clampf(ANGLE_LEVEL_GAIN * (rS * ANGLE_MAX_DEG - imu.roll), -ANGLE_MAX_RATE_DPS, ANGLE_MAX_RATE_DPS);
    const float levelPitch =
        clampf(ANGLE_LEVEL_GAIN * (pS * ANGLE_MAX_DEG - imu.pitch), -ANGLE_MAX_RATE_DPS, ANGLE_MAX_RATE_DPS);
    rollRate = levelRoll;  // ANGLE and HEADING
    pitchRate = levelPitch;
  }
  fl.rateSp[0] = rollRate;
  fl.rateSp[1] = pitchRate;
  fl.rateSp[2] = yawRate;

  // ---- PID + mixer ----
  if (tS < THROTTLE_LOW) {
    // Throttle down (on the ground, or cut in the air): idle, no corrections,
    // nothing integrates. Keeps a landed quad from fighting the ground.
    resetControl();
    fl.airborne = false;  // landed or throttle cut: next take-off starts clean
    fl.lifting = false;
    for (int i = 0; i < 4; i++) fl.motor[i] = MOTOR_IDLE;
  } else {
    if (!fl.airborne) updateAirborne(tS, now);
    for (int i = 0; i < 3; i++)
      fl.pidOut[i] = pid[i].update(fl.rateSp[i], imu.gyroF[i], dt, fl.mixSaturated, fl.airborne);
    const float collective = MOTOR_IDLE + (tS - THROTTLE_LOW) / (1.0f - THROTTLE_LOW) * (MOTOR_MAX - MOTOR_IDLE);
    const MixerOutput m = mixQuadX(collective, fl.pidOut[0], fl.pidOut[1], fl.pidOut[2], MOTOR_IDLE, MOTOR_MAX);
    for (int i = 0; i < 4; i++) fl.motor[i] = m.motor[i];
    fl.mixSaturated = m.saturated;
  }
  outputMotors();
}

// =====================================================================
// ARMING
// =====================================================================
// How far the attitude estimate is from the tilt the accelerometer alone
// shows. On the ground (still, motors off) the accelerometer is the truth;
// after a tumble the estimate can be far off for a few seconds, and arming
// then would make ANGLE mode hold the wrong "level".
float attitudeErrorDeg() {
  const float ax = imu.acc[0], ay = imu.acc[1], az = imu.acc[2];
  const float accRoll = atan2f(ay, az) * 57.29578f;                           // +: left side up
  const float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;  // +: nose down
  return fmaxf(fabsf(accRoll - imu.roll), fabsf(accPitch - imu.pitch));
}

// Why arming would be refused right now (nullptr = OK). Does not look at the
// ARM switch itself.
const char* armBlocker(uint32_t now) {
  if (!imu.ok) return "IMU not detected";
  if (!imu.gyroCalDone) return "Gyro cal: keep still";
  if (now - imu.ahrsStartMs < AHRS_STARTUP_MS) return "Attitude settling";
  if (millis() - imu.lastSampleMs > IMU_LOST_ARM_MS) return "IMU not sampling";
  if (imu.rateHz < MIN_IMU_RATE_HZ) return "IMU rate too low";
  if (!corr.has(CAL_ACCEL)) return "Accel not calibrated";
  if (!corr.has(CAL_LEVEL)) return "Level not calibrated";
  if (!corr.has(CAL_ESC)) return "ESCs not calibrated";
  if (!rcCalOk) return "RC not calibrated";
  if (rcCal.armChannel >= RC_CHANNELS) return "RC: no ARM switch set";
  if (!rcFailsafeDetectable(rcCal)) return "RC failsafe unsafe";
  if (const char* p = modeChannelProblem()) return p;
  if (!rcCmd.signal) return "RC: no signal";
  if (rcCmd.failsafe) return "RC: failsafe";
  if (!batt.present) return "No LiPo";
  if (batt.volts < ARM_MIN_BATTERY_V) return "Battery low";
  if (now - batt.presentSinceMs < ESC_ARM_TIME_MS) return "ESCs starting";
  if (rcCmd.throttle >= THROTTLE_LOW) return "Throttle not down";
  if (ARM_ONLY_SELF_LEVEL && fl.mode == FlightMode::ACRO) return "CH5 in ACRO";
  if (fabsf(imu.roll) > ARM_MAX_TILT_DEG || fabsf(imu.pitch) > ARM_MAX_TILT_DEG) return "Not level";
  if (imu.gyroNorm > ARM_MAX_GYRO_DPS) return "Quad is moving";
  if (attitudeErrorDeg() > ARM_MAX_ATT_ERR_DEG) return "Attitude not settled";
  return nullptr;
}

void arm(uint32_t now) {
  resetControl();
  fl.airborne = false;
  fl.lifting = false;
  fl.headingLocked = false;
  fl.armed = true;
  fl.armedAtMs = now;
  fl.throttleLeftLow = false;
  fl.failsafe = false;
  fl.tilted = false;
  fl.lastGoodThrottle = rcCmd.throttle;
  for (int i = 0; i < 4; i++) fl.motor[i] = MOTOR_IDLE;
  outputMotors();
  setEvent("ARMED");
  Serial.printf("\n*** ARMED (%s) - props spinning ***\n", modeName(fl.mode));
}

void disarm(const char* reason) {
  const bool wasArmed = fl.armed;
  fl.armed = false;
  fl.failsafe = false;
  fl.armSwitchSeenOff = false;  // re-arming needs the switch OFF first
  for (int i = 0; i < 4; i++) fl.motor[i] = 0.0f;
  resetControl();
  escs.stop();  // stop pulse at once (no-op without a LiPo)
  setEvent(reason);
  if (wasArmed) Serial.printf("\n*** DISARMED: %s ***\n", reason);
}

void updateArming(uint32_t now) {
  const bool sw = rcCmd.armSwitch;  // always false during failsafe
  if (fl.armed) {
    if (!rcCmd.failsafe && !sw) disarm("ARM switch OFF");
    return;
  }
  if (rcCmd.failsafe) {  // no trustworthy switch position: demand a fresh OFF
    fl.armSwitchSeenOff = false;
    return;
  }
  if (!sw) {
    fl.armSwitchSeenOff = true;
    return;
  }
  if (!fl.armSwitchSeenOff) return;  // ON since before: needs OFF -> ON
  fl.armSwitchSeenOff = false;       // one attempt per flip
  const char* why = armBlocker(now);
  if (why) {
    char msg[40];
    snprintf(msg, sizeof(msg), "No arm: %s", why);
    setEvent(msg);
    Serial.printf("Arming refused: %s. Flip ARM OFF, fix it, flip ON.\n", why);
    return;
  }
  arm(now);
}

// =====================================================================
// BATTERY
// =====================================================================
void updateBattery(uint32_t now) {
  const float v = corr.battery(readBatteryUncalibrated());
  if (fabsf(v - batt.volts) > 2.0f) {
    batt.volts = v;  // plug / unplug: jump straight there
    batt.voltsSlow = v;
  } else {
    batt.volts += 0.3f * (v - batt.volts);
    batt.voltsSlow += 0.1f * (v - batt.voltsSlow);
  }

  const bool present = batt.volts >= BATT_PRESENT_V;
  if (present && !batt.present) {
    batt.presentSinceMs = now;
    if (!escs.running()) escs.begin();  // LiPo in: stop pulse, the ESCs arm
  }
  if (!present && batt.present) {
    if (fl.armed) disarm("LiPo disconnected");
    escs.noSignal();  // USB back-feed must not drive the ESCs
  }
  batt.present = present;
}

// =====================================================================
// SERIAL
// =====================================================================
void printHelp() {
  Serial.println(F("Commands (disarmed): h = help, s = stored calibration, g = redo gyro bias (keep still)."));
  Serial.println(F("While ARMED, ANY key disarms."));
}

void handleSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (fl.armed) {
      disarm("Serial key");
      while (Serial.available()) Serial.read();
      return;
    }
    switch (c) {
      case 'h': case 'H': case '?':
        printHelp();
        break;
      case 's': case 'S':
        printCalibration(Serial, calData);
        printRcCalibration(Serial, rcCal, rcCalOk);
        break;
      case 'g': case 'G':
        if (imu.ok) {
          Serial.println(F("Re-measuring gyro bias: keep the quad still."));
          startGyroCal();
        }
        break;
      default:
        break;
    }
  }
}

void printStatus(uint32_t now) {
  if (!serialCanWrite(700)) return;
  const char* why = armBlocker(now);
  Serial.println(F("--------------------------"));
  Serial.printf("DISARMED  mode %s | %s", modeName(fl.mode), why ? "can't arm: " : "READY: flip ARM switch ON");
  if (why) Serial.print(why);
  if (rcCmd.armSwitch && why == nullptr && !fl.armSwitchSeenOff) Serial.print(F(" (flip it OFF first)"));
  Serial.println();
  if (fl.event[0]) Serial.printf("Last event: %s (%lu s ago)\n", fl.event, (unsigned long)((now - fl.eventMs) / 1000));
  if (imu.ok) {
    Serial.printf("Attitude R %+.1f P %+.1f | gyro %+.2f %+.2f %+.2f dps | acc %+.3f %+.3f %+.3f g%s\n", imu.roll,
                  imu.pitch, imu.gyroF[0], imu.gyroF[1], imu.gyroF[2], imu.acc[0], imu.acc[1], imu.acc[2],
                  imu.accUsed ? "" : " (accel not trusted)");
    Serial.printf("IMU %.0f Hz (missed %lu/s), %.1f C | control max %lu us, loop max %lu us\n", imu.rateHz,
                  (unsigned long)imu.missedPerSec, imu.tempC, (unsigned long)ctrlUsMax, (unsigned long)loopUsMax);
  } else {
    Serial.println(F("IMU: NOT DETECTED"));
  }
  if (!mag.available) {
    Serial.printf("Heading %.0f deg (gyro only: magnetometer NOT detected, slow drift)\n", bearing(imu.heading));
  } else {
    Serial.printf("Heading %.0f deg, compass %.0f deg (%.0f Hz) %s%s%s\n", bearing(imu.heading), bearing(mag.heading),
                  mag.rateHz, mag.used ? "used" : "NOT used: ", mag.used ? "" : mag.rejectWhy,
                  mag.calibrated ? "" : " (run FC_Calibration 4)");
  }
  if (rcCmd.signal) {
    Serial.printf("RC %s | R %+.2f P %+.2f Y %+.2f T %3.0f%% | ARM %s | CH5 %u us\n",
                  rcCmd.failsafe ? "FAILSAFE" : "OK", rcCmd.roll, rcCmd.pitch, rcCmd.yaw, rcCmd.throttle * 100.0f,
                  rcCmd.armSwitch ? "ON" : "off", rc.channel(MODE_CHANNEL));
  } else {
    Serial.println(F("RC: no signal"));
  }
  if (batt.present) Serial.printf("Battery %.2f V (%.2f V/cell)\n", batt.volts, batt.volts / BATT_CELLS);
  else Serial.println(F("Battery: not connected (ESC signal off)"));
}

void printTelemetry() {
  if (!serialCanWrite(230)) return;
  char hold[16] = "";
  if (fl.activeMode == FlightMode::HEADING && fl.headingLocked) snprintf(hold, sizeof(hold), ">%.0f", bearing(fl.headingTarget));
  Serial.printf("%s%s%s T%3.0f%% | R %+5.1f/%+5.1f P %+5.1f/%+5.1f Y %+6.1f/%+6.1f dps | Hdg %3.0f%s%s | M %4u %4u %4u %4u%s | %.2fV\n",
                modeName(fl.activeMode), fl.failsafe ? "(FS)" : "", fl.airborne ? "" : " GND", fl.stick[3] * 100.0f, imu.roll, fl.rateSp[0],
                imu.pitch, fl.rateSp[1], imu.gyroF[2], fl.rateSp[2], bearing(imu.heading), hold, mag.used ? " m" : "",
                (unsigned)escs.pulseUs(0),
                (unsigned)escs.pulseUs(1), (unsigned)escs.pulseUs(2), (unsigned)escs.pulseUs(3),
                fl.mixSaturated ? " SAT" : "", batt.volts);
}

// =====================================================================
// LED AND OLED
// =====================================================================
void updateLed(uint32_t now) {
  if (!imu.ok) {
    setRGB(true, false, (now / 150) % 2 == 0);  // red / magenta: IMU missing
    return;
  }
  if (fl.armed) {
    if (fl.failsafe) {
      const bool ph = (now / 100) % 2 == 0;
      setRGB(ph, false, !ph);  // red / blue alternating
    } else if (batt.voltsSlow < BATT_CRITICAL_V) {
      setRGB((now / 150) % 2 == 0, false, false);  // fast red: land now
    } else if (batt.voltsSlow < BATT_WARN_V && (now / 500) % 2 == 0) {
      setRGB(true, true, false);  // yellow flash: battery getting low
    } else if (fl.activeMode == FlightMode::ANGLE) {
      setRGB(false, false, true);  // blue
    } else if (fl.activeMode == FlightMode::HEADING) {
      setRGB(false, true, true);  // cyan
    } else {
      setRGB(true, false, true);  // magenta: ACRO
    }
    return;
  }
  if (!imu.gyroCalDone || now - imu.ahrsStartMs < AHRS_STARTUP_MS) {
    setRGB(false, false, (now / 100) % 2 == 0);  // fast blue: keep still
    return;
  }
  if (!batt.present) {
    setRGB(false, (now / 1000) % 2 == 0, false);  // slow green: USB only
    return;
  }
  if (armBlocker(now)) setRGB((now / 500) % 2 == 0, false, false);  // slow red: can't arm
  else setRGB(false, true, false);                                  // green: ready to arm
}

void updateOled(uint32_t now) {
  if (!oledOk) return;
  char line[24];
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  snprintf(line, sizeof(line), "DISARMED  %s", modeName(fl.mode));
  display.print(line);

  display.setCursor(0, 10);
  if (batt.present) snprintf(line, sizeof(line), "Bat %5.2fV %4.2f/c", batt.volts, batt.volts / BATT_CELLS);
  else snprintf(line, sizeof(line), "Bat: USB only");
  display.print(line);

  display.setCursor(0, 20);
  snprintf(line, sizeof(line), "R%+5.0f P%+5.0f H%3.0f%s", imu.roll, imu.pitch, bearing(imu.heading), mag.used ? "m" : "");
  display.print(line);

  display.setCursor(0, 30);
  snprintf(line, sizeof(line), "IMU%5.0f RC %s", imu.rateHz,
           !rcCmd.signal ? "--" : (rcCmd.failsafe ? "FS" : (rcCmd.armSwitch ? "ARM" : "OK")));
  display.print(line);

  display.setCursor(0, 42);
  const char* why = armBlocker(now);
  display.print(why ? why : "READY: flip ARM");

  display.setCursor(0, 54);
  display.print(fl.event);
  display.display();
}

void showArmedOnOled() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 8);
  display.print(F("ARMED"));
  display.setTextSize(1);
  display.setCursor(0, 40);
  display.print(F("display paused"));
  display.display();
}

// =====================================================================
// SETUP
// =====================================================================
void setup() {
  // ESCs first: no signal, then the stop pulse straight away if a LiPo is
  // already connected. With USB only they get no signal until it is.
  escs.beginNoSignal();
  batteryInit();
  if (readBatteryUncalibrated() >= BATT_PRESENT_V) escs.begin();
  escWatchdogTimer.begin(escWatchdogIsr, ESC_WATCHDOG_US);

  ledInit();
  setRGB(false, false, true);

  Serial.begin(115200);
  {
    const uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 1500) {
    }
  }

  calLoad = loadCalibration(calData);
  const bool droppedOldImu = dropOldImuCalibration(calData);
  corr.begin(calData);

  rcLoad = loadRcCalibration(rcCal);
  rcCalOk = (rcLoad == CalLoadResult::OK);
  rc.begin(Serial5);

  Wire2.setSDA(PIN_OLED_SDA);
  Wire2.setSCL(PIN_OLED_SCL);
  Wire2.begin();
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (oledOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("FC FLIGHT"));
    display.println(F("Gyro cal:"));
    display.println(F("keep the quad still"));
    display.display();
  }

  // Magnetometer (SEN0694 on Wire)
  mag.available = initMag();
  mag.calibrated = corr.has(CAL_MAG);

  // SPI: the DPS310 shares the bus and must stay deselected.
  pinMode(PIN_BARO_CS, OUTPUT);
  digitalWrite(PIN_BARO_CS, HIGH);
  SPI.begin();
  const Lsm6dso::Status st = lsm.begin(SPI, PIN_IMU_CS, PIN_IMU_INT1);
  imu.ok = (st == Lsm6dso::Status::OK);
  initFilters(NOMINAL_IMU_HZ);
  if (imu.ok) startGyroCal();

  batt.volts = batt.voltsSlow = corr.battery(readBatteryUncalibrated());
  batt.present = batt.volts >= BATT_PRESENT_V;
  batt.presentSinceMs = millis();

  Serial.println(F("\n================================"));
  Serial.println(F("TEENSY 4.1 F330 FLIGHT CONTROLLER"));
  Serial.println(F("================================"));
  if (imu.ok) {
    Serial.printf("IMU : LSM6DSO OK, SPI %lu MHz, data-ready %s\n", (unsigned long)(lsm.spiHz() / 1000000),
                  lsm.polling() ? "NOT on INT1 (polling)" : "on INT1");
  } else {
    Serial.printf("IMU : LSM6DSO NOT working: %s. Cannot fly.\n", Lsm6dso::statusText(st));
  }
  Serial.printf("Calibration: %s%s\n", calLoadResultText(calLoad),
                droppedOldImu ? " (old-IMU accel/level dropped: redo 2 and 3)" : "");
  Serial.printf("  accel %s, level %s, ESC %s\n", corr.has(CAL_ACCEL) ? "OK" : "MISSING",
                corr.has(CAL_LEVEL) ? "OK" : "MISSING", corr.has(CAL_ESC) ? "OK" : "MISSING");
  Serial.printf("Receiver: %s", calLoadResultText(rcLoad));
  if (rcCalOk) {
    Serial.printf(", ARM switch CH%d, failsafe: %s", rcCal.armChannel + 1, rcFailsafeText(rcCal.failsafe));
  }
  Serial.println();
  if (const char* p = modeChannelProblem()) Serial.printf("  ! %s: fix the transmitter / rerun menu 11\n", p);
  Serial.printf("MAG : SEN0694 %s, calibration %s%s\n", mag.available ? "OK" : "NOT DETECTED",
                mag.calibrated ? "OK" : "MISSING (FC_Calibration 4)",
                (mag.available && mag.calibrated && USE_MAG) ? "" : " -> heading from the gyro only (slow drift)");
  Serial.println(F("Modes on CH5: low = ANGLE, mid = HEADING (angle + heading hold), high = ACRO"));
  Serial.printf("ESCs: %s\n", escs.running() ? "stop pulse on" : "no signal until the LiPo is connected");
  Serial.println(F("Keep the quad still: measuring gyro bias..."));
  printHelp();

  const uint32_t nowUs = micros();
  imu.lastSampleUs = nowUs;
  imu.lastSampleMs = millis();
  lastLoopUs = nowUs;
  windowStartMs = millis();
  imu.missedAtWindow = lsm.missed();
}

// =====================================================================
// LOOP
// =====================================================================
void loop() {
  const uint32_t nowUs = micros();
  const uint32_t loopUs = nowUs - lastLoopUs;
  lastLoopUs = nowUs;
  if (loopUs > loopUsMaxWindow) loopUsMaxWindow = loopUs;

  escs.kick();
  if (escs.tripped()) {
    // The watchdog ISR already forced the stop pulse.
    if (fl.armed) disarm("Loop stalled (watchdog)");
    escs.clearTrip();
  }

  rc.update();
  rcCmd = rcDecode(rc, rcCal, rcCalOk);
  updateModeSwitch();

  if (imu.ok) {
    float a[3], g[3];
    if (lsm.readIfReady(a, g, &imu.tempC)) {
      onImuSample(a, g, micros());
      serviceMag();  // right after a sample: the I2C step never delays the next one
    } else if (fl.armed && millis() - imu.lastSampleMs > IMU_LOST_MS) {
      disarm("IMU stopped");
    }
  }

  const uint32_t now = millis();
  updateArming(now);
  handleSerial();

  if (now - lastBatteryMs >= BATTERY_PERIOD_MS) {
    lastBatteryMs = now;
    updateBattery(now);
  }
  if (now - lastLedMs >= LED_PERIOD_MS) {
    lastLedMs = now;
    updateLed(now);
  }

  static bool wasArmed = false;
  if (fl.armed) {
    if (!wasArmed) showArmedOnOled();  // ~25 ms once, motors at idle
    if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
      lastTelemetryMs = now;
      printTelemetry();
    }
  } else {
    // The OLED blocks the loop ~25 ms: never while armed or during the gyro calibration.
    if (imu.gyroCalDone && now - lastOledMs >= OLED_PERIOD_MS) {
      lastOledMs = now;
      updateOled(now);
    }
    if (now - lastStatusMs >= STATUS_PERIOD_MS) {
      lastStatusMs = now;
      printStatus(now);
    }
  }
  wasArmed = fl.armed;

  if (now - windowStartMs >= 1000) {
    const uint32_t elapsed = now - windowStartMs;
    imu.rateHz = imu.samplesWindow * 1000.0f / elapsed;
    imu.samplesWindow = 0;
    imu.missedPerSec = lsm.missed() - imu.missedAtWindow;
    mag.rateHz = mag.samplesWindow * 1000.0f / elapsed;
    mag.samplesWindow = 0;
    imu.missedAtWindow = lsm.missed();
    loopUsMax = loopUsMaxWindow;
    loopUsMaxWindow = 0;
    ctrlUsMax = ctrlUsMaxWindow;
    ctrlUsMaxWindow = 0;
    windowStartMs = now;
  }
}
