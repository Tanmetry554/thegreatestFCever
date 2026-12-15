// =====================================================================
// FC_SensorTest.ino  —  Teensy 4.1 / F330 hardware bench test
//
// NOT a flight controller. Accel/gyro: LSM6DSO on SPI (~1.7 kHz, data-ready on
// INT1). Magnetometer: DFRobot SEN0694 on I2C (its accel/gyro are not used).
// Reads every sensor with calibration from
// EEPROM applied (run FC_Calibration first), runs a Madgwick AHRS, and
// runs motor tests ONLY when you ask over Serial and confirm.
// Receiver: FlySky iBUS on Serial5 (pin 21), 10 channels, shown in the status.
// Once FC_Calibration menu 11 has set an ARM switch, that switch is also a
// kill switch: motor tests need it ON, and flipping it OFF (or losing the
// signal) stops the motors.
// ESCs: SimonK, standard PWM (1000 us stop .. 2000 us full, 400 Hz) on pins
// 1, 8, 14, 15. The stop pulse is sent only while a LiPo is connected (so the
// ESCs arm when it goes in); with the LiPo out the pins are held low (no
// signal), because USB back-feed can otherwise power and run the ESCs.
// Motor tests need FC_Calibration menu 13 (ESC calibration) done.
//
// Serial Monitor: 115200 baud, line ending = "Newline".
//   t      full test: motor 1..4 one at a time, then all-motor sweep
//   1..4   test a single motor
//   a      all-motor sweep only
//   p      RC throttle test: after y, flip the ARM switch ON with throttle down;
//          the throttle stick then drives all 4 motors (full stick =
//          RC_TEST_MAX_COMMAND, i.e. 20 %). ARM switch OFF ends it.
//   y      confirm (after t / 1-4 / a / p)
//   ANY key while motors run = immediate stop
//   g      re-measure gyro bias (keep still)
//   z      re-zero barometer altitude
//   r      reset AHRS
//   s      print stored calibration (sensors + receiver)
//   h      help
//
// REMOVE ALL PROPELLERS before any motor test.
// =====================================================================

#include <Arduino.h>
#include <IntervalTimer.h>
#include <SPI.h>
#include <Wire.h>

#define IMU_COMM_I2C
#include "DFRobot_Multi_DOF_IMU.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_DPS310.h>

#include <FC_Common.h>
#include <FC_Madgwick.h>
#include <FC_Sen0694Fast.h>
#include <FC_LSM6DSO.h>
#include <FC_AltEstimator.h>
#include <FC_RC.h>
#include <FC_Motors.h>

using namespace fc;

// =====================================================================
// USER SETTINGS
// =====================================================================

// Motor test
constexpr bool     AUTO_START_MOTOR_TEST  = false;  // true = run the full test by itself once the start checks pass (no confirmation)
// Commands are 0..MOTOR_CMD_MAX (1000) = 0..100 % of the calibrated range;
// the pulse sent is 1000 us + command (100 -> 1100 us).
constexpr int16_t  SINGLE_MOTOR_COMMAND   = 100;    // 10 %
constexpr int16_t  ALL_MOTORS_MAX_COMMAND = 200;    // 20 %, bench ceiling

// Start conditions / safety
constexpr float    MIN_START_BATTERY_V   = 10.5f;   // 3.5 V/cell
constexpr float    ABORT_BATTERY_V       = 9.6f;    // 3.2 V/cell, held for 500 ms
constexpr uint32_t ESC_ARM_TIME_MS       = 4000;    // LiPo present + stop pulse this long first (SimonK tune + arm beep)
constexpr float    START_MAX_TILT_DEG    = 30.0f;
constexpr float    START_MAX_GYRO_DPS    = 10.0f;
constexpr float    ABORT_GYRO_DPS        = 150.0f;  // quad rotating = props on / not held down
constexpr float    ABORT_TILT_DEG        = 20.0f;   // attitude change since test start
constexpr uint32_t CONFIRM_TIMEOUT_MS    = 10000;

// RC throttle test ('p')
constexpr int16_t  RC_TEST_MAX_COMMAND   = ALL_MOTORS_MAX_COMMAND;  // full stick = this (bench ceiling)
constexpr float    RC_ARM_MAX_THROTTLE   = 0.05f;   // throttle must be below 5 % to arm
constexpr uint32_t RC_ARM_WAIT_MS        = 30000;   // give up if not armed within this
constexpr uint32_t RC_TEST_MAX_MS        = 120000;  // auto-stop after 2 minutes armed

// AHRS
constexpr bool     USE_MAG_IN_AHRS      = true;   // used only if the mag is calibrated
constexpr float    MAG_REJECT_FRACTION  = 0.25f;  // skip mag if |m| is >25% off the calibrated field
constexpr bool     USE_MAG_WHILE_MOTORS = false;  // ESC/PDB currents corrupt the mag on an F330
constexpr float    AHRS_BETA            = 0.1f;
constexpr float    AHRS_BETA_STARTUP    = 2.0f;   // fast convergence right after boot/reset
constexpr uint32_t AHRS_STARTUP_MS      = 3000;

// Gyro bias at boot
constexpr uint32_t GYRO_BOOT_CAL_MS   = 3000;  // longer average: gyro noise is ~1.3 dps
constexpr float    GYRO_STILL_STD_DPS = 0.5f;  // SEN0694 gyro noise at rest measured 0.09-0.14 dps (1 sigma)
constexpr float    ACCEL_STILL_STD_G  = 0.02f;

// Barometer
constexpr int      BARO_WARMUP_SAMPLES       = 20;
constexpr int      BARO_CAL_SAMPLES          = 25;
constexpr float    ALT_TIME_CONSTANT_S       = 2.0f;   // baro/accel crossover, see FC_AltEstimator.h
constexpr float    BARO_DISPLAY_ALPHA        = 0.15f;  // baro-only smoothing, printed for comparison

// Scheduling
constexpr uint32_t IMU_LOST_MS       = 50;    // no LSM6DSO sample for this long = IMU lost
constexpr uint32_t MAG_STALE_MS      = 100;   // don't fuse a magnetometer reading older than this
constexpr uint32_t ESC_WATCHDOG_US   = 10000; // watchdog check period (FC_Motors.h, MOTOR_WATCHDOG_MS)
constexpr uint32_t BATTERY_PERIOD_MS = 100;
constexpr uint32_t BARO_PERIOD_MS    = 20;
constexpr uint32_t OLED_PERIOD_MS    = 250;
constexpr uint32_t STATUS_PERIOD_MS  = 1000;
constexpr uint32_t TEST_TELEM_MS     = 200;

// =====================================================================
// HARDWARE OBJECTS
// =====================================================================
PwmMotors escs;               // SimonK ESCs, PWM on pins 1, 8, 14, 15
IntervalTimer escWatchdogTimer;

DFRobot_Multi_DOF_IMU_I2C imu(DFRobot_Multi_DOF_IMU::eSensorModel9DOF, &Wire, IMU_I2C_ADDRESS);
DFRobot_Multi_DOF_IMU::sSensorData_t rawAccel, rawGyro, rawMag;

// clkDuring / clkAfter both 400 kHz on Wire2
Adafruit_SSD1306 display(128, 64, &Wire2, -1, 400000UL, 400000UL);
Adafruit_DPS310 dps;
Sen0694Fast fastMag(Wire, IMU_I2C_ADDRESS);  // SEN0694: magnetometer only
Lsm6dso lsm;
AltEstimator altEst(ALT_TIME_CONSTANT_S);
IbusReceiver rc;  // FlySky iBUS on Serial5 (pin 21)

// Declared here (default argument lives only here) so it can be called before its definition.
bool configureImu(bool highPerf = IMU_HIGH_PERFORMANCE);
void abortTest(const char* reason, uint32_t now);  // used by updateBattery() before its definition

CalibrationData  calData;
CalLoadResult    calLoad = CalLoadResult::EMPTY;
SensorCorrection corr;
Madgwick         ahrs;
RcCalibration    rcCal;
CalLoadResult    rcLoad = CalLoadResult::EMPTY;
bool             rcCalOk = false;
RcCommands       rcCmd;

bool oledAvailable = false;

// =====================================================================
// STATE
// =====================================================================
struct ImuState {
  bool available = false;
  float accel[3] = {0, 0, 1};  // corrected, g
  float gyro[3]  = {0, 0, 0};  // corrected, dps
  float mag[3]   = {0, 0, 0};  // corrected, uT
  float gyroNormFilt = 0;      // low-passed |gyro|, dps
  bool magUsed = false;
  bool gyroBiasFromBoot = false;
  float roll = 0, pitch = 0, heading = 0;

  uint32_t lastTickUs = 0;
  uint32_t lastSampleMs = 0;
  uint32_t readUsMaxWindow = 0, readUsMax = 0;  // SPI read time of one sample
  float accZ = 0;  // vertical acceleration, m/s^2, gravity removed
  float tempC = 0;
  uint32_t samplesWindow = 0;
  float rateHz = 0;
  uint32_t ahrsStartMs = 0;
} imuS;

struct MagState {
  bool available = false;
  float raw[3] = {0, 0, 0};  // latest raw SEN0694 magnetometer reading, uT
  uint32_t timeMs = 0;
  uint32_t samplesWindow = 0, failTotal = 0;
  uint32_t sameCount = 0;    // consecutive identical readings (a frozen magnetometer)
  float rateHz = 0;
} magS;

constexpr uint32_t MAG_FROZEN_COUNT = 20;  // ~0.2 s of identical readings = not updating

struct BaroState {
  bool available = false;
  float tempC = 0, pressureHpa = 0;
  float rawAltitude = 0;      // m, straight from pressure
  float altitude = 0;         // m, baro-only smoothing (for comparison)
  float refHpa = 0;
  bool refSet = false;
  int warmup = 0;
  int calCount = 0;
  double calSum = 0;
} baro;

struct RcState {
  uint32_t framesAtWindow = 0;
  float rateHz = 0;
} rcS;

struct BatteryState {
  float volts = 0;
  bool present = false;
  uint32_t presentSinceMs = 0;
} batt;

struct MotorPhase {
  uint8_t mask;      // bit0 = motor 1 ... bit3 = motor 4
  int16_t peak;
  uint16_t upMs, holdMs, downMs, pauseMs;
};

const MotorPhase SEQ_FULL[] = {
    {0b0001, SINGLE_MOTOR_COMMAND, 1000, 2000, 300, 1000},
    {0b0010, SINGLE_MOTOR_COMMAND, 1000, 2000, 300, 1000},
    {0b0100, SINGLE_MOTOR_COMMAND, 1000, 2000, 300, 1000},
    {0b1000, SINGLE_MOTOR_COMMAND, 1000, 2000, 300, 1000},
    {0b1111, ALL_MOTORS_MAX_COMMAND, 2500, 0, 2500, 500},
};
const MotorPhase SEQ_SWEEP[] = {
    {0b1111, ALL_MOTORS_MAX_COMMAND, 2500, 0, 2500, 500},
};
MotorPhase seqSingle[1];

enum class TestMode : uint8_t { IDLE, CONFIRM, RUNNING };

struct MotorTest {
  TestMode mode = TestMode::IDLE;
  const MotorPhase* seq = nullptr;
  uint8_t count = 0;
  uint8_t index = 0;
  const char* label = "";
  uint32_t phaseStartMs = 0;
  uint32_t runStartMs = 0;
  uint32_t confirmStartMs = 0;
  int16_t cmd[4] = {0, 0, 0, 0};
  float rollRef = 0, pitchRef = 0;
  uint32_t lowBattSinceMs = 0;
  uint32_t lastAbortMs = 0;
  char message[22] = "";
  bool autoStarted = false;
  bool rcThrottle = false;  // 'p' test: motors follow the throttle stick
  bool rcArmed = false;     // 'p' test: ARM switch has been flipped ON with throttle down
} mt;

uint32_t lastBatteryMs = 0, lastBaroMs = 0, lastOledMs = 0, lastStatusMs = 0, lastTelemMs = 0;
uint32_t windowStartMs = 0;
uint32_t loopUsMaxWindow = 0, loopUsMax = 0, lastLoopUs = 0;

// =====================================================================
// HELPERS
// =====================================================================
bool serialCanWrite(int bytes) {
  // Don't let a stalled Serial Monitor block the loop.
  return Serial && Serial.availableForWrite() >= bytes;
}

float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

bool motorsRunning() { return mt.mode == TestMode::RUNNING; }

bool anyMotorSpinning() {
  for (int i = 0; i < 4; i++) {
    if (mt.cmd[i] > 0) return true;
  }
  return false;
}

// =====================================================================
// ESC OUTPUT (PWM)
// =====================================================================
// The PWM hardware repeats the last pulse width by itself, so this only has
// to run when a command changes (it skips unchanged outputs).
void sendMotorCommands() { escs.setCommands(mt.cmd); }

void stopAllMotors() {
  for (int i = 0; i < 4; i++) mt.cmd[i] = 0;
  escs.stop();
}

// IntervalTimer ISR: forces the stop pulse if the loop stops running.
void escWatchdogIsr() { escs.watchdogIsr(); }

// =====================================================================
// IMU (LSM6DSO) AND MAGNETOMETER (SEN0694)
// =====================================================================

// The SEN0694's firmware applies config writes; give each time and retry.
bool configureImu(bool highPerf) {
  bool modeOk = false, accelOk = false, gyroOk = false;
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

// SEN0694 on Wire: used for its magnetometer only.
bool initMagModule() {
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  bool ok = false;
  for (int attempt = 0; attempt < 5 && !ok; attempt++) {
    ok = imu.begin();
    if (!ok) delay(200);
  }
  if (!ok) return false;
  delay(50);
  configureImu();

  fastMag.setRanges(8.0f, 2000.0f);
  fastMag.setWaitUs(MAG_READ_WAIT_US);
  fastMag.setMagOnly(true);  // only a request at the mag registers refreshes the mag
  Wire.setClock(1000000);
  delay(20);
  float a[3], g[3], m[3];
  bool fastOk = true;
  for (int i = 0; i < 10 && fastOk; i++) fastOk = fastMag.read(a, g, m);
  if (!fastOk) {
    Wire.setClock(400000);
    Serial.println(F("SEN0694: 1 MHz unreliable, using 400 kHz."));
  }
  return true;
}

// Non-blocking: starts a read, and collects it MAG_READ_WAIT_US later.
void serviceMag() {
  if (!magS.available) return;
  if (!fastMag.pending()) {
    if (!fastMag.start()) magS.failTotal++;
    return;
  }
  if (!fastMag.ready()) return;
  float a[3], g[3], m[3];
  if (fastMag.finish(a, g, m)) {
    const bool same = (m[0] == magS.raw[0] && m[1] == magS.raw[1] && m[2] == magS.raw[2]);
    magS.sameCount = same ? magS.sameCount + 1 : 0;
    memcpy(magS.raw, m, sizeof(magS.raw));
    magS.timeMs = millis();
    magS.samplesWindow++;
  } else {
    magS.failTotal++;
  }
  fastMag.start();
}

// Blocking. The ESCs keep getting the stop pulse from the PWM hardware meanwhile.
bool measureGyroBias(float biasOut[3], uint32_t durationMs) {
  double mean[3] = {0, 0, 0}, m2[3] = {0, 0, 0};
  double aMean = 0, aM2 = 0;
  uint32_t n = 0;
  const uint32_t start = millis();

  while (millis() - start < durationMs) {
    rc.update();  // keep the receiver's serial buffer drained
    float a[3], g[3];
    if (!lsm.readIfReady(a, g, nullptr)) continue;
    n++;
    for (int i = 0; i < 3; i++) {
      const double d = g[i] - mean[i];
      mean[i] += d / n;
      m2[i] += d * (g[i] - mean[i]);
    }
    const double an = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
    const double d = an - aMean;
    aMean += d / n;
    aM2 += d * (an - aMean);
  }

  if (n < 100) return false;
  for (int i = 0; i < 3; i++) {
    if (sqrt(m2[i] / (n - 1)) > GYRO_STILL_STD_DPS) return false;
  }
  if (sqrt(aM2 / (n - 1)) > ACCEL_STILL_STD_G) return false;

  for (int i = 0; i < 3; i++) biasOut[i] = (float)mean[i];
  return true;
}

void runGyroBiasCal() {
  setRGB(false, false, true);
  Serial.println(F("Gyro bias: keep the quad still..."));
  float b[3];
  if (measureGyroBias(b, GYRO_BOOT_CAL_MS)) {
    corr.setGyroBias(b);
    imuS.gyroBiasFromBoot = true;
    Serial.printf("Gyro bias measured: %+.3f %+.3f %+.3f dps\n", b[0], b[1], b[2]);
  } else {
    imuS.gyroBiasFromBoot = false;
    corr.begin(calData);  // back to stored bias (or zero)
    Serial.println(corr.has(CAL_GYRO) ? F("Gyro bias: movement detected, using stored EEPROM bias.")
                                      : F("Gyro bias: movement detected and none stored. Gyro uncorrected!"));
  }
}

void resetAhrs() {
  ahrs.reset();
  ahrs.setBeta(AHRS_BETA_STARTUP);
  imuS.ahrsStartMs = millis();
}

// One LSM6DSO sample (raw axes, g and deg/s) plus the latest magnetometer reading.
void processImuSample(float a[3], float g[3], uint32_t nowUs) {
  imuS.samplesWindow++;
  imuS.lastSampleMs = millis();
  if (lsm.lastReadUs() > imuS.readUsMaxWindow) imuS.readUsMaxWindow = lsm.lastReadUs();

  float dt = (nowUs - imuS.lastTickUs) * 1e-6f;
  imuS.lastTickUs = nowUs;
  if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / 1700.0f;  // skip absurd steps after a long stall

  float m[3];
  memcpy(m, magS.raw, sizeof(m));
  corr.accel(a);
  corr.gyro(g);
  corr.mag(m);
  memcpy(imuS.accel, a, sizeof(imuS.accel));
  memcpy(imuS.gyro, g, sizeof(imuS.gyro));
  memcpy(imuS.mag, m, sizeof(imuS.mag));

  const float gn = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
  imuS.gyroNormFilt += (dt / (0.05f + dt)) * (gn - imuS.gyroNormFilt);  // ~3 Hz low-pass, rate-independent

  if (millis() - imuS.ahrsStartMs > AHRS_STARTUP_MS) ahrs.setBeta(AHRS_BETA);

  const bool magFresh = magS.available && magS.timeMs != 0 && millis() - magS.timeMs < MAG_STALE_MS &&
                        magS.sameCount < MAG_FROZEN_COUNT;
  bool useMag = magFresh && USE_MAG_IN_AHRS && corr.has(CAL_MAG) && (USE_MAG_WHILE_MOTORS || !anyMotorSpinning());
  if (useMag) {
    const float mn = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    const float ref = corr.data().magFieldStrength;
    useMag = ref > 0 && fabsf(mn - ref) < MAG_REJECT_FRACTION * ref;
  }
  imuS.magUsed = useMag;

  if (useMag) {
    ahrs.update(g[0], g[1], g[2], a[0], a[1], a[2], m[0], m[1], m[2], dt);
  } else {
    ahrs.updateIMU(g[0], g[1], g[2], a[0], a[1], a[2], dt);
  }

  imuS.roll    = ahrs.rollDeg();
  imuS.pitch   = ahrs.pitchDeg();
  imuS.heading = ahrs.headingDeg();

  // Vertical acceleration in the earth frame drives the altitude estimator
  float up[3];
  ahrs.upVector(up);
  imuS.accZ = verticalAccel(a, up);
  if (baro.refSet) altEst.update(imuS.accZ, dt);
}

// =====================================================================
// BAROMETER
// =====================================================================
void baroRezero() {
  baro.refSet = false;
  baro.calCount = 0;
  baro.calSum = 0;
}

void updateBarometer() {
  if (!baro.available) return;
  if (!dps.temperatureAvailable() || !dps.pressureAvailable()) return;

  sensors_event_t tEv, pEv;
  if (!dps.getEvents(&tEv, &pEv)) return;

  const float p = pEv.pressure;
  if (isnan(p) || p < 300.0f || p > 1200.0f) return;

  baro.tempC = tEv.temperature;
  baro.pressureHpa = p;

  if (baro.warmup < BARO_WARMUP_SAMPLES) {
    baro.warmup++;
    return;
  }

  if (!baro.refSet) {
    baro.calSum += p;
    baro.calCount++;
    if (baro.calCount >= BARO_CAL_SAMPLES) {
      baro.refHpa = (float)(baro.calSum / baro.calCount);
      baro.refSet = true;
      baro.altitude = 0;
      baro.rawAltitude = 0;
      altEst.reset(0.0f);
      altEst.setBaro(0.0f);
    }
    return;
  }

  // Computed from the sample we already have. (Adafruit's readAltitude()
  // would do a second SPI read to get the same number.)
  baro.rawAltitude = pressureToAltitude(p, baro.refHpa);
  baro.altitude += BARO_DISPLAY_ALPHA * (baro.rawAltitude - baro.altitude);
  altEst.setBaro(baro.rawAltitude);
}

// =====================================================================
// BATTERY
// =====================================================================
void updateBattery(uint32_t now) {
  const float v = corr.battery(readBatteryUncalibrated());
  if (fabsf(v - batt.volts) > 2.0f) {
    batt.volts = v;  // plug/unplug: jump straight there
  } else {
    batt.volts += 0.3f * (v - batt.volts);
  }

  const bool present = batt.volts >= BATT_PRESENT_V;
  if (present && !batt.present) {
    batt.presentSinceMs = now;
    if (!escs.running()) escs.begin();  // LiPo in: stop pulse, the ESCs arm
  }
  if (!present && batt.present) {
    // LiPo out: no signal at all. With the stop pulse still running, ESCs kept
    // alive by USB back-feed were seen spinning the motors on USB power.
    if (motorsRunning()) abortTest("LiPo removed", now);
    escs.noSignal();
  }
  batt.present = present;
}

bool escsArmed(uint32_t now) {
  return batt.present && (now - batt.presentSinceMs >= ESC_ARM_TIME_MS);
}

// =====================================================================
// RECEIVER (FlySky iBUS)
// =====================================================================
void serviceRc() {
  rc.update();
  rcCmd = rcDecode(rc, rcCal, rcCalOk);
}

// The transmitter's ARM switch acts as a kill switch once menu 11 has set one.
bool rcKillSwitch() { return rcCalOk && rcCal.armChannel < RC_CHANNELS; }

// Extra start conditions from the receiver. nullptr = OK.
const char* rcStartBlocker(bool rcThrottleTest) {
  if (rcThrottleTest) {
    if (!rcCalOk) return "RC not calibrated";
    if (rcCal.armChannel >= RC_CHANNELS) return "RC: no arm switch";
    if (!rcFailsafeDetectable(rcCal)) return "RC failsafe unsafe";
  } else if (!rcKillSwitch()) {
    return nullptr;  // no receiver set up: serial commands only, as before
  }
  if (!rcCmd.signal) return "RC: no signal";
  if (rcCmd.failsafe) return "RC: failsafe";
  if (rcThrottleTest) {
    if (rcCmd.armSwitch) return "RC: arm switch is ON";
    if (rcCmd.throttle > RC_ARM_MAX_THROTTLE) return "RC: throttle not low";
  } else if (!rcCmd.armSwitch) {
    return "RC: arm switch OFF";
  }
  return nullptr;
}

// =====================================================================
// MOTOR TEST
// =====================================================================
const char* startBlocker(uint32_t now) {
  if (!corr.has(CAL_ESC)) return "ESCs not calibrated";
  if (!imuS.available) return "IMU not available";
  if (millis() - imuS.lastSampleMs > IMU_LOST_MS) return "IMU not sampling";
  if (!batt.present) return "No LiPo (USB only)";
  if (batt.volts < MIN_START_BATTERY_V) return "Battery too low";
  if (!escsArmed(now)) return "ESCs still arming";
  if (fabsf(imuS.roll) > START_MAX_TILT_DEG || fabsf(imuS.pitch) > START_MAX_TILT_DEG) return "Frame not level";
  if (imuS.gyroNormFilt > START_MAX_GYRO_DPS) return "Frame is moving";
  return nullptr;
}

void setMessage(const char* msg) {
  strncpy(mt.message, msg, sizeof(mt.message) - 1);
  mt.message[sizeof(mt.message) - 1] = '\0';
}

// `now` must be the same clock reading the caller compares against later.
void abortTest(const char* reason, uint32_t now) {
  stopAllMotors();
  mt.mode = TestMode::IDLE;
  mt.lastAbortMs = now;
  setMessage(reason);
  Serial.printf("\n*** MOTORS STOPPED: %s ***\n", reason);
}

void beginRunning(uint32_t now) {
  mt.mode = TestMode::RUNNING;
  mt.rcArmed = false;
  mt.index = 0;
  mt.phaseStartMs = now;
  mt.runStartMs = now;
  mt.rollRef = imuS.roll;
  mt.pitchRef = imuS.pitch;
  mt.lowBattSinceMs = 0;
  setMessage(mt.label);
  Serial.printf("\n>>> RUNNING: %s. Send any key to stop. <<<\n", mt.label);
  if (mt.rcThrottle) {
    setMessage("Flip ARM ON, thr low");
    Serial.println(F("Throttle fully down, then flip the ARM switch ON. ARM switch OFF ends the test."));
  }
}

void requestTest(const MotorPhase* seq, uint8_t count, const char* label, uint32_t now) {
  const char* why = startBlocker(now);
  if (!why) why = rcStartBlocker(false);
  if (why) {
    Serial.printf("Cannot start motor test: %s\n", why);
    setMessage(why);
    return;
  }
  mt.seq = seq;
  mt.count = count;
  mt.label = label;
  mt.rcThrottle = false;
  mt.mode = TestMode::CONFIRM;
  mt.confirmStartMs = now;
  setMessage("Send y to confirm");
  Serial.printf("\n%s requested.\nPROPELLERS REMOVED? Send y within 10 s to start, anything else cancels.\n", label);
  if (rcKillSwitch() && !rcFailsafeDetectable(rcCal)) {
    Serial.println(F("NOTE: receiver failsafe is not detectable. Switching the transmitter OFF will NOT"));
    Serial.println(F("      stop the motors. Use the ARM switch or any key."));
  }
}

void requestRcTest(uint32_t now) {
  const char* why = startBlocker(now);
  if (!why) why = rcStartBlocker(true);
  if (why) {
    Serial.printf("Cannot start RC throttle test: %s\n", why);
    if (strcmp(why, "RC failsafe unsafe") == 0) {
      Serial.printf("  Receiver failsafe: %s. Fix it and rerun FC_Calibration menu 11.\n", rcFailsafeText(rcCal.failsafe));
    }
    setMessage(why);
    return;
  }
  mt.label = "RC throttle test";
  mt.rcThrottle = true;
  mt.mode = TestMode::CONFIRM;
  mt.confirmStartMs = now;
  setMessage("Send y to confirm");
  Serial.printf("\nRC throttle test requested: full stick = %d %% throttle (%d us).\n", RC_TEST_MAX_COMMAND / 10,
                ESC_MIN_US + RC_TEST_MAX_COMMAND);
  Serial.println(F("PROPELLERS REMOVED? Send y within 10 s to start, anything else cancels."));
}

int16_t phaseThrottle(const MotorPhase& p, uint32_t t, bool& done) {
  done = false;
  if (t < p.upMs) return (int16_t)((int32_t)p.peak * (int32_t)t / p.upMs);
  t -= p.upMs;
  if (t < p.holdMs) return p.peak;
  t -= p.holdMs;
  if (t < p.downMs) return (int16_t)(p.peak - (int32_t)p.peak * (int32_t)t / p.downMs);
  t -= p.downMs;
  if (t < p.pauseMs) return 0;
  done = true;
  return 0;
}

const char* safetyCheck(uint32_t now) {
  if (!imuS.available || millis() - imuS.lastSampleMs > IMU_LOST_MS) return "IMU lost";
  if (imuS.gyroNormFilt > ABORT_GYRO_DPS) return "Rotation detected";
  if (fabsf(wrap180(imuS.roll - mt.rollRef)) > ABORT_TILT_DEG ||
      fabsf(imuS.pitch - mt.pitchRef) > ABORT_TILT_DEG) {
    return "Tilt detected";
  }
  if (mt.rcThrottle || rcKillSwitch()) {
    if (rcCmd.failsafe) return rcCmd.signal ? "RC failsafe" : "RC signal lost";
    const bool armRequired = !mt.rcThrottle || mt.rcArmed;
    if (armRequired && !rcCmd.armSwitch) return "RC arm switch OFF";
  }
  if (batt.volts < ABORT_BATTERY_V) {
    if (mt.lowBattSinceMs == 0) mt.lowBattSinceMs = now;
    if (now - mt.lowBattSinceMs > 500) return "Battery low/lost";
  } else {
    mt.lowBattSinceMs = 0;
  }
  return nullptr;
}

void endTest(const char* msg, const char* serialText) {
  stopAllMotors();
  mt.mode = TestMode::IDLE;
  setMessage(msg);
  Serial.println(serialText);
}

void updateRcThrottleTest(uint32_t now) {
  if (!mt.rcArmed) {
    for (int i = 0; i < 4; i++) mt.cmd[i] = 0;
    if (rcCmd.armSwitch) {
      if (rcCmd.throttle > RC_ARM_MAX_THROTTLE) {
        abortTest("Throttle not low", now);
        return;
      }
      mt.rcArmed = true;
      mt.phaseStartMs = now;
      setMessage("RC ARMED");
      Serial.printf("\n>>> RC ARMED: throttle stick drives all 4 motors (full stick = %d us). ARM OFF = stop. <<<\n",
                    ESC_MIN_US + RC_TEST_MAX_COMMAND);
    } else if (now - mt.runStartMs > RC_ARM_WAIT_MS) {
      endTest("Not armed: ended", "\nRC throttle test: not armed within 30 s, ended.");
    }
    return;
  }
  if (now - mt.phaseStartMs > RC_TEST_MAX_MS) {
    endTest("RC test time limit", "\n>>> RC throttle test: 2 minute limit reached, motors stopped. <<<");
    return;
  }
  const int16_t c = (int16_t)lroundf(rcCmd.throttle * RC_TEST_MAX_COMMAND);
  for (int i = 0; i < 4; i++) mt.cmd[i] = constrain(c, (int16_t)0, RC_TEST_MAX_COMMAND);
}

void updateMotorTest(uint32_t now) {
  if (mt.mode == TestMode::CONFIRM && now - mt.confirmStartMs > CONFIRM_TIMEOUT_MS) {
    mt.mode = TestMode::IDLE;
    setMessage("Confirm timed out");
    Serial.println(F("Confirmation timed out. Nothing started."));
  }

  if (AUTO_START_MOTOR_TEST && !mt.autoStarted && mt.mode == TestMode::IDLE &&
      startBlocker(now) == nullptr && baro.refSet) {
    mt.autoStarted = true;
    mt.seq = SEQ_FULL;
    mt.count = sizeof(SEQ_FULL) / sizeof(SEQ_FULL[0]);
    mt.label = "Full motor test";
    beginRunning(now);
  }

  if (mt.mode != TestMode::RUNNING) {
    for (int i = 0; i < 4; i++) mt.cmd[i] = 0;
    return;
  }

  // RC test: ARM switch OFF after arming is the normal way to end it.
  if (mt.rcThrottle && mt.rcArmed && !rcCmd.failsafe && !rcCmd.armSwitch) {
    endTest("RC test ended", "\n>>> ARM switch OFF: RC throttle test ended. <<<");
    return;
  }

  const char* reason = safetyCheck(now);
  if (reason) {
    abortTest(reason, now);
    return;
  }

  if (mt.rcThrottle) {
    updateRcThrottleTest(now);
    return;
  }

  bool done = false;
  const MotorPhase& p = mt.seq[mt.index];
  int16_t thr = phaseThrottle(p, now - mt.phaseStartMs, done);

  if (done) {
    mt.index++;
    mt.phaseStartMs = now;
    for (int i = 0; i < 4; i++) mt.cmd[i] = 0;
    if (mt.index >= mt.count) endTest("Test complete", "\n>>> Motor test complete. <<<");
    return;
  }

  thr = constrain(thr, (int16_t)0, MOTOR_CMD_MAX);
  for (int i = 0; i < 4; i++) {
    mt.cmd[i] = (p.mask & (1 << i)) ? thr : 0;
  }
}

// =====================================================================
// SERIAL COMMANDS
// =====================================================================
void printHelp() {
  Serial.println(F("\nCommands: t=full test  1-4=single motor  a=all-motor sweep  p=RC throttle test  y=confirm"));
  Serial.println(F("          g=gyro bias  z=zero baro  r=reset AHRS  s=show calibration  h=help"));
  Serial.println(F("          While motors run: ANY key stops them."));
  if (rcKillSwitch()) Serial.println(F("          RC ARM switch: must be ON for t/1-4/a; OFF or signal loss stops the motors."));
}

void handleSerial(uint32_t now) {
  while (Serial.available()) {
    const char c = (char)Serial.read();

    if (mt.mode == TestMode::RUNNING) {
      // Ignore the newline that trails the 'y' that started the test.
      if ((c == '\r' || c == '\n') && now - mt.runStartMs < 300) continue;
      abortTest("Stopped by user", now);
      while (Serial.available()) Serial.read();
      return;
    }

    if (c == '\r' || c == '\n' || c == ' ') continue;

    if (mt.mode == TestMode::CONFIRM) {
      if (c == 'y' || c == 'Y') {
        const char* why = startBlocker(now);
        if (!why) why = rcStartBlocker(mt.rcThrottle);
        if (why) {
          mt.mode = TestMode::IDLE;
          setMessage(why);
          Serial.printf("Cannot start: %s\n", why);
        } else {
          beginRunning(now);
        }
      } else {
        mt.mode = TestMode::IDLE;
        setMessage("Cancelled");
        Serial.println(F("Cancelled."));
      }
      continue;
    }

    switch (c) {
      case 't': case 'T':
        requestTest(SEQ_FULL, sizeof(SEQ_FULL) / sizeof(SEQ_FULL[0]), "Full motor test", now);
        break;
      case '1': case '2': case '3': case '4': {
        static char label[16];
        const int idx = c - '1';
        seqSingle[0] = {(uint8_t)(1 << idx), SINGLE_MOTOR_COMMAND, 1000, 2000, 300, 500};
        snprintf(label, sizeof(label), "Motor %d test", idx + 1);
        requestTest(seqSingle, 1, label, now);
        break;
      }
      case 'a': case 'A':
        requestTest(SEQ_SWEEP, 1, "All-motor sweep", now);
        break;
      case 'p': case 'P':
        requestRcTest(now);
        break;
      case 'g': case 'G':
        if (imuS.available) {
          runGyroBiasCal();
          resetAhrs();
        }
        break;
      case 'z': case 'Z':
        baroRezero();
        Serial.println(F("Barometer re-zeroing..."));
        break;
      case 'r': case 'R':
        resetAhrs();
        Serial.println(F("AHRS reset."));
        break;
      case 's': case 'S':
        printCalibration(Serial, calData);
        printRcCalibration(Serial, rcCal, rcCalOk);
        break;
      case 'h': case 'H': case '?':
        printHelp();
        break;
      default:
        break;
    }
  }
}

// =====================================================================
// STATUS LED
// =====================================================================
void updateStatusLED(uint32_t now) {
  // 1. Recent abort: fast red flash (3 s)
  if (mt.lastAbortMs && now - mt.lastAbortMs < 3000) {
    setRGB((now / 80) % 2 == 0, false, false);
    return;
  }
  // 2. Sensor missing: red / magenta blink
  if (!baro.available || !imuS.available) {
    setRGB(true, false, (now / 150) % 2 == 0);
    return;
  }
  // 3. Motor test running: magenta while spinning, blue during pauses
  if (mt.mode == TestMode::RUNNING) {
    if (anyMotorSpinning()) setRGB(true, false, true);
    else setRGB(false, false, true);
    return;
  }
  // 4. Waiting for confirmation: white blink
  if (mt.mode == TestMode::CONFIRM) {
    const bool on = (now / 200) % 2 == 0;
    setRGB(on, on, on);
    return;
  }
  // 5. Barometer zeroing: fast blue blink
  if (!baro.refSet) {
    setRGB(false, false, (now / 120) % 2 == 0);
    return;
  }
  // 6. LiPo just connected, ESCs arming: cyan blink
  if (batt.present && !escsArmed(now)) {
    const bool on = (now / 300) % 2 == 0;
    setRGB(false, on, on);
    return;
  }
  // 7. Idle: battery state
  const float cellV = batt.volts / BATT_CELLS;
  if (!batt.present) {
    setRGB(false, (now / 1000) % 2 == 0, false);  // USB only: slow green heartbeat
  } else if (cellV >= 3.7f) {
    setRGB(false, true, false);                    // green
  } else if (cellV >= 3.5f) {
    setRGB(true, true, false);                     // yellow
  } else {
    setRGB((now / 250) % 2 == 0, false, false);    // blinking red
  }
}

// =====================================================================
// OLED  (blocking ~25 ms at 400 kHz, so never while motors run)
// =====================================================================
void updateOLED(uint32_t now) {
  if (!oledAvailable) return;
  char line[24];

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  if (batt.present) snprintf(line, sizeof(line), "FC TEST   Bat %5.2fV", batt.volts);
  else snprintf(line, sizeof(line), "FC TEST   Bat: USB");
  display.print(line);

  display.setCursor(0, 9);
  if (!baro.available) snprintf(line, sizeof(line), "Baro: ERROR (SPI)");
  else if (!baro.refSet) snprintf(line, sizeof(line), "Alt: zeroing...");
  else snprintf(line, sizeof(line), "Alt%+6.2fm V%+5.2f", altEst.altitude(), altEst.verticalSpeed());
  display.print(line);

  display.setCursor(0, 18);
  if (imuS.available) snprintf(line, sizeof(line), "R%+6.1f P%+6.1f", imuS.roll, imuS.pitch);
  else snprintf(line, sizeof(line), "IMU: NOT DETECTED");
  display.print(line);

  display.setCursor(0, 27);
  if (imuS.available) snprintf(line, sizeof(line), "Y%5.1f Gz%+6.1f", imuS.heading, imuS.gyro[2]);
  else snprintf(line, sizeof(line), "Check Wire 18/19");
  display.print(line);

  display.setCursor(0, 36);
  snprintf(line, sizeof(line), "IMU%4.0f M:%s RC:%s", imuS.rateHz, imuS.magUsed ? "ON" : (magS.available ? "--" : "ER"),
           !rcCmd.signal ? "--" : (rcCmd.failsafe ? "FS" : (rcCmd.armSwitch ? "ARM" : "OK")));
  display.print(line);

  display.setCursor(0, 45);
  snprintf(line, sizeof(line), "Cal G%c A%c L%c M%c B%c E%c",
           imuS.gyroBiasFromBoot ? '*' : (corr.has(CAL_GYRO) ? '+' : '-'),
           corr.has(CAL_ACCEL) ? '+' : '-', corr.has(CAL_LEVEL) ? '+' : '-',
           corr.has(CAL_MAG) ? '+' : '-', corr.has(CAL_BATTERY) ? '+' : '-', corr.has(CAL_ESC) ? '+' : '-');
  display.print(line);

  display.setCursor(0, 55);
  if (mt.mode == TestMode::CONFIRM) display.print(F("CONFIRM: send y"));
  else if (mt.message[0]) display.print(mt.message);
  else if (batt.present && !escsArmed(now)) display.print(F("ESC arming..."));
  else display.print(F("IDLE t/1-4/a/p = test"));

  display.display();
}

// =====================================================================
// SERIAL STATUS
// =====================================================================
void printRcStatus() {
  if (!rcCmd.signal) {
    if (rc.bytes() == 0) Serial.println(F("RC iBUS: no signal (nothing on pin 21)"));
    else if (rc.frames() == 0) Serial.printf("RC iBUS: %lu bytes but no valid frame (wrong port / not i-BUS?)\n", (unsigned long)rc.bytes());
    else Serial.println(F("RC iBUS: SIGNAL LOST (transmitter off / out of range)"));
    return;
  }
  Serial.printf("RC iBUS: %.0f Hz, bad frames %lu, %s | CH1-10:", rcS.rateHz, (unsigned long)rc.badFrames(),
                rcCmd.failsafe ? "FAILSAFE" : "OK");
  for (int i = 0; i < RC_CHANNELS; i++) Serial.printf(" %u", rc.channel(i));
  Serial.println();
  if (rcCalOk) {
    Serial.printf("RC sticks: R %+.2f P %+.2f Y %+.2f T %3.0f%% | ARM %s | failsafe: %s\n", rcCmd.roll, rcCmd.pitch,
                  rcCmd.yaw, rcCmd.throttle * 100.0f,
                  rcCal.armChannel < RC_CHANNELS ? (rcCmd.armSwitch ? "ON" : "off") : "no switch",
                  rcFailsafeText(rcCal.failsafe));
  } else {
    Serial.println(F("RC sticks: receiver not calibrated (FC_Calibration menu 11)"));
  }
}

void printStatus() {
  if (!serialCanWrite(900)) return;

  Serial.println(F("--------------------------"));
  if (batt.present) Serial.printf("Battery: %.2f V (%.2f V/cell)\n", batt.volts, batt.volts / BATT_CELLS);
  else Serial.println(F("Battery: not connected (USB)"));

  if (baro.available) {
    Serial.printf("Baro: %.2f hPa, %.2f C", baro.pressureHpa, baro.tempC);
    if (baro.refSet) {
      Serial.printf(", ref %.2f hPa\n", baro.refHpa);
      Serial.printf("Altitude: fused %+.2f m, vz %+.2f m/s | baro raw %+.2f m, baro smoothed %+.2f m | acc bias %+.3f m/s2\n",
                    altEst.altitude(), altEst.verticalSpeed(), baro.rawAltitude, baro.altitude, altEst.accelBias());
    }
    else Serial.println(F(", zeroing..."));
  } else {
    Serial.println(F("Baro: NOT DETECTED"));
  }

  if (imuS.available) {
    Serial.printf("IMU LSM6DSO: %.0f Hz, missed %lu, SPI %lu MHz%s, read max %lu us, temp %.1f C\n",
                  imuS.rateHz, (unsigned long)lsm.missed(), (unsigned long)(lsm.spiHz() / 1000000),
                  lsm.polling() ? " (POLLING: INT1 not seen)" : "", (unsigned long)imuS.readUsMax, imuS.tempC);
    if (magS.available) {
      Serial.printf("Mag SEN0694: %.0f Hz, errors %lu, %s in AHRS%s\n", magS.rateHz,
                    (unsigned long)magS.failTotal, imuS.magUsed ? "used" : "NOT used",
                    magS.sameCount >= MAG_FROZEN_COUNT ? "  ** FROZEN: identical readings **" : "");
    } else {
      Serial.println(F("Mag SEN0694: NOT DETECTED (AHRS runs 6-DOF, yaw will drift)"));
    }
    Serial.printf("Attitude R/P/Y: %+.2f / %+.2f / %.2f deg\n", imuS.roll, imuS.pitch, imuS.heading);
    Serial.printf("Accel g : %+.4f %+.4f %+.4f\n", imuS.accel[0], imuS.accel[1], imuS.accel[2]);
    Serial.printf("Gyro dps: %+.3f %+.3f %+.3f\n", imuS.gyro[0], imuS.gyro[1], imuS.gyro[2]);
    Serial.printf("Mag uT  : %+.2f %+.2f %+.2f\n", imuS.mag[0], imuS.mag[1], imuS.mag[2]);
  } else {
    Serial.println(F("IMU: NOT DETECTED"));
  }
  printRcStatus();
  Serial.printf("Loop max: %lu us\n", (unsigned long)loopUsMax);

  const char* why = startBlocker(millis());
  if (!why) why = rcStartBlocker(false);
  Serial.printf("Motors: %s\n", why ? why : "ready (t / 1-4 / a / p)");
}

void printTestTelemetry() {
  if (!serialCanWrite(120)) return;
  Serial.printf("[%s] us %4u %4u %4u %4u | bat %5.2fV | |gyro| %5.1f dps | R%+5.1f P%+5.1f",
                mt.label, (unsigned)escs.pulseUs(0), (unsigned)escs.pulseUs(1), (unsigned)escs.pulseUs(2),
                (unsigned)escs.pulseUs(3), batt.volts,
                imuS.gyroNormFilt, imuS.roll, imuS.pitch);
  if (mt.rcThrottle || rcKillSwitch()) {
    Serial.printf(" | RC thr %3.0f%% ARM %s%s", rcCmd.throttle * 100.0f, rcCmd.armSwitch ? "ON" : "off",
                  rcCmd.failsafe ? " FAILSAFE" : "");
  }
  Serial.println();
}

// =====================================================================
// SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) {
  }

  // ESCs first: no signal, then the stop pulse straight away if a LiPo is
  // already connected (they arm). With USB only they get no signal until the
  // LiPo goes in (updateBattery starts it then).
  escs.beginNoSignal();
  batteryInit();
  if (readBatteryUncalibrated() >= BATT_PRESENT_V) escs.begin();
  escWatchdogTimer.begin(escWatchdogIsr, ESC_WATCHDOG_US);

  ledInit();
  setRGB(false, false, false);

  calLoad = loadCalibration(calData);
  const bool droppedOldImu = dropOldImuCalibration(calData);
  corr.begin(calData);

  // Receiver (iBUS on Serial5, pin 21)
  rcLoad = loadRcCalibration(rcCal);
  rcCalOk = (rcLoad == CalLoadResult::OK);
  rc.begin(Serial5);

  // OLED on Wire2
  Wire2.setSDA(PIN_OLED_SDA);
  Wire2.setSCL(PIN_OLED_SCL);
  Wire2.begin();
  oledAvailable = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (oledAvailable) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("FC TEST booting"));
    display.println(F("Keep quad still"));
    display.display();
  }

  // Magnetometer (SEN0694 on Wire)
  magS.available = initMagModule();
  Serial.println(magS.available ? F("SEN0694 magnetometer detected.") : F("SEN0694 magnetometer NOT detected!"));

  // SPI bus: LSM6DSO + DPS310. Keep the DPS310 deselected while the IMU starts.
  pinMode(PIN_BARO_CS, OUTPUT);
  digitalWrite(PIN_BARO_CS, HIGH);
  SPI.begin();
  const Lsm6dso::Status lsmStatus = lsm.begin(SPI, PIN_IMU_CS, PIN_IMU_INT1);
  imuS.available = (lsmStatus == Lsm6dso::Status::OK);
  if (imuS.available) {
    Serial.printf("LSM6DSO detected: SPI %lu MHz, data-ready %s.\n", (unsigned long)(lsm.spiHz() / 1000000),
                  lsm.polling() ? "NOT seen on INT1 (polling instead)" : "on INT1");
  } else {
    Serial.printf("LSM6DSO NOT working: %s\n", Lsm6dso::statusText(lsmStatus));
  }

  // Barometer
  baro.available = dps.begin_SPI(PIN_BARO_CS, &SPI);
  if (baro.available) {
    dps.configurePressure(DPS310_32HZ, DPS310_8SAMPLES);
    dps.configureTemperature(DPS310_32HZ, DPS310_8SAMPLES);
    Serial.println(F("DPS310 detected."));
  } else {
    Serial.println(F("DPS310 NOT detected!"));
  }

  // Battery
  batt.volts = corr.battery(readBatteryUncalibrated());
  batt.present = batt.volts >= BATT_PRESENT_V;
  batt.presentSinceMs = millis();

  // Gyro bias (ESCs keep getting the stop pulse meanwhile)
  if (imuS.available) runGyroBiasCal();
  resetAhrs();

  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F("TEENSY 4.1 F330 BENCH TEST"));
  Serial.println(F("================================"));
  Serial.printf("Calibration: %s\n", calLoadResultText(calLoad));
  if (droppedOldImu) {
    Serial.println(F("  ! accel/gyro/level were measured on the old IMU and are ignored."));
    Serial.println(F("    Redo FC_Calibration steps 2, 3, 1 for the LSM6DSO (mag calibration is kept)."));
  }
  if (calLoad == CalLoadResult::OK) {
    if (!corr.has(CAL_ACCEL)) Serial.println(F("  ! accel not calibrated"));
    if (!corr.has(CAL_LEVEL)) Serial.println(F("  ! level trim not set"));
    if (!corr.has(CAL_MAG)) Serial.println(F("  ! mag not calibrated: AHRS runs 6-DOF, yaw will drift"));
    if (!corr.has(CAL_BATTERY)) Serial.println(F("  ! battery uses nominal resistor values"));
    if (!corr.has(CAL_ESC)) Serial.println(F("  ! ESCs not calibrated: motor tests blocked until FC_Calibration 13 is done"));
  } else {
    Serial.println(F("  ! Run FC_Calibration first. Raw sensor values in use."));
  }
  Serial.printf("Receiver calibration: %s\n", calLoadResultText(rcLoad));
  if (rcCalOk && !rcFailsafeDetectable(rcCal)) {
    Serial.printf("  ! receiver failsafe: %s. RC throttle test disabled until fixed (FC_Calibration 11).\n",
                  rcFailsafeText(rcCal.failsafe));
  }
  if (rcKillSwitch()) Serial.printf("  RC ARM switch (CH%d) is the motor kill switch.\n", rcCal.armChannel + 1);
  Serial.printf("ESCs: PWM %lu Hz on pins %d/%d/%d/%d, stop pulse %d us %s\n", (unsigned long)ESC_PWM_HZ, PIN_ESC[0],
                PIN_ESC[1], PIN_ESC[2], PIN_ESC[3], ESC_MIN_US,
                escs.running() ? "(sending)" : "(no signal until the LiPo is connected)");
  Serial.printf("OLED: %s\n", oledAvailable ? "READY" : "NOT DETECTED");
  Serial.printf("Motor auto-start: %s\n", AUTO_START_MOTOR_TEST ? "ON" : "OFF (command + confirm)");
  Serial.println(F("REMOVE ALL PROPELLERS BEFORE ANY MOTOR TEST."));
  printHelp();

  const uint32_t nowUs = micros();
  imuS.lastTickUs = nowUs;
  imuS.lastSampleMs = millis();
  lastLoopUs = nowUs;
  windowStartMs = millis();
  rcS.framesAtWindow = rc.frames();  // don't count frames buffered during setup in the first rate
}

// =====================================================================
// LOOP
// =====================================================================
void loop() {
  const uint32_t nowUs = micros();
  const uint32_t now = millis();

  // Loop timing (worst case per second)
  const uint32_t loopUs = nowUs - lastLoopUs;
  lastLoopUs = nowUs;
  if (loopUs > loopUsMaxWindow) loopUsMaxWindow = loopUs;

  // IMU + AHRS on every LSM6DSO sample (~1.7 kHz); magnetometer read in the background
  if (imuS.available) {
    float a[3], g[3];
    if (lsm.readIfReady(a, g, &imuS.tempC)) processImuSample(a, g, micros());
  }
  serviceMag();
  serviceRc();
  escs.kick();
  if (escs.tripped()) {
    // The watchdog already forced the stop pulse from its ISR.
    if (motorsRunning()) abortTest("Loop stall: watchdog", now);
    for (int i = 0; i < 4; i++) mt.cmd[i] = 0;
    escs.clearTrip();
  }

  handleSerial(now);
  updateMotorTest(now);
  sendMotorCommands();

  if (now - lastBatteryMs >= BATTERY_PERIOD_MS) {
    lastBatteryMs = now;
    updateBattery(now);
  }

  if (now - lastBaroMs >= BARO_PERIOD_MS) {
    lastBaroMs = now;
    updateBarometer();
  }

  updateStatusLED(now);

  if (!motorsRunning() && now - lastOledMs >= OLED_PERIOD_MS) {
    lastOledMs = now;
    updateOLED(now);
  }

  if (motorsRunning()) {
    if (now - lastTelemMs >= TEST_TELEM_MS) {
      lastTelemMs = now;
      printTestTelemetry();
    }
  } else if (mt.mode == TestMode::IDLE && now - lastStatusMs >= STATUS_PERIOD_MS) {
    lastStatusMs = now;
    printStatus();
  }

  // Once-per-second statistics
  if (now - windowStartMs >= 1000) {
    const uint32_t elapsed = now - windowStartMs;
    imuS.rateHz = imuS.samplesWindow * 1000.0f / elapsed;
    imuS.samplesWindow = 0;
    magS.rateHz = magS.samplesWindow * 1000.0f / elapsed;
    magS.samplesWindow = 0;
    rcS.rateHz = (rc.frames() - rcS.framesAtWindow) * 1000.0f / elapsed;
    rcS.framesAtWindow = rc.frames();
    imuS.readUsMax = imuS.readUsMaxWindow;
    imuS.readUsMaxWindow = 0;
    loopUsMax = loopUsMaxWindow;
    loopUsMaxWindow = 0;
    windowStartMs = now;
  }
}
