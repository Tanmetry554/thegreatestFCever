# thegreatestFCever
Making my own FC: a Teensy 4.1 flight controller for an F330 quad.

## Sensor test + calibration (Teensy 4.1, F330)

```
thegreatestFCever/
├── libraries/FC_Common/        shared library (copy into your Arduino libraries folder)
│   └── src/FC_Common.h         pin map, EEPROM calibration record + CRC, correction pipeline
│   └── src/FC_Madgwick.h       Madgwick AHRS that takes a measured dt
│   └── src/FC_RC.h             FlySky iBUS decoder, receiver calibration record, stick decoding
├── FC_Calibration/             calibration tool, writes EEPROM
└── FC_SensorTest/              your bench test, refined, reads EEPROM
```

### Install

1. Copy `libraries/FC_Common` into your Arduino sketchbook `libraries/` folder
   (e.g. `Documents/Arduino/libraries/FC_Common`). Restart the IDE.
   PlatformIO: put it in the project's `lib/` folder.
2. Keep the libraries you already use: DShot, DFRobot_Multi_DOF_IMU, Adafruit GFX / SSD1306 / DPS310.
   The old `MadgwickAHRS` library is no longer needed.
3. Serial Monitor: 115200 baud, line ending **Newline**.

### Order of use

1. Flash **FC_Calibration**. Run `2` (accel 6-point) → `3` (level) → `1` (gyro) → `4` (mag) → `9` (mag alignment)
   → `5` (battery) → `11` (receiver) → `6` (live check) → `12` (receiver monitor).
   `10` is an optional gyro scale check (flat 360° turn, mag as reference).
2. Flash **FC_SensorTest**. It loads the calibration at boot and shows `Cal G A L M B` on the OLED
   (`+` stored, `-` missing, `*` = gyro bias measured fresh at this boot).
3. Motor tests now run only on command: `t` (full), `1`–`4` (single), `a` (sweep), `p` (RC throttle),
   then `y` to confirm. Any key while running stops all motors. Once menu 11 has set an ARM switch, that
   switch must be ON for `t`/`1`–`4`/`a`, and flipping it OFF or losing the receiver stops the motors.

The same EEPROM record is read by both sketches through `FC_Common.h`. If you ever change
`CalibrationData`, bump `CAL_VERSION`; old data is then rejected rather than misread.

### What changed in the test code, and why

| Problem in the original | Fix |
|---|---|
| **Madgwick integrated with a fixed 1/1000 s.** `ahrsFilter.begin(1000)` assumes exactly 1 kHz. The module actually delivers ~45 Hz through `get9dofData()` (see below), so every gyro step was integrated about 20x too small. | `FC_Madgwick.h` takes the measured dt each update. Verified: 90 dps for 1 s with jittered dt integrates to 90.00°. |
| **Motors spun up automatically 3 s after power-on.** Plug in a LiPo with props on and they spin. | Command + `y` confirmation. Start is refused with no LiPo, ESCs armed less than 3 s, frame tilted >30°, or frame moving. `AUTO_START_MOTOR_TEST` brings the old behaviour back if you really want it. |
| No way to stop a test. | Any serial key stops it. It also auto-aborts on gyro >150 dps, tilt change >20°, battery <9.6 V for 500 ms, or IMU lost. |
| Mag fused raw. An uncalibrated mag makes yaw meaningless and pulls roll/pitch too. The F330 bottom plate is the PDB, so motor current sits right under the sensor. | Mag is used only when calibrated, only when \|m\| is within 25% of the calibrated field, and not while motors spin (`USE_MAG_WHILE_MOTORS`). |
| `dps.readAltitude()` does a second SPI read to get a pressure you already had. | Altitude computed from the sample already read. |
| Baro reference tracking pulled the reference toward the reading whenever altitude was within 0.5 m, hiding noise and drift near the ground (why it looked steady at level and noisy when raised). | Removed. Altitude now comes from a baro + accelerometer estimator (see "Altitude estimation" below). |
| Battery pin used `INPUT`. Teensy 4 pins have a keeper circuit that skews high-impedance analog sources (your divider is ~8.7 kΩ). | `INPUT_DISABLE`, hardware averaging, EMA filter, calibration scale. |
| "USB only ≈ 5 V" LED branch. With USB only the divider sees 0 V, not 5 V, because it hangs off LiPo+. It worked by accident. | Explicit "no LiPo" state below 5 V. ESC arming timer starts when the LiPo appears. |
| DShot timing on `millis()` (±1 ms jitter). | `micros()`-based, and zero frames keep flowing during the blocking gyro cal so ESCs stay armed. Because each IMU read blocks for ~10 ms, DShot frames actually go out ~80-90 times per second, not 1 kHz. |
| IMU loop rate shown as an EMA of 1/dt. | Real successful reads per second, worst read time, error count, worst loop time. |
| Serial prints could stall the loop if the monitor stops reading. | Prints only if `availableForWrite()` has room. |

### Calibration details

- **Gyro**: 3 s still average; rejected if noise >1 dps or accel noise >0.02 g. FC_SensorTest also re-measures at every boot,
  because bias drifts with temperature. The stored value is the fallback if the quad moves during boot.
- **Accel 6-point**: per-axis offset and scale from the +1 g/−1 g readings. Orientation is auto-detected; captures more than ~6° off-axis are rejected.
- **Level**: stores the gravity direction with the assembled quad on a level surface and rotates all three sensors by the smallest rotation that maps it to +Z (no yaw).
  Redo it if you remount the board or change `BOARD_YAW_DEG` / `BOARD_FLIP_180_X`.
- **Mag**: least-squares axis-aligned ellipsoid fit (hard iron + diagonal soft iron) on up to 3000 samples, with coverage and fit-error checks.
  It doesn't model cross-axis soft iron or current-induced fields (that needs a "compassmot" style test with motors running).
- **Battery**: scale = multimeter / reading. Absorbs resistor tolerance and 3.3 V rail error.

Simulation with deliberately injected sensor errors recovered: accel bias/scale exact to 4 decimals, mag offset within 0.02 µT,
mag field 48.3 vs 48.0 µT, battery scale 1.031 vs 1.031. A corrupted EEPROM byte is detected by the CRC.

### Axis conventions (check with menu option 6)

The SEN0694 silkscreen shows **X → toward the pin header, Y → right, Z ⊗ into the board** (away from the components).
Lying flat components-up, the raw accel Z reads −1 g. `BOARD_FLIP_180_X = true` (default, in `FC_Common.h`) rotates 180° about X,
(x, y, z) → (x, −y, −z), so the frame the code uses is: **X = toward the pin header, Y = left (seen from the component side), Z = up**.
Mount the module components-up with the pin header toward the nose. If you mount it components-down, set `BOARD_FLIP_180_X = false`.

Same formulas as the Arduino MadgwickAHRS library you used before:
- The accelerometer axis pointing **up** reads **+1 g**.
- +Y side raised → **roll positive**. +X (nose) raised → **pitch negative**.
- Yaw 0° when +X (nose) points to magnetic north, increasing **counter-clockwise** seen from above
  (maths convention for a Z-up frame; verified on hardware). A phone compass counts clockwise, so
  compass heading = 360° − yaw. Phones set to true north also differ by the local declination.

If the board's X isn't the quad's nose, set `BOARD_YAW_DEG`. If the mag's axes don't line up with the IMU's
(yaw while level makes Mz swing), fix `MAG_AXIS_MAP` / `MAG_AXIS_SIGN`. Both live in `FC_Common.h`.

### Not verified — check on hardware

- Not compiled against the real Teensy core. It was compiled and simulated on a PC against stub headers that copy the API
  calls your original sketch already used (`sendThrottle(int,bool)`, `get9dofData`, `begin_SPI`, etc.).
- Whether the DFRobot library already aligns BMM350 axes to BMI323 axes. Verify with option 6.
- The DShot library's value range. The code keeps your assumption (0 = stop, 1–1999 = throttle).
- Abort thresholds (150 dps, 20°) are guesses for a props-off frame. Watch `|gyro|` in the test telemetry;
  if vibration alone gets near 150, raise it.

### Hardware recommendations

- 100 nF capacitor from pin 23 to GND at the divider. Cheap and quiets the battery reading.
- Get the magnetometer away from the F330 PDB/bottom plate (a small mast). Expect the mag to be useless near battery leads under load.
- For the real flight controller later, see the IMU rate limit below. This module is not fast enough for flight stabilisation as it stands.

## IMU rate limit (DFRobot SEN0694 library)

The DFRobot library calls `delay(10)` inside **every** I2C register read ("Allow firmware time to read sensor data").
The module has its own microcontroller between the sensors and the bus, and the delay gives it time to fetch the data.

| Call | I2C reads | Time | Max rate |
|---|---|---|---|
| `get6dofData()` (accel + gyro) | 1 | ~10 ms | ~90-95 Hz |
| `get9dofData()` (+ mag) | 2 | ~20 ms | ~45 Hz |

Raising the I2C clock to 1 MHz doesn't change this; the delay dominates. What the code does about it:
- `FC_Sen0694Fast.h` reads accel, gyro **and** mag in one 24-byte transaction (registers 0x0010–0x001B are
  contiguous), so 9-DOF costs one wait instead of two: ~96 Hz with the mag on every sample.
- The read is split into start/finish, so FC_SensorTest's loop keeps running DShot, baro and serial during the wait.
- The wait is `MAG_READ_WAIT_US` in FC_Common.h. A speed test on this module measured 7 ms as the shortest that
  still gives fresh, valid data (~127 samples/s; 1 ms and below returned corrupted data). The product page's
  6400 Hz is the BMI323 chip's internal rate, not the I2C rate.

That's fine for bench testing and calibration. It is **not** enough for a quadcopter attitude loop (typically 500 Hz to 8 kHz, with
low latency). Options for the flight code, best first:
1. Use a raw IMU breakout on SPI (e.g. a bare BMI323, BMI088 or ICM-42688-P) with its data-ready interrupt.
2. Try the module's UART mode, but check that library path for delays first.
3. Experimentally reduce that `delay(10)` in your copy of the library. It may return stale or corrupted data, because the
   delay exists for the module's firmware. Verify with the live check before trusting it.

## Altitude estimation (barometer + accelerometer)

How flight controllers do it: the barometer alone is noisy and lags when you filter it; the accelerometer reacts
instantly but drifts when integrated. So they integrate the earth-frame vertical acceleration and let the baro
correct it. INAV's `navigation_pos_estimator.c` corrects altitude, vertical speed and accelerometer bias from the
baro error; ArduPilot's pre-EKF `AP_InertialNav` used a 3rd-order complementary filter (gains 3/τ, 3/τ², 1/τ³);
PX4 and current ArduPilot use an EKF on the same principle.

`FC_AltEstimator.h` is that 3rd-order complementary filter: states altitude, vertical speed, accel bias.
Vertical acceleration = accel · (AHRS up vector) − 1 g. `ALT_TIME_CONSTANT_S` = 2 s by default: smaller trusts the
baro more (noisier, less drift), larger trusts the accelerometer more (smoother, more sensitive to vibration).

Simulated 1 m hand lift (baro noise ~3.5 cm, accel noise and bias at measured levels):

| | Noise at rest | Worst error during lift + hold |
|---|---|---|
| Old baro-only smoothing | ~1 cm | 25.7 cm (lags the movement) |
| Fused, τ = 2 s | ~0.6 cm | 2.3 cm |

Real air movement (drafts, your hand, prop wash) isn't in the simulation, so expect smaller gains on hardware.
Practical notes:
- Leave the quad still for ~15 s after boot so the estimator learns the accelerometer bias.
- `z` re-zeroes the baro and resets the estimator.
- Real FCs cover the baro with open-cell foam to block prop wash and light, and keep it out of direct airflow.
- With motors running, vibration reaches the accelerometer; if the fused altitude wanders under throttle, increase
  the IMU's isolation (soft mount) before lowering τ.

## LSM6DSO (new primary IMU) bring-up

SmartElex LSM6DSO breakout on SPI, shared with the DPS310:
3V3 → 3.3V, GND → GND, SCL → 13, SDA → 11, SDO → 12, **CS → 34**, **INT1 → 22** (no pull-up).
Board prep: cut the `0x6B/0x6A` jumper (required: it ties SDO to 3.3V) and the `I2C` pull-up jumper (recommended).

`FC_LSM6DSO_Test` is a standalone check: WHO_AM_I (0x6C) with a diagnosis if it fails, the fastest reliable
SPI clock (10/4/1 MHz), configuration write + read-back, and 1.66 kHz data-ready sampling on INT1 with
rate / missed samples / interval jitter / gyro noise / accel / temperature printed every second.
Config: gyro and accel 1.66 kHz, ±2000 dps, ±16 g, gyro LPF1 ~221 Hz, BDU on, I2C/I3C off, pulsed data-ready.

## Current sensor setup (LSM6DSO + SEN0694 magnetometer)

- **Accel/gyro: LSM6DSO** on SPI (`FC_LSM6DSO.h`), ~1.7 kHz on its data-ready interrupt. FC_SensorTest runs the
  AHRS, the safety checks and the altitude estimator on every sample.
- **Magnetometer: SEN0694** on I2C, read in the background (~95 Hz). Its own accel/gyro are no longer used.
  Readings older than 100 ms are not fused.
- **Mag alignment:** the mag is on a different board, so `MAG_AXIS_MAP`/`MAG_AXIS_SIGN` in FC_Common.h map its raw
  axes onto the LSM6DSO's. The default `{0,1,2}` / `{1,-1,-1}` is a 180° turn about X, correct when both boards
  are components-up with their X arrows pointing the same way. **FC_Calibration menu 9** measures it: rotate the quad
  in all directions; the gyro tracks the rotation, and the mapping that keeps the Earth's field constant wins
  (all 24 possibilities scored; it refuses if the motion didn't cover enough axes to decide).
- **Calibration records:** a flag marks gyro/accel/level as measured on the LSM6DSO. Records from the old IMU keep
  their mag and battery calibration; their gyro/accel/level are cleared and must be redone (2, 3, 1).
- Bench note: the OLED refresh blocks the loop ~25 ms, so idle status shows some missed IMU samples. The AHRS uses
  measured time between samples, and the OLED is off while motors run.

## Receiver (FlySky FS-i6, iBUS, 10 channels)

**Wiring** (receiver's iBUS **SERVO** port, not SENS):

| Receiver | Teensy 4.1 |
|---|---|
| signal | **pin 21** (Serial5 RX) |
| + (5 V) | 5 V from the same BEC that powers the Teensy (receiver needs 4.0-6.5 V) |
| − | GND |

Teensy pins are **not 5 V tolerant**. iBUS from FlySky receivers is normally 3.3 V, but measure it before
connecting: receiver powered and bound, DC voltage from signal to GND must be ≤ 3.3 V. If it's higher,
put a divider in the signal line (1 kΩ series, 2 kΩ to GND).

**Transmitter:** SYSTEM > RX setup > Output mode > Serial = **i-BUS**. Assign switches to CH5-CH10
(10-channel mod: FUNCTIONS SETUP > Aux. channels). Remove any mixes.

**FC_Calibration menu 11** (stored in its own EEPROM record at address 256, so it never invalidates the
sensor calibration):
1. Rest position (sticks centred, throttle down, switches off).
2. Full travel of every stick/switch/knob: per-channel min/max.
3. Throttle up, roll right, pitch forward, yaw right: finds each stick's channel and direction (any
   order, reversed channels handled). Refuses if another channel moves with it (a mix).
4. ARM switch: flip the one you want; threshold is ¾ of the way to ARMED, so a 3-position switch's
   middle counts as OFF.
5. Failsafe test: switch the transmitter OFF. iBUS has no failsafe flag, so the tool records what the
   receiver actually does:
   - stops sending frames → detected after 100 ms (good)
   - sends a throttle value below the normal range → detected by threshold (good)
   - **keeps sending the last values → undetectable.** The tool prints how to set a throttle failsafe on
     the FS-i6 below the normal low end; the RC throttle test stays disabled until it's fixed.

**Menu 12** shows the live channels, frame rate, decoded sticks and the ARM switch.

**FC_SensorTest:** the status shows frame rate, bad frames, CH1-10 and decoded sticks. The ARM switch is a
motor kill switch (see above). `p` = RC throttle test: with the ARM switch OFF and throttle down send `p`,
`y`, then flip ARM ON with throttle below 5 %; the stick drives all four motors up to `RC_TEST_MAX_COMMAND`
(400 of 1999). ARM OFF ends it; signal loss, tilt, rotation, low battery, any key or a 2-minute limit stop it.
