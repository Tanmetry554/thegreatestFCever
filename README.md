# thegreatestFCever
Making my own FC: a Teensy 4.1 flight controller for an F330 quad.

## Sensor test + calibration (Teensy 4.1, F330)

```
thegreatestFCever/
├── libraries/FC_Common/        shared library (copy into your Arduino libraries folder)
│   └── src/FC_Common.h         pin map, EEPROM calibration record + CRC, correction pipeline
│   └── src/FC_Madgwick.h       Madgwick AHRS that takes a measured dt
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

1. Flash **FC_Calibration**. Run `2` (accel 6-point) → `3` (level) → `1` (gyro) → `4` (mag) → `5` (battery) → `6` (live check).
2. Flash **FC_SensorTest**. It loads the calibration at boot and shows `Cal G A L M B` on the OLED
   (`+` stored, `-` missing, `*` = gyro bias measured fresh at this boot).
3. Motor tests now run only on command: `t` (full), `1`–`4` (single), `a` (sweep), then `y` to confirm.
   Any key while running stops all motors.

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
| Baro reference tracking ran during motor tests too. | Only when motors are idle. It still hides slow real height changes under 0.5 m, which is fine on a bench and wrong in flight. |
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
- FC_SensorTest reads accel/gyro with `get6dofData()` and fetches the mag on every 5th sample, so it gets ~80 Hz.
- FC_Calibration samples accel/gyro with `get6dofData()` and needs at least 30 reads per capture.
- The loop blocks ~10 ms per IMU read, so DShot, battery, baro and serial all run at that pace too.

That's fine for bench testing and calibration. It is **not** enough for a quadcopter attitude loop (typically 500 Hz to 8 kHz, with
low latency). Options for the flight code, best first:
1. Use a raw IMU breakout on SPI (e.g. a bare BMI323, BMI088 or ICM-42688-P) with its data-ready interrupt.
2. Try the module's UART mode, but check that library path for delays first.
3. Experimentally reduce that `delay(10)` in your copy of the library. It may return stale or corrupted data, because the
   delay exists for the module's firmware. Verify with the live check before trusting it.
