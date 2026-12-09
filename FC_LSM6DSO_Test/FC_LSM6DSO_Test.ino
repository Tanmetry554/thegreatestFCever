// =====================================================================
// FC_LSM6DSO_Test.ino  —  standalone bring-up test for the LSM6DSO (SPI)
//
// Wiring (Teensy 4.1):
//   LSM6DSO 3V3 -> 3.3V      GND  -> GND
//           SCL -> 13 (SCK)  SDA  -> 11 (MOSI)   SDO -> 12 (MISO)
//           CS  -> 34        INT1 -> 22
// Board prep: cut the 0x6B/0x6A jumper (required for SPI) and the I2C
// pull-up jumper (recommended).
// SPI mode 0: confirmed working on hardware, and the DPS310 library uses mode 0
// too, so the shared bus never changes clock polarity between devices.
//
// Serial Monitor 115200. Put the board flat, components up, and keep it still
// for the noise numbers; tilt it to see the accel follow.
//
// What it checks:
//   1. WHO_AM_I = 0x6C (with a diagnosis if not)
//   2. fastest reliable SPI clock (10 / 4 / 1 MHz)
//   3. configuration written and read back
//   4. data-ready interrupt on INT1: rate, missed samples, timing jitter
//   5. gyro noise / bias, accel magnitude, temperature
// =====================================================================

#include <Arduino.h>
#include <SPI.h>

// ---------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------
constexpr uint8_t PIN_IMU_CS   = 34;
constexpr uint8_t PIN_IMU_INT1 = 22;
constexpr uint8_t PIN_BARO_CS  = 10;  // DPS310 shares the SPI bus: keep it deselected

// ---------------------------------------------------------------------
// LSM6DSO registers (datasheet DS12140 rev 2, section 8/9)
// ---------------------------------------------------------------------
constexpr uint8_t REG_COUNTER_BDR_REG1 = 0x0B;
constexpr uint8_t REG_INT1_CTRL        = 0x0D;
constexpr uint8_t REG_WHO_AM_I         = 0x0F;
constexpr uint8_t REG_CTRL1_XL         = 0x10;
constexpr uint8_t REG_CTRL2_G          = 0x11;
constexpr uint8_t REG_CTRL3_C          = 0x12;
constexpr uint8_t REG_CTRL4_C          = 0x13;
constexpr uint8_t REG_CTRL6_C          = 0x15;
constexpr uint8_t REG_CTRL9_XL         = 0x18;
constexpr uint8_t REG_STATUS           = 0x1E;
constexpr uint8_t REG_OUT_TEMP_L       = 0x20;  // 0x20..0x2D: temp, gyro XYZ, accel XYZ

constexpr uint8_t WHO_AM_I_VALUE = 0x6C;

// Configuration (see the comment next to each value)
constexpr uint8_t CFG_CTRL3_C  = 0x44;  // BDU=1 (no mixed bytes), IF_INC=1 (burst reads)
constexpr uint8_t CFG_CTRL4_C  = 0x0E;  // DRDY_MASK=1, I2C_disable=1, LPF1_SEL_G=1
constexpr uint8_t CFG_CTRL9_XL = 0xE2;  // default DEN bits + I3C_disable=1
constexpr uint8_t CFG_CTRL6_C  = 0x01;  // FTYPE=001: gyro LPF1 ~221 Hz at 1.66 kHz; accel high-performance
constexpr uint8_t CFG_CTRL1_XL = 0x84;  // accel ODR 1.66 kHz, +/-16 g
constexpr uint8_t CFG_CTRL2_G  = 0x8C;  // gyro ODR 1.66 kHz, +/-2000 dps
constexpr uint8_t CFG_BDR_REG1 = 0x80;  // dataready_pulsed: 75 us pulse per sample
constexpr uint8_t CFG_INT1     = 0x02;  // INT1_DRDY_G: gyro data-ready on INT1

constexpr float GYRO_DPS_PER_LSB = 0.070f;     // 70 mdps/LSB at +/-2000 dps
constexpr float ACCEL_G_PER_LSB  = 0.000488f;  // 0.488 mg/LSB at +/-16 g
constexpr float NOMINAL_RATE_HZ  = 1666.0f;

// ---------------------------------------------------------------------
// SPI access
// ---------------------------------------------------------------------
uint32_t spiHz = 1000000;

void imuRead(uint8_t reg, uint8_t* buf, uint8_t len) {
  SPI.beginTransaction(SPISettings(spiHz, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(0x80 | reg);  // bit 7 = read
  for (uint8_t i = 0; i < len; i++) buf[i] = SPI.transfer(0x00);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
}

uint8_t imuRead8(uint8_t reg) {
  uint8_t v = 0;
  imuRead(reg, &v, 1);
  return v;
}

void imuWrite8(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(SPISettings(spiHz, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg & 0x7F);  // bit 7 = 0: write
  SPI.transfer(val);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
}

// ---------------------------------------------------------------------
// Data-ready interrupt
// ---------------------------------------------------------------------
volatile uint32_t isrCount = 0;
volatile uint32_t isrLastUs = 0;
volatile uint32_t isrDtMin = 0xFFFFFFFF, isrDtMax = 0;

void onDataReady() {
  const uint32_t now = micros();
  if (isrCount > 0) {
    const uint32_t dt = now - isrLastUs;
    if (dt < isrDtMin) isrDtMin = dt;
    if (dt > isrDtMax) isrDtMax = dt;
  }
  isrLastUs = now;
  isrCount++;
}

// ---------------------------------------------------------------------
// Bring-up helpers
// ---------------------------------------------------------------------
void halt(const char* msg) {
  Serial.println();
  Serial.print(F("STOPPED: "));
  Serial.println(msg);
  while (true) {
    delay(1000);
  }
}

// ---------------------------------------------------------------------
// Wiring diagnostics (run before the SPI peripheral owns the pins)
// ---------------------------------------------------------------------
constexpr uint8_t DIAG_PIN_MOSI = 11;
constexpr uint8_t DIAG_PIN_MISO = 12;
constexpr uint8_t DIAG_PIN_SCK  = 13;

// With every chip deselected nothing should drive MISO, so it must follow the
// Teensy's own weak pull-up and pull-down. Returns 0 = OK (floating),
// 1 = stuck low (shorted to GND), 2 = stuck high (tied to 3.3V / driven).
int misoLineTest() {
  digitalWrite(PIN_IMU_CS, HIGH);
  digitalWrite(PIN_BARO_CS, HIGH);
  pinMode(DIAG_PIN_MISO, INPUT_PULLUP);
  delay(2);
  const int withPullUp = digitalRead(DIAG_PIN_MISO);
  pinMode(DIAG_PIN_MISO, INPUT_PULLDOWN);
  delay(2);
  const int withPullDown = digitalRead(DIAG_PIN_MISO);
  pinMode(DIAG_PIN_MISO, INPUT);
  if (withPullUp == LOW) return 1;
  if (withPullDown == HIGH) return 2;
  return 0;
}

// Slow bit-banged SPI read (mode 0, like the hardware reads) on any pins,
// used to find swapped wires.
uint8_t bitBangRead(uint8_t sck, uint8_t mosi, uint8_t reg) {
  pinMode(sck, OUTPUT);
  pinMode(mosi, OUTPUT);
  pinMode(DIAG_PIN_MISO, INPUT);
  digitalWrite(sck, LOW);  // mode 0: clock idles low
  digitalWrite(PIN_IMU_CS, LOW);
  delayMicroseconds(5);
  const uint8_t cmd = 0x80 | reg;
  for (int i = 7; i >= 0; i--) {  // address byte: chip samples on the rising edge
    digitalWrite(mosi, (cmd >> i) & 1);
    delayMicroseconds(5);
    digitalWrite(sck, HIGH);
    delayMicroseconds(5);
    digitalWrite(sck, LOW);  // after the 8th falling edge the chip drives the first data bit
  }
  uint8_t v = 0;
  for (int i = 7; i >= 0; i--) {  // data byte
    delayMicroseconds(5);
    digitalWrite(sck, HIGH);
    delayMicroseconds(2);
    v |= (digitalRead(DIAG_PIN_MISO) ? 1 : 0) << i;
    delayMicroseconds(3);
    digitalWrite(sck, LOW);
  }
  digitalWrite(PIN_IMU_CS, HIGH);
  return v;
}

void diagnoseWhoAmI(uint8_t v, int lineState) {
  Serial.printf("WHO_AM_I read 0x%02X, expected 0x%02X.\n", v, WHO_AM_I_VALUE);
  if (lineState == 1) {
    Serial.println(F("The data line (SDO -> pin 12) is shorted to GND. Most likely the middle pad of the"));
    Serial.println(F("0x6B/0x6A jumper is bridged to the 0x6A side (GND). Clean the gap between those"));
    Serial.println(F("two pads; SDO <-> GND must read open on a multimeter."));
    return;
  }
  if (lineState == 2 && v == 0xFF) {
    Serial.println(F("The data line (SDO -> pin 12) is held high. Either the 0x6B side of the address"));
    Serial.println(F("jumper isn't fully cut (SDO <-> 3V3 must read open), or the chip isn't answering"));
    Serial.println(F("and a pull-up elsewhere on the bus (e.g. the DPS310 board) holds the line high."));
  }

  // The line is free, so the chip just isn't answering. Try bit-banged reads
  // with normal and swapped clock/data wiring.
  SPI.end();
  const uint8_t normal  = bitBangRead(DIAG_PIN_SCK, DIAG_PIN_MOSI, REG_WHO_AM_I);
  const uint8_t swapped = bitBangRead(DIAG_PIN_MOSI, DIAG_PIN_SCK, REG_WHO_AM_I);
  Serial.printf("Slow test reads: normal wiring 0x%02X, SCL/SDA swapped 0x%02X\n", normal, swapped);
  if (swapped == WHO_AM_I_VALUE) {
    Serial.println(F("The chip answers with clock and data SWAPPED: the board's SCL wire is on pin 11"));
    Serial.println(F("and SDA on pin 13. Swap them: SCL -> 13, SDA -> 11."));
  } else if (normal == WHO_AM_I_VALUE) {
    Serial.println(F("The chip answers slowly with the correct wiring, but not at full SPI speed."));
    Serial.println(F("Likely long/loose wires or a weak joint on SCL. Paste this output back."));
  } else {
    Serial.println(F("The chip doesn't answer with either wiring, so it isn't seeing the messages."));
    Serial.println(F("Check with a multimeter: Teensy 34 <-> CS, 13 <-> SCL, 11 <-> SDA, 12 <-> SDO"));
    Serial.println(F("(each should beep), resolder the header joints, and measure ~3.3V between the"));
    Serial.println(F("board's 3V3 and GND pins while powered."));
  }
}

// Reads WHO_AM_I n times at the current clock; true if every read is correct.
bool whoAmIStable(int n) {
  for (int i = 0; i < n; i++) {
    if (imuRead8(REG_WHO_AM_I) != WHO_AM_I_VALUE) return false;
  }
  return true;
}

bool writeAndVerify(uint8_t reg, uint8_t val, const char* name) {
  imuWrite8(reg, val);
  delayMicroseconds(50);
  const uint8_t back = imuRead8(reg);
  const bool ok = (back == val);
  Serial.printf("  %-18s wrote 0x%02X read 0x%02X  %s\n", name, val, back, ok ? "OK" : "MISMATCH");
  return ok;
}

// ---------------------------------------------------------------------
// Statistics
// ---------------------------------------------------------------------
struct Stats {
  uint32_t n;
  double g[3], g2[3], a[3];
  float tempC;
  uint32_t readUsMax;
};
Stats st = {};

void resetStats() {
  st = Stats{};
}

uint32_t lastServed = 0, missed = 0, windowStartMs = 0, polledSamples = 0;

// Start counting from now, so pulses during setup's interrupt check don't
// show up as missed samples and the first window isn't stretched by setup.
void startMeasuring() {
  noInterrupts();
  lastServed = isrCount;
  isrDtMin = 0xFFFFFFFF;
  isrDtMax = 0;
  interrupts();
  missed = 0;
  polledSamples = 0;
  windowStartMs = millis();
  resetStats();
}

// ---------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {
  }
  Serial.println(F("\n=== LSM6DSO SPI bring-up test ==="));

  pinMode(PIN_BARO_CS, OUTPUT);
  digitalWrite(PIN_BARO_CS, HIGH);  // DPS310 off the bus
  pinMode(PIN_IMU_CS, OUTPUT);
  digitalWrite(PIN_IMU_CS, HIGH);
  pinMode(PIN_IMU_INT1, INPUT);     // no pull-up: INT1 must be low at power-up
  delay(50);                        // datasheet turn-on time: 35 ms

  // 0) Line checks before the SPI peripheral takes the pins
  if (digitalRead(PIN_IMU_INT1) == HIGH) {
    Serial.println(F("Note: INT1 (pin 22) is HIGH at start-up. The datasheet needs it low or floating at"));
    Serial.println(F("power-on; check nothing pulls pin 22 up."));
  }
  const int lineState = misoLineTest();
  Serial.printf("Data line (SDO -> 12) with chip deselected: %s\n",
                lineState == 0   ? "free (OK)"
                : lineState == 1 ? "STUCK LOW (shorted to GND?)"
                                 : "held high (fine if another board on the bus has a pull-up)");
  SPI.begin();

  // 1) Talk to it at a safe 1 MHz first
  spiHz = 1000000;
  const uint8_t id = imuRead8(REG_WHO_AM_I);
  if (id != WHO_AM_I_VALUE) {
    diagnoseWhoAmI(id, lineState);
    halt("fix the problem above and reset");
  }
  Serial.println(F("WHO_AM_I = 0x6C at 1 MHz: chip found."));

  // 2) Fastest reliable clock
  const uint32_t speeds[] = {10000000, 4000000, 1000000};
  for (uint32_t hz : speeds) {
    spiHz = hz;
    if (whoAmIStable(500)) break;
    Serial.printf("  %lu MHz: errors, trying slower\n", (unsigned long)(hz / 1000000));
  }
  Serial.printf("SPI clock: %lu MHz (500/500 reads correct)\n", (unsigned long)(spiHz / 1000000));
  if (spiHz < 10000000) {
    Serial.println(F("  Below 10 MHz usually means long or loose SPI wires. Fine for testing."));
  }

  // 3) Reset and configure
  imuWrite8(REG_CTRL3_C, 0x01);  // SW_RESET
  uint32_t ts = millis();
  while ((imuRead8(REG_CTRL3_C) & 0x01) && millis() - ts < 100) {
  }
  delay(10);
  if (imuRead8(REG_WHO_AM_I) != WHO_AM_I_VALUE) halt("chip did not come back after reset");

  Serial.println(F("Configuration:"));
  bool ok = true;
  ok &= writeAndVerify(REG_CTRL3_C, CFG_CTRL3_C, "CTRL3_C (BDU,INC)");
  ok &= writeAndVerify(REG_CTRL4_C, CFG_CTRL4_C, "CTRL4_C (I2C off)");
  ok &= writeAndVerify(REG_CTRL9_XL, CFG_CTRL9_XL, "CTRL9_XL (I3C off)");
  ok &= writeAndVerify(REG_CTRL6_C, CFG_CTRL6_C, "CTRL6_C (gyro LPF)");
  ok &= writeAndVerify(REG_CTRL1_XL, CFG_CTRL1_XL, "CTRL1_XL (accel)");
  ok &= writeAndVerify(REG_CTRL2_G, CFG_CTRL2_G, "CTRL2_G (gyro)");
  ok &= writeAndVerify(REG_COUNTER_BDR_REG1, CFG_BDR_REG1, "BDR_REG1 (pulsed)");
  ok &= writeAndVerify(REG_INT1_CTRL, CFG_INT1, "INT1_CTRL (DRDY_G)");
  if (!ok) halt("a setting didn't stick: check wiring, try shorter wires");

  // 4) Interrupt
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT1), onDataReady, RISING);
  uint8_t dump[14];
  imuRead(REG_OUT_TEMP_L, dump, sizeof(dump));  // clear any pending data
  delay(200);
  if (isrCount == 0) {
    Serial.println(F("WARNING: no data-ready pulses on pin 22. Check INT1 -> 22."));
    Serial.printf("  STATUS_REG = 0x%02X (bit1 = new gyro data; if set, the chip is running)\n",
                  imuRead8(REG_STATUS));
    Serial.println(F("  Continuing by polling STATUS_REG instead."));
  } else {
    Serial.printf("Data-ready interrupt working (%lu pulses in 200 ms).\n", (unsigned long)isrCount);
  }

  Serial.println(F("\nFlat & still, components up: expect gyro ~0 (bias up to ~1 dps), noise ~0.05-0.15 dps,"));
  Serial.println(F("accel Z ~ +1.00 g. Tilt it and watch the accel follow.\n"));
  startMeasuring();
}

void readSample() {
  uint8_t b[14];
  const uint32_t t0 = micros();
  imuRead(REG_OUT_TEMP_L, b, sizeof(b));
  const uint32_t readUs = micros() - t0;
  if (readUs > st.readUsMax) st.readUsMax = readUs;

  const int16_t rt = (int16_t)(b[0] | (b[1] << 8));
  float g[3], a[3];
  for (int i = 0; i < 3; i++) {
    g[i] = (int16_t)(b[2 + 2 * i] | (b[3 + 2 * i] << 8)) * GYRO_DPS_PER_LSB;
    a[i] = (int16_t)(b[8 + 2 * i] | (b[9 + 2 * i] << 8)) * ACCEL_G_PER_LSB;
  }
  st.n++;
  for (int i = 0; i < 3; i++) {
    st.g[i] += g[i];
    st.g2[i] += (double)g[i] * g[i];
    st.a[i] += a[i];
  }
  st.tempC = 25.0f + rt / 256.0f;
}

void loop() {
  const uint32_t count = isrCount;  // 32-bit read is atomic on the Teensy 4
  if (count != lastServed) {
    if (count - lastServed > 1) missed += count - lastServed - 1;
    lastServed = count;
    readSample();
  } else if (count == 0 && (imuRead8(REG_STATUS) & 0x02)) {
    readSample();  // fallback when INT1 isn't wired
    polledSamples++;
  }

  if (millis() - windowStartMs >= 1000) {
    const float sec = (millis() - windowStartMs) / 1000.0f;
    windowStartMs = millis();
    if (st.n == 0) {
      Serial.println(F("No samples this second."));
      return;
    }
    float gm[3], gs[3], am[3];
    for (int i = 0; i < 3; i++) {
      gm[i] = st.g[i] / st.n;
      gs[i] = sqrt(fmax(0.0, st.g2[i] / st.n - (double)gm[i] * gm[i]));
      am[i] = st.a[i] / st.n;
    }
    const float an = sqrtf(am[0] * am[0] + am[1] * am[1] + am[2] * am[2]);
    noInterrupts();
    const uint32_t dmin = isrDtMin, dmax = isrDtMax;
    isrDtMin = 0xFFFFFFFF;
    isrDtMax = 0;
    interrupts();

    Serial.printf("rate %4.0f Hz (nominal %.0f)  missed %lu  ", st.n / sec, NOMINAL_RATE_HZ, (unsigned long)missed);
    if (polledSamples) Serial.print(F("[POLLING: INT1 not seen]  "));
    else Serial.printf("INT dt %lu-%lu us  ", (unsigned long)dmin, (unsigned long)dmax);
    Serial.printf("read %lu us  temp %.1f C\n", (unsigned long)st.readUsMax, st.tempC);
    Serial.printf("  gyro dps  mean %+6.2f %+6.2f %+6.2f   noise %.3f %.3f %.3f\n",
                  gm[0], gm[1], gm[2], gs[0], gs[1], gs[2]);
    Serial.printf("  accel g   %+.3f %+.3f %+.3f   |a| %.3f\n", am[0], am[1], am[2], an);
    resetStats();
    polledSamples = 0;
  }
}
