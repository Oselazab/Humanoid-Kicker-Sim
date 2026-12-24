// Bench test for the Humanoid_vB_BuckModules carrier board (v2 and v3 share this pinout).
//
// Board: NodeMCU-32S (or ESP32 Dev Module), Arduino ESP32 core 3.x or 4.x, no libraries.
// Serial Monitor: 115200 baud, line ending "Newline".
//
// The automatic test runs at power-up and never moves a servo. It checks the I2C lines,
// PCA9685, OE line, ADXL345, battery divider, both 74HC4051 wiper muxes and Wi-Fi, and
// prints PASS / WARN / FAIL with the parts to look at. Most of it works on USB power alone.
// Servos move only on a typed command, one at a time. Type h for the commands.
//
// Vnn numbers are the wire vias on the map in v3_bench_debug_sheet.pdf (v3 board only).

#include <WiFi.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_system.h>
#include <math.h>

// ---- Board pins (same as humanoid_kicker_esp32/config.h) ---------------------
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define PIN_PCA_OE      4      // active LOW, 10k pull-up R_OE
#define PIN_STAT_LED    2
#define PIN_VBAT_SENSE  34     // 47k/12k
#define PIN_MUX_S0      25
#define PIN_MUX_S1      26
#define PIN_MUX_S2      27
#define PIN_MUXA_Z      32
#define PIN_MUXB_Z      33
#define ADDR_PCA9685    0x40
#define ADDR_ADXL345    0x53

// ---- Limits --------------------------------------------------------------------
#define VBAT_SCALE        (59.0f / 12.0f)
#define VBAT_PRESENT_V    2.0f     // below: USB power only
#define VBAT_LOW_V        9.9f     // 3S pack: no servo test below this
#define VBAT_CUTOFF_V     9.0f     // outputs off if it sags to this
#define VBAT_MAX_V        12.8f
#define WIPER_LIVE_MIN_MV 250      // the ESP32 ADC reads about 140 mV for 0 V
#define WIPER_LIVE_MAX_MV 3100
#define SERVO_MIN_US      600
#define SERVO_MAX_US      2400
#define SERVO_TEST_US     150      // t<n> moves this far to each side (about 13 deg)
#define SERVO_US_PER_S    400      // ramp speed, about 36 deg/s
#define WIPER_MV_CENTRE   1664.0f  // expected at 1500 us with a 5.8 V servo rail
#define WIPER_MV_PER_US   1.33f

#define N_CH 12
#define PCA_US_TO_TICKS   (25.0f / 122.0f)   // 25 MHz, prescale 121 (50 Hz)

static int nPass = 0, nWarn = 0, nFail = 0;
static bool pcaOk = false, accOk = false, outputsOn = false, liveView = false;
static bool abortFlag = false;
static float heldUs[N_CH];              // pulse now on each channel, 0 = off
static char line[24]; static uint8_t lineLen = 0; static bool lineReady = false;

// ---------- reporting ----------
static void result(const char* tag, int& counter, const char* fmt, va_list ap) {
  char msg[200]; vsnprintf(msg, sizeof(msg), fmt, ap);
  counter++;
  Serial.printf("[%s] %s\n", tag, msg);
}
static void pass(const char* fmt, ...) { va_list a; va_start(a, fmt); result("PASS", nPass, fmt, a); va_end(a); }
static void warn(const char* fmt, ...) { va_list a; va_start(a, fmt); result("WARN", nWarn, fmt, a); va_end(a); }
static void fail(const char* fmt, ...) { va_list a; va_start(a, fmt); result("FAIL", nFail, fmt, a); va_end(a); }

// ---------- I2C ----------
static bool i2cWrite(uint8_t addr, uint8_t reg, const uint8_t* d, size_t n) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(d, n);
  return Wire.endTransmission() == 0;
}
static bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t v) { return i2cWrite(addr, reg, &v, 1); }
static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}
static bool i2cPresent(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }

// ---------- servo outputs ----------
static void allOff() {
  digitalWrite(PIN_PCA_OE, HIGH);                    // hardware off first
  outputsOn = false;
  for (int c = 0; c < N_CH; c++) heldUs[c] = 0;
  if (pcaOk) i2cWrite8(ADDR_PCA9685, 0xFD, 0x10);    // ALL_LED full off
}

static bool setPulse(int ch, float us) {
  uint16_t off = (uint16_t)lroundf(us * PCA_US_TO_TICKS);
  uint8_t b[4] = {0, 0, (uint8_t)(off & 0xFF), (uint8_t)(off >> 8)};
  if (!i2cWrite(ADDR_PCA9685, 0x06 + 4 * ch, b, 4)) { allOff(); return false; }
  heldUs[ch] = us;
  return true;
}

// ---------- serial input ----------
// x stops at once, even in the middle of a servo test.
static void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'x' || c == 'X') {
      allOff(); abortFlag = true; liveView = false; lineLen = 0;
      Serial.println("outputs OFF");
    } else if (c == '\n' || c == '\r') {
      if (lineLen) { line[lineLen] = 0; lineReady = true; lineLen = 0; }
    } else if (c >= ' ' && c < 127 && lineLen < sizeof(line) - 1) {
      line[lineLen++] = (char)c;
    }
  }
}

// Wait without blocking serial input. False if the user pressed x.
static bool waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { pollSerial(); if (abortFlag) return false; yield(); }
  return !abortFlag;
}

// ---------- analog ----------
static int readMv(uint8_t pin, int samples = 16) {
  uint32_t sum = 0;
  for (int i = 0; i < samples; i++) sum += analogReadMilliVolts(pin);
  return sum / samples;
}
static float readVbat() { return readMv(PIN_VBAT_SENSE, 32) / 1000.0f * VBAT_SCALE; }

static void muxSelect(int y) {
  digitalWrite(PIN_MUX_S0, y & 1); digitalWrite(PIN_MUX_S1, (y >> 1) & 1); digitalWrite(PIN_MUX_S2, (y >> 2) & 1);
  delayMicroseconds(20);
}
static uint8_t muxPin(int m) { return m ? PIN_MUXB_Z : PIN_MUXA_Z; }
static int readWiper(int ch) { muxSelect(ch % 6); return readMv(muxPin(ch / 6)); }
static bool wiperLive(int mv) { return mv >= WIPER_LIVE_MIN_MV && mv <= WIPER_LIVE_MAX_MV; }

// ---------- automatic tests ----------
static void testReset() {
  esp_reset_reason_t r = esp_reset_reason();
  if (r == ESP_RST_BROWNOUT) warn("last reset was a BROWNOUT: the 5 V logic supply sagged. Check J_BK5_OUT, C_5V_BULK, USB cable");
  else if (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) warn("last reset was a crash or watchdog (reason %d)", (int)r);
  else pass("ESP32 running, %lu MHz, normal reset", (unsigned long)getCpuFrequencyMhz());
}

// Returns false when the bus cannot work at all.
static bool testI2cLines() {
  bool ok = true;
  const uint8_t pins[2] = {PIN_I2C_SDA, PIN_I2C_SCL};
  const char* names[2] = {"SDA (GPIO21)", "SCL (GPIO22)"};
  for (int i = 0; i < 2; i++) {
    pinMode(pins[i], INPUT_PULLUP); delayMicroseconds(200);
    if (!digitalRead(pins[i])) { fail("%s is stuck LOW: short to GND or a module holding it", names[i]); ok = false; continue; }
    pinMode(pins[i], INPUT_PULLDOWN); delayMicroseconds(200);
    if (digitalRead(pins[i])) pass("%s idles high, module pull-ups present", names[i]);
    else warn("%s has no external pull-up: PCA9685/ADXL345 unplugged or 3V3 not reaching them (V17 V36 V37 V41)", names[i]);
  }
  if (ok) {
    pinMode(PIN_I2C_SCL, INPUT_PULLUP);
    pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN); digitalWrite(PIN_I2C_SDA, LOW); delayMicroseconds(200);
    if (!digitalRead(PIN_I2C_SCL)) { fail("SDA and SCL are shorted together"); ok = false; }
    digitalWrite(PIN_I2C_SDA, HIGH);
  }
  pinMode(PIN_I2C_SDA, INPUT_PULLUP); pinMode(PIN_I2C_SCL, INPUT_PULLUP);
  return ok;
}

static void scanI2c() {
  Serial.print("       I2C devices:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) if (i2cPresent(a)) { Serial.printf(" 0x%02X", a); n++; }
  Serial.println(n ? "   (expected 0x40 and 0x53; 0x70 is the PCA9685 all-call address)" : " none");
}

static void testPca() {
  pcaOk = false;
  if (!i2cPresent(ADDR_PCA9685)) { fail("PCA9685 0x40 missing: check J_PCA_CTRL wires (1 GND, 2 OE, 3 SCL, 4 SDA, 5 VCC), 3V3 via V17 V36 V37 V41"); return; }
  uint8_t pre = 0; bool ok = true;
  ok &= i2cWrite8(ADDR_PCA9685, 0xFD, 0x10);         // all outputs off
  ok &= i2cWrite8(ADDR_PCA9685, 0x00, 0x10);         // sleep, needed to set the prescaler
  ok &= i2cWrite8(ADDR_PCA9685, 0xFE, 121);          // 50 Hz
  ok &= i2cWrite8(ADDR_PCA9685, 0x01, 0x04);         // totem pole, LOW while OE is high
  ok &= i2cWrite8(ADDR_PCA9685, 0x00, 0x20);         // wake, auto-increment
  delayMicroseconds(1000);
  ok &= i2cRead(ADDR_PCA9685, 0xFE, &pre, 1);
  if (!ok || pre != 121) { fail("PCA9685 answers but registers read back wrong (prescale %u, expected 121): bad I2C joint", pre); return; }
  int errors = 0;                                    // register stress test, outputs stay off (OE high)
  for (int i = 0; i < 200; i++) {
    uint8_t w = (uint8_t)(i * 37), r = 0;
    if (!i2cWrite8(ADDR_PCA9685, 0x42, w) || !i2cRead(ADDR_PCA9685, 0x42, &r, 1) || r != w) errors++;   // unused output 15
  }
  ok = i2cWrite8(ADDR_PCA9685, 0xFD, 0x10);
  if (errors || !ok) { fail("PCA9685: %d of 200 register writes failed: loose jumper or weak pull-ups", errors); return; }
  pcaOk = true;
  pass("PCA9685 0x40: 200 register writes read back correctly at 400 kHz");
}

// Runs after testPca so that the PCA9685 outputs are known to be off.
static void testOe() {
  if (!pcaOk) { warn("OE line skipped: PCA9685 not ready"); return; }
  pinMode(PIN_PCA_OE, INPUT);                        // released: R_OE alone must hold it high
  delayMicroseconds(1000);
  int mv = readMv(PIN_PCA_OE);                       // ADC2, usable only while Wi-Fi is off
  pinMode(PIN_PCA_OE, OUTPUT); digitalWrite(PIN_PCA_OE, LOW); delayMicroseconds(100);
  bool low = !digitalRead(PIN_PCA_OE);
  digitalWrite(PIN_PCA_OE, HIGH); delayMicroseconds(100);
  bool high = digitalRead(PIN_PCA_OE);
  if (!low || !high) fail("OE (GPIO4) cannot be driven %s: short on PCA_OE", !low ? "low" : "high");
  else if (mv > 2400) pass("OE (GPIO4) pulled up to %.2f V by R_OE, servos stay off at boot", mv / 1000.0f);
  else if (mv > 1000) warn("OE only reaches %.2f V when released: the PCA9685 breakout has its own pull-down. Remove it, or servos can twitch at boot", mv / 1000.0f);
  else fail("OE sits at %.2f V when released: check R_OE (10k to 3V3), V46 V55", mv / 1000.0f);
}

static bool readAcc(float g[3]) {
  uint8_t b[6];
  if (!i2cRead(ADDR_ADXL345, 0x32, b, 6)) return false;
  for (int i = 0; i < 3; i++) g[i] = (int16_t)((b[2 * i + 1] << 8) | b[2 * i]) / 256.0f;
  return true;
}

static void testAcc() {
  accOk = false;
  uint8_t id = 0;
  if (!i2cPresent(ADDR_ADXL345)) {
    if (i2cPresent(0x1D)) fail("ADXL345 is at 0x1D instead of 0x53: SDO (U_ACC pin 6) is not at GND, check V48");
    else fail("ADXL345 0x53 missing: check U_ACC seating, GND via V45 and V48, CS (pin 3) at 3V3");
    return;
  }
  if (!i2cRead(ADDR_ADXL345, 0x00, &id, 1) || id != 0xE5) { fail("device at 0x53 has ID 0x%02X, an ADXL345 returns 0xE5", id); return; }
  bool ok = i2cWrite8(ADDR_ADXL345, 0x2C, 0x0A) && i2cWrite8(ADDR_ADXL345, 0x31, 0x0B) && i2cWrite8(ADDR_ADXL345, 0x2D, 0x08);
  if (!waitMs(50)) return;
  float s[3] = {0, 0, 0}, g[3];
  for (int i = 0; i < 20 && ok; i++) {
    ok = readAcc(g);
    for (int k = 0; k < 3; k++) s[k] += g[k] / 20.0f;
    if (!waitMs(11)) return;
  }
  if (!ok) { fail("ADXL345 found, but reading it failed"); return; }
  float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
  if (n > 0.8f && n < 1.2f) { accOk = true; pass("ADXL345 0x53: x %.2f  y %.2f  z %.2f g, total %.2f g", s[0], s[1], s[2], n); }
  else fail("ADXL345 reads %.2f g in total, expected about 1 g with the board still", n);
}

static void testBattery() {
  float v = readVbat();
  if (v < VBAT_PRESENT_V) warn("no battery voltage: USB power only. If the battery is connected, check F_MAIN, Q1, R_VBAT1 (V2 V3)");
  else if (v > VBAT_MAX_V) fail("battery reads %.2f V, too high for 3S: check R_VBAT2 (12k) and its GND via V7 before going on", v);
  else if (v < VBAT_LOW_V) warn("battery reads %.2f V: low for a 3S pack (9.9 V minimum)", v);
  else pass("battery %.2f V. Compare with a multimeter at Q1 pin 3", v);
}

// The internal pull-up (about 45k) of the ADC pin feeds the selected mux input.
// Y6 and Y7 are wired to GND, so they must read near 0. Y0-Y5 have 100k to GND, so an
// unplugged channel reads about 1.8-2.5 V. This tests mux, soldering and 100k without servos.
// Each input also has 100 nF, which keeps its charge for some ms: charging one input and
// then reading the others shows whether every select line really changes the input.
static void testMux(int m) {
  const uint8_t pin = muxPin(m); const gpio_num_t gp = (gpio_num_t)pin;
  const char name = m ? 'B' : 'A';
  const int first = m * 6;
  int passive[8], pulled[8];
  bool open[6] = {false}, bad = false;

  for (int y = 0; y < 8; y++) { muxSelect(y); if (!waitMs(3)) return; passive[y] = readMv(pin); }
  gpio_pullup_en(gp);                                // after the first ADC read, which sets the pin up
  for (int y = 0; y < 8; y++) { muxSelect(y); if (!waitMs(20)) { gpio_pullup_dis(gp); return; } pulled[y] = readMv(pin); }
  gpio_pullup_dis(gp);

  Serial.printf("       mux %c mV, normal  :", name); for (int y = 0; y < 8; y++) Serial.printf(" %5d", passive[y]);
  Serial.printf("\n       mux %c mV, pull-up :", name); for (int y = 0; y < 8; y++) Serial.printf(" %5d", pulled[y]);
  Serial.println("   (Y0..Y7; Y6 and Y7 are GND)");

  int high = 0; for (int y = 0; y < 8; y++) high += pulled[y] > 2900;
  if (high == 8) {
    fail("mux %c: nothing connected at its output. Check U_MUX%c soldering, 3V3 (%s), GND (%s) and pin 3 to GPIO%d", name, name,
         m ? "V28 V42 V49 V62 V68 V83 V101" : "V17 V24", m ? "V67" : "V29", pin);
    return;
  }
  if (pulled[6] > 300 || pulled[7] > 300) {
    fail("mux %c: Y6/Y7 are GND but read %d/%d mV: select lines S1/S2 (S1 V4 %s, S2 V13 %s) or enable/GND pins", name, pulled[6], pulled[7],
         m ? "V59" : "V16", m ? "V58" : "V11");
    bad = true;
  }
  bool low[6]; int nLow = 0;
  for (int y = 0; y < 6; y++) { low[y] = pulled[y] < 300; nLow += low[y]; }
  if (!bad && nLow == 2 && ((low[4] && low[5]) || (low[2] && low[3]))) {   // these land on Y6/Y7 instead
    fail("mux %c: select line %s is stuck HIGH at this mux", name, low[4] ? "S1 (GPIO26)" : "S2 (GPIO27)");
    return;
  }
  for (int y = 0; y < 6; y++) {
    int ch = first + y;
    if (wiperLive(passive[y])) Serial.printf("       CH%-2d wiper connected, %d mV\n", ch, passive[y]);
    else if (passive[y] > WIPER_LIVE_MAX_MV) { fail("CH%d: %d mV is above the normal range: R_FBB%d (100k) open or wiper at the supply", ch, passive[y], ch); bad = true; }
    else if (pulled[y] < 300) { fail("CH%d: input shorted to GND: C_FB%d, D_FB%d or the mux pin", ch, ch, ch); bad = true; }
    else if (pulled[y] > 2900) { fail("CH%d: input open: mux pin or R_FBB%d (100k) not connected", ch, ch); bad = true; }
    else if (pulled[y] < 1500) Serial.printf("       CH%-2d wiper connected, servo power off\n", ch);
    else open[y] = true;
  }
  if (bad) return;

  int nOpen = 0; for (int y = 0; y < 6; y++) nOpen += open[y];
  uint8_t badLines = 0; bool crosstalk = false;
  for (int c = 0; c < 6 && nOpen >= 2; c++) {
    if (!open[c]) continue;
    gpio_pullup_dis(gp); muxSelect(6); if (!waitMs(80)) return;    // let every input discharge
    muxSelect(c); gpio_pullup_en(gp); bool go = waitMs(20); gpio_pullup_dis(gp);
    if (!go) return;
    for (int d = 0; d < 6; d++) {
      if (d == c || !open[d]) continue;
      muxSelect(d);
      if (readMv(pin, 4) > 700) { crosstalk = true; int x = c ^ d; if (x == 1 || x == 2 || x == 4) badLines |= x; }
    }
  }
  if (crosstalk) {
    fail("mux %c: different inputs give the same signal. Suspect%s%s%s%s", name, badLines & 1 ? (m ? " S0 (GPIO25)" : " S0 (GPIO25, V8 V10)") : "",
         badLines & 2 ? " S1 (GPIO26)" : "", badLines & 4 ? " S2 (GPIO27)" : "", badLines ? "" : " a short between inputs");
  } else if (nOpen == 6) pass("mux %c: all 6 inputs answer separately, 100k resistors and GND inputs correct", name);
  else pass("mux %c: %d wiper(s) connected, %d free inputs correct. Use t<n> to confirm the connected ones", name, 6 - nOpen, nOpen);
}

static void testWifi() {
  bool ok = WiFi.softAP("KICKER-TEST", "mec356kick");
  bool kept = waitMs(1500);
  WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF);
  if (!kept) return;
  if (ok) pass("Wi-Fi access point ran for 1.5 s without a brownout");
  else fail("Wi-Fi access point did not start");
}

static void runAll() {
  nPass = nWarn = nFail = 0;
  allOff();
  Serial.println("\n=== Humanoid vB board test ===   servos stay off");
  testReset();
  Wire.end();
  if (testI2cLines()) {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000); Wire.setTimeOut(20);
    scanI2c(); testPca(); testAcc();
  } else { pcaOk = accOk = false; }
  testOe();
  testBattery();
  testMux(0); testMux(1);
  if (!abortFlag) testWifi();
  if (abortFlag) { Serial.println("test stopped"); return; }
  Serial.printf("=== RESULT: %d pass, %d warn, %d fail ===\n", nPass, nWarn, nFail);
  Serial.println("Check by eye: green power LED on, blue LED blinking once a second.");
  Serial.println("Type h for the servo tests and the other commands.\n");
}

// ---------- servo tests ----------
static bool batteryOk(const char* what) {
  float v = readVbat();
  if (v >= VBAT_LOW_V && v <= VBAT_MAX_V) return true;
  Serial.printf("%s refused: battery reads %.2f V, needs %.1f to %.1f V\n", what, v < VBAT_PRESENT_V ? 0.0f : v, VBAT_LOW_V, VBAT_MAX_V);
  return false;
}

// Ramp one channel. Outputs go off on x, an I2C error or a sagging battery.
static bool rampTo(int ch, float us, bool needBattery) {
  uint32_t last = millis();
  while (heldUs[ch] != us) {
    if (!waitMs(20)) return false;
    uint32_t now = millis();
    float step = SERVO_US_PER_S * (now - last) / 1000.0f, e = us - heldUs[ch]; last = now;
    if (!setPulse(ch, fabsf(e) <= step ? us : heldUs[ch] + (e > 0 ? step : -step))) { Serial.println("I2C error, outputs OFF"); return false; }
    if (needBattery && readVbat() < VBAT_CUTOFF_V) { allOff(); Serial.println("battery sagged below 9 V, outputs OFF"); return false; }
  }
  return true;
}

static bool enableOn(int ch, float us) {
  allOff();
  if (!setPulse(ch, us)) { Serial.println("I2C error, outputs OFF"); return false; }
  digitalWrite(PIN_PCA_OE, LOW); outputsOn = true;
  return true;
}

// Small move around the present position, checked with the wiper of every channel.
static bool testServo(int ch) {
  if (!pcaOk) { Serial.println("PCA9685 not ready, run r first"); return false; }
  if (!batteryOk("servo test")) return false;
  int mv0 = readWiper(ch);
  if (!wiperLive(mv0)) {
    Serial.printf("CH%d has no wiper signal (%d mV). Without a 4th wire use s%d 1500: the servo jumps to its centre.\n", ch, mv0, ch);
    return false;
  }
  float start = 1500.0f + (mv0 - WIPER_MV_CENTRE) / WIPER_MV_PER_US;
  start = constrain(start, (float)(SERVO_MIN_US + SERVO_TEST_US), (float)(SERVO_MAX_US - SERVO_TEST_US));
  int lo[N_CH], hi[N_CH];
  Serial.printf("CH%d: moving +/-%d us around %.0f us, x = stop\n", ch, SERVO_TEST_US, start);
  if (!enableOn(ch, start)) return false;
  bool ok = waitMs(500) && rampTo(ch, start - SERVO_TEST_US, true) && waitMs(400);
  if (ok) for (int c = 0; c < N_CH; c++) lo[c] = readWiper(c);
  ok = ok && rampTo(ch, start + SERVO_TEST_US, true) && waitMs(400);
  if (ok) for (int c = 0; c < N_CH; c++) hi[c] = readWiper(c);
  ok = ok && rampTo(ch, start, true) && waitMs(300);
  allOff();
  if (!ok) return false;

  int best = 0; for (int c = 1; c < N_CH; c++) if (abs(hi[c] - lo[c]) > abs(hi[best] - lo[best])) best = c;
  int d = hi[ch] - lo[ch], expect = (int)(2 * SERVO_TEST_US * WIPER_MV_PER_US);
  if (abs(hi[best] - lo[best]) < expect / 4) { fail("CH%d did not move: servo power at J_SRV%d pin 2, PWM jumper from the PCA9685, R_PWM%d", ch, ch, ch); return false; }
  if (best != ch) { fail("CH%d was driven but the wiper of CH%d moved: swapped plug or PWM jumper", ch, best); return false; }
  if (abs(d) < expect / 2) { warn("CH%d moved less than expected (%d mV, about %d): blocked joint, low servo voltage or a different servo", ch, d, expect); return true; }
  pass("CH%d servo and wiper work: %+d mV over %d us (about %d expected)%s", ch, d, 2 * SERVO_TEST_US, expect, d < 0 ? ", wiper runs reversed" : "");
  return true;
}

static void testAllServos() {
  int tested = 0;
  for (int ch = 0; ch < N_CH; ch++) {
    if (!wiperLive(readWiper(ch))) { Serial.printf("CH%d skipped: no wiper signal\n", ch); continue; }
    testServo(ch); tested++;
    if (abortFlag || !pcaOk || !waitMs(300)) return;
  }
  Serial.printf("%d servo(s) tested\n", tested);
}

// Hold one channel at a pulse width: servos without a wiper wire, trimming the centre, or
// measuring the PWM at J_SRVn pin 3 (works without a battery).
static void holdServo(int ch, int us) {
  if (!pcaOk) { Serial.println("PCA9685 not ready, run r first"); return; }
  if (us < SERVO_MIN_US || us > SERVO_MAX_US) { Serial.printf("pulse must be %d to %d us\n", SERVO_MIN_US, SERVO_MAX_US); return; }
  float v = readVbat();
  if (v >= VBAT_PRESENT_V && !batteryOk("hold")) return;
  if (outputsOn && heldUs[ch] > 0) { if (!rampTo(ch, us, v >= VBAT_PRESENT_V)) return; }
  else if (!enableOn(ch, us)) return;
  Serial.printf("CH%d holds %d us, wiper %d mV. x = off\n", ch, us, readWiper(ch));
}

// ---------- commands ----------
static void help() {
  Serial.println(F(
    "Commands (then Enter):\n"
    "  r            run the automatic test again (no servo moves)\n"
    "  v            live view on/off: battery, accelerometer, 12 wipers\n"
    "  t<n>         test servo channel n (0-11): small move, checked with the wiper\n"
    "  t            test every channel that has a wiper signal, one after another\n"
    "  s<n> <us>    hold channel n at a pulse width, e.g. s0 1500 (JUMPS there first)\n"
    "  x            all servo outputs OFF at once\n"
    "Support the robot or take the horns off before t and s."));
}

static void printLive() {
  float g[3] = {0, 0, 0};
  if (accOk) readAcc(g);
  Serial.printf("bat %5.2f V | g %+.2f %+.2f %+.2f | wiper mV", readVbat(), g[0], g[1], g[2]);
  for (int c = 0; c < N_CH; c++) Serial.printf(" %4d", readWiper(c));
  Serial.println();
}

static void runCommand(const char* s) {
  int ch = -1, us = 0;
  switch (s[0]) {
    case 'h': case '?': help(); break;
    case 'r': runAll(); break;
    case 'v': liveView = !liveView; break;
    case 't':
      if (!s[1]) testAllServos();
      else if (sscanf(s + 1, "%d", &ch) == 1 && ch >= 0 && ch < N_CH) testServo(ch);
      else Serial.println("channel must be 0 to 11");
      break;
    case 's':
      if (sscanf(s + 1, "%d %d", &ch, &us) == 2 && ch >= 0 && ch < N_CH) holdServo(ch, us);
      else Serial.println("use s<n> <us>, e.g. s0 1500");
      break;
    default: Serial.println("unknown command, h = help");
  }
}

void setup() {
  digitalWrite(PIN_PCA_OE, HIGH); pinMode(PIN_PCA_OE, OUTPUT); digitalWrite(PIN_PCA_OE, HIGH);   // servos off first
  pinMode(PIN_STAT_LED, OUTPUT);
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  Serial.begin(115200);
  waitMs(500);
  runAll();
}

void loop() {
  static uint32_t lastLiveMs = 0, lastBatMs = 0;
  uint32_t now = millis();
  digitalWrite(PIN_STAT_LED, (now / 500) & 1);
  pollSerial();
  if (lineReady) {
    lineReady = false; abortFlag = false;
    runCommand(line);
    abortFlag = false;
  }
  if (outputsOn && now - lastBatMs >= 100) {         // a held servo must not drain the pack
    lastBatMs = now;
    float v = readVbat();
    if (v >= VBAT_PRESENT_V && v < VBAT_CUTOFF_V) { allOff(); Serial.println("battery below 9 V, outputs OFF"); }
  }
  if (liveView && now - lastLiveMs >= 500) { lastLiveMs = now; printLive(); }
}
