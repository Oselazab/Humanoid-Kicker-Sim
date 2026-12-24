// Send the servos to 90 degrees one at a time over Bluetooth, to fit the horns, and show
// the real servo angles from the wiper feedback.
//
// Board: NodeMCU-32S (or ESP32 Dev Module), Arduino ESP32 core 3.x, no extra libraries.
// Core 4.x does not support Bluetooth serial by default.
//
// Upload over USB, unplug, and run from the battery. In Windows, pair with "KICKER-SERVO"; that
// adds COM ports. Open the Serial Monitor on the outgoing one (any baud rate, any line ending).
// The USB Serial Monitor at 115200 baud takes the same commands.
//
//   1..10   that servo goes to 90 degrees and holds; servos sent earlier keep holding
//   0 or x  all servos off
//   a       show all measured angles once
//   v       live angles on/off, twice a second
//   t1..t10 movement test: that servo goes to 90, 80, 100 and back to 90 degrees, and the
//           change of its wiper signal shows whether it really moves
//   If Bluetooth drops, servos turned on over Bluetooth switch off after LINK_LOST_OFF_MS.
//
//   Number  Joint           Board header       Number  Joint            Board header
//     1     left hip        J_SRV0               6     right hip        J_SRV6
//     2     left knee       J_SRV1               7     right knee       J_SRV7
//     3     left ankle      J_SRV2               8     right ankle      J_SRV8
//     4     left shoulder   J_SRV3               9     right shoulder   J_SRV9
//     5     left elbow      J_SRV4              10     right elbow      J_SRV10
//
// Angles are servo angles, 90 = middle. They come from the 4th (wiper) wire through the two
// 74HC4051 and need the 5.8 V servo supply, but the servo itself may be off, so a joint can be
// turned by hand and read. The 90 degree reading is what six of the robot's servos gave on
// 2026-12-24; the scale per degree is an estimate until t1..t10 has measured it.
//
// All servos are off at power-up. A servo turns to 90 at full speed, so keep the horns off or
// the joints free to move. The servos need the battery; USB only powers the ESP32.

#include <Wire.h>
#include <BluetoothSerial.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#if !defined(CONFIG_BT_SPP_ENABLED)
#error "Bluetooth serial is not available: use an original ESP32 board and Arduino ESP32 core 3.x"
#endif

#define BT_NAME          "KICKER-SERVO"
#define LINK_LOST_OFF_MS 30000

// ---- Board pins (same as humanoid_kicker_esp32/config.h) ---------------------
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define PIN_PCA_OE      4      // active LOW, board pull-up keeps servos off at boot
#define PIN_VBAT_SENSE  34     // 47k/12k
#define PIN_MUX_S0      25     // 74HC4051 select lines, shared by both muxes
#define PIN_MUX_S1      26
#define PIN_MUX_S2      27
#define PIN_MUXA_Z      32     // mux A output, CH0-5
#define PIN_MUXB_Z      33     // mux B output, CH6-11
#define ADDR_PCA9685    0x40

// ---- Servos ------------------------------------------------------------------
#define SERVO_90_US     1500   // middle of the MG996R's 500..2500 us range
#define SERVO_US_PER_DEG (2000.0f / 180.0f)
#define PCA_OSC_HZ      25000000UL   // keep equal to config.h
#define SERVO_FRAME_HZ  50
#define N_SERVOS        10
static const uint8_t SERVO_CH[N_SERVOS] = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10};   // CH5 and CH11 are spare
static const char* const SERVO_NAME[N_SERVOS] = {
  "left hip", "left knee", "left ankle", "left shoulder", "left elbow",
  "right hip", "right knee", "right ankle", "right shoulder", "right elbow"};

// ---- Wiper feedback -------------------------------------------------------
#define WIPER_MV_AT_90  1200.0f
#define WIPER_MV_PER_DEG 10.7f // bench test slope, scaled by 1200 / 1664
#define WIPER_MIN_MV    250    // outside this window: no wiper signal
#define WIPER_MAX_MV    3100
#define LIVE_MS         500
#define ARRIVE_MS       1000   // measured angle is reported this long after a move

#define TEST_DEG        10     // t1..t10 moves this far to each side of 90
#define TEST_STEP_MS    1000
#define TEST_MIN_MV     50     // less change than this over the test: not moving

// ---- Battery (3S) ------------------------------------------------------------
#define VBAT_SCALE      (59.0f / 12.0f)
#define VBAT_PRESENT_V  2.0f   // below: USB power only
#define VBAT_LOW_V      9.9f   // refuse to turn a servo on
#define VBAT_CUTOFF_V   9.0f   // servos off

#define CHECK_MS        100    // battery and PCA9685 check while a servo is on
#define INPUT_IDLE_MS   200    // ends an entry when the monitor sends no line ending

static bool servoOn[N_SERVOS];
static float usToTicks = 0;
static uint32_t lastCheckMs = 0, lastLinkMs = 0;
static int32_t wiperMv[12], wiperHist[12][3];
static bool liveView = false;
static uint32_t lastLiveMs = 0, moveMs = 0;
static int movedServo = -1;                    // waiting for its angle report
static int testServo = -1, testStep = 0;       // running movement test
static int32_t testMv[3];                      // at 90, low side, high side
static uint32_t testMs = 0;
static bool linkUp = false;
static bool servosByBt = false;                   // the last servo was turned on over Bluetooth

struct Input { char line[16]; uint8_t len; uint32_t lastMs; bool bt; };
static Input usbIn = {{0}, 0, 0, false}, btIn = {{0}, 0, 0, true};
static BluetoothSerial SerialBT;

static void say(const char* fmt, ...) {        // to USB and Bluetooth
  char b[160];
  va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
  Serial.println(b);
  if (linkUp) SerialBT.println(b);
}

static bool pcaWrite(uint8_t reg, const uint8_t* d, size_t n) {
  Wire.beginTransmission(ADDR_PCA9685); Wire.write(reg); Wire.write(d, n);
  return Wire.endTransmission() == 0;
}
static bool pcaWrite8(uint8_t reg, uint8_t v) { return pcaWrite(reg, &v, 1); }

static bool pcaInit() {
  int pre = (int)lroundf((float)PCA_OSC_HZ / (4096.0f * SERVO_FRAME_HZ)) - 1;
  usToTicks = (float)PCA_OSC_HZ / ((pre + 1) * 1e6f);
  bool ok = pcaWrite8(0x00, 0x10)              // sleep, needed to set the prescaler
         && pcaWrite8(0xFE, (uint8_t)pre)
         && pcaWrite8(0x01, 0x04)              // totem pole, low while OE is high
         && pcaWrite8(0xFD, 0x10)              // all outputs off
         && pcaWrite8(0x00, 0x20);             // wake, auto-increment
  delay(1);
  return ok;
}

static bool pcaAwake() {                       // false after a supply dip reset the chip
  Wire.beginTransmission(ADDR_PCA9685); Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(ADDR_PCA9685, 1) != 1) return false;
  return (Wire.read() & 0x30) == 0x20;
}

static float readVbat() {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(PIN_VBAT_SENSE);
  return s / 16 / 1000.0f * VBAT_SCALE;
}

static void wiperPoll() {                      // one input of each mux per call, median of 3
  static uint8_t y = 0;
  digitalWrite(PIN_MUX_S0, y & 1); digitalWrite(PIN_MUX_S1, (y >> 1) & 1); digitalWrite(PIN_MUX_S2, (y >> 2) & 1);
  delayMicroseconds(20);
  for (int m = 0; m < 2; m++) {
    uint32_t s = 0;
    for (int i = 0; i < 8; i++) s += analogReadMilliVolts(m ? PIN_MUXB_Z : PIN_MUXA_Z);
    int32_t* h = wiperHist[y + 6 * m];
    h[0] = h[1]; h[1] = h[2]; h[2] = s / 8;
    wiperMv[y + 6 * m] = h[0] + h[1] + h[2] - min(h[0], min(h[1], h[2])) - max(h[0], max(h[1], h[2]));
  }
  y = (y + 1) % 6;
}

static bool readAngle(int i, float* deg) {     // false: no wiper signal
  int32_t mv = wiperMv[SERVO_CH[i]];
  *deg = 90.0f + (mv - WIPER_MV_AT_90) / WIPER_MV_PER_DEG;
  return mv >= WIPER_MIN_MV && mv <= WIPER_MAX_MV;
}

static void printAngle(int i) {
  float d;
  int mv = (int)wiperMv[SERVO_CH[i]];
  if (readAngle(i, &d)) say("  %2d  %-14s  %6.1f deg  (%d mV)%s", i + 1, SERVO_NAME[i], d, mv, servoOn[i] ? "  holding 90" : "");
  else say("  %2d  %-14s  no signal   (%d mV)", i + 1, SERVO_NAME[i], mv);
}

static void printLive() {
  char b[140];
  int n = 0;
  for (int i = 0; i < N_SERVOS; i++) {
    float d;
    if (readAngle(i, &d)) n += snprintf(b + n, sizeof(b) - n, "%d:%.0f  ", i + 1, d);
    else n += snprintf(b + n, sizeof(b) - n, "%d:--  ", i + 1);
  }
  say("%s", b);
}

static bool anyOn() { for (int i = 0; i < N_SERVOS; i++) if (servoOn[i]) return true; return false; }

static void allOff(const char* why) {
  digitalWrite(PIN_PCA_OE, HIGH);              // hardware off first
  pcaWrite8(0xFD, 0x10);
  for (int i = 0; i < N_SERVOS; i++) servoOn[i] = false;
  movedServo = testServo = -1;
  liveView = false;
  say("%s", why);
}

static void printHelp() {
  say("\nType a number to send that servo to 90 degrees. 0 or x = all off, a = angles, v = live angles, t1 to t10 = movement test.");
  for (int i = 0; i < N_SERVOS; i++) say("  %2d  %-14s  J_SRV%d", i + 1, SERVO_NAME[i], SERVO_CH[i]);
}

static bool setAngle(int i, float deg) {
  uint16_t ticks = (uint16_t)lroundf((SERVO_90_US + (deg - 90.0f) * SERVO_US_PER_DEG) * usToTicks);
  uint8_t b[4] = {0, 0, (uint8_t)(ticks & 0xFF), (uint8_t)(ticks >> 8)};
  if (pcaWrite(0x06 + 4 * SERVO_CH[i], b, 4)) return true;
  allOff("I2C error, all servos off.");
  return false;
}

static bool servoTo90(int i, bool bt) {
  if (testServo >= 0) {                        // a new command ends a running test
    int k = testServo;
    testServo = -1;
    say("Test of servo %d stopped.", k + 1);
    if (!setAngle(k, 90)) return false;
  }
  float v = readVbat();
  if (v >= VBAT_PRESENT_V && v < VBAT_LOW_V) { say("Refused: battery is %.1f V. Charge it first (9.9 V minimum).", v); return false; }
  if (!anyOn() && !pcaInit()) { allOff("PCA9685 is not answering: check its control wires and 3V3. All servos off."); return false; }
  if (!setAngle(i, 90)) return false;
  servoOn[i] = true;
  servosByBt = bt;
  movedServo = i; moveMs = millis();
  digitalWrite(PIN_PCA_OE, LOW);
  say("%d: %s (J_SRV%d) at 90 degrees%s", i + 1, SERVO_NAME[i], SERVO_CH[i],
      v < VBAT_PRESENT_V ? " - signal only, no battery voltage seen" : "");
  return true;
}

static void startTest(int i, bool bt) {
  if (!servoTo90(i, bt)) return;
  movedServo = -1;
  testServo = i; testStep = 0; testMs = millis();
}

static void testTick(uint32_t now) {
  if (testServo < 0 || now - testMs < TEST_STEP_MS) return;
  int i = testServo;
  testMs = now;
  if (testStep < 3) testMv[testStep] = wiperMv[SERVO_CH[i]];
  static const int8_t NEXT[3] = {-TEST_DEG, TEST_DEG, 0};
  if (testStep < 3 && !setAngle(i, 90 + NEXT[testStep])) return;
  if (testStep++ < 2) return;
  testServo = -1;
  int d = (int)(testMv[2] - testMv[1]);
  bool inRange = true;
  for (int k = 0; k < 3; k++) if (testMv[k] < WIPER_MIN_MV || testMv[k] > WIPER_MAX_MV) inRange = false;
  say("TEST %d %s: 90 = %d mV, %d = %d mV, %d = %d mV, %.1f mV/deg", i + 1, SERVO_NAME[i], (int)testMv[0],
      90 - TEST_DEG, (int)testMv[1], 90 + TEST_DEG, (int)testMv[2], d / (2.0f * TEST_DEG));
  if (!inRange) say("  -> wiper signal out of range: check the wiper wire");
  else if (abs(d) < TEST_MIN_MV) say("  -> the wiper did not follow: servo not moving, blocked, or wire on the wrong point");
  else say("  -> moves, wiper follows%s", d < 0 ? " (reversed)" : "");
}

static void runLine(Input& in) {
  in.line[in.len] = 0;
  in.len = 0;
  if (!strcmp(in.line, "a") || !strcmp(in.line, "A")) { for (int i = 0; i < N_SERVOS; i++) printAngle(i); return; }
  if (!strcmp(in.line, "v") || !strcmp(in.line, "V")) { liveView = !liveView; say(liveView ? "Live angles in degrees, v = stop" : "Live angles stopped."); return; }
  bool test = in.line[0] == 't' || in.line[0] == 'T';
  char* start = in.line + (test ? 1 : 0);
  char* end;
  long n = strtol(start, &end, 10);
  while (*end == ' ') end++;
  if (end == start || *end) { printHelp(); return; }
  if (n == 0 && !test) allOff("All servos off.");
  else if (n >= 1 && n <= N_SERVOS) {
    if (test) startTest((int)n - 1, in.bt);
    else servoTo90((int)n - 1, in.bt);
  }
  else say(test ? "Enter t1 to t10." : "Enter 1 to 10, or 0 for all off.");
}

static void pollInput(Stream& port, Input& in) {
  while (port.available()) {
    int c = port.read();
    in.lastMs = millis();
    if (c == 'x' || c == 'X') { in.len = 0; allOff("All servos off."); }
    else if (c == '\n' || c == '\r') { if (in.len) runLine(in); }
    else if (c >= ' ' && c < 127 && in.len < sizeof(in.line) - 1) in.line[in.len++] = (char)c;
  }
  if (in.len && millis() - in.lastMs >= INPUT_IDLE_MS) runLine(in);
}

static void checkLink() {
  bool up = SerialBT.hasClient();
  uint32_t now = millis();
  if (up) lastLinkMs = now;
  if (up != linkUp) {
    linkUp = up;
    btIn.len = 0;
    if (up) printHelp();
    else Serial.println("Bluetooth disconnected.");
  }
  if (!up && servosByBt && anyOn() && now - lastLinkMs >= LINK_LOST_OFF_MS) allOff("Bluetooth lost, all servos off.");
}

void setup() {
  digitalWrite(PIN_PCA_OE, HIGH); pinMode(PIN_PCA_OE, OUTPUT); digitalWrite(PIN_PCA_OE, HIGH);   // servos off first
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(20);
  if (!pcaInit()) say("PCA9685 is not answering: check its control wires and 3V3.");
  if (SerialBT.begin(BT_NAME)) Serial.println("Bluetooth ready: pair with " BT_NAME);
  else Serial.println("Bluetooth did not start. USB commands still work.");
  for (int i = 0; i < 18; i++) wiperPoll();    // fill the median filter
  printHelp();
}

void loop() {
  wiperPoll();
  checkLink();
  pollInput(Serial, usbIn);
  pollInput(SerialBT, btIn);
  uint32_t now = millis();
  if (movedServo >= 0 && now - moveMs >= ARRIVE_MS) { printAngle(movedServo); movedServo = -1; }
  testTick(now);
  if (liveView && now - lastLiveMs >= LIVE_MS) { lastLiveMs = now; printLive(); }
  if (now - lastCheckMs < CHECK_MS) return;
  lastCheckMs = now;
  if (!anyOn()) return;
  float v = readVbat();
  if (v >= VBAT_PRESENT_V && v < VBAT_CUTOFF_V) allOff("Battery below 9 V, all servos off.");
  else if (!pcaAwake()) allOff("PCA9685 stopped answering or was reset, all servos off.");
}
