// Send the servos to 90 degrees one at a time from the Serial Monitor, to fit the horns.
//
// Board: NodeMCU-32S (or ESP32 Dev Module), Arduino ESP32 core 3.x, no extra libraries.
// Serial Monitor: 115200 baud, any line ending.
//
//   1..10   that servo goes to 90 degrees and holds; servos sent earlier keep holding
//   0 or x  all servos off
//
//   Number  Joint           Board header       Number  Joint            Board header
//     1     left hip        J_SRV0               6     right hip        J_SRV6
//     2     left knee       J_SRV1               7     right knee       J_SRV7
//     3     left ankle      J_SRV2               8     right ankle      J_SRV8
//     4     left shoulder   J_SRV3               9     right shoulder   J_SRV9
//     5     left elbow      J_SRV4              10     right elbow      J_SRV10
//
// All servos are off at power-up. A servo turns to 90 at full speed, so keep the horns off or
// the joints free to move. The servos need the battery; USB only powers the ESP32.

#include <Wire.h>
#include <math.h>
#include <stdlib.h>

// ---- Board pins (same as humanoid_kicker_esp32/config.h) ---------------------
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define PIN_PCA_OE      4      // active LOW, board pull-up keeps servos off at boot
#define PIN_VBAT_SENSE  34     // 47k/12k
#define ADDR_PCA9685    0x40

// ---- Servos ------------------------------------------------------------------
#define SERVO_90_US     1500   // middle of the MG996R's 500..2500 us range
#define PCA_OSC_HZ      25000000UL   // keep equal to config.h
#define SERVO_FRAME_HZ  50
#define N_SERVOS        10
static const uint8_t SERVO_CH[N_SERVOS] = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10};   // CH5 and CH11 are spare
static const char* const SERVO_NAME[N_SERVOS] = {
  "left hip", "left knee", "left ankle", "left shoulder", "left elbow",
  "right hip", "right knee", "right ankle", "right shoulder", "right elbow"};

// ---- Battery (3S) ------------------------------------------------------------
#define VBAT_SCALE      (59.0f / 12.0f)
#define VBAT_PRESENT_V  2.0f   // below: USB power only
#define VBAT_LOW_V      9.9f   // refuse to turn a servo on
#define VBAT_CUTOFF_V   9.0f   // servos off

#define CHECK_MS        100    // battery and PCA9685 check while a servo is on
#define INPUT_IDLE_MS   200    // ends an entry when the monitor sends no line ending

static bool servoOn[N_SERVOS];
static uint16_t ticks90 = 0;
static char line[16];
static uint8_t lineLen = 0;
static uint32_t lastCharMs = 0, lastCheckMs = 0;

static bool pcaWrite(uint8_t reg, const uint8_t* d, size_t n) {
  Wire.beginTransmission(ADDR_PCA9685); Wire.write(reg); Wire.write(d, n);
  return Wire.endTransmission() == 0;
}
static bool pcaWrite8(uint8_t reg, uint8_t v) { return pcaWrite(reg, &v, 1); }

static bool pcaInit() {
  int pre = (int)lroundf((float)PCA_OSC_HZ / (4096.0f * SERVO_FRAME_HZ)) - 1;
  ticks90 = (uint16_t)lroundf(SERVO_90_US * ((float)PCA_OSC_HZ / ((pre + 1) * 1e6f)));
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

static bool anyOn() { for (int i = 0; i < N_SERVOS; i++) if (servoOn[i]) return true; return false; }

static void allOff(const char* why) {
  digitalWrite(PIN_PCA_OE, HIGH);              // hardware off first
  pcaWrite8(0xFD, 0x10);
  for (int i = 0; i < N_SERVOS; i++) servoOn[i] = false;
  Serial.println(why);
}

static void printHelp() {
  Serial.println("\nType a number to send that servo to 90 degrees. 0 or x = all off.");
  for (int i = 0; i < N_SERVOS; i++) Serial.printf("  %2d  %-14s  J_SRV%d\n", i + 1, SERVO_NAME[i], SERVO_CH[i]);
}

static void servoTo90(int i) {
  float v = readVbat();
  if (v >= VBAT_PRESENT_V && v < VBAT_LOW_V) { Serial.printf("Refused: battery is %.1f V. Charge it first (9.9 V minimum).\n", v); return; }
  if (!anyOn() && !pcaInit()) { allOff("PCA9685 is not answering: check its control wires and 3V3. All servos off."); return; }
  uint8_t b[4] = {0, 0, (uint8_t)(ticks90 & 0xFF), (uint8_t)(ticks90 >> 8)};
  if (!pcaWrite(0x06 + 4 * SERVO_CH[i], b, 4)) { allOff("I2C error, all servos off."); return; }
  servoOn[i] = true;
  digitalWrite(PIN_PCA_OE, LOW);
  Serial.printf("%d: %s (J_SRV%d) at 90 degrees%s\n", i + 1, SERVO_NAME[i], SERVO_CH[i],
                v < VBAT_PRESENT_V ? " - signal only, no battery voltage seen" : "");
}

static void runLine() {
  line[lineLen] = 0;
  lineLen = 0;
  char* end;
  long n = strtol(line, &end, 10);
  while (*end == ' ') end++;
  if (end == line || *end) { printHelp(); return; }
  if (n == 0) allOff("All servos off.");
  else if (n >= 1 && n <= N_SERVOS) servoTo90((int)n - 1);
  else Serial.println("Enter 1 to 10, or 0 for all off.");
}

static void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    lastCharMs = millis();
    if (c == 'x' || c == 'X') { lineLen = 0; allOff("All servos off."); }
    else if (c == '\n' || c == '\r') { if (lineLen) runLine(); }
    else if (c >= ' ' && c < 127 && lineLen < sizeof(line) - 1) line[lineLen++] = (char)c;
  }
  if (lineLen && millis() - lastCharMs >= INPUT_IDLE_MS) runLine();
}

void setup() {
  digitalWrite(PIN_PCA_OE, HIGH); pinMode(PIN_PCA_OE, OUTPUT); digitalWrite(PIN_PCA_OE, HIGH);   // servos off first
  Serial.begin(115200);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(20);
  if (!pcaInit()) Serial.println("PCA9685 is not answering: check its control wires and 3V3.");
  printHelp();
}

void loop() {
  pollSerial();
  uint32_t now = millis();
  if (now - lastCheckMs < CHECK_MS) return;
  lastCheckMs = now;
  if (!anyOn()) return;
  float v = readVbat();
  if (v >= VBAT_PRESENT_V && v < VBAT_CUTOFF_V) allOff("Battery below 9 V, all servos off.");
  else if (!pcaAwake()) allOff("PCA9685 stopped answering or was reset, all servos off.");
}
