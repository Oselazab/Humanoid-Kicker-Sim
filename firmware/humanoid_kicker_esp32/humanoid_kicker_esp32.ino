// Humanoid kicker: Wi-Fi move player for the ESP32 (Arduino core 3.x) on the
// Humanoid_vA_BuckModules carrier board (Rev A).
//
// Servo PWM comes from a PCA9685 (0x40), wiper feedback from three ADS1115 (0x48/49/4A),
// tilt from an MPU-6050 (0x68), all on one I2C bus (GPIO21/22). No extra libraries:
// the three chips are driven with Wire directly.
//
// The laptop (field camera) sends one move at a time over UDP:  "<seq> <CMD> <arg>"
// The robot answers "<seq> ACK" when it starts and "<seq> DONE" when it is back in READY,
// or "<seq> ERR <why>". It streams "TEL <ms> <q1..q10 rad>" (wiper angles) at 20 Hz and
// "STAT <ms> vbat=<V> tilt=<deg> limp=<0|1> lowbat=<0|1>" once a second to whoever sent
// the last command. Moves are stored keyframes (moves.h, generated from the MuJoCo-tested
// moves), so Wi-Fi latency never affects the motion itself.
//
// Extra commands: STOP (freeze where you are), LIMP (servo outputs off),
// RAW <0|1> (send raw ADS1115 counts in the telemetry, for calibration).
//
// KICK can carry the kicking-leg strike pose from the ROS 2 leg IK node:
//   "<seq> KICK 0 <hip_r> <knee_r> <ankle_r>"   (milliradians)
// The robot then plays the stored kick with the right leg's strike keyframes (the ones
// where the right hip is furthest forward) set to those angles, clamped to the joint
// limits and to +/-KICK_IK_MAX_DQ of the tuned pose. Plain "KICK" plays the tuned kick.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <math.h>
#include "config.h"
#include "moves.h"

#define N_CH 12                // board channels (two banks of 6)

WiFiUDP udp;
IPAddress peerIp; uint16_t peerPort = 0;

float cmdQ[N_JOINTS];          // commanded angle (rad), before clamping, like the simulator
const Move* playing = nullptr;
uint32_t playStartMs = 0, lastSeq = 0, lastTickUs = 0, lastTelMs = 0, lastStatMs = 0;
uint32_t lastServoUs = 0, lastSlowMs = 0;
bool limp = true, rawTelemetry = false;

bool pcaOk = false, imuOk = false, adsOk[3] = {false, false, false};
int32_t wiperRaw[N_CH];        // ADS1115 count per board channel (median of the last 3)
int32_t wiperHist[N_CH][3];    // last 3 samples per channel
uint8_t adsPass = 0;           // full passes done (median needs 3)
bool wipersReady = false;      // one full pass over all channels done
float pcaUsToTicks = 0;        // PCA9685 counts per microsecond of pulse
float vbatAvg = -1, tiltDeg = 0;
bool lowBat = false;
uint32_t tiltOverSinceMs = 0;

float wiperToRad(int j, int32_t raw);
void reply(const char* s);

// ---------- I2C helpers ----------
bool i2cWrite(uint8_t addr, uint8_t reg, const uint8_t* data, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data, n);
  return Wire.endTransmission() == 0;
}
bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t v) { return i2cWrite(addr, reg, &v, 1); }
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}
bool i2cPresent(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }

// ---------- PCA9685 servo driver ----------
#define PCA_MODE1 0x00
#define PCA_MODE2 0x01
#define PCA_LED0  0x06
#define PCA_ALL_OFF_H 0xFD
#define PCA_PRESCALE 0xFE

bool pcaInit() {
  if (!i2cPresent(I2C_ADDR_PCA9685)) return false;
  int pre = (int)lroundf((float)PCA_OSC_HZ / (4096.0f * SERVO_FRAME_HZ)) - 1;
  pre = constrain(pre, 3, 255);
  pcaUsToTicks = (float)PCA_OSC_HZ / ((pre + 1) * 1e6f);
  i2cWrite8(I2C_ADDR_PCA9685, PCA_MODE1, 0x10);          // sleep (needed to set prescale)
  i2cWrite8(I2C_ADDR_PCA9685, PCA_PRESCALE, (uint8_t)pre);
  i2cWrite8(I2C_ADDR_PCA9685, PCA_MODE2, 0x04);          // totem-pole outputs, low while OE is high
  i2cWrite8(I2C_ADDR_PCA9685, PCA_ALL_OFF_H, 0x10);      // every channel fully off
  i2cWrite8(I2C_ADDR_PCA9685, PCA_MODE1, 0x20);          // wake, register auto-increment
  delay(2);
  i2cWrite8(I2C_ADDR_PCA9685, PCA_MODE1, 0xA0);          // restart PWM
  return true;
}

int jointUs(int j, float q) {
  float lo = Q_MIN_MRAD[j] / 1000.0f, hi = Q_MAX_MRAD[j] / 1000.0f;
  q = q < lo ? lo : (q > hi ? hi : q);
  int us = SERVO_CENTER_US[j] + (int)(SERVO_DIR[j] * q * SERVO_US_PER_RAD);
  return constrain(us, SERVO_US_MIN, SERVO_US_MAX);
}

// Write all 12 channels in one I2C transaction. Joints get a pulse; spare channels
// (and everything when limp) stay fully off. Pulse starts are staggered by channel so
// the 10 servos don't all draw their pulse current at the same instant.
void writeServos() {
  if (!pcaOk) return;
  uint8_t buf[N_CH * 4];
  for (int c = 0; c < N_CH; c++) { buf[4 * c] = 0; buf[4 * c + 1] = 0; buf[4 * c + 2] = 0; buf[4 * c + 3] = 0x10; }
  if (!limp) {
    for (int j = 0; j < N_JOINTS; j++) {
      int c = JOINT_CH[j];
      uint16_t on = c * 256, off = on + (uint16_t)lroundf(jointUs(j, cmdQ[j]) * pcaUsToTicks);
      buf[4 * c] = on & 0xFF; buf[4 * c + 1] = on >> 8;
      buf[4 * c + 2] = off & 0xFF; buf[4 * c + 3] = (off >> 8) & 0x0F;
    }
  }
  i2cWrite(I2C_ADDR_PCA9685, PCA_LED0, buf, sizeof(buf));
}

void goLimp() {
  playing = nullptr; limp = true;
  digitalWrite(PIN_PCA_OE, HIGH);                        // outputs off at once
  writeServos();                                         // and stay off if OE is re-enabled
}

void goActive() {                                        // start from where the joints really are
  for (int j = 0; j < N_JOINTS; j++) cmdQ[j] = wiperToRad(j, wiperRaw[JOINT_CH[j]]);
  limp = false;
  writeServos();                                         // load targets first...
  digitalWrite(PIN_PCA_OE, LOW);                         // ...then enable the outputs
}

// ---------- ADS1115 wiper feedback (non-blocking) ----------
// The three chips convert in parallel, one input each per round: 4 rounds of ~1.3 ms
// read all 12 channels in about 6 ms.
#define ADS_CONV 0x00
#define ADS_CFG  0x01
#define ADS_CONV_US 1400        // 860 SPS single shot is 1.16 ms, plus margin
uint8_t adsRound = 0; bool adsBusy = false; uint32_t adsStartUs = 0;

void adsPoll() {
  if (!adsBusy) {
    // OS=1 start, MUX=AINx vs GND, PGA +/-4.096 V, single shot, 860 SPS, comparator off
    uint16_t cfg = 0x8000 | ((4 + adsRound) << 12) | (1 << 9) | (1 << 8) | (7 << 5) | 0x03;
    uint8_t b[2] = {(uint8_t)(cfg >> 8), (uint8_t)cfg};
    for (int c = 0; c < 3; c++) if (adsOk[c]) i2cWrite(ADS_ADDR[c], ADS_CFG, b, 2);
    adsBusy = true; adsStartUs = micros();
    return;
  }
  if (micros() - adsStartUs < ADS_CONV_US) return;
  for (int c = 0; c < 3; c++) {
    uint8_t b[2];
    if (adsOk[c] && i2cRead(ADS_ADDR[c], ADS_CONV, b, 2)) {
      int16_t v = (int16_t)((b[0] << 8) | b[1]);
      int ch = c * 4 + adsRound;
      int32_t* h = wiperHist[ch];
      h[0] = h[1]; h[1] = h[2]; h[2] = v < 0 ? 0 : v;
      int32_t lo = h[0] < h[1] ? h[0] : h[1], hi = h[0] < h[1] ? h[1] : h[0];
      if (h[2] < lo) lo = h[2];
      if (h[2] > hi) hi = h[2];
      wiperRaw[ch] = h[0] + h[1] + h[2] - lo - hi;      // median of 3
    }
  }
  adsBusy = false;
  if (++adsRound >= 4) { adsRound = 0; if (adsPass < 3 && ++adsPass >= 3) wipersReady = true; }
}

float wiperToRad(int j, int32_t raw) {
  float span = WIPER_ADC_AT_HALF[j] - WIPER_ADC_AT_0[j];
  return span == 0 ? 0 : 0.5f * (raw - WIPER_ADC_AT_0[j]) / span;
}

bool feedbackOk() {
  if (!wipersReady) return false;
  for (int j = 0; j < N_JOINTS; j++) if (!adsOk[JOINT_CH[j] / 4]) return false;
  return true;
}

// First joint whose wiper reads outside the plausible window (loose wire), or -1.
int badWiper() {
  for (int j = 0; j < N_JOINTS; j++) {
    int32_t r = wiperRaw[JOINT_CH[j]];
    if (r < WIPER_MIN_RAW || r > WIPER_MAX_RAW) return j;
  }
  return -1;
}

// ---------- battery and IMU (50 Hz) ----------

void imuInit() {
  imuOk = i2cPresent(I2C_ADDR_MPU6050);
  if (!imuOk) return;
  i2cWrite8(I2C_ADDR_MPU6050, 0x6B, 0x00);               // wake up
  i2cWrite8(I2C_ADDR_MPU6050, 0x1C, 0x00);               // accel +/-2 g
  i2cWrite8(I2C_ADDR_MPU6050, 0x1A, 0x03);               // 44 Hz low-pass
}

void slowChecks() {
  uint32_t now = millis();
  if (now - lastSlowMs < 20) return;
  lastSlowMs = now;

  float v = analogReadMilliVolts(PIN_VBAT_SENSE) / 1000.0f * VBAT_SCALE * VBAT_CAL;
  vbatAvg = vbatAvg < 0 ? v : vbatAvg + 0.02f * (v - vbatAvg);   // ~1 s average
  bool batSensed = vbatAvg > 2.0f;                       // below that: USB only, no pack
  lowBat = batSensed && vbatAvg < VBAT_LOW_V;
  if (batSensed && vbatAvg < VBAT_CUTOFF_V && !limp) {
    char out[48]; snprintf(out, sizeof(out), "%lu ERR battery %.2f", (unsigned long)lastSeq, vbatAvg);
    goLimp(); reply(out);
  }

  if (imuOk) {
    uint8_t b[6];
    if (i2cRead(I2C_ADDR_MPU6050, 0x3B, b, 6)) {
      float a[3];
      for (int i = 0; i < 3; i++) a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
      float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      if (n > 1) tiltDeg = acosf(constrain(IMU_UP_SIGN * a[IMU_UP_AXIS] / n, -1.0f, 1.0f)) * 57.2958f;
    }
#if FALL_STOP
    if (tiltDeg > FALL_TILT_DEG && !limp) {
      if (!tiltOverSinceMs) tiltOverSinceMs = now;
      if (now - tiltOverSinceMs >= FALL_MS) {
        char out[32]; snprintf(out, sizeof(out), "%lu ERR fell", (unsigned long)lastSeq);
        goLimp(); reply(out);
      }
    } else tiltOverSinceMs = 0;
#endif
  }

  // status LED: solid = moving/holding, slow blink = limp, fast blink = low battery or a missing chip
  bool fault = lowBat || !pcaOk || !feedbackOk();
  digitalWrite(PIN_STAT_LED, fault ? (now / 100) & 1 : (!limp ? HIGH : (now / 500) & 1));
}

// ---------- keyframe player (same rules as kick.Player in MuJoCo) ----------
void target(const Move* m, uint32_t tms, float* out) {
  const Key* k = m->keys;
  if (tms >= k[m->n - 1].t_ms) { for (int j = 0; j < N_JOINTS; j++) out[j] = k[m->n - 1].q_mrad[j] / 1000.0f; return; }
  int i = 0;
  while (i + 1 < m->n && k[i + 1].t_ms <= tms) i++;
  float t0 = k[i].t_ms, t1 = k[i + 1].t_ms, s = t1 > t0 ? (tms - t0) / (t1 - t0) : 1.0f;
  for (int j = 0; j < N_JOINTS; j++) out[j] = (k[i].q_mrad[j] + s * (k[i + 1].q_mrad[j] - k[i].q_mrad[j])) / 1000.0f;
}

// ---------- kick with the strike pose from the leg IK ----------
#define KICK_IK_MAX_DQ 500             // mrad, largest change from the tuned strike pose
#define KICK_MAX_KEYS 16
Key kickIkKeys[KICK_MAX_KEYS];
Move kickIkMove = {"KICK", 0, 0, kickIkKeys};

int16_t clampMrad(int v, int lo, int hi) { return (int16_t)(v < lo ? lo : (v > hi ? hi : v)); }

// Copy of the stored kick with the right leg's strike keyframes set to (hip, knee, ankle).
const Move* kickWithStrike(const Move* base, int hip, int knee, int ankle) {
  if (base->n > KICK_MAX_KEYS) return base;
  int16_t hipMin = 32767;
  for (int i = 0; i < base->n; i++) if (base->keys[i].q_mrad[1] < hipMin) hipMin = base->keys[i].q_mrad[1];
  const int J[3] = {1, 3, 5};                  // hip R, knee R, ankle R in the moves.h joint order
  const int want[3] = {hip, knee, ankle};
  for (int i = 0; i < base->n; i++) {
    kickIkKeys[i] = base->keys[i];
    if (base->keys[i].q_mrad[1] != hipMin) continue;
    for (int k = 0; k < 3; k++) {
      int j = J[k], q0 = base->keys[i].q_mrad[j];
      int v = clampMrad(want[k], q0 - KICK_IK_MAX_DQ, q0 + KICK_IK_MAX_DQ);
      kickIkKeys[i].q_mrad[j] = clampMrad(v, Q_MIN_MRAD[j], Q_MAX_MRAD[j]);
    }
  }
  kickIkMove.n = base->n;
  return &kickIkMove;
}

const Move* findMove(const char* cmd, int arg) {
  for (int i = 0; i < N_MOVES; i++)
    if (!strcmp(MOVES[i].cmd, cmd) && (MOVES[i].arg == arg || MOVES[i].arg == 0)) return &MOVES[i];
  return nullptr;
}

void reply(const char* s) {
  if (!peerPort) return;
  udp.beginPacket(peerIp, peerPort); udp.print(s); udp.endPacket();
}

void handlePacket() {
  int len = udp.parsePacket();
  if (len <= 0) return;
  char buf[64]; len = udp.read(buf, sizeof(buf) - 1); buf[len > 0 ? len : 0] = 0;
  peerIp = udp.remoteIP(); peerPort = udp.remotePort();
  unsigned long seq; char cmd[16] = ""; int arg = 0, ikHip = 0, ikKnee = 0, ikAnkle = 0;
  int nf = sscanf(buf, "%lu %15s %d %d %d %d", &seq, cmd, &arg, &ikHip, &ikKnee, &ikAnkle);
  if (nf < 2) return;
  char out[48];
  if (seq == lastSeq) {                         // laptop resent because our ACK got lost
    snprintf(out, sizeof(out), "%lu %s", seq, playing ? "ACK" : "DONE"); reply(out); return;
  }
  lastSeq = seq;
  if (!strcmp(cmd, "STOP")) { playing = nullptr; snprintf(out, sizeof(out), "%lu DONE", seq); reply(out); return; }
  if (!strcmp(cmd, "LIMP")) { goLimp(); snprintf(out, sizeof(out), "%lu DONE", seq); reply(out); return; }
  if (!strcmp(cmd, "RAW"))  { rawTelemetry = arg != 0; snprintf(out, sizeof(out), "%lu DONE", seq); reply(out); return; }
  if (!strcmp(cmd, "WAIT")) { snprintf(out, sizeof(out), "%lu DONE", seq); reply(out); return; }
  const Move* m = findMove(cmd, arg);
  if (!m) { snprintf(out, sizeof(out), "%lu ERR unknown %s %d", seq, cmd, arg); reply(out); return; }
  if (playing) { snprintf(out, sizeof(out), "%lu ERR busy", seq); reply(out); return; }
  if (!pcaOk) { snprintf(out, sizeof(out), "%lu ERR no_pca9685", seq); reply(out); return; }
  if (limp && !feedbackOk()) { snprintf(out, sizeof(out), "%lu ERR no_wiper_feedback", seq); reply(out); return; }
  if (limp && badWiper() >= 0) { snprintf(out, sizeof(out), "%lu ERR bad_wiper joint %d", seq, badWiper()); reply(out); return; }
  if (lowBat) { snprintf(out, sizeof(out), "%lu ERR low_battery %.2f", seq, vbatAvg); reply(out); return; }
  if (nf == 6 && !strcmp(cmd, "KICK")) m = kickWithStrike(m, ikHip, ikKnee, ikAnkle);  // not while busy
  if (limp) goActive();
  playing = m; playStartMs = millis();
  snprintf(out, sizeof(out), "%lu ACK", seq); reply(out);
}

void tick() {
  uint32_t now = micros();
  if (now - lastTickUs < 1000000UL / PLAY_HZ) return;
  float dt = (now - lastTickUs) / 1e6f; lastTickUs = now;
  if (dt > 0.05f) dt = 0.05f;
  if (limp) return;
  if (playing) {
    float tgt[N_JOINTS]; uint32_t t = millis() - playStartMs;
    target(playing, t, tgt);
    float lim = SERVO_SPEED_RAD_S * dt;
    for (int j = 0; j < N_JOINTS; j++) {
      float e = tgt[j] - cmdQ[j];
      cmdQ[j] += e > lim ? lim : (e < -lim ? -lim : e);
    }
    if (t >= playing->keys[playing->n - 1].t_ms) {
      char out[32]; snprintf(out, sizeof(out), "%lu DONE", (unsigned long)lastSeq); reply(out);
      playing = nullptr;
    }
  }
  // The PCA9685 only puts out a new pulse every 20 ms, so 100 Hz updates are plenty
  // and keep the I2C bus free for the ADS1115 reads.
  if (now - lastServoUs >= 10000UL) { lastServoUs = now; writeServos(); }
}

void telemetry() {
  if (!peerPort) return;
  uint32_t ms = millis();
  if (ms - lastTelMs >= 1000 / TELEMETRY_HZ) {
    lastTelMs = ms;
    char out[160]; int n = snprintf(out, sizeof(out), "TEL %lu", (unsigned long)ms);
    for (int j = 0; j < N_JOINTS && n < (int)sizeof(out) - 10; j++) {
      int32_t raw = wiperRaw[JOINT_CH[j]];
      n += rawTelemetry ? snprintf(out + n, sizeof(out) - n, " %ld", (long)raw)
                        : snprintf(out + n, sizeof(out) - n, " %.3f", wiperToRad(j, raw));
    }
    reply(out);
  }
  if (ms - lastStatMs >= 1000 / STATUS_HZ) {
    lastStatMs = ms;
    char out[96];
    snprintf(out, sizeof(out), "STAT %lu vbat=%.2f tilt=%.1f limp=%d lowbat=%d",
             (unsigned long)ms, vbatAvg, tiltDeg, limp ? 1 : 0, lowBat ? 1 : 0);
    reply(out);
  }
}

void setup() {
  pinMode(PIN_PCA_OE, OUTPUT); digitalWrite(PIN_PCA_OE, HIGH);   // servos stay off until the first move
  pinMode(PIN_STAT_LED, OUTPUT); digitalWrite(PIN_STAT_LED, LOW);
  Serial.begin(115200);
  analogReadResolution(12); analogSetPinAttenuation(PIN_VBAT_SENSE, ADC_11db);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  pcaOk = pcaInit();
  for (int c = 0; c < 3; c++) adsOk[c] = i2cPresent(ADS_ADDR[c]);
  imuInit();
  Serial.printf("I2C: PCA9685 0x40 %s | ADS1115 0x48 %s, 0x49 %s, 0x4A %s | MPU-6050 0x68 %s\n",
                pcaOk ? "ok" : "MISSING", adsOk[0] ? "ok" : "MISSING", adsOk[1] ? "ok" : "MISSING",
                adsOk[2] ? "ok" : "MISSING", imuOk ? "ok" : "MISSING");

  if (strlen(WIFI_SSID)) {
    WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    while (WiFi.status() != WL_CONNECTED) { delay(250); Serial.print("."); }
    Serial.printf("\njoined %s, ip %s\n", WIFI_SSID, WiFi.localIP().toString().c_str());
  } else {
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.printf("access point %s, ip %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  WiFi.setSleep(false);                         // no power-save latency spikes
  udp.begin(UDP_PORT);
  lastTickUs = micros();
}

void loop() {
  handlePacket();
  adsPoll();
  tick();
  slowChecks();
  telemetry();
}
