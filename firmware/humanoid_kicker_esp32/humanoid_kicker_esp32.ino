// Humanoid kicker: Wi-Fi move player for the ESP32 (Arduino core 3.x) on the
// Humanoid_vB_BuckModules carrier board (Rev B).
//
// Servo PWM comes from a PCA9685 (0x40) and tilt from an ADXL345 (0x53) on one I2C bus
// (GPIO21/22). Wiper feedback comes through two 74HC4051 muxes into ADC1 (GPIO32/33).
// No extra libraries: the chips are driven with Wire and analogReadMilliVolts directly.
//
// The laptop (field camera) sends one move at a time over UDP:  "<seq> <CMD> <arg>"
// The robot answers "<seq> ACK" when it starts and "<seq> DONE" when it is back in READY,
// or "<seq> ERR <why>". It streams "TEL <ms> <q1..q10 rad>" (wiper angles) at 20 Hz and
// "STAT <ms> vbat=<V> tilt=<deg> limp=<0|1> lowbat=<0|1>" once a second to whoever sent
// the last command. Moves are stored keyframes (moves.h, generated from the MuJoCo-tested
// moves), so Wi-Fi latency never affects the motion itself.
//
// Extra commands: STOP (freeze where you are), LIMP (servo outputs off),
// RAW <0|1> (send wiper millivolts at the ADC in the telemetry, for calibration).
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
#include <stdarg.h>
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

bool pcaOk = false, imuOk = false;
int32_t wiperMv[N_CH];         // ADC millivolts per board channel (median of the last 3)
int32_t wiperHist[N_CH][3];    // last 3 samples per channel
uint8_t muxPass = 0;           // full passes done (median needs 3)
bool wipersReady = false;      // three full passes over all channels done
float pcaUsToTicks = 0;        // PCA9685 counts per microsecond of pulse
float vbatAvg = -1, tiltDeg = 0;
bool lowBat = false;
uint32_t tiltOverSinceMs = 0;
uint8_t pcaErrors = 0;          // failed servo writes in a row
uint32_t lastPcaTryMs = 0;
uint32_t playSeq = 0;           // command that started the current move
char lastAnswer[48] = "";       // latest answer to lastSeq, sent again if the laptop repeats it

float wiperToRad(int j, int32_t mv);
void reply(const char* s);
void answer(uint32_t seq, const char* fmt, ...);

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
#define PCA_MAX_ERRORS 5       // 50 ms of failed servo writes = lost
#define PCA_RETRY_MS 1000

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
  if (i2cWrite(I2C_ADDR_PCA9685, PCA_LED0, buf, sizeof(buf))) { pcaErrors = 0; return; }
  if (++pcaErrors >= PCA_MAX_ERRORS) pcaOk = false;      // slowChecks() goes limp and retries the chip
}

void goLimp() {
  playing = nullptr; limp = true;
  digitalWrite(PIN_PCA_OE, HIGH);                        // outputs off at once
  writeServos();                                         // and stay off if OE is re-enabled
}

void goActive() {                                        // start from where the joints really are
  for (int j = 0; j < N_JOINTS; j++) cmdQ[j] = wiperToRad(j, wiperMv[JOINT_CH[j]]);
  limp = false;
  writeServos();                                         // load targets first...
  digitalWrite(PIN_PCA_OE, LOW);                         // ...then enable the outputs
}

// ---------- 74HC4051 wiper feedback (non-blocking) ----------
// Both muxes share the select lines, so one step gives channel n and channel n + 6.
uint8_t muxCh = 0; bool muxSettling = false; uint32_t muxStepUs = 0;

void muxSelect(uint8_t ch) {
  digitalWrite(PIN_MUX_S0, ch & 1);
  digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
  digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
}

void storeWiper(int ch, int32_t mv) {
  int32_t* h = wiperHist[ch];
  h[0] = h[1]; h[1] = h[2]; h[2] = mv;
  int32_t lo = min(h[0], min(h[1], h[2])), hi = max(h[0], max(h[1], h[2]));
  wiperMv[ch] = h[0] + h[1] + h[2] - lo - hi;            // median of 3
}

void wiperPoll() {
  uint32_t now = micros();
  if (!muxSettling) {
    if (now - muxStepUs < MUX_STEP_US) return;
    muxSelect(muxCh);
    muxStepUs = micros(); muxSettling = true;
    return;
  }
  if (now - muxStepUs < MUX_SETTLE_US) return;
  storeWiper(muxCh, analogReadMilliVolts(PIN_MUXA_Z));
  storeWiper(muxCh + MUX_CHANNELS, analogReadMilliVolts(PIN_MUXB_Z));
  muxSettling = false;
  if (++muxCh >= MUX_CHANNELS) { muxCh = 0; if (muxPass < 3 && ++muxPass >= 3) wipersReady = true; }
}

float wiperToRad(int j, int32_t mv) {
  float span = WIPER_MV_AT_HALF[j] - WIPER_MV_AT_0[j];
  return span == 0 ? 0 : 0.5f * (mv - WIPER_MV_AT_0[j]) / span;
}

// First joint whose wiper reads outside the plausible window (loose wire), or -1.
int badWiper() {
  for (int j = 0; j < N_JOINTS; j++) {
    int32_t mv = wiperMv[JOINT_CH[j]];
    if (mv < WIPER_MIN_MV || mv > WIPER_MAX_MV) return j;
  }
  return -1;
}

// ---------- battery and IMU (50 Hz) ----------

#define ADXL_DEVID       0x00
#define ADXL_BW_RATE     0x2C
#define ADXL_POWER_CTL   0x2D
#define ADXL_DATA_FORMAT 0x31
#define ADXL_DATAX0      0x32

void imuInit() {
  uint8_t id = 0;
  imuOk = i2cRead(I2C_ADDR_ADXL345, ADXL_DEVID, &id, 1) && id == 0xE5;
  if (!imuOk) return;
  i2cWrite8(I2C_ADDR_ADXL345, ADXL_BW_RATE, 0x0A);       // 100 Hz output, 50 Hz bandwidth
  i2cWrite8(I2C_ADDR_ADXL345, ADXL_DATA_FORMAT, 0x0B);   // full resolution, +/-16 g
  i2cWrite8(I2C_ADDR_ADXL345, ADXL_POWER_CTL, 0x08);     // measure
}

// Servos off, and tell the laptop which command it ended.
void stopWithError(const char* why) {
  uint32_t seq = playing ? playSeq : lastSeq;
  goLimp(); answer(seq, "%s", why);
}

// A PCA9685 that lost power for a moment answers again, but sleeps with default registers.
bool pcaAwake() {
  uint8_t mode = 0;
  return i2cRead(I2C_ADDR_PCA9685, PCA_MODE1, &mode, 1) && (mode & 0x30) == 0x20;   // awake, auto-increment
}

void slowChecks() {
  uint32_t now = millis();
  if (now - lastSlowMs < 20) return;
  lastSlowMs = now;

  float v = analogReadMilliVolts(PIN_VBAT_SENSE) / 1000.0f * VBAT_SCALE * VBAT_CAL;
  vbatAvg = vbatAvg < 0 ? v : vbatAvg + 0.02f * (v - vbatAvg);   // ~1 s average
  if (pcaOk && now - lastPcaTryMs >= PCA_RETRY_MS) { lastPcaTryMs = now; pcaOk = pcaAwake(); }
  if (!pcaOk) {                                          // chip or its wiring dropped out
    if (!limp) stopWithError("ERR no_pca9685");
    if (now - lastPcaTryMs >= PCA_RETRY_MS) { lastPcaTryMs = now; pcaErrors = 0; pcaOk = pcaInit(); }
  }
  bool batSensed = vbatAvg > 2.0f;                       // below that: USB only, no pack
  lowBat = batSensed && vbatAvg < VBAT_LOW_V;
  if (batSensed && vbatAvg < VBAT_CUTOFF_V && !limp) {
    char why[24]; snprintf(why, sizeof(why), "ERR battery %.2f", vbatAvg);
    stopWithError(why);
  }

  if (imuOk) {
    uint8_t b[6];
    if (i2cRead(I2C_ADDR_ADXL345, ADXL_DATAX0, b, 6)) {
      float a[3];
      for (int i = 0; i < 3; i++) a[i] = (int16_t)((b[2 * i + 1] << 8) | b[2 * i]);   // low byte first
      float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      if (n > 1) tiltDeg = acosf(constrain(IMU_UP_SIGN * a[IMU_UP_AXIS] / n, -1.0f, 1.0f)) * 57.2958f;
    }
#if FALL_STOP
    if (tiltDeg > FALL_TILT_DEG && !limp) {
      if (!tiltOverSinceMs) tiltOverSinceMs = now;
      if (now - tiltOverSinceMs >= FALL_MS) {
        stopWithError("ERR fell");
      }
    } else tiltOverSinceMs = 0;
#endif
  }

  // status LED: solid = moving/holding, slow blink = limp, fast blink = low battery or a missing chip
  bool fault = lowBat || !pcaOk || !wipersReady;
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

// Send "<seq> <text>" and remember it, so a resent command gets the same answer
// (a refused move must never come back as DONE).
void answer(uint32_t seq, const char* fmt, ...) {
  char text[36], out[48];
  va_list a; va_start(a, fmt); vsnprintf(text, sizeof(text), fmt, a); va_end(a);
  snprintf(out, sizeof(out), "%lu %s", (unsigned long)seq, text);
  if (seq == lastSeq) memcpy(lastAnswer, out, sizeof(out));
  reply(out);
}

void handlePacket() {
  int len = udp.parsePacket();
  if (len <= 0) return;
  char buf[64]; len = udp.read(buf, sizeof(buf) - 1); buf[len > 0 ? len : 0] = 0;
  peerIp = udp.remoteIP(); peerPort = udp.remotePort();
  unsigned long seq; char cmd[16] = ""; int arg = 0, ikHip = 0, ikKnee = 0, ikAnkle = 0;
  int nf = sscanf(buf, "%lu %15s %d %d %d %d", &seq, cmd, &arg, &ikHip, &ikKnee, &ikAnkle);
  if (nf < 2) return;
  if (seq == lastSeq) {                         // laptop resent because our answer got lost
    if (lastAnswer[0]) reply(lastAnswer);
    return;
  }
  lastSeq = seq; lastAnswer[0] = 0;
  if (!strcmp(cmd, "STOP")) { playing = nullptr; answer(seq, "DONE"); return; }
  if (!strcmp(cmd, "LIMP")) { goLimp(); answer(seq, "DONE"); return; }
  if (!strcmp(cmd, "RAW"))  { rawTelemetry = arg != 0; answer(seq, "DONE"); return; }
  if (!strcmp(cmd, "WAIT")) { answer(seq, "DONE"); return; }
  const Move* m = findMove(cmd, arg);
  if (!m) { answer(seq, "ERR unknown %s %d", cmd, arg); return; }
  if (playing) { answer(seq, "ERR busy"); return; }
  if (!pcaOk) { answer(seq, "ERR no_pca9685"); return; }
  if (limp && !wipersReady) { answer(seq, "ERR no_wiper_feedback"); return; }
  if (limp && badWiper() >= 0) { answer(seq, "ERR bad_wiper joint %d", badWiper()); return; }
  if (lowBat) { answer(seq, "ERR low_battery %.2f", vbatAvg); return; }
  if (nf == 6 && !strcmp(cmd, "KICK")) m = kickWithStrike(m, ikHip, ikKnee, ikAnkle);  // not while busy
  if (limp) goActive();
  playing = m; playSeq = seq; playStartMs = millis();
  answer(seq, "ACK");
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
      playing = nullptr;
      answer(playSeq, "DONE");
    }
  }
  // The PCA9685 only puts out a new pulse every 20 ms, so 100 Hz updates are plenty
  // and keep the loop free for the wiper reads.
  if (now - lastServoUs >= 10000UL) { lastServoUs = now; writeServos(); }
}

void telemetry() {
  if (!peerPort) return;
  uint32_t ms = millis();
  if (ms - lastTelMs >= 1000 / TELEMETRY_HZ) {
    lastTelMs = ms;
    char out[160]; int n = snprintf(out, sizeof(out), "TEL %lu", (unsigned long)ms);
    for (int j = 0; j < N_JOINTS && n < (int)sizeof(out) - 10; j++) {
      int32_t mv = wiperMv[JOINT_CH[j]];
      n += rawTelemetry ? snprintf(out + n, sizeof(out) - n, " %ld", (long)mv)
                        : snprintf(out + n, sizeof(out) - n, " %.3f", wiperToRad(j, mv));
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
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  muxSelect(0);
  Serial.begin(115200);
  analogReadResolution(12); analogSetPinAttenuation(PIN_VBAT_SENSE, ADC_11db);
  analogSetPinAttenuation(PIN_MUXA_Z, ADC_11db); analogSetPinAttenuation(PIN_MUXB_Z, ADC_11db);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  pcaOk = pcaInit();
  imuInit();
  Serial.printf("I2C: PCA9685 0x40 %s | ADXL345 0x53 %s\n", pcaOk ? "ok" : "MISSING", imuOk ? "ok" : "MISSING");

  bool joined = false;
  if (strlen(WIFI_SSID)) {
    WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t t0 = millis();                     // servos are still off, so waiting here is safe
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_JOIN_MS) { delay(250); Serial.print("."); }
    joined = WiFi.status() == WL_CONNECTED;
    if (joined) Serial.printf("\njoined %s, ip %s\n", WIFI_SSID, WiFi.localIP().toString().c_str());
    else { Serial.printf("\n%s not found\n", WIFI_SSID); WiFi.disconnect(true); WiFi.mode(WIFI_AP); }
  }
  if (!joined) {
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.printf("access point %s, ip %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  WiFi.setSleep(false);                         // no power-save latency spikes
  udp.begin(UDP_PORT);
  lastTickUs = micros();
}

void loop() {
  handlePacket();
  wiperPoll();
  tick();
  slowChecks();
  telemetry();
}
