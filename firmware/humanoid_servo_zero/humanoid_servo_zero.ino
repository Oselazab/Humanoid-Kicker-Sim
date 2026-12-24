// Set and test the servo zero positions over Wi-Fi, for the Humanoid_vB_BuckModules
// carrier board (v2 and v3 share this pinout).
//
// Board: NodeMCU-32S (or ESP32 Dev Module), Arduino ESP32 core 3.x, no extra libraries.
//
// The ESP32 joins the Wi-Fi network in wifi_secrets.h (copy wifi_secrets.example.h). The page
// is served by a PC on the same network: run  python pc_server/zero_server.py  there. It finds
// the board by itself and opens the page.
//
// Changes that need no upload: the page /settings lists every value in settings.h, the servo data of
// each joint and the Wi-Fi network (settings_store.h). Moves come from files on the PC and are sent
// with the start request (pose_moves.h, page /moves). A new sketch is needed only for new functions.
//
// For each joint: power it, trim it until the joint is at its zero pose, save, check the
// direction, measure the wiper. The page then shows the lines to paste into
// humanoid_kicker_esp32/config.h. Saved values also stay in the ESP32's flash.
//
// After the first USB upload, new versions can be uploaded over Wi-Fi: in the Arduino IDE choose
// the network port "kicker-zero"; the upload password is the Wi-Fi password.
//
// When the leg joints are zeroed, the page's "Leg movement" link moves whole legs with inverse
// kinematics (leg_ik.h, leg_moves.h) and the foot paths of the simulated moves (sim_moves.h).
//
// The page's "Stand and limits" link (/setup) sets the standing pose of all joints at once, saves how
// far each joint may turn, and tests the movements (joint_limits.h). Every command respects saved limits.
//
// Zero pose = every joint angle 0 = standing straight: legs straight, soles flat, arms down.
//
// Servos are off at power-up. All of them switch off on an I2C fault, when the battery sags,
// or when no page has been connected for PAGE_LOST_OFF_MS. Hold the robot on a stand.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <math.h>
#include <stdarg.h>
#include "leg_ik.h"
#include "wifi_secrets.h"   // WIFI_SSID, WIFI_PASSWORD; not in git

// ---- Wi-Fi ---------------------------------------------------------------------
#define WIFI_RETRY_MS   15000  // then the other network, if one was saved on the page
#define OTA_NAME        "kicker-zero"
#define FIND_PORT       4212   // the PC broadcasts FIND_QUERY here, the board answers FIND_REPLY
#define FIND_QUERY      "KICKER-ZERO?"
#define FIND_REPLY      "KICKER-ZERO"

// ---- Joints ------------------------------------------------------------------------
// Everything else that can be adjusted is in settings.h and is changed on the page, not here.
// The zero pulse widths are only valid for the PCA_OSC_HZ they were set with; the main firmware
// (humanoid_kicker_esp32/config.h) must use the same one.
#define N_JOINTS        10
#define N_CH            12
static const uint8_t DEFAULT_CH[N_JOINTS] = {0, 6, 1, 7, 2, 8, 3, 9, 4, 10};   // servo header of each joint, can be changed on /setup
// 2026-12-24: two servos died. They sit in the elbows now, so both elbows start disabled; enable
// them on /setup when new servos are fitted.
static const uint8_t DEFAULT_USE[N_JOINTS] = {1, 1, 1, 1, 1, 1, 1, 1, 0, 0};
static const int8_t DEFAULT_DIR[N_JOINTS] = {1, -1, 1, -1, 1, -1, 1, -1, 1, -1};

#define PROBE_RAD (PROBE_DEG * 0.01745329f)
// Direction check and wiper measurement move to the side that is free. The elbow stops at +10 deg.
static const int8_t DEFAULT_PROBE[N_JOINTS] = {1, 1, 1, 1, 1, 1, 1, 1, -1, -1};

// ---------- types (above the first function: the Arduino IDE puts its prototypes there) ----------
enum JobType : uint8_t { JOB_NONE, JOB_TEST, JOB_WIPER, JOB_SWEEP };
struct Job { JobType type; uint8_t joint, step; bool arrived; uint32_t arrivedMs; float startUs; int32_t mvA[N_CH]; int32_t mvZero; bool live; float atLo; };
enum LegPhase : uint8_t { LEG_IDLE, LEG_POWER, LEG_GLIDE, LEG_PATH };
struct LegRun { LegPhase phase; uint8_t legs; MoveParams m; int cycles, cycle; float percent, s, rate; bool stopping; uint32_t nextPowerMs; };
struct PoseRun { LegPhase phase; uint16_t mask; int n, cycles, cycle; float percent, t, rate; bool stopping; char name[24]; };
struct Net { char ssid[33], pass[65]; };
struct Out { char* p; size_t cap, n; };     // text being built for the page

// ---------- calibration (kept in flash) ----------
#define CAL_VERSION 1
#define DONE_ZERO  1
#define DONE_DIR   2
#define DONE_WIPER 4
struct Cal {
  uint32_t version;
  int16_t centre[N_JOINTS];
  int8_t  dir[N_JOINTS];
  uint8_t done[N_JOINTS];
  int16_t mv0[N_JOINTS], mvHalf[N_JOINTS];
};
Cal cal;

// Which joints have a working servo, and the header each one is plugged into.
#define USE_VERSION 1
struct Use { uint32_t version; uint8_t ch[N_JOINTS], on[N_JOINTS]; };
Use use;

// Servo data of each joint. The wiper millivolts at servo angles 0, 90 and 180 are used until the
// wiper is measured on the page. 1200 at 90 is what six of the robot's servos gave on 2026-12-24,
// their ends are an estimate. Servo angle 90 = 1500 us. fb -1: feedback input = servo header.
#define JC_VERSION 1
struct JointCfg { uint32_t version; int16_t usMin[N_JOINTS], usMax[N_JOINTS], mv0[N_JOINTS], mv90[N_JOINTS], mv180[N_JOINTS]; float usPerDeg[N_JOINTS]; int8_t fb[N_JOINTS], probe[N_JOINTS]; };
JointCfg jc;
Preferences prefs;

float usPerDeg(int j) { return jc.usPerDeg[j]; }
float usPerRad(int j) { return jc.usPerDeg[j] * 57.29578f; }
int fbCh(int j) { return jc.fb[j] < 0 ? use.ch[j] : jc.fb[j]; }

float mapMv(int j, float servoDeg) {
  float x = (servoDeg - 90) / 90;
  return jc.mv90[j] + (x >= 0 ? x * (jc.mv180[j] - jc.mv90[j]) : -x * (jc.mv0[j] - jc.mv90[j]));
}

float mapServoDeg(int j, float mv) {
  float x = (mv - jc.mv90[j]) / (jc.mv180[j] - jc.mv90[j]);       // above 90 degrees when positive
  if (x < 0) x = -(mv - jc.mv90[j]) / (jc.mv0[j] - jc.mv90[j]);
  return 90 + 90 * x;
}

// The wiper numbers belong to one zero and one direction.
void forgetWiper(int j) {
  float zeroDeg = 90 + (cal.centre[j] - 1500) / usPerDeg(j);
  cal.done[j] &= ~DONE_WIPER;
  cal.mv0[j] = lroundf(mapMv(j, zeroDeg)); cal.mvHalf[j] = lroundf(mapMv(j, zeroDeg + cal.dir[j] * 28.64789f));
}

void calDefaults() {
  memset(&cal, 0, sizeof(cal));
  cal.version = CAL_VERSION;
  for (int j = 0; j < N_JOINTS; j++) {
    cal.centre[j] = 1500; cal.dir[j] = DEFAULT_DIR[j];
    forgetWiper(j);
  }
}

bool calSave() { return prefs.putBytes("cal", &cal, sizeof(cal)) == sizeof(cal); }

void calLoad() {
  if (prefs.getBytesLength("cal") != sizeof(cal) || prefs.getBytes("cal", &cal, sizeof(cal)) != sizeof(cal) ||
      cal.version != CAL_VERSION) calDefaults();
  for (int j = 0; j < N_JOINTS; j++) if (!(cal.done[j] & DONE_WIPER)) forgetWiper(j);   // saved with older defaults
}

// ---------- state ----------
Job job;
LegRun legRun;                        // leg movement, see leg_moves.h
PoseRun poseRun;                      // move sent by the PC, see pose_moves.h
Net netSaved;                         // network saved on the page; empty = only the one in wifi_secrets.h
volatile uint32_t netChangedMs = 0, restartMs = 0;
bool busy();                          // a movement or test is running

bool on[N_JOINTS];
float us[N_JOINTS], goal[N_JOINTS];   // pulse now and where it is ramping to
int32_t wiperMv[N_CH], wiperHist[N_CH][3];
bool pcaOk = false;
void standStop();                     // joint_limits.h
bool uploading = false;               // Wi-Fi upload running: servos stay off
uint8_t pcaErrors = 0;
float vbat = -1, usToTicks = 0;
uint32_t lastPageMs = 0, lastServoMs = 0, lastSlowMs = 0, lastPcaMs = 0;
char msg[140] = "Servos are off.";
SemaphoreHandle_t mtx;                // the web server runs in its own task

void say(const char* fmt, ...) {
  va_list a; va_start(a, fmt); vsnprintf(msg, sizeof(msg), fmt, a); va_end(a);
  Serial.println(msg);
}

static const char* const JOINT_NAME[N_JOINTS] = {"left hip", "right hip", "left knee", "right knee", "left ankle",
  "right ankle", "left shoulder", "right shoulder", "left elbow", "right elbow"};

// ---------- PCA9685 ----------
bool i2cWrite(uint8_t addr, uint8_t reg, const uint8_t* d, size_t n) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(d, n);
  return Wire.endTransmission() == 0;
}
bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t v) { return i2cWrite(addr, reg, &v, 1); }

bool pcaInit() {
  int pre = constrain((int)lroundf((float)PCA_OSC_HZ / (4096.0f * SERVO_FRAME_HZ)) - 1, 3, 255);
  usToTicks = (float)PCA_OSC_HZ / ((pre + 1) * 1e6f);
  bool ok = i2cWrite8(ADDR_PCA9685, 0x00, 0x10);      // sleep, needed to set the prescaler
  ok = ok && i2cWrite8(ADDR_PCA9685, 0xFE, (uint8_t)pre);
  ok = ok && i2cWrite8(ADDR_PCA9685, 0x01, 0x04);     // totem pole, low while OE is high
  ok = ok && i2cWrite8(ADDR_PCA9685, 0xFD, 0x10);     // all outputs off
  ok = ok && i2cWrite8(ADDR_PCA9685, 0x00, 0x20);     // wake, auto-increment
  delay(1);
  pcaErrors = 0;
  return ok;
}

bool pcaAwake() {                                     // false after a power dip reset the chip
  Wire.beginTransmission(ADDR_PCA9685); Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(ADDR_PCA9685, 1) != 1) return false;
  return (Wire.read() & 0x30) == 0x20;
}

bool writeServos() {
  uint8_t b[N_CH * 4];
  for (int c = 0; c < N_CH; c++) { b[4 * c] = b[4 * c + 1] = b[4 * c + 2] = 0; b[4 * c + 3] = 0x10; }
  for (int j = 0; j < N_JOINTS; j++) {
    if (!on[j]) continue;
    int c = use.ch[j];                              // staggered starts, as in the main firmware
    uint16_t a = c * 256, z = a + (uint16_t)lroundf(us[j] * usToTicks);
    b[4 * c] = a & 0xFF; b[4 * c + 1] = a >> 8; b[4 * c + 2] = z & 0xFF; b[4 * c + 3] = (z >> 8) & 0x0F;
  }
  return i2cWrite(ADDR_PCA9685, 0x06, b, sizeof(b));
}

void allOff() {
  digitalWrite(PIN_PCA_OE, HIGH);
  job.type = JOB_NONE; legRun.phase = poseRun.phase = LEG_IDLE; standStop();
  for (int j = 0; j < N_JOINTS; j++) on[j] = false;
  if (pcaOk) writeServos();
}

int nOn() { int n = 0; for (int j = 0; j < N_JOINTS; j++) n += on[j]; return n; }

// ---------- wipers ----------
void muxSelect(int y) {
  digitalWrite(PIN_MUX_S0, y & 1); digitalWrite(PIN_MUX_S1, (y >> 1) & 1); digitalWrite(PIN_MUX_S2, (y >> 2) & 1);
  delayMicroseconds(20);
}

int32_t readMv(uint8_t pin) {
  uint32_t s = 0;
  for (int i = 0; i < 8; i++) s += analogReadMilliVolts(pin);
  return s / 8;
}

void storeWiper(int ch, int32_t mv) {                 // median of the last 3
  int32_t* h = wiperHist[ch];
  h[0] = h[1]; h[1] = h[2]; h[2] = mv;
  int32_t lo = min(h[0], min(h[1], h[2])), hi = max(h[0], max(h[1], h[2]));
  wiperMv[ch] = h[0] + h[1] + h[2] - lo - hi;
}

void wiperPoll() {                                    // one mux input per call
  static uint8_t y = 0;
  muxSelect(y);
  storeWiper(y, readMv(PIN_MUXA_Z));
  storeWiper(y + 6, readMv(PIN_MUXB_Z));
  y = (y + 1) % 6;
}

int32_t jointMv(int j) { return wiperMv[fbCh(j)]; }
bool wiperLive(int j) { return jointMv(j) >= WIPER_MIN_MV && jointMv(j) <= WIPER_MAX_MV; }

// Where the servo is now, so powering it does not make it jump.
float usFromWiper(int j) {
  float u;
  if (cal.done[j] & DONE_WIPER)
    u = cal.centre[j] + cal.dir[j] * 0.5f * usPerRad(j) * (jointMv(j) - cal.mv0[j]) / (float)(cal.mvHalf[j] - cal.mv0[j]);
  else
    u = 1500 + (mapServoDeg(j, jointMv(j)) - 90) * usPerDeg(j);
  return constrain(u, (float)jc.usMin[j], (float)jc.usMax[j]);
}

float angleUs(int j, float q) {
  float u = cal.centre[j] + cal.dir[j] * q * usPerRad(j);
  return constrain(u, (float)jc.usMin[j], (float)jc.usMax[j]);
}
float jointDeg(int j, float u) { return cal.dir[j] * (u - cal.centre[j]) / usPerDeg(j); }

// ---------- commands ----------
bool canPower() {
  if (vbat > VBAT_HIGH_V) { say("Supply reads %.1f V (limit %.1f V). Switch it off and check the voltage sensing.", vbat, VBAT_HIGH_V); return false; }
  if (uploading) { say("A new sketch is being uploaded."); return false; }
  if (!pcaOk) { say("PCA9685 is not answering. Check its control wires and 3V3."); return false; }
  if (vbat >= VBAT_PRESENT_V && vbat < VBAT_LOW_V) { say("Battery is %.1f V. Charge it first (%.1f V minimum).", vbat, VBAT_LOW_V); return false; }
  return true;
}

bool powerOn(int j, float startUs) {
  if (on[j]) return true;
  if (!use.on[j]) { say("%s is disabled.", JOINT_NAME[j]); return false; }
  us[j] = goal[j] = startUs; on[j] = true;
  if (!writeServos()) { allOff(); say("I2C error, all servos off."); return false; }
  digitalWrite(PIN_PCA_OE, LOW);
  return true;
}

void startJob(JobType t, int j) {
  memset(&job, 0, sizeof(job));
  job.type = t; job.joint = j; job.startUs = goal[j];
}

#include "joint_limits.h"

bool busy() { return job.type || legRun.phase != LEG_IDLE || poseRun.phase != LEG_IDLE || standRun.active; }

// Runs one command from the page. arg is tenths of a degree for "nudge" and "goto", 1 = confirmed for "on".
void command(const char* c, int j, int arg) {
  if (!strcmp(c, "off")) { allOff(); say("All servos off."); return; }
  if (!strcmp(c, "restart")) { allOff(); say("Restarting the board."); restartMs = millis() | 1; return; }
  if ((legRun.phase != LEG_IDLE || poseRun.phase != LEG_IDLE) && strcmp(c, "offone") && strcmp(c, "reset")) { say("Wait for the movement, or stop it."); return; }
  if (standRun.active && strcmp(c, "offone") && strcmp(c, "reset")) { say("Wait until the standing pose is reached."); return; }
  if (!strcmp(c, "stand") || !strcmp(c, "standsave")) {
    if (job.type) { say("Wait for the running test."); return; }
    if (c[5]) standSave(); else standStart(arg);
    return;
  }
  if (!strcmp(c, "reset")) { allOff(); calDefaults(); for (int k = 0; k < N_JOINTS; k++) limClear(k); say(calSave() && limSave() ? "All saved values cleared." : "Could not write to flash."); return; }

  if (j < 0 || j >= N_JOINTS) { say("Unknown joint."); return; }
  const char* name = JOINT_NAME[j];
  if (!strcmp(c, "offone")) {
    if (job.type && job.joint == j) job.type = JOB_NONE;
    on[j] = false; standStop();
    if (j < 6 && legRun.phase != LEG_IDLE) { legRun.phase = LEG_IDLE; for (int k = 0; k < 6; k++) goal[k] = us[k]; }
    if (poseRun.phase != LEG_IDLE) { poseRun.phase = LEG_IDLE; for (int k = 0; k < N_JOINTS; k++) goal[k] = us[k]; }
    if (!nOn()) allOff();
    else if (!writeServos()) { allOff(); say("I2C error, all servos off."); return; }
    say("%s off.", name); return;
  }
  if (job.type) { say("Wait for the running test."); return; }
  if (!strcmp(c, "use") || !strcmp(c, "chan")) { useCommand(c[0] == 'u', j, arg); return; }
  if (!use.on[j]) { say("%s is disabled. Enable it on the Stand and limits page.", name); return; }
  if (!strcmp(c, "on")) {
    if (!canPower()) return;
    if (!wiperLive(j) && !arg) { say("%s has no wiper signal, so it would jump. Confirm on the page.", name); return; }
    if (powerOn(j, wiperLive(j) ? usFromWiper(j) : bounded(j, cal.centre[j])))
      say(vbat < VBAT_PRESENT_V ? "%s has a signal, but no battery is connected." : "%s on.", name);
    return;
  }
  if (!strcmp(c, "flip")) {
    cal.dir[j] = -cal.dir[j]; cal.done[j] |= DONE_DIR; forgetWiper(j);
    if (on[j]) setGoal(j, cal.centre[j]);
    say(calSave() ? "%s direction reversed and saved." : "%s: could not write to flash.", name); return;
  }
  if (!strcmp(c, "dirok")) { cal.done[j] |= DONE_DIR; say(calSave() ? "%s direction confirmed." : "%s: could not write to flash.", name); if (on[j]) setGoal(j, cal.centre[j]); return; }
  if (!strcmp(c, "limclr")) { limClear(j); say(limSave() ? "%s limits cleared." : "%s: could not write to flash.", name); return; }

  if (!on[j]) { say("Turn the %s on first.", name); return; }
  if (!strcmp(c, "nudge")) {
    float u = goal[j] + cal.dir[j] * arg / 10.0f * usPerDeg(j);
    if (setGoal(j, u)) return;
    if (goal[j] <= jc.usMin[j] || goal[j] >= jc.usMax[j]) say("%s is at the end of the pulse range. Move the horn by one tooth.", name);
    else say("%s is at its saved limit.", name);
  } else if (!strcmp(c, "goto")) {
    if (arg < 0 || arg > 1800) { say("Enter a servo angle from 0 to 180 degrees."); return; }
    if (setGoal(j, 1500 + (arg / 10.0f - 90) * usPerDeg(j))) say("%s going to servo angle %.1f degrees.", name, arg / 10.0f);
    else say("%s going to its saved limit; %.1f degrees is outside.", name, arg / 10.0f);
  } else if (!strcmp(c, "mid")) { say(setGoal(j, 1500) ? "%s going to 1500 us, the middle of the servo." : "%s going to its saved limit; 1500 us is outside.", name);
  } else if (!strcmp(c, "zero")) { setGoal(j, cal.centre[j]); say("%s going to its zero.", name);
  } else if (!strcmp(c, "probe")) { setGoal(j, angleUs(j, jc.probe[j] * PROBE_RAD)); say("Watch which way the %s moves.", name);
  } else if (!strcmp(c, "save")) {
    if (us[j] != goal[j]) { say("%s is still moving. Save again when it stops.", name); return; }
    cal.centre[j] = (int16_t)lroundf(goal[j]); cal.done[j] |= DONE_ZERO; forgetWiper(j);
    us[j] = goal[j] = cal.centre[j];
    say(calSave() ? "%s zero saved at %d us." : "%s: could not write to flash (%d us).", name, cal.centre[j]);
  } else if (!strcmp(c, "limit")) { limitHere(j, arg);
  } else if (!strcmp(c, "sweep")) { sweepStart(j);
  } else if (!strcmp(c, "test")) { startJob(JOB_TEST, j); say("Testing the %s.", name);
  } else if (!strcmp(c, "wiper")) {
    if ((cal.done[j] & (DONE_ZERO | DONE_DIR)) != (DONE_ZERO | DONE_DIR)) { say("Save the zero and check the direction of the %s first.", name); return; }
    startJob(JOB_WIPER, j); say("Measuring the %s wiper.", name);
  } else say("Unknown command.");
}

// ---------- servo test and wiper measurement ----------
void jobTick() {
  if (!job.type) return;
  int j = job.joint, ch = fbCh(j);
  if (us[j] != goal[j]) { job.arrived = false; if (job.type == JOB_SWEEP) sweepBlockCheck(j); return; }
  if (!job.arrived) { job.arrived = true; job.arrivedMs = millis(); return; }
  if (millis() - job.arrivedMs < SETTLE_MS) return;
  const char* name = JOINT_NAME[j];

  if (job.type == JOB_TEST) {
    if (job.step == 0) { jobTarget(job.startUs - TEST_US); return; }
    if (job.step == 1) { memcpy(job.mvA, wiperMv, sizeof(wiperMv)); jobTarget(job.startUs + TEST_US); return; }
    if (job.step == 2) {
      int best = 0; int32_t d[N_CH];
      for (int c = 0; c < N_CH; c++) { d[c] = wiperMv[c] - job.mvA[c]; if (abs(d[c]) > abs(d[best])) best = c; }
      const int32_t expect = TEST_MV_EXPECT;
      if (abs(d[best]) < expect / 4) say("%s: no wiper moved. If the servo did not move either, check power and signal at J_SRV%d.", name, use.ch[j]);
      else if (best != ch) say("%s: the wiper on J_SRV%d moved instead of J_SRV%d. Two plugs or signal jumpers are swapped.", name, best, ch);
      else if (abs(d[ch]) < expect / 2) say("%s moved less than expected (%ld of about %ld mV). Blocked joint or low servo voltage?", name, (long)abs(d[ch]), (long)expect);
      else say("%s servo and wiper work (%+ld mV).", name, (long)d[ch]);
      jobTarget(job.startUs); return;
    }
    job.type = JOB_NONE; return;
  }

  if (job.type == JOB_SWEEP) { sweepStep(j); return; }

  // JOB_WIPER: zero, probe, back to zero
  if (job.step == 0) { jobTarget(cal.centre[j]); return; }
  if (job.step == 1) { job.mvZero = wiperMv[ch]; jobTarget(angleUs(j, jc.probe[j] * PROBE_RAD)); return; }
  if (job.step == 2) {
    float moved = jointDeg(j, us[j]) / 57.29578f;     // shorter than PROBE_RAD if the pulse range ended
    int32_t atProbe = wiperMv[ch];
    int32_t half = moved != 0 ? job.mvZero + lroundf((atProbe - job.mvZero) * 0.5f / moved) : job.mvZero;
    if (job.mvZero < WIPER_MIN_MV || job.mvZero > WIPER_MAX_MV || atProbe < WIPER_MIN_MV || atProbe > WIPER_MAX_MV)
      say("%s: no usable wiper signal (%ld mV). Check pin 4 of J_SRV%d.", name, (long)job.mvZero, ch);
    else if (abs(half - job.mvZero) < WIPER_MIN_HALF_MV)
      say("%s: the wiper barely changed (%ld to %ld mV). Not saved. Is the joint blocked?", name, (long)job.mvZero, (long)atProbe);
    else {
      cal.mv0[j] = job.mvZero; cal.mvHalf[j] = half; cal.done[j] |= DONE_WIPER;
      say(calSave() ? "%s wiper saved: %d mV at zero, %d mV at +0.5 rad." : "%s: could not write to flash (%d, %d mV).", name, cal.mv0[j], cal.mvHalf[j]);
    }
    jobTarget(cal.centre[j]); return;
  }
  job.type = JOB_NONE;
}

// ---------- text for the page ----------
void put(Out& o, const char* fmt, ...) {
  if (o.n + 1 >= o.cap) return;
  va_list a; va_start(a, fmt); int k = vsnprintf(o.p + o.n, o.cap - o.n, fmt, a); va_end(a);
  if (k > 0) o.n = min(o.cap - 1, o.n + (size_t)k);
}

#include "leg_moves.h"
#include "pose_moves.h"
#include "settings_store.h"

// ---------- periodic work ----------
void servoTick() {
  uint32_t now = millis();
  if (now - lastServoMs < 20) return;
  float dt = min((now - lastServoMs) / 1000.0f, 0.05f); lastServoMs = now;
  if (!nOn() && legRun.phase == LEG_IDLE && !standRun.active) return;

  uint32_t quiet = now - lastPageMs;
  if (quiet > PAGE_LOST_OFF_MS) { allOff(); say("Page was closed for %ld s, all servos off.", (long)PAGE_LOST_OFF_MS / 1000); return; }
  if (quiet > PAGE_LOST_HOLD_MS) {
    bool moving = job.type != JOB_NONE || standRun.active;
    standStop();
    for (int j = 0; j < N_JOINTS; j++) if (on[j] && goal[j] != us[j]) { goal[j] = us[j]; moving = true; }
    job.type = JOB_NONE;
    if (legRun.phase != LEG_IDLE) { legHold(nullptr); moving = true; }
    if (poseRun.phase != LEG_IDLE) { poseRun.phase = LEG_IDLE; moving = true; }
    if (moving) say("Connection to the page was lost, movement stopped.");
  }

  for (int j = 0; j < N_JOINTS; j++) {
    float e = goal[j] - us[j], lim = RAMP_US_PER_S * dt;
    us[j] = fabsf(e) <= lim ? goal[j] : us[j] + (e > 0 ? lim : -lim);
  }
  standTick();
  legTick(dt);
  poseTick(dt);
  if (writeServos()) pcaErrors = 0;
  else if (++pcaErrors >= 5) { allOff(); pcaOk = false; say("Lost the PCA9685, all servos off."); return; }
  jobTick();
}

void slowTick() {
  uint32_t now = millis();
  if (now - lastSlowMs >= 20) {
    lastSlowMs = now;
    float v = analogReadMilliVolts(PIN_VBAT_SENSE) / 1000.0f * VBAT_SCALE;
    vbat = vbat < 0 ? v : vbat + 0.05f * (v - vbat);  // about 0.4 s average
    if (nOn() && vbat >= VBAT_PRESENT_V && vbat < VBAT_CUTOFF_V) { allOff(); say("Battery fell to %.1f V, all servos off.", vbat); }
    digitalWrite(PIN_STAT_LED, pcaOk ? (nOn() ? HIGH : (now / 500) & 1) : (now / 100) & 1);
  }
  if (now - lastPcaMs >= 1000) {
    lastPcaMs = now;
    if (pcaOk && !pcaAwake()) { allOff(); pcaOk = false; say("The PCA9685 lost power or its connection, all servos off."); }
    if (!pcaOk && (pcaOk = pcaInit())) say("PCA9685 ready. Servos are off.");
  }
}

// ---------- state and config text ----------
size_t stateJson(char* buf, size_t cap) {
  Out o = {buf, cap, 0};
  put(o, "{\"msg\":\"%s\",\"vbat\":%.2f,\"pca\":%d,\"job\":%d,\"stand\":%d,\"j\":[", msg, max(vbat, 0.0f), pcaOk, job.type ? job.joint : -1, standRun.active);
  char a[2][12];
  for (int j = 0; j < N_JOINTS; j++) {
    for (int k = 0; k < 2; k++) { float d; if (limDeg(j, 2 * k - 1, d)) snprintf(a[k], sizeof(a[k]), "%.1f", d); else strcpy(a[k], "null"); }
    put(o, "%s{\"on\":%d,\"us\":%.0f,\"deg\":%.1f,\"mv\":%d,\"wd\":%.0f,\"c\":%d,\"dir\":%d,\"done\":%d,\"move\":%d,\"lim\":[%s,%s],\"use\":%d,\"ch\":%d,\"sd\":%.1f,\"ud\":%.7g}", j ? "," : "",
        on[j], us[j], jointDeg(j, us[j]), wiperLive(j) ? (int)jointMv(j) : -1, 90 + (usFromWiper(j) - 1500) / usPerDeg(j), cal.centre[j], cal.dir[j], cal.done[j],
        on[j] && us[j] != goal[j], a[0], a[1], use.on[j], use.ch[j], 90 + (us[j] - 1500) / usPerDeg(j), usPerDeg(j));
  }
  put(o, "]}");
  return o.n;
}

size_t configText(char* buf, size_t cap) {
  Out o = {buf, cap, 0};
  static const char* const NEED[3] = {"zero", "direction", "wiper"};
  for (int b = 0; b < 3; b++) {
    bool any = false;
    for (int j = 0; j < N_JOINTS; j++) if (use.on[j] && !(cal.done[j] & (1 << b))) { put(o, "%s%s", any ? ", " : "// NOT SET YET: ", JOINT_NAME[j]); any = true; }
    if (any) put(o, " %s\n", NEED[b]);
  }
  for (int j = 0; j < N_JOINTS; j++) {
    if (!use.on[j]) put(o, "// Disabled: %s\n", JOINT_NAME[j]);
    else if (use.ch[j] != DEFAULT_CH[j]) put(o, "// JOINT_CH: %s is on channel %d\n", JOINT_NAME[j], use.ch[j]);
  }
  put(o, "// Set with PCA_OSC_HZ %lu. Order: hip, knee, ankle, shoulder, elbow, each left then right.\n", (unsigned long)PCA_OSC_HZ);
  put(o, "static const int SERVO_CENTER_US[10] = {"); for (int j = 0; j < N_JOINTS; j++) put(o, "%s%d", j ? ", " : "", cal.centre[j]);
  put(o, "};\nstatic const int SERVO_DIR[10] = {"); for (int j = 0; j < N_JOINTS; j++) put(o, "%s%d", j ? ", " : "", cal.dir[j]);
  put(o, "};\nstatic const int32_t WIPER_MV_AT_0[10]    = {"); for (int j = 0; j < N_JOINTS; j++) put(o, "%s%d", j ? ", " : "", cal.mv0[j]);
  put(o, "};\nstatic const int32_t WIPER_MV_AT_HALF[10] = {"); for (int j = 0; j < N_JOINTS; j++) put(o, "%s%d", j ? ", " : "", cal.mvHalf[j]);
  put(o, "};\n// Saved limits in degrees from straight:");
  for (int j = 0; j < N_JOINTS; j++) {
    float d[2]; bool have[2] = {limDeg(j, -1, d[0]), limDeg(j, 1, d[1])};
    if (!have[0] && !have[1]) continue;
    put(o, "\n//   %s", JOINT_NAME[j]);
    for (int k = 0; k < 2; k++) if (have[k]) put(o, " %s %+.0f", k ? "max" : "min", d[k]);
  }
  put(o, "\n");
  return o.n;
}

// ---------- web server ----------
// It runs in its own task and handles one request at a time, so one buffer is enough.
// Everything shared with loop() is touched only while holding mtx.
static char httpBuf[14000];          // the settings list is the longest text

esp_err_t sendBuf(httpd_req_t* r, const char* type, size_t n) {
  httpd_resp_set_type(r, type);
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_send(r, httpBuf, n);
}

esp_err_t sendState(httpd_req_t* r) {
  xSemaphoreTake(mtx, portMAX_DELAY);
  lastPageMs = millis();
  size_t n = stateJson(httpBuf, sizeof(httpBuf));
  xSemaphoreGive(mtx);
  return sendBuf(r, "application/json", n);
}

esp_err_t onConfig(httpd_req_t* r) {
  xSemaphoreTake(mtx, portMAX_DELAY);
  size_t n = configText(httpBuf, sizeof(httpBuf));
  xSemaphoreGive(mtx);
  return sendBuf(r, "text/plain; charset=utf-8", n);
}

// POST /cmd?c=<command>&j=<joint>&v=<value>
esp_err_t onCmd(httpd_req_t* r) {
  char q[64] = "", c[12] = "", num[8] = "";
  int j = -1, v = 0;
  if (httpd_req_get_url_query_str(r, q, sizeof(q)) == ESP_OK) {
    httpd_query_key_value(q, "c", c, sizeof(c));
    if (httpd_query_key_value(q, "j", num, sizeof(num)) == ESP_OK) j = atoi(num);
    if (httpd_query_key_value(q, "v", num, sizeof(num)) == ESP_OK) v = atoi(num);
  }
  xSemaphoreTake(mtx, portMAX_DELAY);
  lastPageMs = millis();
  command(c, j, v);
  xSemaphoreGive(mtx);
  return sendState(r);
}

esp_err_t sendLeg(httpd_req_t* r) {
  xSemaphoreTake(mtx, portMAX_DELAY);
  lastPageMs = millis();
  size_t n = legJson(httpBuf, sizeof(httpBuf));
  xSemaphoreGive(mtx);
  return sendBuf(r, "application/json", n);
}

// POST /leg?m=<movement>&leg=<0 left, 1 right, 2 both>&x=<mm>&h=<mm>&n=<cycles>&v=<percent>&hip=<deg>
esp_err_t onLeg(httpd_req_t* r) {
  char q[96] = "", m[12] = "", num[8];
  float a[6] = {0, 0, 0, 1, 5, HIP_FWD_DEG};
  static const char* const KEY[6] = {"leg", "x", "h", "n", "v", "hip"};
  if (httpd_req_get_url_query_str(r, q, sizeof(q)) == ESP_OK) {
    httpd_query_key_value(q, "m", m, sizeof(m));
    for (int i = 0; i < 6; i++) if (httpd_query_key_value(q, KEY[i], num, sizeof(num)) == ESP_OK) a[i] = atof(num);
  }
  for (float& v : a) if (!isfinite(v) || fabsf(v) > 1000) v = 0;
  xSemaphoreTake(mtx, portMAX_DELAY);
  lastPageMs = millis();
  legCommand(m, (int)a[0], a[1], a[2], (int)a[3], a[4], a[5]);
  xSemaphoreGive(mtx);
  return sendLeg(r);
}

// Reads the text of a POST into httpBuf. The answer uses the same buffer, so it is written after.
bool readBody(httpd_req_t* r) {
  if (r->content_len >= sizeof(httpBuf)) return false;
  size_t n = 0;
  while (n < r->content_len) {
    int k = httpd_req_recv(r, httpBuf + n, r->content_len - n);
    if (k <= 0) return false;
    n += k;
  }
  httpBuf[n] = 0;
  return true;
}

esp_err_t sendSettings(httpd_req_t* r) {
  xSemaphoreTake(mtx, portMAX_DELAY);
  lastPageMs = millis();
  size_t n = settingsJson(httpBuf, sizeof(httpBuf));
  xSemaphoreGive(mtx);
  return sendBuf(r, "application/json", n);
}

// POST /settings: lines KEY=value and key.joint=value.  POST /wifi: network name, password.
esp_err_t onText(httpd_req_t* r, void (*change)(char*)) {
  bool ok = readBody(r);
  xSemaphoreTake(mtx, portMAX_DELAY);
  if (ok) change(httpBuf); else say("The request was too long or incomplete.");
  xSemaphoreGive(mtx);
  return sendSettings(r);
}

esp_err_t onSettings(httpd_req_t* r) { return onText(r, settingsChange); }
esp_err_t onWifi(httpd_req_t* r) { return onText(r, netChange); }

// POST /move?v=<percent>&n=<cycles>&leg=<0 left, 1 right, 2 both>&hip=<deg>, text of the move as body
esp_err_t onMove(httpd_req_t* r) {
  char q[64] = "", num[8];
  float a[4] = {5, 1, 2, HIP_FWD_DEG};
  static const char* const KEY[4] = {"v", "n", "leg", "hip"};
  if (httpd_req_get_url_query_str(r, q, sizeof(q)) == ESP_OK)
    for (int i = 0; i < 4; i++) if (httpd_query_key_value(q, KEY[i], num, sizeof(num)) == ESP_OK) a[i] = atof(num);
  for (float& v : a) if (!isfinite(v) || fabsf(v) > 1000) v = 0;
  bool ok = readBody(r);
  xSemaphoreTake(mtx, portMAX_DELAY);
  lastPageMs = millis();
  if (ok) moveCommand(httpBuf, (int)a[2], (int)a[1], a[0], a[3]); else say("The move is too long or incomplete.");
  xSemaphoreGive(mtx);
  return sendLeg(r);
}

bool startWeb() {
  httpd_handle_t srv = nullptr;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.lru_purge_enable = true;         // browsers leave idle connections open
  cfg.stack_size = 8192;
  cfg.max_uri_handlers = 12;
  if (httpd_start(&srv, &cfg) != ESP_OK) return false;
  const httpd_uri_t state = {"/state", HTTP_GET, sendState, nullptr},
                    config = {"/config", HTTP_GET, onConfig, nullptr}, cmd = {"/cmd", HTTP_POST, onCmd, nullptr},
                    leg = {"/leg", HTTP_GET, sendLeg, nullptr}, legCmd = {"/leg", HTTP_POST, onLeg, nullptr},
                    set = {"/settings", HTTP_GET, sendSettings, nullptr}, setCmd = {"/settings", HTTP_POST, onSettings, nullptr},
                    net = {"/wifi", HTTP_POST, onWifi, nullptr}, move = {"/move", HTTP_POST, onMove, nullptr};
  return httpd_register_uri_handler(srv, &state) == ESP_OK &&
         httpd_register_uri_handler(srv, &config) == ESP_OK && httpd_register_uri_handler(srv, &cmd) == ESP_OK &&
         httpd_register_uri_handler(srv, &leg) == ESP_OK && httpd_register_uri_handler(srv, &legCmd) == ESP_OK &&
         httpd_register_uri_handler(srv, &set) == ESP_OK && httpd_register_uri_handler(srv, &setCmd) == ESP_OK &&
         httpd_register_uri_handler(srv, &net) == ESP_OK && httpd_register_uri_handler(srv, &move) == ESP_OK;
}

// ---------- Wi-Fi: join the network, answer the PC's search ----------
WiFiUDP finder;

// The upload blocks loop(), so the servos go off first and cannot be turned on until it ends.
void otaSetup() {
  ArduinoOTA.setHostname(OTA_NAME);
  ArduinoOTA.setPassword(WIFI_PASSWORD);
  ArduinoOTA.onStart([]() {
    xSemaphoreTake(mtx, portMAX_DELAY);
    uploading = true; allOff(); say("Uploading a new sketch, all servos off.");
    xSemaphoreGive(mtx);
  });
  ArduinoOTA.onError([](ota_error_t e) {
    xSemaphoreTake(mtx, portMAX_DELAY);
    uploading = false; say("Wi-Fi upload failed (error %d). The old sketch is still running.", (int)e);
    xSemaphoreGive(mtx);
  });
}

// The network saved on the page goes first; every retry changes over between it and the built-in one,
// so a wrong name or password cannot lock the board out. The upload password stays WIFI_PASSWORD.
const char* wifiJoin(bool first) {
  static bool useSaved = false;
  static Net n;                                       // the page may change netSaved meanwhile
  xSemaphoreTake(mtx, portMAX_DELAY); n = netSaved; xSemaphoreGive(mtx);
  useSaved = n.ssid[0] && (first || !useSaved);
  const char* ssid = useSaved ? n.ssid : WIFI_SSID;
  WiFi.begin(ssid, useSaved ? n.pass : WIFI_PASSWORD);
  return ssid;
}

void wifiTick() {
  static bool up = false;
  static uint32_t lastTryMs = 0;
  if (restartMs && millis() - restartMs > 500) ESP.restart();                  // after the page got its answer
  if (netChangedMs && millis() - netChangedMs > 500) {
    netChangedMs = 0; lastTryMs = millis();
    WiFi.disconnect(); Serial.printf("Joining %s\n", wifiJoin(true));
    return;
  }
  bool now = WiFi.status() == WL_CONNECTED;
  if (now != up) {
    up = now; lastTryMs = millis();
    if (up) {
      Serial.printf("Joined the Wi-Fi, board address %s\n", WiFi.localIP().toString().c_str());
      ArduinoOTA.begin();
    }
    else Serial.println("Lost the Wi-Fi");
  }
  if (!up) {
    if (millis() - lastTryMs < WIFI_RETRY_MS) return;
    lastTryMs = millis();
    WiFi.disconnect();
    Serial.printf("Not joined yet, now trying %s (it must be a 2.4 GHz network)\n", wifiJoin(false));
    return;
  }
  ArduinoOTA.handle();
  if (finder.parsePacket() <= 0) return;
  char q[24]; int n = finder.read(q, sizeof(q) - 1); q[n > 0 ? n : 0] = 0;
  if (strcmp(q, FIND_QUERY)) return;
  finder.beginPacket(finder.remoteIP(), finder.remotePort()); finder.print(FIND_REPLY); finder.endPacket();
}

void setup() {
  prefs.begin("servo_zero", false);
  settingsLoad();                                     // pins first; until then the board's pull-up keeps the servos off
  netLoad();
  digitalWrite(PIN_PCA_OE, HIGH); pinMode(PIN_PCA_OE, OUTPUT); digitalWrite(PIN_PCA_OE, HIGH);   // servos off first
  pinMode(PIN_STAT_LED, OUTPUT);
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  Serial.begin(115200);
  mtx = xSemaphoreCreateMutex();
  calLoad();
  limLoad();
  useLoad();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  Wire.setTimeOut(20);
  pcaOk = pcaInit();
  if (!pcaOk) say("PCA9685 is not answering. Check its control wires and 3V3.");
  for (int i = 0; i < 18; i++) wiperPoll();            // fill the median filter
  if (pinsSkipped) say("The changed pins or I2C values did not start properly, so the defaults are in use. Correct them on the Settings page.");
  configText(httpBuf, sizeof(httpBuf)); Serial.println(httpBuf);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  wifiJoin(true);
  if (!startWeb()) Serial.println("Web server did not start");
  finder.begin(FIND_PORT);
  otaSetup();
}

void loop() {
  xSemaphoreTake(mtx, portMAX_DELAY);
  wiperPoll();
  slowTick();
  servoTick();
  settingsTick();
  xSemaphoreGive(mtx);
  wifiTick();
  delay(1);                                           // lets the web server task in
}
