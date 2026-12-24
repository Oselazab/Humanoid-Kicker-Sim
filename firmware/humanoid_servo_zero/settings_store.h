// Reads, checks, saves and lists everything that can be changed without a new sketch: the values in
// settings.h, the values of each joint, and the Wi-Fi network. Included once by humanoid_servo_zero.ino.
//
// The page sends lines  KEY=value  or  key.joint=value  (POST /settings). No value = back to the
// default. Either all lines are accepted and saved, or none.
#pragma once

struct Setting { const char *key, *group, *label, *unit; bool isInt; void* live; float def, lo, hi; uint8_t flags; };
#define IS_F false
#define IS_I true
#define X(t, name, g, l, u, def, lo, hi, fl) {#name, g, l, u, IS_##t, &name, def, lo, hi, fl},
static const Setting SET[] = { SETTINGS(X) };
#undef X
static const int N_SET = sizeof(SET) / sizeof(SET[0]);
static float setVal[N_SET];          // saved values; pins and I2C reach the variables only at a restart
static bool restartNeeded = false, pinsSkipped = false;
#define PIN_TRIES 3                  // restarts without PIN_OK_MS of running before changed pins are ignored
#define PIN_OK_MS 20000

enum JKey : uint8_t { JK_USE, JK_CH, JK_FB, JK_USMIN, JK_USMAX, JK_USDEG, JK_MV0, JK_MV90, JK_MV180, JK_PROBE, JK_ZERO, JK_DIR, JK_MVZ, JK_MVH, JK_LO, JK_HI, N_JK };
struct JField { const char *key, *label, *unit; float lo, hi; bool whole; };
static const JField JF[N_JK] = {          // in the order in which they have to be applied
  {"use", "In use (1) or disabled (0)", "", 0, 1, true},
  {"ch", "Servo header J_SRV", "", 0, N_CH - 1, true},
  {"fb", "Feedback input, -1 = same as header", "", -1, N_CH - 1, true},
  {"usmin", "Shortest pulse", "us", HARD_US_MIN, 1500, true},
  {"usmax", "Longest pulse", "us", 1500, HARD_US_MAX, true},
  {"usdeg", "Pulse per degree (11.11 = 180 deg servo, 7.41 = 270 deg)", "us/deg", 3, 25, false},
  {"mv0", "Feedback at servo angle 0", "mV", 0, 3300, true},
  {"mv90", "Feedback at servo angle 90", "mV", 0, 3300, true},
  {"mv180", "Feedback at servo angle 180", "mV", 0, 3300, true},
  {"probe", "Free side for checks: 1 or -1", "", -1, 1, true},
  {"zero", "Straight position", "us", HARD_US_MIN, HARD_US_MAX, true},
  {"dir", "Direction: 1 or -1", "", -1, 1, true},
  {"mvz", "Measured feedback at straight", "mV", 0, 3300, true},
  {"mvh", "Measured feedback at +0.5 rad", "mV", 0, 3300, true},
  {"lo", "Travel limit, short pulse side", "us", HARD_US_MIN, HARD_US_MAX, true},
  {"hi", "Travel limit, long pulse side", "us", HARD_US_MIN, HARD_US_MAX, true},
};

static bool jcSave() { return prefs.putBytes("jcfg", &jc, sizeof(jc)) == sizeof(jc); }
static void jcDefault(int j) {
  jc.usMin[j] = 500; jc.usMax[j] = 2500; jc.usPerDeg[j] = 2000.0f / 180; jc.fb[j] = -1;
  jc.mv0[j] = 237; jc.mv90[j] = 1200; jc.mv180[j] = 2163; jc.probe[j] = DEFAULT_PROBE[j];
}

static float jointValue(int j, int k) {               // NAN = not set
  switch (k) {
    case JK_USE: return use.on[j];
    case JK_CH: return use.ch[j];
    case JK_FB: return jc.fb[j];
    case JK_USMIN: return jc.usMin[j];
    case JK_USMAX: return jc.usMax[j];
    case JK_USDEG: return jc.usPerDeg[j];
    case JK_MV0: return jc.mv0[j];
    case JK_MV90: return jc.mv90[j];
    case JK_MV180: return jc.mv180[j];
    case JK_PROBE: return jc.probe[j];
    case JK_ZERO: return cal.done[j] & DONE_ZERO ? cal.centre[j] : NAN;
    case JK_DIR: return cal.done[j] & DONE_DIR ? cal.dir[j] : NAN;
    case JK_MVZ: return cal.done[j] & DONE_WIPER ? cal.mv0[j] : NAN;
    case JK_MVH: return cal.done[j] & DONE_WIPER ? cal.mvHalf[j] : NAN;
    case JK_LO: return lim.set[j] & 1 ? lim.lo[j] : NAN;
    case JK_HI: return lim.set[j] & 2 ? lim.hi[j] : NAN;
  }
  return NAN;
}

// Numbers travel as text with 7 digits, so a value that comes back may differ in the last one.
static bool sameNumber(float a, float b) { return fabsf(a - b) <= 1e-6f * fabsf(b); }

static void jointApply(int j, int k, float v) {       // v NAN = default or "not set"
  const float before = jointValue(j, k);
  if (sameNumber(v, before) || (isnan(v) && isnan(before))) return;
  const bool clear = isnan(v);
  JointCfg d = jc;
  if (clear && k <= JK_PROBE) { jcDefault(j); std::swap(d, jc); }      // d: jc with this joint's defaults
  switch (k) {
    case JK_USE: use.on[j] = clear ? DEFAULT_USE[j] : v; return;
    case JK_CH: use.ch[j] = clear ? DEFAULT_CH[j] : v; return;
    case JK_FB: jc.fb[j] = clear ? d.fb[j] : v; break;
    case JK_USMIN: jc.usMin[j] = clear ? d.usMin[j] : v; if (!(lim.set[j] & 1)) lim.lo[j] = jc.usMin[j]; return;
    case JK_USMAX: jc.usMax[j] = clear ? d.usMax[j] : v; if (!(lim.set[j] & 2)) lim.hi[j] = jc.usMax[j]; return;
    case JK_USDEG: jc.usPerDeg[j] = clear ? d.usPerDeg[j] : v; break;
    case JK_MV0: jc.mv0[j] = clear ? d.mv0[j] : v; if (!(cal.done[j] & DONE_WIPER)) forgetWiper(j); return;
    case JK_MV90: jc.mv90[j] = clear ? d.mv90[j] : v; if (!(cal.done[j] & DONE_WIPER)) forgetWiper(j); return;
    case JK_MV180: jc.mv180[j] = clear ? d.mv180[j] : v; if (!(cal.done[j] & DONE_WIPER)) forgetWiper(j); return;
    case JK_PROBE: jc.probe[j] = clear ? d.probe[j] : v; return;
    case JK_ZERO:
      cal.centre[j] = clear ? 1500 : v;
      if (clear) cal.done[j] &= ~DONE_ZERO; else cal.done[j] |= DONE_ZERO;
      break;
    case JK_DIR:
      cal.dir[j] = clear ? DEFAULT_DIR[j] : v;
      if (clear) cal.done[j] &= ~DONE_DIR; else cal.done[j] |= DONE_DIR;
      break;
    case JK_MVZ: case JK_MVH:
      if (clear) break;
      (k == JK_MVZ ? cal.mv0 : cal.mvHalf)[j] = v; cal.done[j] |= DONE_WIPER; return;
    case JK_LO: lim.lo[j] = clear ? jc.usMin[j] : v; if (clear) lim.set[j] &= ~1; else lim.set[j] |= 1; return;
    case JK_HI: lim.hi[j] = clear ? jc.usMax[j] : v; if (clear) lim.set[j] &= ~2; else lim.set[j] |= 2; return;
  }
  forgetWiper(j);                                     // the measurement belonged to the old value
}

// ---------- checks ----------
static bool pinOk(int p, bool out) {
  if (!out) return p >= 32 && p <= 39;
  return p == 2 || p == 4 || p == 5 || (p >= 13 && p <= 19) || (p >= 21 && p <= 23) || (p >= 25 && p <= 27) || p == 32 || p == 33;
}

static int setIndex(const char* key) { for (int i = 0; i < N_SET; i++) if (!strcmp(SET[i].key, key)) return i; return -1; }
static float saved(const char* key) { return setVal[setIndex(key)]; }

static bool inRange(const Setting& s, float v) {
  if (!(v >= s.lo && v <= s.hi) || (s.isInt && v != floorf(v))) return false;
  return !(s.flags & (SF_OUT | SF_ADC)) || pinOk((int)v, s.flags & SF_OUT);
}

static bool globalsFit(bool tell) {                   // values that depend on each other
  const char* e = nullptr;
  if (!(saved("VBAT_PRESENT_V") < saved("VBAT_CUTOFF_V") && saved("VBAT_CUTOFF_V") < saved("VBAT_LOW_V") && saved("VBAT_LOW_V") < saved("VBAT_HIGH_V")))
    e = "Supply voltages must rise: present, switch off, switch on, highest.";
  else if (saved("PAGE_LOST_HOLD_MS") >= saved("PAGE_LOST_OFF_MS")) e = "Without a page, stopping must come before switching off.";
  for (int i = 0; !e && i < N_SET; i++) for (int k = 0; k < i; k++)
    if ((SET[i].flags & SET[k].flags & SF_BOOT) && (SET[i].flags & (SF_OUT | SF_ADC)) && (SET[k].flags & (SF_OUT | SF_ADC)) && setVal[i] == setVal[k]) {
      if (tell) say("Not saved: GPIO %d would be used twice.", (int)setVal[i]);
      return false;
    }
  if (e && tell) say("Not saved. %s", e);
  return !e;
}

static uint16_t touched = 0;          // joints changed by the present request; only these are checked

static bool jointsFit() {
  for (int j = 0; j < N_JOINTS; j++) {
    if (!(touched & (1 << j))) continue;
    const char* n = JOINT_NAME[j];
    for (int k = 0; k < N_JOINTS; k++) if (k != j && use.on[j] && use.on[k] && use.ch[j] == use.ch[k]) { say("Not saved: J_SRV%d would be used by the %s and the %s.", use.ch[j], JOINT_NAME[k], n); return false; }
    if (!jc.probe[j] || !cal.dir[j]) { say("Not saved: direction and free side of the %s must be 1 or -1.", n); return false; }
    if (abs(jc.mv90[j] - jc.mv0[j]) < 50 || abs(jc.mv180[j] - jc.mv90[j]) < 50 || (jc.mv90[j] > jc.mv0[j]) != (jc.mv180[j] > jc.mv90[j])) { say("Not saved: feedback of the %s must rise or fall from 0 to 180 degrees.", n); return false; }
    if ((cal.done[j] & DONE_WIPER) && abs(cal.mvHalf[j] - cal.mv0[j]) < WIPER_MIN_HALF_MV) { say("Not saved: measured feedback of the %s differs by less than %d mV.", n, (int)WIPER_MIN_HALF_MV); return false; }
    if (lim.lo[j] >= lim.hi[j]) { say("Not saved: the limits of the %s are the wrong way round.", n); return false; }
    if ((cal.done[j] & DONE_ZERO) && (cal.centre[j] < jc.usMin[j] || cal.centre[j] > jc.usMax[j])) { say("Not saved: the straight position of the %s is outside its pulse range.", n); return false; }
  }
  return true;
}

// ---------- flash ----------
static void putLive(int i) { if (SET[i].isInt) *(int32_t*)SET[i].live = (int32_t)setVal[i]; else *(float*)SET[i].live = setVal[i]; }

static bool settingsSave() {                          // only what differs from the defaults
  static char text[2400]; Out o = {text, sizeof(text), 0};
  for (int i = 0; i < N_SET; i++) if (setVal[i] != SET[i].def) put(o, "%s=%.9g\n", SET[i].key, setVal[i]);
  return prefs.putBytes("tune", text, o.n + 1) == o.n + 1;
}

static bool pinChanged() { for (int i = 0; i < N_SET; i++) if ((SET[i].flags & SF_BOOT) && setVal[i] != SET[i].def) return true; return false; }

static void settingsLoad() {                          // first thing at start, before any pin is used
  for (int i = 0; i < N_SET; i++) setVal[i] = SET[i].def;
  static char text[2400];
  size_t n = prefs.getBytesLength("tune");
  if (n > 1 && n <= sizeof(text) && prefs.getBytes("tune", text, n) == n) {
    text[n - 1] = 0;
    char* rest = nullptr;
    for (char* l = strtok_r(text, "\n", &rest); l; l = strtok_r(nullptr, "\n", &rest)) {
      char* eq = strchr(l, '='); if (!eq) continue;
      *eq = 0; int i = setIndex(l); float v = strtof(eq + 1, nullptr);
      if (i >= 0 && inRange(SET[i], v)) setVal[i] = v;   // names of an older sketch are skipped
    }
    if (!globalsFit(false)) for (int i = 0; i < N_SET; i++) setVal[i] = SET[i].def;
  }
  // Wrong pins could keep the board from starting. After a few short runs it starts on the defaults.
  uint8_t tries = 0;
  if (pinChanged()) {
    prefs.getBytes("tries", &tries, 1);
    if (tries < 255) tries++;
    prefs.putBytes("tries", &tries, 1);
  }
  pinsSkipped = tries > PIN_TRIES;
  for (int i = 0; i < N_SET; i++) {
    float keep = setVal[i];
    if (pinsSkipped && (SET[i].flags & SF_BOOT)) setVal[i] = SET[i].def;
    putLive(i); setVal[i] = keep;
  }
  restartNeeded = false;
  bool ok = prefs.getBytesLength("jcfg") == sizeof(jc) && prefs.getBytes("jcfg", &jc, sizeof(jc)) == sizeof(jc) && jc.version == JC_VERSION;
  if (!ok) { jc.version = JC_VERSION; for (int j = 0; j < N_JOINTS; j++) jcDefault(j); }
}

static void settingsTick() {                          // ran long enough: the pins are good
  static bool done = false;
  if (done || pinsSkipped || millis() < PIN_OK_MS) return;
  done = true;
  uint8_t tries = 0;
  if (prefs.getBytes("tries", &tries, 1) == 1 && tries) { tries = 0; prefs.putBytes("tries", &tries, 1); }
}

// ---------- change ----------
static bool settingsLine(char* l) {
  char* eq = strchr(l, '='); if (!eq) { say("Not saved: a line has no value."); return false; }
  *eq = 0;
  char* end = eq + 1; float v = strtof(eq + 1, &end);
  while (*end == ' ') end++;
  if (*end) { say("Not saved: enter a number."); return false; }
  const bool clear = end == eq + 1;
  char* dot = strchr(l, '.');
  if (!dot) {
    int i = setIndex(l); if (i < 0) { say("Not saved: this sketch does not have one of the settings."); return false; }
    const Setting& s = SET[i];
    if (clear) v = s.def;
    if (!inRange(s, v)) {
      if (s.flags & (SF_OUT | SF_ADC)) say("Not saved: %s cannot be on this GPIO.", s.key);
      else say("Not saved: %s must be from %.6g to %.6g%s.", s.key, s.lo, s.hi, s.isInt ? ", whole" : "");
      return false;
    }
    if (sameNumber(v, setVal[i])) return true;
    if ((s.flags & 3) != SF_LIVE && nOn()) { say("Not saved: switch all servos off to change %s.", s.key); return false; }
    setVal[i] = v;
    if (s.flags & SF_BOOT) restartNeeded = true; else putLive(i);
    return true;
  }
  *dot = 0;
  int j = atoi(dot + 1), k = 0;
  while (k < N_JK && strcmp(JF[k].key, l)) k++;
  if (k == N_JK || !isdigit((unsigned char)dot[1]) || j >= N_JOINTS) { say("Not saved: unknown joint setting."); return false; }
  if (clear) v = NAN;
  else if (!(v >= JF[k].lo && v <= JF[k].hi) || (JF[k].whole && v != floorf(v))) { say("Not saved: %s, %s must be from %g to %g.", JOINT_NAME[j], JF[k].key, JF[k].lo, JF[k].hi); return false; }
  float now = jointValue(j, k);
  if (sameNumber(v, now) || (isnan(v) && isnan(now))) return true;
  if (on[j]) { say("Not saved: switch the %s off first.", JOINT_NAME[j]); return false; }
  jointApply(j, k, v); touched |= 1 << j;
  return true;
}

static void settingsChange(char* text) {
  if (busy()) { say("Wait for the running movement, or press Stop."); return; }
  static float oldSet[N_SET]; memcpy(oldSet, setVal, sizeof(setVal));
  static Cal oldCal; static Use oldUse; static Limits oldLim; static JointCfg oldJc;
  oldCal = cal; oldUse = use; oldLim = lim; oldJc = jc;
  bool oldRestart = restartNeeded, ok = true;
  touched = 0;
  int n = 0; char* rest = nullptr;
  for (char* l = strtok_r(text, "\r\n", &rest); l && ok; l = strtok_r(nullptr, "\r\n", &rest)) { ok = settingsLine(l); n++; }
  if (ok && !n) { say("Nothing to change."); return; }
  ok = ok && globalsFit(true) && jointsFit();
  if (!ok) {
    memcpy(setVal, oldSet, sizeof(setVal)); cal = oldCal; use = oldUse; lim = oldLim; jc = oldJc; restartNeeded = oldRestart;
    for (int i = 0; i < N_SET; i++) if (!(SET[i].flags & SF_BOOT)) putLive(i);
    return;
  }
  bool saved = (!memcmp(oldSet, setVal, sizeof(setVal)) || settingsSave());
  if (memcmp(&oldJc, &jc, sizeof(jc))) saved &= jcSave();
  if (memcmp(&oldUse, &use, sizeof(use))) saved &= useSave();
  if (memcmp(&oldCal, &cal, sizeof(cal))) saved &= calSave();
  if (memcmp(&oldLim, &lim, sizeof(lim))) saved &= limSave();
  bool driver = false, boot = false;
  for (int i = 0; i < N_SET; i++) if (oldSet[i] != setVal[i]) { driver |= !strcmp(SET[i].group, "Servo driver"); boot |= SET[i].flags & SF_BOOT; }
  if (boot) { uint8_t z = 0; prefs.putBytes("tries", &z, 1); }
  if (driver && pcaOk) pcaOk = pcaInit();
  if (!saved) say("The new values are in use, but could not be written to flash.");
  else say(boot ? "Saved. Restart the board to use the new pins or I2C values." : "Saved.");
}

// ---------- list for the page ----------
static size_t settingsJson(char* buf, size_t cap) {
  Out o = {buf, cap, 0};
  put(o, "{\"msg\":\"%s\",\"on\":%d,\"restart\":%d,\"skipped\":%d,\"wifi\":%d,\"s\":[", msg, nOn(), restartNeeded, pinsSkipped, netSaved.ssid[0] != 0);
  for (int i = 0; i < N_SET; i++) {
    const Setting& s = SET[i];
    put(o, "%s[\"%s\",\"%s\",\"%s\",\"%s\",%.7g,%.7g,%.7g,%.7g,%d]", i ? "," : "", s.key, s.group, s.label, s.unit, setVal[i], s.def, s.lo, s.hi, s.flags & 3);
  }
  put(o, "],\"j\":[");
  for (int k = 0; k < N_JK; k++) {
    put(o, "%s{\"k\":\"%s\",\"l\":\"%s\",\"u\":\"%s\",\"r\":[%g,%g],\"v\":[", k ? "," : "", JF[k].key, JF[k].label, JF[k].unit, JF[k].lo, JF[k].hi);
    for (int j = 0; j < N_JOINTS; j++) { float v = jointValue(j, k); if (isnan(v)) put(o, j ? ",null" : "null"); else put(o, "%s%.7g", j ? "," : "", v); }
    put(o, "]}");
  }
  put(o, "]}");
  return o.n;
}

// ---------- Wi-Fi network ----------
static void netLoad() {
  if (prefs.getBytesLength("wifi") != sizeof(netSaved) || prefs.getBytes("wifi", &netSaved, sizeof(netSaved)) != sizeof(netSaved)) memset(&netSaved, 0, sizeof(netSaved));
  netSaved.ssid[sizeof(netSaved.ssid) - 1] = netSaved.pass[sizeof(netSaved.pass) - 1] = 0;
}

static void netChange(char* text) {                   // "name\npassword"; nothing = only the built-in network
  if (busy() || nOn()) { say("Switch all servos off before changing the Wi-Fi network."); return; }
  Net n; memset(&n, 0, sizeof(n));
  char* pass = strchr(text, '\n'); if (pass) *pass++ = 0; else pass = text + strlen(text);
  if (strlen(text) >= sizeof(n.ssid) || strlen(pass) >= sizeof(n.pass) || (*pass && strlen(pass) < 8)) { say("Not saved: the name has up to 32 characters, the password 8 to 63."); return; }
  strcpy(n.ssid, text); if (n.ssid[0]) strcpy(n.pass, pass);
  if (prefs.putBytes("wifi", &n, sizeof(n)) != sizeof(n)) { say("Could not write to flash."); return; }
  netSaved = n; netChangedMs = millis() | 1;
  say(n.ssid[0] ? "Network saved. The board changes over now. If it cannot join, it returns to the built-in network." : "Saved network removed. The board uses the built-in one.");
}
