// Saved travel limits of every joint, the standing pose for all joints in use, and the movement test
// between the limits. Included once by humanoid_servo_zero.ino.
//
// Limits are kept as pulse widths, because the place where the parts touch belongs to the servo
// position: they stay right when the zero is trimmed or the direction is reversed. They are wrong
// after a horn was moved on its spline; clear them then.
#pragma once

#define STAND_BLIND        1        // stand flags: also joints without a wiper signal (they jump) ...
#define STAND_UNSAVED      2        // ... and joints without a saved zero

static int nInUse() { int n = 0; for (int j = 0; j < N_JOINTS; j++) n += use.on[j]; return n; }

#define LIM_VERSION 1
struct Limits { uint32_t version; int16_t lo[N_JOINTS], hi[N_JOINTS]; uint8_t set[N_JOINTS]; };   // set: 1 = lo, 2 = hi
static Limits lim;

static void limClear(int j) { lim.lo[j] = jc.usMin[j]; lim.hi[j] = jc.usMax[j]; lim.set[j] = 0; }
static bool limSave() { return prefs.putBytes("lim", &lim, sizeof(lim)) == sizeof(lim); }
static void limLoad() {
  bool ok = prefs.getBytesLength("lim") == sizeof(lim) && prefs.getBytes("lim", &lim, sizeof(lim)) == sizeof(lim) && lim.version == LIM_VERSION;
  for (int j = 0; j < N_JOINTS; j++)
    if (!ok || lim.lo[j] < HARD_US_MIN || lim.hi[j] > HARD_US_MAX || lim.lo[j] > lim.hi[j]) limClear(j);
  lim.version = LIM_VERSION;
}

// ---------- servos in use ----------
static bool useSave() { return prefs.putBytes("use", &use, sizeof(use)) == sizeof(use); }

static void useLoad() {
  bool ok = prefs.getBytesLength("use") == sizeof(use) && prefs.getBytes("use", &use, sizeof(use)) == sizeof(use) && use.version == USE_VERSION;
  for (int j = 0; ok && j < N_JOINTS; j++) if (use.ch[j] >= N_CH) ok = false;
  if (ok) return;
  use.version = USE_VERSION;
  memcpy(use.ch, DEFAULT_CH, sizeof(use.ch)); memcpy(use.on, DEFAULT_USE, sizeof(use.on));
  // First start of this version: the right hip and the elbows got other servos, so nothing saved
  // for them holds.
  for (int j : {1, 8, 9}) { cal.centre[j] = 1500; cal.dir[j] = DEFAULT_DIR[j]; cal.done[j] = 0; forgetWiper(j); limClear(j); }
  calSave(); limSave(); useSave();
}

// "use": arg 1 = enable, 0 = disable. "chan": arg = servo header number.
static void useCommand(bool enable, int j, int arg) {
  const char* name = JOINT_NAME[j];
  int ch = enable ? use.ch[j] : arg;
  if (on[j]) { say("Turn the %s off first.", name); return; }
  if (ch < 0 || ch >= N_CH) { say("Unknown servo header."); return; }
  if (enable ? arg : use.on[j])
    for (int k = 0; k < N_JOINTS; k++) if (k != j && use.on[k] && use.ch[k] == ch) { say("J_SRV%d is already used by the %s.", ch, JOINT_NAME[k]); return; }
  if (enable) use.on[j] = arg != 0; else use.ch[j] = ch;
  if (!useSave()) say("%s: could not write to flash.", name);
  else if (!enable) say("%s is now on J_SRV%d.", name, ch);
  else say(arg ? "%s enabled." : "%s disabled.", name);
}

static int loUs(int j) { return max(lim.lo[j], jc.usMin[j]); }
static int hiUs(int j) { return min(lim.hi[j], jc.usMax[j]); }
static float bounded(int j, float u) { return constrain(u, (float)loUs(j), (float)hiUs(j)); }

// The same for a position written directly: a joint that was turned by hand to outside its limits
// may come back slowly, but never goes further out.
static float boundedFrom(int j, float u) { return constrain(u, min((float)loUs(j), us[j]), max((float)hiUs(j), us[j])); }

static bool setGoal(int j, float u) { goal[j] = bounded(j, u); return fabsf(goal[j] - u) < 1; }
static void jobTarget(float u) { setGoal(job.joint, u); job.step++; job.arrived = false; }

// Limit on the negative (side -1) or positive (+1) side of the joint angle, in degrees.
static bool limDeg(int j, int side, float& deg) {
  bool high = cal.dir[j] * side > 0;
  if (!(lim.set[j] & (high ? 2 : 1))) return false;
  deg = jointDeg(j, high ? lim.hi[j] : lim.lo[j]);
  return true;
}

static void limitHere(int j, int side) {
  const char* name = JOINT_NAME[j];
  if (side != 1 && side != -1) { say("Unknown side."); return; }
  if ((cal.done[j] & (DONE_ZERO | DONE_DIR)) != (DONE_ZERO | DONE_DIR)) { say("Save the zero and check the direction of the %s first.", name); return; }
  if (us[j] != goal[j]) { say("%s is still moving. Save again when it stops.", name); return; }
  bool high = cal.dir[j] * side > 0;
  float past = jointDeg(j, us[j]) * side;             // degrees beyond straight, towards this side
  if (past < -0.5f) { say("%s is on the other side of straight. Move it to the side of this limit first.", name); return; }
  past = max(0.0f, past - LIMIT_MARGIN_DEG);          // the standing pose always stays allowed
  int16_t u = (int16_t)lroundf(cal.centre[j] + cal.dir[j] * side * past * usPerDeg(j));
  (high ? lim.hi : lim.lo)[j] = constrain(u, jc.usMin[j], jc.usMax[j]);
  lim.set[j] |= high ? 2 : 1;
  goal[j] = bounded(j, us[j]);
  say(limSave() ? "%s limit saved at %+.0f degrees, %.1f degrees before this position." : "%s: could not write to flash (%+.0f degrees).", name, side * past, LIMIT_MARGIN_DEG);
}

// ---------- standing pose ----------
static struct { bool active; uint8_t next, flags; uint8_t moved, skipped; uint32_t atMs; } standRun;

void standStop() { standRun.active = false; }

static void standStart(int flags) {
  if (!canPower()) return;
  standRun = {true, 0, (uint8_t)flags, 0, 0, millis()};
  say("Going to the standing pose, one joint after another.");
}

static void standTick() {
  if (!standRun.active || (int32_t)(millis() - standRun.atMs) < 0) return;
  while (standRun.next < N_JOINTS) {
    int j = standRun.next++;
    if (!use.on[j]) continue;
    bool blind = !on[j] && !wiperLive(j);
    if ((!(cal.done[j] & DONE_ZERO) && !(standRun.flags & STAND_UNSAVED)) || (blind && !(standRun.flags & STAND_BLIND))) { standRun.skipped++; continue; }
    if (!powerOn(j, blind ? bounded(j, cal.centre[j]) : usFromWiper(j))) { standRun.active = false; return; }
    setGoal(j, cal.centre[j]); standRun.moved++;
    standRun.atMs = millis() + STAND_GAP_MS;
    return;
  }
  for (int j = 0; j < N_JOINTS; j++) if (on[j] && us[j] != goal[j]) return;
  standRun.active = false;
  if (standRun.skipped) say("Standing pose: %d joints moved, %d left alone (zero not saved, or off with no wiper signal).", standRun.moved, standRun.skipped);
  else say("All %d joints in use are at the standing pose.", nInUse());
}

static void standSave() {                             // every powered joint: straight is where it is now
  int n = 0;
  for (int j = 0; j < N_JOINTS; j++) if (on[j] && us[j] != goal[j]) { say("%s is still moving. Save again when it stops.", JOINT_NAME[j]); return; }
  for (int j = 0; j < N_JOINTS; j++) if (on[j]) {
    int16_t c = (int16_t)lroundf(us[j]);
    bool same = c == cal.centre[j];
    cal.centre[j] = c; cal.done[j] |= DONE_ZERO;
    if (!same) forgetWiper(j);
    us[j] = goal[j] = c; n++;
  }
  if (!n) { say("No servo is on, nothing saved."); return; }
  say(calSave() ? "Standing straight saved for %d of %d joints in use." : "Could not write to flash (%d of %d joints).", n, nInUse());
}

// ---------- movement test between the limits ----------
static void sweepStart(int j) {
  if (!(cal.done[j] & DONE_ZERO) || lim.set[j] != 3) { say("Save the zero and both limits of the %s first.", JOINT_NAME[j]); return; }
  startJob(JOB_SWEEP, j); say("Testing the %s between its limits.", JOINT_NAME[j]);
}

static void sweepBlockCheck(int j) {                  // while it moves; only a measured wiper is exact enough
  static uint32_t sinceMs; static int last = -1;
  float off = fabsf(usFromWiper(j) - us[j]) / usPerDeg(j);
  if (last != j || !(cal.done[j] & DONE_WIPER) || !wiperLive(j) || off < SWEEP_BLOCK_DEG) { last = j; sinceMs = millis(); return; }
  if (millis() - sinceMs < SWEEP_BLOCK_MS) return;
  last = -1; job.type = JOB_NONE;
  us[j] = goal[j] = boundedFrom(j, usFromWiper(j));   // stop pushing
  say("%s FAILED: blocked near %+.0f degrees.", JOINT_NAME[j], jointDeg(j, us[j]));
}

static void sweepStep(int j) {                        // called when the joint has arrived and settled
  const char* name = JOINT_NAME[j];
  float a = 0, b = 0; limDeg(j, -1, a); limDeg(j, 1, b);
  switch (job.step) {
    case 0: jobTarget(lim.lo[j]); return;
    case 1: job.live = wiperLive(j); job.atLo = usFromWiper(j); jobTarget(lim.hi[j]); return;
    case 2: {
      float want = (hiUs(j) - loUs(j)) / usPerDeg(j), got = fabsf(usFromWiper(j) - job.atLo) / usPerDeg(j);
      if (!job.live || !wiperLive(j)) say("%s was sent from %+.0f to %+.0f degrees. No wiper signal: did you see it move all the way?", name, a, b);
      else if (got < SWEEP_MIN_RATIO * want) say("%s FAILED: moved about %.0f of %.0f degrees. Blocked, or no servo power?", name, got, want);
      else say("%s OK: moved between %+.0f and %+.0f degrees.", name, a, b);
      jobTarget(cal.centre[j]); return;
    }
    default: job.type = JOB_NONE;
  }
}
