// Runs foot paths on the real legs. Included once by humanoid_servo_zero.ino; uses its
// calibration, servo output and messages.
//
// The simulated moves (sim_moves.h) are the foot paths of the tuned MuJoCo moves. The others are
// simple paths for the first checks.
//
// Every 20 ms: foot position on the path -> inverse kinematics -> joint angles -> pulses.
// The path slows down by itself where a joint would exceed the chosen speed, so the foot stays
// on the path and both legs stay in step.
#pragma once
#include "leg_ik.h"

static int legJoint(int leg, int k) { return 2 * k + leg; }   // k: 0 hip, 1 knee, 2 ankle
static bool legUsed(int leg) { return legRun.legs & (1 << leg); }

static float jointRad(int j) { return jointDeg(j, us[j]) * LEG_DEG; }
static LegQ legNow(int leg) { return {jointRad(legJoint(leg, 0)), jointRad(legJoint(leg, 1)), jointRad(legJoint(leg, 2))}; }

// Joint angle from the wiper, only if it was measured on the zero page.
static bool wiperTrusted(int j) { return (cal.done[j] & DONE_WIPER) && wiperLive(j); }

static bool legFail(IkResult r, float hipDeg) {
  switch (r) {
    case IK_TOO_FAR: say("Out of reach: the leg would have to be longer than %.0f mm. Use a smaller distance.", LEG_L1_MM + LEG_L2_MM); break;
    case IK_HIP_FWD: say("This needs the hip further forward than %.0f degrees. Use a smaller movement.", hipDeg); break;
    case IK_HIP_BACK: say("This needs the hip further back than %.0f degrees. Use a smaller movement.", HIP_BACK_DEG); break;
    case IK_KNEE: say("This needs the knee bent more than %.0f degrees. Use a smaller movement.", KNEE_MAX_DEG); break;
    case IK_ANKLE: say("The sole cannot stay flat: the ankle stops at %.0f degrees. Use a smaller movement.", ANKLE_MAX_DEG); break;
    default: return false;
  }
  return true;
}

static void legHold(const char* why) {                // keeps the servos powered where they are
  legRun.phase = LEG_IDLE;
  for (int j = 0; j < 6; j++) goal[j] = us[j];
  if (why) say("%s", why);
}

static bool legPose(float s, LegQ q[2], IkResult& r) {
  for (int leg = 0; leg < 2; leg++) {
    if (!legUsed(leg)) { q[leg] = legNow(leg); continue; }
    if (legRun.m.type == MV_STAND) { q[leg] = {0, 0, 0}; continue; }
    r = legIk(footPath(legRun.m, leg, s), legRun.m.hipFwd, moveOnFloor(legRun.m.type), q[leg]);
    if (r != IK_OK) return false;
  }
  return true;
}

static float legBiggestStep(const LegQ q[2]) {
  float big = 0;
  for (int leg = 0; leg < 2; leg++) if (legUsed(leg)) {
    LegQ n = legNow(leg);
    big = max(big, max(fabsf(q[leg].hip - n.hip), max(fabsf(q[leg].knee - n.knee), fabsf(q[leg].ankle - n.ankle))));
  }
  return big;
}

static void legWrite(const LegQ q[2]) {
  for (int leg = 0; leg < 2; leg++) if (legUsed(leg)) {
    const float a[3] = {q[leg].hip, q[leg].knee, q[leg].ankle};
    for (int k = 0; k < 3; k++) { int j = legJoint(leg, k); us[j] = goal[j] = boundedFrom(j, angleUs(j, a[k])); }
  }
}

// Requests from the page. leg: 0 left, 1 right, 2 both. x, h in mm, percent of the simulation speed, hip in deg.
static void legCommand(const char* m, int leg, float x, float h, int cycles, float percent, float hipDeg) {
  if (!strcmp(m, "stop")) {
    if (legRun.phase == LEG_PATH) { legRun.stopping = true; say("Stopping. The servos keep holding."); }
    else if (legRun.phase != LEG_IDLE) legHold("Stopped. The servos keep holding.");
    else if (poseRun.phase == LEG_PATH) { poseRun.stopping = true; say("Stopping. The servos keep holding."); }
    else if (poseRun.phase != LEG_IDLE) { poseRun.phase = LEG_IDLE; for (int j = 0; j < N_JOINTS; j++) goal[j] = us[j]; say("Stopped. The servos keep holding."); }
    return;
  }
  if (busy()) { say("Wait for the running movement, or press Stop."); return; }
  const bool powerUp = !strcmp(m, "on");
  int t = powerUp ? (int)MV_STAND : (int)MV_NONE;
  const SimMove* sim = nullptr;
  if (!powerUp) for (int i = MV_STAND; i < MV_SIM; i++) if (!strcmp(m, HAND_MOVES[i])) t = i;
  for (int i = 0; i < N_SIM_MOVES; i++) if (!strcmp(m, SIM_MOVES[i].name)) { t = MV_SIM; sim = &SIM_MOVES[i]; }
  if (customMove.n && !strcmp(m, "custom")) { t = MV_SIM; sim = &customMove; }
  if (t == MV_NONE) { say("Unknown movement."); return; }
  if (moveOnFloor((MoveType)t)) leg = 2;
  if (leg == 2 && sim && simOneLeg(*sim)) leg = 1;
  if (leg < 0 || leg > 2) { say("Unknown leg."); return; }
  if (!canPower()) return;

  LegRun next = {};
  next.legs = leg == 2 ? 3 : 1 << leg;
  for (int l = 0; l < 2; l++) { float d; if ((next.legs & (1 << l)) && limDeg(l, -1, d)) hipDeg = min(hipDeg, -d); }   // hips are joints 0 and 1
  next.m = {(MoveType)t, constrain(x, -120.0f, 120.0f), constrain(h, 0.0f, 100.0f), constrain(hipDeg, 5.0f, 85.0f) * LEG_DEG, sim};
  next.cycles = t == MV_STAND || t == MV_GOTO ? 0 : constrain(cycles, 1, 20);
  next.percent = constrain(percent, 2.0f, 100.0f) / 100;

  for (int l = 0; l < 2; l++) if (next.legs & (1 << l)) for (int k = 0; k < 3; k++) {
    int j = legJoint(l, k);
    if (!use.on[j]) { say("The %s is disabled.", JOINT_NAME[j]); return; }
    if ((cal.done[j] & (DONE_ZERO | DONE_DIR)) != (DONE_ZERO | DONE_DIR)) {
      say("Save the zero and check the direction of the %s first (Servo zero page).", JOINT_NAME[j]); return;
    }
    if (!powerUp && !on[j]) { say("The %s is off. Press \"Power the legs\" first.", JOINT_NAME[j]); return; }
  }

  // Check the whole path before anything moves.
  legRun = next;
  for (int i = 0; i <= 200; i++) {
    LegQ q[2]; IkResult r = IK_OK;
    if (!legPose(i / 200.0f, q, r)) { legRun.phase = LEG_IDLE; legFail(r, hipDeg); return; }
    for (int l = 0; l < 2; l++) if (legUsed(l)) {
      const float a[3] = {q[l].hip, q[l].knee, q[l].ankle};
      for (int k = 0; k < 3; k++) {
        int j = legJoint(l, k);
        float u = cal.centre[j] + cal.dir[j] * a[k] * usPerRad(j);
        if (fabsf(bounded(j, u) - u) > 0.5f * usPerDeg(j) && u > jc.usMin[j] && u < jc.usMax[j]) {
          legRun.phase = LEG_IDLE;
          say("Not started: it needs the %s at %+.0f degrees, outside its saved limit.", JOINT_NAME[j], a[k] / LEG_DEG); return;
        }
        const float soft = LEG_SOFT * usPerRad(j);
        if (u < jc.usMin[j] - soft || u > jc.usMax[j] + soft) {
          legRun.phase = LEG_IDLE;
          say("The %s servo would run out of travel. Refit its horn closer to the middle.", JOINT_NAME[j]); return;
        }
      }
    }
  }
  legRun.nextPowerMs = millis();
  legRun.phase = powerUp ? LEG_POWER : LEG_GLIDE;
  if (powerUp) say("Powering the leg servos one by one.");
  else say("%s: moving to the start.", moveName(legRun.m));
}

// Stops pushing with a measured joint that stays behind its command. Returns that joint or -1.
static int blockedJoint(uint16_t mask, uint32_t* sinceMs) {
  uint32_t now = millis();
  for (int j = 0; j < N_JOINTS; j++) {
    float off = jointDeg(j, usFromWiper(j)) - jointDeg(j, us[j]);
    if (!on[j] || !(mask & (1 << j)) || !wiperTrusted(j) || fabsf(off) < LEG_BLOCK_DEG) { sinceMs[j] = now; continue; }
    if (now - sinceMs[j] < LEG_BLOCK_MS) continue;
    sinceMs[j] = now;
    for (int k = 0; k < N_JOINTS; k++) if (on[k]) goal[k] = us[k];
    us[j] = goal[j] = boundedFrom(j, usFromWiper(j));                 // stop pushing against whatever is in the way
    say("Stopped: the %s is %.0f degrees away from its command. Blocked, or low servo voltage?", JOINT_NAME[j], fabsf(off));
    return j;
  }
  return -1;
}

static void legBlockCheck() {
  static uint32_t sinceMs[N_JOINTS];
  if (blockedJoint((legUsed(0) ? 0x15 : 0) | (legUsed(1) ? 0x2A : 0), sinceMs) >= 0) legRun.phase = LEG_IDLE;
}

static void legTick(float dt) {
  if (legRun.phase == LEG_IDLE) return;

  if (legRun.phase == LEG_POWER) {
    if ((int32_t)(millis() - legRun.nextPowerMs) < 0) return;
    for (int leg = 0; leg < 2; leg++) if (legUsed(leg)) for (int k = 0; k < 3; k++) {
      int j = legJoint(leg, k);
      if (on[j]) continue;
      // Without a measured wiper the real angle is unknown, so the servo starts at its zero.
      if (!powerOn(j, wiperTrusted(j) ? usFromWiper(j) : cal.centre[j])) return;
      legRun.nextPowerMs = millis() + LEG_POWER_GAP_MS;
      return;
    }
    legRun.phase = LEG_GLIDE;
  }

  LegQ q[2]; IkResult r = IK_OK;
  if (legRun.phase == LEG_GLIDE) {                    // straight line in joint angles to the first point
    if (!legPose(0, q, r)) { legFail(r, legRun.m.hipFwd / LEG_DEG); legHold(nullptr); return; }
    float big = legBiggestStep(q), lim = min(legRun.percent * LEG_FULL_SPEED, LEG_GLIDE_DEG_S * LEG_DEG) * dt, f = big > lim ? lim / big : 1;
    for (int leg = 0; leg < 2; leg++) if (legUsed(leg)) {
      LegQ n = legNow(leg);
      q[leg] = {n.hip + f * (q[leg].hip - n.hip), n.knee + f * (q[leg].knee - n.knee), n.ankle + f * (q[leg].ankle - n.ankle)};
    }
    legWrite(q);
    legBlockCheck();
    if (legRun.phase != LEG_GLIDE || f < 1) return;
    if (!legRun.cycles) {
      const bool stand = legRun.m.type == MV_STAND;
      FootMm f = legFk(legNow(legRun.legs == 2 ? 1 : 0));
      legHold(stand ? "Legs are straight." : nullptr);
      if (!stand && fabsf(f.x - legRun.m.x) > 1) say("Foot at x %.0f, up %.0f mm: the hip limit does not allow x %.0f at this height.", f.x, f.h, legRun.m.x);
      else if (!stand) say("Foot is at the target.");
      return;
    }
    legRun.phase = LEG_PATH; legRun.s = 0; legRun.rate = 0;
    if (legRun.m.type == MV_SIM && simFitted(legRun.m))
      say("%s running: simulated foot path at %.0f %% size, moved to fit the hip limit.", moveName(legRun.m), legRun.m.sim->scale * 100);
    else say("%s running.", moveName(legRun.m));
    return;
  }

  // LEG_PATH
  legRun.rate = constrain(legRun.rate + (legRun.stopping ? -dt : dt) / LEG_RAMP_S, 0.0f, 1.0f);
  if (legRun.stopping && legRun.rate <= 0) { legHold("Stopped. The servos keep holding."); return; }
  float step = legRun.rate * legRun.percent * dt / (legRun.m.type == MV_SIM ? simSeconds(*legRun.m.sim) : LEG_CYCLE_S);
  const float lim = legRun.percent * LEG_FULL_SPEED * dt;
  for (int i = 0; i < 14; i++, step *= 0.6f) {        // shorten the step until every joint is slow enough
    if (!legPose(min(legRun.s + step, 1.0f), q, r)) { legFail(r, legRun.m.hipFwd / LEG_DEG); legHold(nullptr); return; }
    if (legBiggestStep(q) <= lim) break;
  }
  legRun.s = min(legRun.s + step, 1.0f);
  legWrite(q);
  legBlockCheck();
  if (legRun.phase != LEG_PATH || legRun.s < 1) return;
  legRun.s = 0; legRun.cycle++;
  if (legRun.cycle >= legRun.cycles) { say("%s finished, %d cycles.", moveName(legRun.m), legRun.cycle); legHold(nullptr); return; }
  if (legPose(0, q, r) && legBiggestStep(q) > lim) legRun.phase = LEG_GLIDE;   // the path does not end where it starts
}

// "need": joints without zero or direction, bit 0..2 = hip, knee, ankle. "fb": foot measured by the wipers.
static size_t legJson(char* buf, size_t cap) {
  Out o = {buf, cap, 0};
  put(o, "{\"msg\":\"%s\",\"vbat\":%.2f,\"pca\":%d,\"run\":\"%s\",\"cycle\":%d,\"cycles\":%d,\"legs\":[", msg, max(vbat, 0.0f), pcaOk,
      legRun.phase != LEG_IDLE ? moveName(legRun.m) : poseRun.phase != LEG_IDLE ? poseRun.name : "",
      poseRun.phase != LEG_IDLE ? poseRun.cycle : legRun.cycle, poseRun.phase != LEG_IDLE ? poseRun.cycles : legRun.cycles);
  for (int leg = 0; leg < 2; leg++) {
    int need = 0, isOn = 0, fbk = 0; float a[3];
    for (int k = 0; k < 3; k++) {
      int j = legJoint(leg, k);
      if ((cal.done[j] & 3) != 3) need |= 1 << k;
      if (on[j]) isOn |= 1 << k;
      if (wiperTrusted(j)) fbk |= 1 << k;
      a[k] = jointDeg(j, usFromWiper(j));
    }
    LegQ q = isOn == 7 ? legNow(leg) : LegQ{0, 0, 0}; FootMm f = legFk(q);
    put(o, "%s{\"need\":%d,\"on\":%d,\"wip\":%d,\"q\":[%.1f,%.1f,%.1f],\"foot\":[%.1f,%.1f],\"qm\":[%.1f,%.1f,%.1f]", leg ? "," : "", need, isOn, fbk,
        q.hip / LEG_DEG, q.knee / LEG_DEG, q.ankle / LEG_DEG, f.x, f.h, a[0], a[1], a[2]);
    if (fbk == 7) { f = legFk({a[0] * LEG_DEG, a[1] * LEG_DEG, a[2] * LEG_DEG}); put(o, ",\"fb\":[%.1f,%.1f]", f.x, f.h); }
    put(o, "}");
  }
  put(o, "]}");
  return o.n;
}
