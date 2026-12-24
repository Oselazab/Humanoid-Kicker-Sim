// Moves sent by the PC. The board stores none of them: the page sends the whole move with the start
// request, so moves can be changed or added without a new sketch. Included once by
// humanoid_servo_zero.ino, after leg_moves.h.
//
// Text of a move (POST /move?v=<percent>&n=<cycles>&leg=<0..2>&hip=<deg>):
//   joint;<name>                                     then lines  t_ms,a0,...,a9
//     angles in degrees from straight, joint order of JOINT_NAME; "-" = leave this joint alone
//   foot;<name>;<scale>;<dx>;<dh>;<hip deg>;<one leg 0/1>   then lines  t_ms,xL,hL,soleL,xR,hR,soleR
//     mm and degrees, like sim_moves.h; played by leg_moves.h through the inverse kinematics
#pragma once

#define MOVE_KEYS     120
#define MOVE_MAX_MS   60000
#define POSE_TOL_DEG  0.5f

static uint16_t poseT[MOVE_KEYS];
static int16_t poseQ[MOVE_KEYS][N_JOINTS];            // 0.1 degree
static SimKey footKeys[MOVE_KEYS];
static char footName[24];

static void poseHold(const char* why) {
  poseRun.phase = LEG_IDLE;
  for (int j = 0; j < N_JOINTS; j++) if (on[j]) goal[j] = us[j];
  if (why) say("%s", why);
}

static float poseAngle(int j, float t) {              // degrees
  int i = 0; while (i < poseRun.n - 2 && t > poseT[i + 1]) i++;
  if (poseRun.n < 2) return poseQ[0][j] / 10.0f;
  float w = constrain((t - poseT[i]) / (poseT[i + 1] - poseT[i]), 0.0f, 1.0f);
  return (poseQ[i][j] + w * (poseQ[i + 1][j] - poseQ[i][j])) / 10.0f;
}

static bool poseHas(int j) { return poseRun.mask & (1 << j); }

static float poseBiggestStep(float t) {               // degrees from the present position
  float big = 0;
  for (int j = 0; j < N_JOINTS; j++) if (poseHas(j)) big = max(big, fabsf(poseAngle(j, t) - jointDeg(j, us[j])));
  return big;
}

// Allowed angles of a joint: the saved limits; where one is missing, the leg geometry settings.
static bool poseRange(int j, float& lo, float& hi) {
  int k = j >> 1;
  bool a = limDeg(j, -1, lo), b = limDeg(j, 1, hi);
  if (k > 2) return a && b;
  if (!a) lo = k == 0 ? -HIP_FWD_DEG : k == 1 ? 0 : -ANKLE_MAX_DEG;
  if (!b) hi = k == 0 ? HIP_BACK_DEG : k == 1 ? KNEE_MAX_DEG : ANKLE_MAX_DEG;
  return true;
}

static void poseStart(int cycles, float percent) {
  if (!canPower()) return;
  for (int j = 0; j < N_JOINTS; j++) if (poseHas(j)) {
    const char* name = JOINT_NAME[j];
    if (!use.on[j]) { say("Not started: the %s is disabled. Leave it out of the move.", name); return; }
    if ((cal.done[j] & (DONE_ZERO | DONE_DIR)) != (DONE_ZERO | DONE_DIR)) { say("Not started: save the zero and check the direction of the %s first.", name); return; }
    if (!on[j]) { say("Not started: the %s is off. Go to the standing pose first.", name); return; }
    float lo, hi;
    if (!poseRange(j, lo, hi)) { say("Not started: save both limits of the %s first.", name); return; }
    for (int i = 0; i < poseRun.n; i++) {
      float q = poseQ[i][j] / 10.0f, u = cal.centre[j] + cal.dir[j] * q * usPerDeg(j);
      if (q < lo - POSE_TOL_DEG || q > hi + POSE_TOL_DEG) { say("Not started: %s at %+.0f degrees (%.2f s) is outside %+.0f to %+.0f.", name, q, poseT[i] / 1000.0f, lo, hi); return; }
      if (fabsf(bounded(j, u) - u) > POSE_TOL_DEG * usPerDeg(j)) { say("Not started: the %s servo would run out of travel.", name); return; }
    }
  }
  poseRun.cycles = constrain(cycles, 1, 20); poseRun.cycle = 0;
  poseRun.percent = constrain(percent, 2.0f, 100.0f) / 100;
  poseRun.t = poseRun.rate = 0; poseRun.stopping = false;
  poseRun.phase = LEG_GLIDE;
  say("%s: moving to the start.", poseRun.name);
}

static void poseWrite(float t, float f) {             // f: share of the way from here to the pose at t
  for (int j = 0; j < N_JOINTS; j++) if (poseHas(j)) {
    float q = jointDeg(j, us[j]);
    us[j] = goal[j] = boundedFrom(j, angleUs(j, (q + f * (poseAngle(j, t) - q)) * LEG_DEG));
  }
  static uint32_t since[N_JOINTS];
  int j = blockedJoint(poseRun.mask, since);
  if (j >= 0) poseRun.phase = LEG_IDLE;
}

static void poseTick(float dt) {
  if (poseRun.phase == LEG_IDLE) return;
  const float cap = poseRun.percent * LEG_FULL_SPEED / LEG_DEG * dt;
  if (poseRun.phase == LEG_GLIDE) {
    float big = poseBiggestStep(0), lim = min(cap, LEG_GLIDE_DEG_S * dt), f = big > lim ? lim / big : 1;
    poseWrite(0, f);
    if (poseRun.phase != LEG_GLIDE || f < 1) return;
    if (poseRun.n < 2) { poseHold(nullptr); say("%s: position reached.", poseRun.name); return; }
    poseRun.phase = LEG_PATH; poseRun.t = poseRun.rate = 0;
    say("%s running.", poseRun.name);
    return;
  }
  const float end = poseT[poseRun.n - 1];
  poseRun.rate = constrain(poseRun.rate + (poseRun.stopping ? -dt : dt) / LEG_RAMP_S, 0.0f, 1.0f);
  if (poseRun.stopping && poseRun.rate <= 0) { poseHold("Stopped. The servos keep holding."); return; }
  float step = poseRun.rate * poseRun.percent * dt * 1000;
  for (int i = 0; i < 14 && poseBiggestStep(min(poseRun.t + step, end)) > cap; i++) step *= 0.6f;
  poseRun.t = min(poseRun.t + step, end);
  float big = poseBiggestStep(poseRun.t);
  poseWrite(poseRun.t, big > cap ? cap / big : 1);
  if (poseRun.phase != LEG_PATH || poseRun.t < end) return;
  if (++poseRun.cycle >= poseRun.cycles) { poseHold(nullptr); say("%s finished, %d cycles.", poseRun.name, poseRun.cycle); return; }
  poseRun.t = 0;
  if (poseBiggestStep(0) > cap) poseRun.phase = LEG_GLIDE;            // the move does not end where it starts
}

// Reads one line of n comma-separated numbers. "-" or nothing gives NAN.
static bool moveLine(char* p, float* v, int n) {
  for (int i = 0; i < n; i++) {
    while (*p == ' ') p++;
    char* e = p;
    if (*p == ',' || !*p || (*p == '-' && (p[1] == ',' || !p[1]))) { v[i] = NAN; e = *p == '-' ? p + 1 : p; }
    else { v[i] = strtof(p, &e); if (e == p || !isfinite(v[i])) return false; }
    while (*e == ' ') e++;
    if (*e != (i < n - 1 ? ',' : 0)) return false;
    p = e + 1;
  }
  return true;
}

static void moveCommand(char* text, int leg, int cycles, float percent, float hipDeg) {
  if (busy()) { say("Wait for the running movement, or press Stop."); return; }
  char kind[8] = "", name[24] = ""; float scale = 1, dx = 0, dh = 0, need = 0; int one = 0, n = 0;
  uint16_t mask = 0;
  bool foot = false;
  char* rest = nullptr;
  for (char* line = strtok_r(text, "\r\n", &rest); line; line = strtok_r(nullptr, "\r\n", &rest)) {
    if (!kind[0]) {
      sscanf(line, "%7[^;];%23[^;];%f;%f;%f;%f;%d", kind, name, &scale, &dx, &dh, &need, &one);
      for (char* c = name; *c; c++) if (!isalnum((unsigned char)*c) && !strchr(" _-", *c)) *c = '_';
      foot = !strcmp(kind, "foot");
      if ((!foot && strcmp(kind, "joint")) || !name[0]) { say("This is not a move."); return; }
      if (!(scale >= 0.05f && scale <= 1 && fabsf(dx) <= 100 && fabsf(dh) <= 100 && need >= 0 && need <= 90)) { say("%s: scale or shift out of range.", name); return; }
      continue;
    }
    float v[1 + N_JOINTS];
    if (n >= MOVE_KEYS) { say("%s has more than %d lines.", name, MOVE_KEYS); return; }
    if (!moveLine(line, v, foot ? 7 : 1 + N_JOINTS) || isnan(v[0])) { say("%s: line %d cannot be read.", name, n + 1); return; }
    static float first;
    if (!n) first = v[0];
    v[0] -= first;
    if (v[0] > MOVE_MAX_MS || (n && lroundf(v[0]) <= (foot ? footKeys[n - 1].t_ms : poseT[n - 1]))) { say("%s: the time in line %d must be later than the line before, 60 s at most.", name, n + 1); return; }
    if (foot) {
      SimKey& k = footKeys[n]; k.t_ms = lroundf(v[0]);
      for (int l = 0; l < 2; l++) {
        const float* f = v + 1 + 3 * l;
        if (!(fabsf(f[0]) <= 300 && f[1] >= -5 && f[1] <= 300 && fabsf(f[2]) <= 90)) { say("%s: foot position out of range in line %d.", name, n + 1); return; }
        k.foot[l][0] = lroundf(f[0] * 10); k.foot[l][1] = lroundf(f[1] * 10); k.foot[l][2] = lroundf(f[2] * LEG_DEG * 1000);
      }
    } else {
      uint16_t m = 0;
      poseT[n] = lroundf(v[0]);
      for (int j = 0; j < N_JOINTS; j++) {
        poseQ[n][j] = 0;
        if (isnan(v[1 + j])) continue;
        if (fabsf(v[1 + j]) > 180) { say("%s: angle out of range in line %d.", name, n + 1); return; }
        poseQ[n][j] = lroundf(v[1 + j] * 10); m |= 1 << j;
      }
      if (!n) mask = m;
      if (!m || m != mask) { say("%s: every line must give angles for the same joints (line %d).", name, n + 1); return; }
    }
    n++;
  }
  if (n < (foot ? 2 : 1)) { say("The move has too few lines."); return; }
  if (foot) {
    strcpy(footName, name);
    customMove = {footName, footKeys, (uint16_t)n, need, scale, dx, dh};
    customOneLeg = one != 0;
    legCommand("custom", leg, 0, 0, cycles, percent, hipDeg);
    return;
  }
  strcpy(poseRun.name, name); poseRun.n = n; poseRun.mask = mask;
  poseStart(cycles, percent);
}
