// Host test for the leg movement in humanoid_servo_zero. Needs a wifi_secrets.h on the include path.
// No argument: run the checks. "trace <hip deg> <percent> <file>": play every simulated move and
// write the simulated servo positions as leg joint angles, for check_legs.py.
#define main zero_main
#include "t_zero.cpp"
#undef main
std::string leg(const char* m, int l = 0, float x = 0, float h = 0, int n = 1, float v = 10, float hip = 17) {
  char q[96]; snprintf(q, 96, "m=%s&leg=%d&x=%g&h=%g&n=%d&v=%g&hip=%g", m, l, x, h, n, v, hip); return http("POST /leg", q); }
double worstSpeed = 0;
void runLeg(double sec) { double e = S.t + sec; while (S.t < e && legRun.phase != LEG_IDLE) run(.1); }
double servoQ(int j) { return cal.dir[j] * (S.us[use.ch[j]] - cal.centre[j]) / usPerRad(j); }
void calibrated() { board(); setup(); allUsed(); WiFi.st = WL_CONNECTED; run(1);
  for (int j = 0; j < 10; j++) { cal.centre[j] = 1500 + 7 * j; cal.done[j] = 3; forgetWiper(j); S.us[use.ch[j]] = 1500 + 7 * j + 60; } run(.5); }

void legTests() {
  board(); setup(); allUsed(); run(1);
  // forward and inverse kinematics agree over the whole range
  float worst = 0; int n = 0;
  for (float a = -80; a <= 18; a += 2) for (float b = 0; b <= 86; b += 2) { LegQ q = {a * LEG_DEG, b * LEG_DEG, -(a + b) * LEG_DEG}, p; FootMm f = legFk(q);
    if (legIk(f, 81 * LEG_DEG, false, p) != IK_OK) { worst = 99; continue; } FootMm g = legFk(p); worst = max(worst, max(fabsf(g.x - f.x), fabsf(g.h - f.h))); n++; }
  printf("      %d poses, worst foot error %.4f mm\n", n, worst); CHECK(worst < .05);
  { LegQ q; CHECK(legIk({0, -5, 0}, 1, false, q) == IK_TOO_FAR && legIk({-105, 40, 0}, 1, false, q) == IK_HIP_BACK && legIk({0, 95, 0}, 1.5, false, q) == IK_KNEE && legIk({0, 30, 0}, .3, true, q) == IK_HIP_FWD);
    CHECK(legIk({0, 30, 0}, .3, false, q) == IK_OK && fabs(q.hip + .3) < 1e-4 && fabs(legFk(q).h - 30) < .01 && legFk(q).x < -20); }
  leg("walk", 0); CHECK(has("Save the zero") && !anyPulse());                 // not calibrated: refuses
  leg("on", 0); CHECK(has("Save the zero") && !anyPulse());
  calibrated();
  leg("walk", 0); CHECK(has("is off") && !anyPulse());
  leg("on", 0); run(.1); CHECK(nOn() == 1); runLeg(5); CHECK(nOn() == 3 && on[0] && on[2] && on[4] && has("straight"));
  CHECK(fabs(servoQ(0)) < .02 && fabs(servoQ(2)) < .02);
  leg("lift", 0, 0, 30, 2); CHECK(legRun.phase != LEG_IDLE); cmd("goto", 0, 900, 0); CHECK(has("Wait")); runLeg(60); CHECK(has("2 cycles"));
  leg("squat", 0, 0, 5); CHECK(has("is off"));
  leg("goto", 0, 200, 0); CHECK(has("Out of reach")); leg("goto", 0, 10, 4); runLeg(20); { FootMm f = legFk(legNow(0)); CHECK(fabs(f.x - 10) < .5 && fabs(f.h - 4) < .5 && has("at the target")); }
  leg("goto", 0, 10, 25); runLeg(20); CHECK(has("does not allow x 10") && fabs(legFk(legNow(0)).h - 25) < .5);
  leg("on", 2); runLeg(9); CHECK(nOn() == 6);
  leg("squat", 2, 0, 7); CHECK(legRun.phase != LEG_IDLE); runLeg(60); leg("squat", 2, 0, 20); CHECK(has("hip further forward")); leg("squat", 2, 0, 20, 1, 10, 60); CHECK(legRun.phase != LEG_IDLE); runLeg(60);
  leg("fixkick", 0, 0, 0, 1, 20); { float kn = 0; while (legRun.phase != LEG_IDLE) { run(.05); kn = max(kn, (float)servoQ(2)); } CHECK(kn > .5 && fabs(servoQ(3)) < .02 && has("finished")); }
  // stop holds, off cuts power, closing the page stops
  leg("walk", 2, 0, 0, 5); run(3); leg("stop"); run(1); CHECK(legRun.phase == LEG_IDLE && nOn() == 6); double a = us[2]; run(1); CHECK(us[2] == a);
  leg("walk", 2, 0, 0, 20); run(3); page = false; run(2.6); CHECK(legRun.phase == LEG_IDLE && has("lost")); run(30); CHECK(!anyPulse()); page = true;
  leg("on", 2); runLeg(9); leg("walk", 2, 0, 0, 5); run(3); cmd("off"); CHECK(!anyPulse() && legRun.phase == LEG_IDLE);
  leg("on", 2); runLeg(9); leg("walk", 2, 0, 0, 5); run(3); cmd("offone", 2); CHECK(!on[2] && on[0] && legRun.phase == LEG_IDLE);
  leg("on", 2); runLeg(9); leg("walk", 2, 0, 0, 20); run(3); S.vbat = 8.5; run(2); CHECK(!anyPulse() && legRun.phase == LEG_IDLE); S.vbat = 11.8; run(2);
  // a blocked joint with a measured wiper stops the move; without one it cannot be seen
  leg("on", 2); runLeg(9); S.servoDead[1] = true; leg("lift", 0, 0, 35, 1); runLeg(60); CHECK(has("finished"));
  S.servoDead[1] = false; run(1); cmd("wiper", 2, 0, 6); CHECK(cal.done[2] == 7); leg("stand", 0); runLeg(9);
  S.servoDead[1] = true; leg("lift", 0, 0, 35, 1); runLeg(60); CHECK(has("left knee is") && nOn() == 6); S.servoDead[1] = false;
  // horn fitted too far off the middle
  cal.centre[2] = 2300; leg("on", 0); runLeg(9); leg("lift", 0, 0, 35); CHECK(has("run out of travel")); cal.centre[2] = 1514;
  http("POST /leg", ""); CHECK(has("Unknown")); http("POST /leg", "m=walk&leg=nan&x=inf&h=1e30&n=-5&v=nan&hip=nan"); CHECK(legRun.legs == 1); cmd("off");
  memset(msg, 'x', sizeof(msg) - 1); std::string js = http("/leg"); CHECK(js.size() < sizeof(httpBuf) - 100 && js.back() == '}'); puts(js.c_str());
  printf("%s, %d failed\n", bad ? "FAILED" : "ALL PASSED", bad);
}

// "serve <port>": like t_zero, but with every leg joint already calibrated.
void trace(float hip, float percent, const char* file) {
  FILE* f = fopen(file, "w"); fprintf(f, "move,t,s,hip_l,hip_r,knee_l,knee_r,ankle_l,ankle_r\n");
  calibrated(); leg("on", 2); runLeg(9);
  for (int i = 0; i < N_SIM_MOVES; i++) {
    const char* n = SIM_MOVES[i].name; int l = strcmp(n, "fixkick") ? 2 : 1;
    leg("stand", 2); runLeg(20);
    leg(n, l, 0, 0, 1, percent, hip); if (legRun.phase == LEG_IDLE) { printf("%s refused: %s\n", n, msg); bad++; continue; }
    double t0 = -1; char seen[140] = "";
    while (legRun.phase != LEG_IDLE) { if (legRun.phase == LEG_PATH) { if (t0 < 0) { t0 = S.t; strcpy(seen, msg); }
        fprintf(f, "%s,%.4f,%.5f", n, S.t - t0, legRun.s); for (int j = 0; j < 6; j++) fprintf(f, ",%.5f", servoQ(j)); fputc('\n', f); }
      run(.02); }
    printf("%-8s %5.1f s  %s | %s\n", n, S.t - t0, seen, msg);
  }
  fclose(f);
}
#ifndef LEGS_LIB
int main(int n, char** v) { if (n > 4 && !strcmp(v[1], "trace")) trace(atof(v[2]), atof(v[3]), v[4]); else if (n > 2 && !strcmp(v[1], "serve")) { prefs.begin("servo_zero", false); settingsLoad(); allUsed(); calDefaults(); for (int j = 0; j < 10; j++) { cal.done[j] = j % 2 ? 3 : 7; cal.centre[j] = 1500; } cal.version = CAL_VERSION; prefs.begin("servo_zero", false); calSave(); serve(atoi(v[2])); }
  else legTests(); return bad != 0; }
#endif
