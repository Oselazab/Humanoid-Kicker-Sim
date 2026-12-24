// Host test for the standing pose, the saved limits and the movement test in humanoid_servo_zero.
// Build like t_legs.cpp.
#define LEGS_LIB
#include "t_legs.cpp"
double at(int j) { return S.us[use.ch[j]]; }
double qd(int j) { return jointDeg(j, at(j)); }
void limitTests() {
  board(); setup(); WiFi.st = WL_CONNECTED; run(1);
  // both elbows start disabled; an update forgets only the old right hip servo and only once
  CHECK(!use.on[8] && !use.on[9] && use.on[1] && nInUse() == 8);
  cmd("on", 8, 1); CHECK(has("disabled") && !anyPulse()); cmd("stand", -1, 3, 9); CHECK(nOn() == 8 && has("All 8") && S.cmd(4) == 0 && S.cmd(10) == 0); cmd("standsave"); CHECK(has("8 of 8")); 
  cmd("use", 1, 0); CHECK(has("off first") && use.on[1]); cmd("off");
  for (int j : {0, 1}) { cal.centre[j] = 1611; cal.dir[j] = 1; cal.done[j] = 7; lim.lo[j] = 1400; lim.set[j] = 1; } calSave(); limSave(); Preferences::flash.erase("use"); setup();
  CHECK(cal.centre[1] == 1500 && cal.dir[1] == -1 && !cal.done[1] && !lim.set[1] && lim.lo[1] == 500 && cal.centre[0] == 1611 && cal.done[0] == 7 && lim.set[0] == 1);
  cal.centre[1] = 1620; cal.done[1] = 1; calSave(); setup(); CHECK(cal.centre[1] == 1620 && cal.done[1] == 1 && !use.on[8]);
  // another header: refused while taken, free ones work, the pulse moves with it
  cmd("chan", 1, 0); CHECK(has("already used by the left hip") && use.ch[1] == 6); cmd("chan", 1, 12); CHECK(has("Unknown servo header"));
  cmd("chan", 1, 4); CHECK(has("J_SRV4")); cmd("on", 1, 1, 1); CHECK(S.cmd(4) > 0 && S.cmd(6) == 0); cmd("off");
  cmd("use", 8, 1); CHECK(has("already used by the right hip") && !use.on[8]); setup(); CHECK(use.ch[1] == 4);
  CHECK(http("/config").find("right hip is on channel 4") != std::string::npos && http("/config").find("Disabled: left elbow") != std::string::npos);
  cmd("use", 1, 0); leg("on", 1); CHECK(has("right hip is disabled") && !anyPulse()); cmd("chan", 1, 6); cmd("use", 1, 1); cmd("reset"); cmd("use", 8, 1); cmd("use", 9, 1); CHECK(nInUse() == 10);
  // standing pose from nothing saved: joints switch on one after another, slowly
  cmd("stand"); run(8); CHECK(nOn() == 0 && has("10 left alone"));
  cmd("stand", -1, 3, .5); CHECK(nOn() == 2 && http("/state").find("\"stand\":1") != std::string::npos);
  cmd("nudge", 0, 50); CHECK(has("Wait until")); leg("on", 0); CHECK(has("Wait for the running"));
  maxJump = 0; run(8); CHECK(nOn() == 10 && has("All 10") && maxJump < 17); { bool ok = true; for (int j = 0; j < 10; j++) ok &= fabs(at(j) - 1500) < 4; CHECK(ok); }
  cmd("nudge", 2, 60, 0); cmd("standsave", -1, 0, 0); CHECK(has("still moving") && !(cal.done[0] & 1)); run(1);
  cmd("standsave"); CHECK(has("10 of 10") && cal.centre[2] == 1567 && (cal.done[9] & 1));
  cmd("off"); cmd("standsave"); CHECK(has("nothing saved")); cmd("stand"); run(8); CHECK(fabs(at(2) - 1567) < 4);
  cmd("stand", -1, 0, .1); cmd("off"); run(1); CHECK(!anyPulse() && !standRun.active);
  cmd("stand", -1, 0, .5); page = false; run(3); CHECK(!standRun.active && nOn() > 0 && nOn() < 9); page = true; cmd("stand"); run(9); CHECK(nOn() == 10);
  // limits of a normal and of a mirrored joint
  for (int j : {0, 1}) {
    cmd("limit", j, -1); CHECK(has("direction")); cmd("dirok", j);
    cmd("nudge", j, -200, 1.5); cmd("limit", j, 1); CHECK(has("other side")); cmd("limit", j, 0); CHECK(has("Unknown side")); cmd("limit", j, -1);
    float d = 0; CHECK(limDeg(j, -1, d) && fabs(d + 18) < .2 && !limDeg(j, 1, d)); run(.5); CHECK(fabs(qd(j) + 18) < .4);
    cmd("nudge", j, -300, 1); CHECK(has("saved limit") && fabs(qd(j) + 18) < .4); cmd("goto", j, 0, 1); cmd("goto", j, 1800, 8); cmd("goto", j, 0, 8);
    cmd("zero", j, 0, 9); cmd("nudge", j, 250, 1.5); cmd("limit", j, 1); CHECK(limDeg(j, 1, d) && fabs(d - 23) < .2);
    for (int u : {0, 1800}) { cmd("goto", j, u, 5); CHECK(has("outside") && qd(j) > -18.4 && qd(j) < 23.4); }
    cmd("mid", j, 0, 3);
  }
  // standing straight at a limit is always allowed (knee)
  cmd("dirok", 2); cmd("limit", 2, -1); { float d = 9; CHECK(limDeg(2, -1, d) && fabs(d) < .1); }
  cmd("nudge", 2, 600, 3); cmd("limit", 2, 1);
  // sweep
  cmd("sweep", 3); CHECK(has("both limits")); cmd("sweep", 0, 0, .1); cmd("nudge", 0, 10); CHECK(has("Wait"));
  run(9); CHECK(has("left hip OK")); CHECK(fabs(qd(0)) < .4);
  cmd("sweep", 1, 0, 9); CHECK(has("right hip OK"));
  S.servoDead[0] = true; cmd("sweep", 0, 0, 9); CHECK(has("FAILED: moved")); S.servoDead[0] = false; run(1);
  cmd("wiper", 2, 0, 6); CHECK(cal.done[2] == 7); S.servoDead[1] = true; cmd("sweep", 2, 0, 9); CHECK(has("FAILED: blocked") && job.type == JOB_NONE && fabs(us[2] - at(2)) < 60); S.servoDead[1] = false;
  run(1); S.plugged[1] = false; run(.5); cmd("zero", 2, 0, 3); cmd("sweep", 2, 0, 12); CHECK(has("did you see")); S.plugged[1] = true;
  // trimming the zero and reversing keep the physical limit
  { int lo = lim.lo[0], hi = lim.hi[0]; cmd("nudge", 0, 30, 1); cmd("save", 0); float d; limDeg(0, 1, d); CHECK(lim.lo[0] == lo && lim.hi[0] == hi && fabs(d - 20) < .3);
    cmd("flip", 0, 0, 1); limDeg(0, 1, d); CHECK(fabs(d - 21) < .3); cmd("flip", 0, 0, 1); cmd("nudge", 0, -30, 1); cmd("save", 0); }
  // leg moves
  for (int j = 0; j < 6; j++) if ((cal.done[j] & 3) != 3) cmd("dirok", j, 0, .5);
  leg("on", 0); runLeg(9);
  leg("lift", 0, 0, 20, 1); CHECK(legRun.phase != LEG_IDLE); { double lo = 0; while (legRun.phase != LEG_IDLE) { run(.05); lo = min(lo, qd(0)); } CHECK(lo > -18.4 && has("finished")); }
  leg("goto", 0, 0, 40); CHECK(has("Not started") && has("left knee")); run(.5); CHECK(fabs(qd(2)) < .4);
  leg("goto", 0, 100, 20, 1, 10, 80); runLeg(20); CHECK(qd(0) > -18.4);        // the page's hip limit cannot exceed the saved one
  // turned by hand to outside the limit: comes back slowly, never further out
  cmd("off"); S.us[0] = 1000; run(.5); cmd("on", 0); CHECK(fabs(at(0) - 1000) < 30); maxJump = 0; cmd("nudge", 0, -50, 5); CHECK(fabs(qd(0) + 18) < .5 && maxJump < 17);
  cmd("off"); S.us[0] = 1000; run(.5); maxJump = 0; leg("on", 0); double far = 0; while (legRun.phase != LEG_IDLE) { run(.05); far = min(far, qd(0)); } CHECK(far > -48 && maxJump < 17 && fabs(qd(0)) < .4);
  // survives a restart, is cleared, damaged data is ignored
  cmd("off"); Limits k = lim; memset(&lim, 0, sizeof lim); setup(); CHECK(!memcmp(&k, &lim, sizeof k)); http("/config"); CHECK(http("/config").find("left hip min -18 max +23") != std::string::npos);
  cmd("limclr", 0); CHECK(!lim.set[0] && lim.lo[0] == 500 && lim.set[1] == 3); lim.lo[1] = 2600; limSave(); limLoad(); CHECK(lim.set[1] == 0 && lim.lo[1] == 500);
  S.vbat = 15.6; run(2); cmd("on", 0); CHECK(!anyPulse() && has("limit 13.5")); cmd("stand"); CHECK(!standRun.active); S.vbat = 12.07; run(2);
  // worst-case text sizes
  memset(msg, 'x', sizeof(msg) - 1); for (int j = 0; j < 10; j++) { on[j] = true; us[j] = 2499; goal[j] = 500; lim.lo[j] = 500; lim.hi[j] = 2500; lim.set[j] = 3; }
  { std::string a = http("/state"), b = http("/config"); printf("      %zu %zu of %zu\n", a.size(), b.size(), sizeof(httpBuf)); CHECK(a.size() < sizeof(httpBuf) - 100 && b.size() < sizeof(httpBuf) - 100 && a.back() == '}'); }
  allOff(); cmd("reset"); CHECK(!lim.set[3]);
  printf("%s, %d failed\n", bad ? "FAILED" : "ALL PASSED", bad);
}
int main() { limitTests(); return bad != 0; }
