// Host test for what can be changed without an upload in humanoid_servo_zero: settings, joint data,
// pins, Wi-Fi network and moves sent by the PC. Build like t_legs.cpp.
#define LEGS_LIB
#include "t_legs.cpp"
std::string post(const char* path, const std::string& body, const char* q = "") { httpd_req_t r; r.query = q; r.in = body; r.content_len = body.size(); auto it = routes.find(std::string("POST ") + path); (it == routes.end() ? routes[path] : it->second).handler(&r); return r.body; }
bool set(const std::string& t, const char* want = "Saved") { post("/settings", t); return has(want) && (strcmp(want, "Saved") || !has("Not")); }
void moveIt(const std::string& t, const char* q = "v=20&n=1") { post("/move", t, q); }
double qd(int j) { return jointDeg(j, S.us[use.ch[j]]); }
void runPose(double sec) { double e = S.t + sec; while (S.t < e && busy()) run(.1); }
void settingsTests() {
  calibrated(); allOff(); run(.2);
  std::string first = http("/settings"); printf("      settings %zu of %zu bytes\n", first.size(), sizeof(httpBuf)); CHECK(first.size() < sizeof(httpBuf) - 1500 && first.back() == '}');
  if (FILE* f = fopen("/tmp/settings.json", "w")) { fputs(first.c_str(), f); fclose(f); }
  // defaults equal the old constants
  CHECK(RAMP_US_PER_S == 330 && PIN_PCA_OE == 4 && PCA_OSC_HZ == 25e6f && jc.usMin[3] == 500 && fabs(usPerRad(0) - 636.6) < .1);
  // speed: takes effect at once, also with a servo on; survives a restart
  cmd("on", 0, 1); cmd("mid", 0, 0, 3); CHECK(set("RAMP_US_PER_S=1000")); { double a = us[0]; cmd("goto", 0, 1800, .5); CHECK(fabs(us[0] - a - 500) < 60); } run(1);
  CHECK(set("VBAT_HIGH_V=14", "off to change")); CHECK(set("zero.0=1520", "off first")); CHECK(set("zero.2=1520")); CHECK(cal.centre[2] == 1520 && !(cal.done[2] & 4));
  cmd("off"); RAMP_US_PER_S = 1; setup(); CHECK(RAMP_US_PER_S == 1000 && cal.centre[2] == 1520); CHECK(set("RAMP_US_PER_S=")); CHECK(RAMP_US_PER_S == 330); setup(); CHECK(RAMP_US_PER_S == 330);
  // bad input changes nothing, and one bad line rejects the whole text
  CHECK(set("RAMP_US_PER_S=5000", "must be from 20 to 2000")); CHECK(set("RAMP_US_PER_S=abc", "number")); CHECK(set("NOPE=1", "does not have")); CHECK(set("zero.12=1500", "unknown joint")); CHECK(set("zero.x=1500", "unknown joint")); CHECK(set("RAMP_US_PER_S=nan", "must be")); CHECK(set("rubbish", "no value")); CHECK(set("", "Nothing"));
  CHECK(set("RAMP_US_PER_S=500\nusdeg.1=9\nVBAT_LOW_V=14", "must rise")); CHECK(RAMP_US_PER_S == 330 && fabs(usPerDeg(1) - 11.111) < .01 && VBAT_LOW_V == 9.9f); CHECK(set("TEST_US=100.5", "whole")); CHECK(set("PAGE_LOST_OFF_MS=2000\nPAGE_LOST_HOLD_MS=3000", "stopping"));
  // supply thresholds
  CHECK(set("VBAT_PRESENT_V=2\nVBAT_CUTOFF_V=5\nVBAT_LOW_V=5.5\nVBAT_HIGH_V=8")); S.vbat = 7.4; run(2); cmd("on", 0, 1); CHECK(on[0]); S.vbat = 4.5; run(2); CHECK(!anyPulse()); S.vbat = 11.8; run(2); cmd("on", 0, 1); CHECK(!anyPulse() && has("limit 8.0")); CHECK(set("VBAT_CUTOFF_V=\nVBAT_LOW_V=\nVBAT_HIGH_V="));
  // servo of another kind: 270 degrees, other pulse range; feedback on its own input
  CHECK(set("usdeg.6=7.4074\nusmin.6=600\nusmax.6=2400")); cmd("on", 6, 1); cmd("goto", 6, 1350, 3); CHECK(fabs(S.us[3] - 1833.3) < 4); cmd("goto", 6, 1800, 3); cmd("nudge", 6, 900, 4); CHECK(us[6] <= 2400 && has("pulse range")); cmd("offone", 6);
  CHECK(set("usdeg.6=\nusmin.6=\nusmax.6=")); CHECK(jc.usMin[6] == 500 && lim.hi[6] == 2500);
  S.wiperMap[3] = 5; S.wiperMap[5] = 3; run(.5); CHECK(set("fb.6=5")); cmd("on", 6, 1); cmd("test", 6, 0, 5); CHECK(has("work")); cmd("offone", 6); CHECK(set("fb.6=")); S.wiperMap[3] = 3; S.wiperMap[5] = 5; run(.5);
  // swap two headers in one go; a double one is refused
  CHECK(set("ch.0=6", "J_SRV6 would be used by")); CHECK(set("ch.0=6\nch.1=0")); cmd("on", 0, 1); CHECK(S.cmd(6) > 0 && S.cmd(0) == 0); cmd("off"); CHECK(set("ch.0=\nch.1="));
  CHECK(set("use.9=0")); cmd("on", 9, 1); CHECK(has("disabled")); CHECK(set("use.9=1"));
  // calibration by number, and clearing it
  CHECK(set("dir.4=-1\nmvz.4=1200\nmvh.4=900\nlo.4=1200\nhi.4=1800")); CHECK(cal.done[4] == 7 && cal.dir[4] == -1 && lim.set[4] == 3); CHECK(set("mvh.4=1190", "less than")); CHECK(set("lo.4=1900", "wrong way")); CHECK(set("dir.4=0", "must be 1 or -1")); CHECK(set("mv90.4=100", "rise or fall"));
  // the whole list can be sent back (backup), also after everything was cleared
  { Cal c = cal; Limits l = lim; JointCfg k = jc; Use u = use; std::string all;
    for (int i = 0; i < N_SET; i++) { char b[80]; snprintf(b, 80, "%s=%.7g\n", SET[i].key, setVal[i]); all += b; }
    for (int f = 0; f < N_JK; f++) for (int j = 0; j < 10; j++) { char b[40]; float v = jointValue(j, f); if (isnan(v)) snprintf(b, 40, "%s.%d=\n", JF[f].key, j); else snprintf(b, 40, "%s.%d=%.7g\n", JF[f].key, j, v); all += b; }
    printf("      backup %zu bytes\n", all.size()); CHECK(all.size() < sizeof(httpBuf)); cmd("reset"); CHECK(!cal.done[4]); CHECK(set("usdeg.2=9")); CHECK(set(all));
    CHECK(!memcmp(&c, &cal, sizeof c) && !memcmp(&l, &lim, sizeof l) && fabs(k.usPerDeg[2] - jc.usPerDeg[2]) < 1e-5 && !memcmp(k.mv0, jc.mv0, sizeof k.mv0) && !memcmp(k.fb, jc.fb, sizeof k.fb) && !memcmp(&u, &use, sizeof u)); }
  CHECK(set("dir.4=\nlo.4=\nhi.4=")); CHECK(set("dir.4=1"));
  CHECK(set("WIPER_MIN_HALF_MV=600")); CHECK(set("RAMP_US_PER_S=350\nRAMP_US_PER_S=")); CHECK(set("WIPER_MIN_HALF_MV="));
  // pins: checked, used only after a restart
  CHECK(set("PIN_STAT_LED=6", "cannot be on this GPIO")); CHECK(set("PIN_MUXA_Z=25", "cannot be")); CHECK(set("PIN_STAT_LED=4", "used twice")); CHECK(set("PIN_STAT_LED=5")); CHECK(has("Restart") && PIN_STAT_LED == 2 && http("/settings").find("\"restart\":1") != std::string::npos);
  cmd("restart", -1, 0, 1); CHECK(ESP.restarts > 0); restartMs = 0; setup(); CHECK(PIN_STAT_LED == 5 && !restartNeeded);
  CHECK(set("PIN_MUX_S0=26\nPIN_MUX_S1=25")); setup(); CHECK(PIN_MUX_S0 == 26 && PIN_MUX_S1 == 25);
  for (int i = 0; i < 3; i++) setup(); CHECK(PIN_STAT_LED == 2 && pinsSkipped && has("did not start") && set("PIN_STAT_LED=\nPIN_MUX_S0=\nPIN_MUX_S1=")); setup(); CHECK(!pinsSkipped);
  // damaged or foreign saved text
  { std::string t = "RAMP_US_PER_S=99999\nOLD_NAME=3\nTEST_US=200\nxx\n"; Preferences::flash["tune"] = std::string(t.c_str(), t.size() + 1); setup(); CHECK(RAMP_US_PER_S == 330 && TEST_US == 200); Preferences::flash["tune"] = "\xff\xff"; setup(); CHECK(TEST_US == 150); }
  // Wi-Fi: kept, never shown, falls back
  post("/wifi", "home\nshort"); CHECK(has("8 to 63")); post("/wifi", "home net\nsecret123"); run(1); CHECK(has("changes over") && !strcmp(netSaved.ssid, "home net")); CHECK(http("/settings").find("secret") == std::string::npos && http("/settings").find("\"wifi\":1") != std::string::npos);
  CHECK(!strcmp(wifiJoin(true), "home net") && !strcmp(wifiJoin(false), "testnet") && !strcmp(wifiJoin(false), "home net")); setup(); CHECK(!strcmp(netSaved.pass, "secret123")); post("/wifi", ""); run(1); CHECK(!netSaved.ssid[0] && !strcmp(wifiJoin(true), "testnet"));
}
void moveTests() {
  calibrated(); for (int j = 0; j < 10; j++) { lim.lo[j] = 900; lim.hi[j] = 2100; lim.set[j] = 3; } run(.1);
  const std::string wave = "joint;wave\n0,0,-,0,-,0,-,0,-,0,-\n500,-10,-,30,-,-20,-,20,-,-15,-\n1000,0,-,0,-,0,-,0,-,0,-\n";
  moveIt(wave); CHECK(has("left hip is off") && !anyPulse()); cmd("stand", -1, 3, 9); CHECK(nOn() == 10);
  double r = S.us[7], top = 0; maxJump = 0; moveIt(wave, "v=20&n=2"); CHECK(poseRun.phase != LEG_IDLE); cmd("nudge", 0, 50, 0); CHECK(has("Wait for")); leg("walk", 2); CHECK(has("Wait")); CHECK(set("RAMP_US_PER_S=400", "Wait")); CHECK(http("/leg").find("\"run\":\"wave\"") != std::string::npos);
  while (busy()) { run(.05); top = max(top, qd(2)); } CHECK(has("2 cycles") && fabs(top - 30) < 1 && S.us[7] == r && maxJump < 20 && fabs(qd(0)) < .5);
  // the speed limit holds for a jump in the table
  maxJump = 0; moveIt("joint;jump\n0,-,-,0,-,-,-,-,-,-,-\n1,-,-,45,-,-,-,-,-,-,-\n", "v=10&n=3"); runPose(30); printf("      largest step %.1f us\n", maxJump); CHECK(has("3 cycles") && maxJump < 12 && fabs(qd(2) - 45) < 1);
  moveIt("joint;pose\n0,-,-,10,-,-,-,-,-,-,-\n"); runPose(9); CHECK(has("position reached") && fabs(qd(2) - 10) < .5);
  // refusals leave the servos where they are
  double a = us[2]; const char* bads[][2] = {{"joint;x\n0,-,-,80,-,-,-,-,-,-,-\n", "outside"}, {"joint;x\n0,1,2\n", "line 1"}, {"joint;x\n5,-,-,1,-,-,-,-,-,-,-\n5,-,-,1,-,-,-,-,-,-,-\n", "later"}, {"joint;x\n0,-,-,1,-,-,-,-,-,-,-\n5,1,-,1,-,-,-,-,-,-,-\n", "same joints"},
    {"joint;x\n0,-,-,nan,-,-,-,-,-,-,-\n", "line 1"}, {"hello", "not a move"}, {"", "too few"}, {"foot;x;1;0;0;0;0\n0,0,0,0,0,0,0\n", "too few"}, {"foot;x;9;0;0;0;0\n0,0,0,0,0,0,0\n", "out of range"}, {"foot;x;1;0;0;0;0\n0,999,0,0,0,0,0\n", "out of range"}, {"joint;x\n0,-,-,-,-,-,-,-,-,-,-\n", "same joints"}, {"joint;x\n0,-,-,1,-,-,-,-,-,-,-\n70000,-,-,1,-,-,-,-,-,-,-\n", "60 s"}};
  for (auto& b : bads) { moveIt(b[0]); CHECK(has(b[1]) && !busy() && us[2] == a); }
  { std::string t = "joint;long\n"; for (int i = 0; i < 130; i++) t += std::to_string(i * 10) + ",-,-,1,-,-,-,-,-,-,-\n"; moveIt(t); CHECK(has("more than 120")); moveIt("joint;big\n" + std::string(20000, '1')); CHECK(has("too long")); }
  use.on[8] = 0; on[8] = false; moveIt(wave); CHECK(has("left elbow is disabled")); use.on[8] = 1; cmd("on", 8, 1); lim.set[6] = 0; moveIt(wave); CHECK(has("both limits of the left shoulder")); lim.set[6] = 3; cal.done[4] = 1; moveIt(wave); CHECK(has("direction of the left ankle")); cal.done[4] = 3;
  lim.set[2] = 0; lim.lo[2] = 500; lim.hi[2] = 2500; moveIt("joint;x\n0,-,-,95,-,-,-,-,-,-,-\n"); CHECK(has("outside +0 to +88")); lim.set[2] = 3; lim.lo[2] = 900; lim.hi[2] = 2100;
  // stop, page lost, all off, one off, supply lost
  std::string slow = "joint;slow\n0,-,-,0,-,-,-,-,-,-,-\n9000,-,-,40,-,-,-,-,-,-,-\n";
  moveIt(slow, "v=50"); run(3); leg("stop"); run(1); CHECK(!busy() && nOn() == 10 && has("Stopped")); a = us[2]; run(1); CHECK(us[2] == a);
  moveIt(slow, "v=50"); run(3); page = false; run(2.6); CHECK(!busy() && has("lost")); a = us[2]; run(1); CHECK(us[2] == a); page = true;
  moveIt(slow, "v=50"); run(2); cmd("offone", 2); CHECK(!busy() && !on[2]); cmd("on", 2, 1); moveIt(slow, "v=50"); run(2); cmd("off"); CHECK(!busy() && !anyPulse());
  cmd("stand", -1, 3, 9); cmd("wiper", 2, 0, 6); CHECK(cal.done[2] == 7); moveIt(slow, "v=100"); run(1); S.servoDead[1] = true; runPose(30); CHECK(has("left knee is") && nOn() == 10); S.servoDead[1] = false; run(1);
  // a built-in foot move sent as text gives the same path as the built-in one
  { for (int j = 0; j < 6; j++) { lim.set[j] = 0; lim.lo[j] = 500; lim.hi[j] = 2500; }
    const SimMove& m = SIM_MOVES[1]; std::string t = "foot;my walk;1;-45;-24;50.4;0\n"; char b[100];
    for (int i = 0; i < m.n; i++) { const SimKey& k = m.keys[i]; snprintf(b, 100, "%d,%.1f,%.1f,%.4f,%.1f,%.1f,%.4f\n", k.t_ms, k.foot[0][0] / 10., k.foot[0][1] / 10., k.foot[0][2] * .001 / LEG_DEG, k.foot[1][0] / 10., k.foot[1][1] / 10., k.foot[1][2] * .001 / LEG_DEG); t += b; }
    std::vector<float> A, B; leg("stand", 2); runLeg(20); leg("walk", 2); while (busy()) { run(.02); A.push_back(us[0]); A.push_back(us[3]); }
    leg("stand", 2); runLeg(20); moveIt(t, "v=10&n=1&leg=2&hip=17"); CHECK(!strcmp(moveName(legRun.m), "my walk")); while (busy()) { run(.02); B.push_back(us[0]); B.push_back(us[3]); }
    float w = 0; size_t n = min(A.size(), B.size()); for (size_t i = 0; i < n; i++) w = max(w, fabsf(A[i] - B[i])); printf("      %zu %zu samples, largest difference %.2f us (one 20 ms step is up to 9.5)\n", A.size(), B.size(), w); CHECK(w < 11 && has("my walk finished")); }
  // a foot move that ends elsewhere glides back between cycles
  leg("stand", 2); runLeg(20); maxJump = 0; leg("ready", 2, 0, 0, 2, 10); runLeg(90); CHECK(has("2 cycles") && maxJump < 12);
  // changed geometry
  cmd("off"); CHECK(set("LEG_L1_MM=100\nLEG_L2_MM=90")); { FootMm f = legFk({0, 90 * LEG_DEG, 0}); CHECK(fabs(f.x + 90) < .1 && fabs(f.h - 90) < .1); }
}
int main() { settingsTests(); moveTests(); printf("%s, %d failed\n", bad ? "FAILED" : "ALL PASSED", bad); return bad != 0; }
