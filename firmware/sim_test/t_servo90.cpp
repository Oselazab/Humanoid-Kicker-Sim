// Host test of humanoid_servo_90 on the board simulator: g++ -I. t_servo90.cpp && ./a.out
#include "Arduino.h"
#include "Wire.h"
#include "../humanoid_servo_90/humanoid_servo_90.ino"
Sim S; Ser Serial; TW Wire;
static int bad = 0;
static void check(bool ok, const char* what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); bad += !ok; }
static void run(double s) { double e = S.t + s; while (S.t < e) { loop(); S.adv(2e-4); } }
static void type(const char* s) { while (*s) Serial.in.push_back(*s++); run(1.0); }
static int count() { int n = 0; for (int c = 0; c < 12; c++) n += S.cmd(c) > 0; return n; }
int main() {
  static const int ch[10] = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10};
  static const char* const eol[4] = {"\n", "\r\n", "\r", ""};
  S.vbat = 11.8; S.vrail = 5.8;
  for (int c = 0; c < 12; c++) S.us[c] = 1100;
  setup(); run(0.5);
  check(count() == 0, "all off at start");
  for (int i = 0; i < 10; i++) {
    char s[8]; snprintf(s, sizeof s, "%d%s", i + 1, eol[i % 4]); type(s);
    check(count() == i + 1 && fabs(S.cmd(ch[i]) - 1500) < 3 && fabs(S.us[ch[i]] - 1500) < 3, s);
  }
  check(S.us[5] == 1100 && S.us[11] == 1100, "spare channels untouched");
  type("0\n"); check(count() == 0, "0 = off");
  type("10"); check(count() == 1 && S.cmd(10) > 0, "10 without line ending");
  type("11\n"); type("-1\n"); type("abc\n"); type("2 3\n"); check(count() == 1, "bad input ignored");
  type("x"); check(count() == 0, "x = off");
  type("3\n"); S.vbat = 8.5; run(0.5); check(count() == 0, "cutoff");
  type("3\n"); check(count() == 0, "low battery refused");
  S.vbat = 11.8; type("3\n"); type("4\n"); S.pca[0] = 0x11; run(0.5); check(S.out[4] == 1, "PCA reset = off");
  type("4\n"); check(count() == 1 && S.cmd(3) > 0, "recovers, only the new servo on");
  S.pcaPresent = false; run(0.5); type("1\n"); check(S.out[4] == 1, "no PCA9685 = off");
  printf("%d failed\n", bad); return bad;
}
