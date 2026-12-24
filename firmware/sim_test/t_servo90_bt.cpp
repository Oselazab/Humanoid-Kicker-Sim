// Host test of humanoid_servo_90_bt on the board simulator: g++ -I. t_servo90_bt.cpp && ./a.out
#include "Arduino.h"
#include "Wire.h"
#include "BluetoothSerial.h"
#include "../humanoid_servo_90_bt/humanoid_servo_90_bt.ino"
Sim S; Ser Serial; TW Wire;
static int bad = 0;
static void check(bool ok, const char* what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); bad += !ok; }
static void run(double s) { double e = S.t + s; while (S.t < e) { loop(); S.adv(2e-4); } }
static void type(Ser& p, const char* s) { while (*s) p.in.push_back(*s++); run(1.0); }
static int count() { int n = 0; for (int c = 0; c < 12; c++) n += S.cmd(c) > 0; return n; }
int main() {
  static const int ch[10] = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10};
  static const char* const eol[4] = {"\n", "\r\n", "\r", ""};
  S.vbat = 11.8; S.vrail = 5.8 * 1200 / 1664;   // gives the 1200 mV at 90 seen on the robot
  for (int c = 0; c < 12; c++) S.us[c] = 1100;
  for (int c = 0; c < 12; c++) S.plugged[c] = c != 8;   // servo 8 is on CH8: no wiper wire
  setup(); run(0.5); SerialBT.client = true; run(0.5);
  check(count() == 0, "all off at start and on connect");
  for (int i = 0; i < 10; i++) {
    char s[8]; snprintf(s, sizeof s, "%d%s", i + 1, eol[i % 4]); type(SerialBT, s);
    check(count() == i + 1 && fabs(S.us[ch[i]] - 1500) < 3, "number over Bluetooth");
  }
  check(S.us[5] == 1100 && S.us[11] == 1100, "spare channels untouched");
  for (int i = 0; i < 10; i++) {
    float d; bool live = readAngle(i, &d);
    check(ch[i] == 8 ? !live : live && fabs(d - 90) < 2, "angle at 90, missing wiper seen");
  }
  type(SerialBT, "x"); check(count() == 0, "x = off");
  for (int i = 0; i < 10; i++) S.us[ch[i]] = 1500 + (i - 4) * 100;      // turned by hand, 9 deg apart
  run(0.5);
  for (int i = 0; i < 10; i++) {
    float d; bool live = readAngle(i, &d);
    if (ch[i] != 8) check(live && fabs(d - (90 + (i - 4) * 9)) < 2, "each angle comes from its own servo");
  }
  type(SerialBT, "t1\n"); check(testServo == 0 && count() == 1, "test runs"); run(5);
  check(testServo < 0 && fabs(S.us[0] - 1500) < 3 && abs(testMv[2] - testMv[1] - 214) < 15, "test ends at 90 with the right change");
  S.servoDead[1] = true; type(SerialBT, "t2\n"); run(5); check(abs(testMv[2] - testMv[1]) < 50, "dead servo seen");
  type(SerialBT, "t10\n"); run(1); type(SerialBT, "4\n"); check(testServo < 0 && fabs(S.us[10] - 1500) < 3 && servoOn[3], "number ends a test");
  type(SerialBT, "t3\n"); type(SerialBT, "x"); run(3); check(count() == 0 && testServo < 0, "x ends a test");
  type(SerialBT, "t0\n"); type(SerialBT, "t11\n"); type(SerialBT, "t\n"); check(count() == 0, "bad test number ignored");
  type(SerialBT, "a\n"); type(SerialBT, "v\n"); check(liveView, "live on");
  type(SerialBT, "v"); check(!liveView && count() == 0, "live off, nothing moved");
  type(SerialBT, "v\n"); type(SerialBT, "x"); check(!liveView, "x stops live");
  type(SerialBT, "2\n"); SerialBT.client = false; run(25); check(count() == 1, "short dropout keeps holding");
  SerialBT.client = true; run(10); check(count() == 1, "reconnect keeps holding");
  SerialBT.client = false; run(31); check(count() == 0, "link lost = off after 30 s");
  type(Serial, "4\n"); run(40); check(count() == 1, "USB servo not affected by Bluetooth");
  SerialBT.client = true; run(0.5); type(SerialBT, "0\n"); check(count() == 0, "Bluetooth 0 stops a USB servo");
  type(SerialBT, "3\n"); S.vbat = 8.5; run(0.5); check(count() == 0, "battery cutoff");
  type(SerialBT, "3\n"); check(count() == 0, "low battery refused");
  S.vbat = 11.8; type(SerialBT, "3\n"); S.pca[0] = 0x11; run(0.5); check(S.out[4] == 1, "PCA reset = off");
  printf("%d failed\n", bad); return bad;
}
