#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>
#include <deque>
#include <algorithm>
using std::min; using std::max;
#define HIGH 1
#define LOW 0
#define INPUT 1
#define OUTPUT 3
#define INPUT_PULLUP 5
#define INPUT_PULLDOWN 9
#define OUTPUT_OPEN_DRAIN 0x13
#define ADC_11db 3
#define F(x) x
#define constrain(a,l,h) ((a)<(l)?(l):((a)>(h)?(h):(a)))
typedef int gpio_num_t; typedef int esp_reset_reason_t;
enum{ESP_RST_POWERON=1,ESP_RST_BROWNOUT,ESP_RST_PANIC,ESP_RST_INT_WDT,ESP_RST_TASK_WDT,ESP_RST_WDT};
inline int esp_reset_reason(){return 1;} inline uint32_t getCpuFrequencyMhz(){return 240;}
// ---- board model ----
struct Sim{
  double t=0; int mode[40]={0},out[40]={0}; bool pu[40]={0};
  double cap[12]={0}; bool plugged[12]={0},servoDead[12]={0}; double us[12],vbat=0,vrail=0; int wiperMap[12];
  uint8_t pca[256]={0},adx[256]={0}; bool pcaPresent=true,adxPresent=true,pullups=true,oePulldown=false,sclsda=false;
  int selStuck=-1; int selVal=0; bool muxDead[2]={0,0}; bool capShort[12]={0}; double maxStep=0; int oeLowEvents=0;
  bool multi=false; int rev=-1;   // channel with the reversed right hip servo
  Sim(){for(int i=0;i<12;i++){us[i]=1500;wiperMap[i]=i;} pca[0]=0x11; adx[0]=0xE5; pca[0xFE]=0x1E;}
  int sel(){int s=0;int p[3]={25,26,27};for(int i=0;i<3;i++){int v=out[p[i]];if(selStuck==i)v=selVal;s|=v<<i;}return s;}
  bool oe(){ if(mode[4]==OUTPUT)return out[4]; return !oePulldown;}
  double cmd(int c){uint8_t*b=pca+6+4*c; if(oe()||(pca[0]&0x10)||(b[3]&0x10))return 0; int on=b[0]|b[1]<<8,off=b[2]|(b[3]&15)<<8; return ((off-on)&4095)*122/25.0;}
  void adv(double d){ while(d>0){double h=min(d,0.0005);d-=h;t+=h;
    int n=0;
    for(int c=0;c<12;c++){double u=cmd(c); if(u>0)n++; if(u>0&&vrail>4&&!servoDead[c]){double m=700*2*h; us[c]+=constrain(u-us[c],-m,m);}
      double g=1/100e3,i=0; if(plugged[c]){double vw=c==rev?(us[c]<1500?1540+(1500-us[c])*.575:1540-(us[c]-1500)*.722)/820.0:vrail>0?(1664+(us[wiperMap[c]]-1500)*1.332)/820.0*vrail/5.8:0; g+=1/23e3;i+=vw/23e3;}
      int m=c/6; if(sel()==c%6&&!muxDead[m]&&pu[32+m]){g+=1/45e3;i+=3.3/45e3;}
      double vi=i/g; if(capShort[c])vi=0,g=1; cap[c]=vi+(cap[c]-vi)*exp(-h*g/100e-9);}
    if(n>1)multi=true;}}
  double adc(int p){double v; if(p==34)v=vbat*12/59; else if(p==4)v=oePulldown?1.65:3.3; else{int m=p-32,s=sel(); if(muxDead[m])v=pu[p]?3.3:0; else v=s<6?cap[m*6+s]:0.005;} return constrain(v*1000,142.0,3150.0);}
};
extern Sim S;
inline uint32_t micros(){return (uint32_t)(S.t*1e6);} inline uint32_t millis(){S.adv(5e-6);return (uint32_t)(S.t*1e3);}
inline void delay(int m){S.adv(m/1e3);} inline void delayMicroseconds(int u){S.adv(u/1e6);} inline void yield(){S.adv(1e-4);}
inline void pinMode(int p,int m){S.mode[p]=m;}
inline void digitalWrite(int p,int v){if(p==4&&!v&&S.out[4])S.oeLowEvents++;S.out[p]=v;}
inline int digitalRead(int p){ if(p==21||p==22){ int o=43-p; if(S.mode[p]==OUTPUT_OPEN_DRAIN&&!S.out[p])return 0; if(S.sclsda&&S.mode[o]==OUTPUT_OPEN_DRAIN&&!S.out[o])return 0; if(S.mode[p]==INPUT_PULLDOWN)return S.pullups; return 1;} return S.out[p];}
inline int analogReadMilliVolts(int p){S.adv(50e-6);return (int)S.adc(p);}
inline void analogReadResolution(int){} inline void analogSetPinAttenuation(int,int){}
inline void gpio_pullup_en(int p){S.pu[p]=true;} inline void gpio_pullup_dis(int p){S.pu[p]=false;}
struct Ser{std::deque<char> in; void begin(int){} int available(){return in.size();} int read(){int c=in.front();in.pop_front();return c;}
 void printf(const char*f,...) __attribute__((format(printf,2,3))){va_list a;va_start(a,f);vprintf(f,a);va_end(a);} void print(const char*s){fputs(s,stdout);} void println(const char*s=""){puts(s);} };
extern Ser Serial;
struct EspChip{int restarts=0;void restart(){restarts++;}};extern EspChip ESP;
#include <cctype>
