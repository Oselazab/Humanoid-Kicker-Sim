#include "Arduino.h"
#include "Wire.h"
#include "../humanoid_board_test/humanoid_board_test.ino"
Sim S;Ser Serial;TW Wire;WF WiFi;
void type(const char*s){for(;*s;s++)Serial.in.push_back(*s);Serial.in.push_back('\n');}
void run(double sec){double e=S.t+sec;while(S.t<e){loop();S.adv(2e-4);}}
int main(int c,char**v){std::string k=v[1];printf("\n##### %s\n",v[1]);
 bool srv=k.rfind("servo",0)==0; if(srv||k=="full"){S.vbat=11.8;S.vrail=5.8;for(int i=0;i<12;i++)S.plugged[i]=true;for(int i=0;i<12;i++)S.us[i]=1300+i*40;S.adv(.2);}
 if(k=="nopca")S.pcaPresent=false; if(k=="noi2c")S.pcaPresent=S.adxPresent=S.pullups=false; if(k=="oepd")S.oePulldown=true; if(k=="short")S.sclsda=true;
 if(k.size()==4&&k[0]=='s'&&k[1]=='e'){S.selStuck=k[2]-'0';S.selVal=k[3]-'0';}
 if(k=="muxb")S.muxDead[1]=true; if(k=="cap3")S.capShort[3]=true; if(k=="partial"){S.plugged[2]=S.plugged[7]=true;}
 if(k=="servoswap"){S.wiperMap[1]=2;S.wiperMap[2]=1;} if(k=="servodead")S.servoDead[1]=true;
 setup(); if(S.oeLowEvents>1)puts("!! OE low more than once in auto test"); if(S.multi)puts("!! MULTI"); 
 if(srv){ double u=S.us[1]; type("t1");run(5); printf("us1 %.0f -> %.0f\n",u,S.us[1]);
  if(k=="servo"){type("t");run(45);type("s0 1500");run(1);type("s0 1700");run(1);printf("us0 %.0f\n",S.us[0]);type("t12");type("s0 99");run(.1);type("v");run(1.1);
   S.vbat=8;run(.5);printf("on after sag: %d\n",outputsOn);S.vbat=11.8; type("v"); run(.1); type("t1");run(1.2);Serial.in.push_back('x');run(.2);printf("on after x: %d, OE %d\n",outputsOn,S.out[4]);} 
  if(S.multi)puts("!! MULTI");}
 if(k=="usb"){type("t0");type("s0 1500");run(.5);printf("us cmd ch0 %.0f\n",S.cmd(0));}
}
