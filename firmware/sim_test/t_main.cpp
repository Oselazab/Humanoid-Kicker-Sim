#include "Arduino.h"
#include "Wire.h"
#include "../humanoid_kicker_esp32/humanoid_kicker_esp32.ino"
Sim S;Ser Serial;TW Wire;WF WiFi;
void run(double sec){double e=S.t+sec;while(S.t<e){loop();S.adv(1e-4);}}
size_t seen=0; void show(){for(;seen<udp.tx.size();seen++)if(udp.tx[seen][0]!='T')printf("   < %s\n",udp.tx[seen].c_str());}
void cmd(const char*s,double w){printf("> %s\n",s);udp.rx.push_back(s);run(w);show();}
int main(){S.vbat=11.8;S.vrail=5.8;for(int i=0;i<12;i++)S.plugged[i]=true;S.adv(.2);setup();run(.5);
 cmd("1 RAW 1",.2);cmd("2 FOO 1",.2);cmd("2 FOO 1",.1);cmd("3 READY 0",2.0);cmd("3 READY 0",.1);
 printf("hipL us %.0f (target %d)\n",S.us[0],1500-(int)(.629*636.6));
 cmd("4 KICK 0",1);cmd("5 WALK 2",.2);cmd("5 WALK 2",.1);cmd("6 RAW 0",5);cmd("7 STEP 0",.5);
 puts("-- pca lost");S.pcaPresent=false;run(1.2);show();printf("limp %d OE %d\n",limp,S.out[4]);S.pcaPresent=true;run(1.5);cmd("8 READY 0",2);
 puts("-- pca power glitch");memset(S.pca,0,256);S.pca[0]=0x11;run(1.5);show();printf("limp %d OE %d\n",limp,S.out[4]);cmd("9 READY 0",2);
 puts("-- low battery");S.vbat=9.5;run(5);cmd("10 READY 0",.2);S.vbat=8.5;run(6);show();printf("limp %d\n",limp);S.vbat=11.8;run(6);
 puts("-- wiper unplugged");S.plugged[7]=false;run(.5);cmd("11 READY 0",.2);}
