// Host test for humanoid_servo_zero. No argument: run the checks.
// "serve <port>": run the sketch in real time and serve its page, to try it in a browser.
#include "Arduino.h"
#include "Wire.h"
#include "../humanoid_servo_zero/humanoid_servo_zero.ino"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <unistd.h>
#include <chrono>
Sim S;Ser Serial;TW Wire;WF WiFi;OTA ArduinoOTA;EspChip ESP;int mtxHeld=0;std::map<std::string,httpd_uri_t> routes;std::map<std::string,std::string> Preferences::flash;
int bad=0; bool page=true; float maxJump=0;
#define CHECK(x) do{bool ok_=(x);if(!ok_)bad++;printf("%s  %s   [%s]\n",ok_?"ok  ":"FAIL",#x,msg);}while(0)
std::string http(const char*path,const char*q=""){httpd_req_t r;r.query=q;routes[path].handler(&r);return r.body;}
void run(double sec){double e=S.t+sec,nextPage=0;double prev[12];
 while(S.t<e){if(page&&S.t>nextPage){http("/state");nextPage=S.t+.25;}for(int c=0;c<12;c++)prev[c]=S.cmd(c);
  loop();for(int c=0;c<12;c++)if(prev[c]>0&&S.cmd(c)>0)maxJump=max(maxJump,(float)fabs(S.cmd(c)-prev[c]));}}
void cmd(const char*c,int j=-1,int v=0,double w=.3){char q[64];snprintf(q,64,"c=%s&j=%d&v=%d",c,j,v);http("/cmd",q);run(w);}
bool has(const char*s){return strstr(msg,s);}
bool anyPulse(){for(int c=0;c<12;c++)if(S.cmd(c)>0)return true;return false;}
void allUsed(){useLoad();for(int j=0;j<10;j++)use.on[j]=1;useSave();}   // the elbows start disabled
void board(){S=Sim();S.vbat=11.8;S.vrail=5.8*1200/1664;for(int i=0;i<12;i++){S.plugged[i]=true;S.us[i]=1300+i*40;}S.adv(.2);}

void tests(){
 board();setup();allUsed();run(3);
 finder.rx.push_back("KICKER-ZERO?");run(.1);CHECK(finder.tx.empty());WiFi.st=WL_CONNECTED;run(.1);CHECK(finder.tx.size()==1&&finder.tx[0]=="KICKER-ZERO");
 finder.rx.push_back("hello");run(.1);CHECK(finder.tx.size()==1);
 CHECK(!anyPulse()&&S.oeLowEvents==0);                       // nothing moves by itself
 cmd("nudge",3,50);CHECK(has("first"));CHECK(!anyPulse());
 double u0=S.us[7];cmd("on",3);CHECK(fabs(S.us[7]-u0)<20);CHECK(S.cmd(7)>0&&S.cmd(0)==0);   // no jump, one servo only
 cmd("mid",3,0,2);CHECK(fabs(S.us[7]-1500)<4);
 cmd("goto",3,1200,3);CHECK(fabs(S.us[7]-1833.3)<4&&has("120.0"));cmd("goto",3,1801);cmd("goto",3,-1);CHECK(fabs(us[3]-1833.3)<1&&has("0 to 180"));
 cmd("goto",3,900,3);CHECK(fabs(S.us[7]-1500)<4);cmd("goto",1,900);CHECK(has("first")&&!on[1]);
 cmd("nudge",3,50);CHECK(fabs(goal[3]-(1500-55.6))<1);       // right knee turns the other way
 cmd("nudge",3,-10);cmd("save",3);CHECK(cal.centre[3]==1456&&(cal.done[3]&1));
 cmd("wiper",3);CHECK(has("direction"));
 cmd("probe",3,0,2);CHECK(fabs(us[3]-(1456-191))<1.5);
 cmd("flip",3,0,2);CHECK(cal.dir[3]==1&&us[3]==1456);
 cmd("probe",3,0,2);CHECK(us[3]>1640);cmd("dirok",3,0,2);
 cmd("wiper",3,0,.2);cmd("save",3);CHECK(has("Wait"));run(4);
 int want0=1200+(int)((1456-1500)*0.96),wantH=want0+306;
 printf("      wiper %d %d, expected %d %d\n",cal.mv0[3],cal.mvHalf[3],want0,wantH);
 CHECK((cal.done[3]&4)&&abs(cal.mv0[3]-want0)<25&&abs(cal.mvHalf[3]-wantH)<35);CHECK(us[3]==1456);
 cmd("test",3,0,5);CHECK(has("work"));
 S.wiperMap[7]=8;S.wiperMap[8]=7;run(.5);cmd("test",3,0,5);CHECK(has("J_SRV8 moved instead of J_SRV7"));S.wiperMap[7]=7;S.wiperMap[8]=8;
 S.servoDead[7]=true;cmd("test",3,0,5);CHECK(has("no wiper moved"));S.servoDead[7]=false;
 cmd("offone",3);CHECK(!anyPulse()&&S.out[4]==HIGH);
 S.plugged[0]=false;run(.5);cmd("on",0);CHECK(has("Confirm"));CHECK(!anyPulse());cmd("on",0,1);CHECK(on[0]);cmd("off");CHECK(!anyPulse());S.plugged[0]=true;run(.5);

 for(int j=0;j<10;j++){if(j==3)continue;cmd("on",j,0,.1);cmd("mid",j,0,2);cmd("nudge",j,j*5,.6);cmd("save",j,0,.1);cmd("dirok",j,0,.1);cmd("wiper",j,0,5);cmd("offone",j,0,.1);}
 bool all=true;for(int j=0;j<10;j++)all&=cal.done[j]==7;CHECK(all);
 CHECK(http("/config").find("NOT SET")==std::string::npos);
 for(int c=0;c<12;c++)S.us[c]=1200+c*50;
 run(.3);cmd("stand",-1,0,9);bool at=true;for(int j=0;j<10;j++)at&=fabs(S.us[use.ch[j]]-cal.centre[j])<4;CHECK(at);
 CHECK(maxJump<17);                                          // one step of the ramp is at most 330 us/s x 50 ms

 cmd("mid",1);cmd("zero",1);goal[1]=2500;run(.1);page=false;run(2.5);float h=us[1];run(1);CHECK(us[1]==h&&has("lost"));
 run(30);CHECK(!anyPulse()&&S.out[4]==HIGH&&has("30 s"));page=true;run(.5);
 cmd("on",1);S.pcaPresent=false;run(1.5);CHECK(nOn()==0&&S.out[4]==HIGH);S.pcaPresent=true;run(1.5);CHECK(pcaOk&&!anyPulse());
 cmd("on",1);memset(S.pca,0,256);S.pca[0]=0x11;run(1.5);CHECK(nOn()==0);run(1.2);CHECK(pcaOk);
 cmd("on",1);S.vbat=8.5;run(2);CHECK(nOn()==0&&S.out[4]==HIGH);S.vbat=9.5;run(2);cmd("on",1);CHECK(nOn()==0&&has("Charge"));S.vbat=11.8;run(2);

 Cal keep=cal;std::string cfg=http("/config");memset(&cal,0,sizeof cal);setup();CHECK(!memcmp(&keep,&cal,sizeof cal)&&http("/config")==cfg);   // survives a restart
 cmd("on",1);CHECK(on[1]&&ArduinoOTA.begun);ArduinoOTA.start();CHECK(!anyPulse()&&S.out[4]==HIGH);cmd("on",1);CHECK(!on[1]&&has("uploaded"));
 ArduinoOTA.error(3);cmd("on",1);CHECK(on[1]);cmd("off");
 cmd("nonsense",1);cmd("on",99);CHECK(has("Unknown joint"));http("/cmd");http("/cmd","c=nudge&j=1&v=999999999999");
 memset(msg,'x',sizeof(msg)-1);for(int j=0;j<10;j++){on[j]=true;us[j]=2499;goal[j]=500;}std::string js=http("/state");CHECK(js.size()<sizeof(httpBuf)-100&&js.back()=='}');allOff();
 puts(cfg.c_str());cmd("reset");CHECK(http("/config").find("NOT SET")!=std::string::npos);
 CHECK(http("/config").size()<sizeof(httpBuf)-100);
 printf("%s, %d failed\n",bad?"FAILED":"ALL PASSED",bad);
}

void serve(int port){
 board();setup();if(getenv("SIM_ALL"))allUsed();int s=socket(AF_INET,SOCK_STREAM,0),one=1;setsockopt(s,SOL_SOCKET,SO_REUSEADDR,&one,sizeof one);
 sockaddr_in a{};a.sin_family=AF_INET;a.sin_port=htons(port);a.sin_addr.s_addr=htonl(INADDR_ANY);if(bind(s,(sockaddr*)&a,sizeof a)||listen(s,16)){perror("bind");exit(1);}
int u=socket(AF_INET,SOCK_DGRAM,0);sockaddr_in f{};f.sin_family=AF_INET;f.sin_port=htons(FIND_PORT);if(bind(u,(sockaddr*)&f,sizeof f)){perror("udp");exit(1);}WiFi.st=WL_CONNECTED;
 auto t0=std::chrono::steady_clock::now();double base=S.t;
 for(;;){double real=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
  while(S.t-base<real)loop();
  char fb[64];sockaddr_in from;socklen_t fl=sizeof from;int fn=recvfrom(u,fb,63,MSG_DONTWAIT,(sockaddr*)&from,&fl);
  if(fn>0){finder.rx.push_back(std::string(fb,fn));size_t had=finder.tx.size();loop();if(finder.tx.size()>had)sendto(u,finder.tx.back().data(),finder.tx.back().size(),0,(sockaddr*)&from,fl);}
  pollfd p{s,POLLIN,0};if(poll(&p,1,2)<1)continue;int c=accept(s,0,0);timeval tv{0,200000};setsockopt(c,SOL_SOCKET,SO_RCVTIMEO,&tv,sizeof tv);
  static char b[40000];int n=read(c,b,sizeof b-1);if(n>0){b[n]=0;std::string in;if(char*h=strstr(b,"\r\n\r\n")){size_t want=0;for(const char*k:{"Content-Length: ","content-length: "})if(char*l=strstr(b,k))want=atoi(l+16);
   while(n<(int)(h+4-b+want)&&n<(int)sizeof b-1){int m=read(c,b+n,sizeof b-1-n);if(m<=0)break;n+=m;}in.assign(h+4,b+n-h-4);}char m[8],u[256];if(sscanf(b,"%7s %255s",m,u)==2){std::string path=u,q;size_t k=path.find('?');if(k!=path.npos){q=path.substr(k+1);path=path.substr(0,k);}
   std::string out;auto it=routes.find("POST "+path);if(it==routes.end()||strcmp(m,"POST"))it=routes.find(path);if(it==routes.end()||(it->second.method==HTTP_POST)!=!strcmp(m,"POST"))out="HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
   else{httpd_req_t r;r.query=q;r.in=in;r.content_len=in.size();it->second.handler(&r);out="HTTP/1.1 200 OK\r\nContent-Type: "+r.type+"\r\nContent-Length: "+std::to_string(r.body.size())+"\r\nConnection: close\r\n\r\n"+r.body;}
   if(write(c,out.data(),out.size())<0)perror("write");}}close(c);}
}
int main(int n,char**v){if(n>2&&!strcmp(v[1],"serve"))serve(atoi(v[2]));tests();return bad!=0;}
