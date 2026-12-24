#pragma once
#include "Arduino.h"
#define WIFI_OFF 0
#define WIFI_STA 1
#define WIFI_AP 2
#define WL_CONNECTED 3
struct IPAddress{std::string toString(){return "192.168.4.1";}};
struct WF{bool softAP(const char*,const char*){return true;}void softAPdisconnect(bool){}void mode(int){}void begin(const char*,const char*){}int st=0;int status(){return st;}void disconnect(bool=false){}void setSleep(bool){}IPAddress localIP(){return{};}IPAddress softAPIP(){return{};}};
extern WF WiFi;
