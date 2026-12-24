#pragma once
#include "WiFi.h"
struct WiFiUDP{std::deque<std::string> rx;std::vector<std::string> tx;std::string cur;void begin(int){}int parsePacket(){if(rx.empty())return 0;cur=rx.front();rx.pop_front();return cur.size();}int read(char*b,int n){int k=min(n,(int)cur.size());memcpy(b,cur.data(),k);return k;}IPAddress remoteIP(){return{};}int remotePort(){return 9;}void beginPacket(IPAddress,int){}void print(const char*s){tx.push_back(s);}void endPacket(){}};
