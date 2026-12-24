#pragma once
#include "Arduino.h"
struct TW{int a=0;std::vector<uint8_t> b;uint8_t reg=0;std::deque<uint8_t> q;
 void begin(int,int,int){} void end(){} void setTimeOut(int){}
 void beginTransmission(int x){a=x;b.clear();} void write(uint8_t v){b.push_back(v);} void write(const uint8_t*d,size_t n){b.insert(b.end(),d,d+n);}
 bool here(int x){return (x==0x40&&S.pcaPresent)||(x==0x70&&S.pcaPresent)||(x==0x53&&S.adxPresent);}
 int endTransmission(bool=true){S.adv(3e-5*(b.size()+1)); if(!here(a))return 2; uint8_t*m=a==0x53?S.adx:S.pca; if(b.size()){reg=b[0];
   for(size_t i=1;i<b.size();i++){uint8_t r=reg+i-1; if(a==0x40&&r==0xFD){for(int c=0;c<16;c++)S.pca[9+4*c]=b[i];} else if(a==0x40&&r==0xFE){if(S.pca[0]&0x10)m[r]=b[i];} else m[r]=(a==0x40&&r==0)?b[i]&0x7F:b[i];}}return 0;}
 int requestFrom(int x,int n){S.adv(3e-5*n);if(!here(x))return 0; if(x==0x53){int16_t z=256;S.adx[0x36]=z&255;S.adx[0x37]=z>>8;} for(int i=0;i<n;i++)q.push_back((x==0x53?S.adx:S.pca)[(uint8_t)(reg+i)]);return n;}
 int read(){int v=q.front();q.pop_front();return v;} };
extern TW Wire;
