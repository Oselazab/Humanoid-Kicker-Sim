#pragma once
#include "Arduino.h"
#include <map>
struct Preferences{static std::map<std::string,std::string> flash;
 bool begin(const char*,bool){return true;}
 size_t putBytes(const char*k,const void*d,size_t n){flash[k]=std::string((const char*)d,n);return n;}
 size_t getBytesLength(const char*k){return flash.count(k)?flash[k].size():0;}
 size_t getBytes(const char*k,void*d,size_t n){size_t z=min(n,getBytesLength(k));memcpy(d,flash[k].data(),z);return z;}};
