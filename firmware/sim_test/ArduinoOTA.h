#pragma once
#include "Arduino.h"
#include <functional>
typedef int ota_error_t;
struct OTA {
  std::function<void()> start; std::function<void(ota_error_t)> error; bool begun = false;
  void setHostname(const char*) {} void setPassword(const char*) {} void begin() { begun = true; } void handle() {}
  void onStart(std::function<void()> f) { start = f; } void onError(std::function<void(ota_error_t)> f) { error = f; }
};
extern OTA ArduinoOTA;
