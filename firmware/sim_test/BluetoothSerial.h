#pragma once
#include "Arduino.h"
#define CONFIG_BT_SPP_ENABLED 1
typedef Ser Stream;
struct BluetoothSerial : Ser { bool client = false; bool begin(const char*) { return true; } bool hasClient() { return client; } };
