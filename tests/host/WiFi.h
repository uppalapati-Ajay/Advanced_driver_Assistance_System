#pragma once
#include "Arduino.h"
struct Client {};
struct WiFiClient : Client {};
struct WiFiClass { void begin(const char*, const char*, int); int status(); };
extern WiFiClass WiFi;
