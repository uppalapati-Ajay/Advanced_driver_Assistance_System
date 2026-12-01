#pragma once
#include "WiFi.h"
struct PubSubClient { PubSubClient(Client&); PubSubClient& setServer(const char*, uint16_t);
  PubSubClient& setCallback(void (*)(char*, byte*, unsigned int)); bool setBufferSize(uint16_t);
  bool connect(const char*); bool connected(); bool loop(); bool subscribe(const char*); bool publish(const char*, const char*); int state(); };
