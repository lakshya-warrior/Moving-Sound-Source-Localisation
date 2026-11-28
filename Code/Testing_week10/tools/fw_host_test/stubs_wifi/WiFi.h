#pragma once
#include "Arduino.h"
#include <string>
#define WL_CONNECTED 3
#define WIFI_STA 1
struct IPAddress { uint32_t a = 0; bool operator==(const IPAddress &o) const { return a == o.a; } std::string toString() const { return "0.0.0.0"; } };
struct WiFiClass { void mode(int) {} void setSleep(bool) {} void begin(const char *, const char *) {} int status() { return WL_CONNECTED; }
  IPAddress localIP() { return {}; } int RSSI() { return -50; } void reconnect() {} };
static WiFiClass WiFi;
