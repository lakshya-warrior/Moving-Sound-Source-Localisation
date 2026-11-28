#pragma once
#include "WiFi.h"
struct WiFiUDP { void begin(uint16_t) {} int parsePacket() { return 0; } int read(uint8_t *, size_t) { return 0; }
  IPAddress remoteIP() { return {}; } uint16_t remotePort() { return 0; } int beginPacket(IPAddress, uint16_t) { return 1; }
  size_t write(const uint8_t *, size_t n) { return n; } int endPacket() { return 1; } };
