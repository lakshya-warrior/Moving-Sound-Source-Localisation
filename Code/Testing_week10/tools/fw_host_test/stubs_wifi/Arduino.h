#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
class HardwareSerial {
public:
  void begin(unsigned long) {}
  void setRxBufferSize(size_t) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t *, size_t n) { return n; }
  size_t write(uint8_t) { return 1; }
  size_t println(const char *) { return 0; }
  size_t println() { return 0; }
  size_t print(const char *) { return 0; }
  size_t printf(const char *, ...) __attribute__((format(printf, 2, 3))) { return 0; }
  void flush() {}
};
extern HardwareSerial Serial;
void delay(uint32_t);
uint32_t millis();
void esp_restart();

struct EspClass { uint32_t getFreeHeap() { return 0; } };
static EspClass ESP;
#define ESP_OK 0
