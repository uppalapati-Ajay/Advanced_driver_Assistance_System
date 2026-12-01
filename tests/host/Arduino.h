#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define HEX 16
#define WL_CONNECTED 3
void pinMode(int, int); void digitalWrite(int, int); int digitalRead(int);
unsigned long millis(); unsigned long micros(); void delay(unsigned long); uint32_t esp_random();
struct String { String(){} String(const char*){} String(uint32_t, int){} String(double, int){}
  const char* c_str() const { return ""; } String operator+(const String&) const { return *this; } };
inline String operator+(const char*, const String& s) { return s; }
struct SerialClass { void begin(int); void print(const char*); void println(const char*); void println(const String&);
  void printf(const char*, ...) __attribute__((format(printf, 2, 3))); };
extern SerialClass Serial;
