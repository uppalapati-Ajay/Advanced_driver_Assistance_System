#pragma once
#include "Wire.h"
#include "Arduino.h"
#define SSD1306_WHITE 1
#define SSD1306_SWITCHCAPVCC 2
struct Adafruit_SSD1306 { Adafruit_SSD1306(int, int, TwoWire*, int); bool begin(int, int); void clearDisplay(); void display();
  void setTextColor(int); void setTextSize(int); void setCursor(int, int); void print(const char*); void println(const char*);
  void printf(const char*, ...) __attribute__((format(printf, 2, 3))); void drawRect(int,int,int,int,int); void fillRect(int,int,int,int,int); };
