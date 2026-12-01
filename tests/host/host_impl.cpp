#include "Arduino.h"
#include "WiFi.h"
#include "PubSubClient.h"
#include "Wire.h"
#include "Adafruit_SSD1306.h"
#include <stdarg.h>
#include <string>
#include <iostream>
static void (*g_cb)(char*, byte*, unsigned int) = nullptr;
SerialClass Serial; WiFiClass WiFi; TwoWire Wire;
static unsigned long g_ms = 0;
void pinMode(int, int) {} void digitalWrite(int, int) {} int digitalRead(int) { return 1; }
unsigned long millis() { return g_ms; } unsigned long micros() { return g_ms * 1000UL; }
void delay(unsigned long) {} uint32_t esp_random() { return 1; }
void SerialClass::begin(int) {} void SerialClass::print(const char*) {} void SerialClass::println(const char*) {} void SerialClass::println(const String&) {}
void SerialClass::printf(const char* f, ...) { va_list a; va_start(a, f); vfprintf(stderr, f, a); va_end(a); }
void WiFiClass::begin(const char*, const char*, int) {} int WiFiClass::status() { return WL_CONNECTED; }
void TwoWire::begin(int, int) {}
Adafruit_SSD1306::Adafruit_SSD1306(int, int, TwoWire*, int) {} bool Adafruit_SSD1306::begin(int, int) { return true; }
void Adafruit_SSD1306::clearDisplay() {} void Adafruit_SSD1306::display() {} void Adafruit_SSD1306::setTextColor(int) {}
void Adafruit_SSD1306::setTextSize(int) {} void Adafruit_SSD1306::setCursor(int, int) {} void Adafruit_SSD1306::print(const char*) {}
void Adafruit_SSD1306::println(const char*) {} void Adafruit_SSD1306::printf(const char*, ...) {}
void Adafruit_SSD1306::drawRect(int,int,int,int,int) {} void Adafruit_SSD1306::fillRect(int,int,int,int,int) {}
PubSubClient::PubSubClient(Client&) {} PubSubClient& PubSubClient::setServer(const char*, uint16_t) { return *this; }
PubSubClient& PubSubClient::setCallback(void (*f)(char*, byte*, unsigned int)) { g_cb = f; return *this; }
bool PubSubClient::setBufferSize(uint16_t) { return true; } bool PubSubClient::connect(const char*) { return true; }
bool PubSubClient::connected() { return true; } bool PubSubClient::subscribe(const char*) { return true; } int PubSubClient::state() { return 0; }
bool PubSubClient::publish(const char* t, const char* m) { std::cout << t << " " << m << std::endl; return true; }
bool PubSubClient::loop() {                       // one inbound line = one MQTT message
  std::string line;
  if (!std::getline(std::cin, line)) exit(0);
  g_ms += 50;
  if (g_cb) g_cb((char*)"adas/x/sensor", (byte*)line.c_str(), (unsigned int)line.size());
  return true;
}
extern void setup(); extern void loop();
int main() { setup(); for (;;) loop(); }
