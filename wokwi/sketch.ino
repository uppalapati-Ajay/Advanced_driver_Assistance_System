/*
 * ADAS ECU  -  Forward Collision Warning + Automatic Emergency Braking
 * ESP32 firmware for Wokwi.  The "car" lives in the browser (web/dashboard.html);
 * this board is the ECU:   radar frame  --MQTT-->  ESP32  --MQTT-->  brake command
 *
 *   topic  adas/<SIM_ID>/sensor   sim -> ECU   {"n":12,"rst":0,"dt":0.05,"en":1,"ok":1,"tgt":1,"d":23.41,"vr":8.20,"ve":13.90}
 *   topic  adas/<SIM_ID>/cmd      ECU -> sim   {"n":12,"m":4,"b":8.0,"ttc":1.8,"d":23.3,"vr":8.1,"f":1,"en":1}
 *
 * Board : ESP32 DevKit (Wokwi)        Author : Ajay Chowdary Uppalapati
 * Pins  : D26 green LED (ready)   D27 amber LED (warning)   D14 red LED (braking)
 *         D13 buzzer              D4  push-button (AEB on/off)
 *         D21/D22 I2C OLED SSD1306 128x64
 */
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "adas_logic.h"

/* ---- change this to the same ID you type into the web simulator ---- */
#define SIM_ID "ajay4821"

static const char *WIFI_SSID = "Wokwi-GUEST";
static const char *WIFI_PASS = "";
static const char *MQTT_HOST = "broker.hivemq.com";
static const uint16_t MQTT_PORT = 1883;
static const char TOPIC_SENSOR[] = "adas/" SIM_ID "/sensor";
static const char TOPIC_CMD[]    = "adas/" SIM_ID "/cmd";

static const int PIN_GREEN = 26, PIN_AMBER = 27, PIN_RED = 14;
static const int PIN_BUZZER = 13, PIN_BTN = 4;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
WiFiClient net;
PubSubClient mqtt(net);

AdasParams P;
AdasState  ecu;
AdasOutput out;
bool   aebLocal = true;          /* toggled by the push-button           */
long   lastN = -1;
double lastVe = 0;
uint32_t frames = 0, lastFrameMs = 0, lastMqttTry = 0, lastOled = 0;
int    lastMode = -1;
char   lastCmd[160] = "";

/* ---------- tiny JSON number reader: finds  "key":123.4  ------------- */
static bool jnum(const char *js, const char *key, double *val) {
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\":", key);
  const char *p = strstr(js, pat);
  if (!p) return false;
  *val = atof(p + strlen(pat));
  return true;
}

static void publishCmd(long n) {
  snprintf(lastCmd, sizeof lastCmd,
           "{\"n\":%ld,\"m\":%d,\"b\":%.1f,\"ttc\":%.2f,\"d\":%.2f,\"vr\":%.2f,\"f\":%d,\"en\":%d}",
           n, out.mode, (double)out.brake, (double)out.ttc, (double)out.d, (double)out.vr,
           out.fcw ? 1 : 0, aebLocal ? 1 : 0);
  mqtt.publish(TOPIC_CMD, lastCmd);
}

/* ---------- one radar frame in -> one decision out -------------------- */
static void onFrame(const char *js) {
  double n, rst = 0, dt, en = 1, ok, tgt, d, vr, ve;
  if (!jnum(js, "n", &n) || !jnum(js, "dt", &dt) || !jnum(js, "ok", &ok) ||
      !jnum(js, "tgt", &tgt) || !jnum(js, "d", &d) || !jnum(js, "vr", &vr) ||
      !jnum(js, "ve", &ve)) return;                       /* malformed frame */
  jnum(js, "rst", &rst);
  jnum(js, "en", &en);

  if (rst > 0.5) { adasReset(&ecu); lastN = -1; }         /* new run in the sim */
  lastFrameMs = millis();
  if ((long)n == lastN) { mqtt.publish(TOPIC_CMD, lastCmd); return; }   /* resend: do not step twice */
  lastN = (long)n;

  AdasInput in;
  in.enabled = (en > 0.5) && aebLocal;
  in.ok = ok > 0.5;  in.tgt = tgt > 0.5;
  in.d = d;  in.vr = vr;  in.ve = ve;  in.dt = dt;
  lastVe = ve;

  out = adasStep(&ecu, &in, &P);
  publishCmd(lastN);
  frames++;

  if (out.mode != lastMode) {
    static const char *names[] = {"OFF", "READY", "WARNING", "BRAKE 50%", "FULL BRAKE", "HOLD", "RADAR FAULT"};
    Serial.printf("[%lu ms] frame %ld  mode %s  gap %.1f m  ttc %.2f s  brake %.1f\n",
                  (unsigned long)millis(), lastN, names[out.mode], (double)out.d, (double)out.ttc, (double)out.brake);
    lastMode = out.mode;
  }
}

static void mqttCallback(char *topic, byte *payload, unsigned int len) {
  (void)topic;
  char buf[200];
  if (len >= sizeof buf) len = sizeof buf - 1;
  memcpy(buf, payload, len);
  buf[len] = 0;
  onFrame(buf);
}

/* ------------------------------ outputs ------------------------------- */
static bool linkAlive() { return frames > 0 && (millis() - lastFrameMs) < 2000; }

static void updateLeds() {
  uint32_t t = millis();
  bool g = false, a = false, r = false;
  if (!linkAlive())                       g = (t % 1000) < 120;             /* waiting for the sim */
  else switch (out.mode) {
    case ADAS_OFF:        break;
    case ADAS_READY:      g = true; break;
    case ADAS_WARN:       a = true; break;
    case ADAS_BRAKE_PART: r = (t % 200) < 120; a = true; break;
    case ADAS_BRAKE_FULL: r = true; break;
    case ADAS_HOLD:       g = true; r = true; break;
    case ADAS_FAULT:      a = (t % 300) < 150; break;
  }
  digitalWrite(PIN_GREEN, g);
  digitalWrite(PIN_AMBER, a);
  digitalWrite(PIN_RED, r);
}

/* software square wave: portable, no ledc API differences between core versions */
static void updateBuzzer() {
  static uint32_t lastToggle = 0;
  static bool level = false;
  uint32_t t = millis();
  int freq = 0;
  if (linkAlive()) switch (out.mode) {
    case ADAS_WARN:       freq = (t % 500) < 120 ? 1000 : 0; break;
    case ADAS_BRAKE_PART: freq = (t % 200) < 100 ? 1500 : 0; break;
    case ADAS_BRAKE_FULL: freq = 2200; break;
    case ADAS_FAULT:      freq = (t % 2000) < 250 ? 400 : 0; break;
    default: break;
  }
  if (freq == 0) { if (level) { level = false; digitalWrite(PIN_BUZZER, LOW); } return; }
  uint32_t us = micros(), half = 500000UL / freq;
  if (us - lastToggle >= half) { lastToggle = us; level = !level; digitalWrite(PIN_BUZZER, level); }
}

static void updateOled() {
  static const char *names[] = {"AEB OFF", "READY", "WARNING!", "BRAKING", "FULL BRAKE!", "HOLD", "RADAR FAULT"};
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("ADAS ECU  ");
  oled.print(mqtt.connected() ? "MQTT ok" : "MQTT --");
  if (!linkAlive()) {
    oled.setTextSize(1);
    oled.setCursor(0, 20); oled.print("Waiting for simulator");
    oled.setCursor(0, 34); oled.print("topic adas/" SIM_ID);
    oled.setCursor(0, 48); oled.print("press Start in web UI");
  } else {
    oled.setTextSize(2);
    oled.setCursor(0, 12);
    oled.print(names[out.mode]);
    oled.setTextSize(1);
    oled.setCursor(0, 32);
    if (out.mode == ADAS_OFF || out.mode == ADAS_FAULT) oled.print("no braking available");
    else if (out.d > 0) oled.printf("gap %.1fm  ttc %s", (double)out.d, out.ttc > 0 ? String(out.ttc, 1).c_str() : "--");
    else oled.print("no target in lane");
    oled.setCursor(0, 42);
    oled.printf("speed %.0f km/h", lastVe * 3.6);
    oled.drawRect(0, 54, 128, 10, SSD1306_WHITE);                        /* brake request bar */
    int w = (int)(124.0 * out.brake / P.a_full);
    if (w > 0) oled.fillRect(2, 56, w, 6, SSD1306_WHITE);
  }
  oled.display();
}

static void handleButton() {
  static bool prev = true;
  static uint32_t tChange = 0;
  bool now = digitalRead(PIN_BTN);
  if (now != prev && millis() - tChange > 40) {
    tChange = millis();
    prev = now;
    if (!now) { aebLocal = !aebLocal; Serial.printf("AEB %s (button)\n", aebLocal ? "ENABLED" : "DISABLED"); }
  }
}

static void mqttService() {
  if (mqtt.connected()) { mqtt.loop(); return; }
  if (millis() - lastMqttTry < 2000) return;
  lastMqttTry = millis();
  String id = "adas-ecu-" + String((uint32_t)esp_random(), HEX);
  if (mqtt.connect(id.c_str())) {
    mqtt.subscribe(TOPIC_SENSOR);
    Serial.println("MQTT connected, listening on " + String(TOPIC_SENSOR));
  } else {
    Serial.printf("MQTT connect failed, rc=%d\n", mqtt.state());
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_GREEN, OUTPUT); pinMode(PIN_AMBER, OUTPUT); pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_BTN, INPUT_PULLUP);

  Wire.begin(21, 22);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled.clearDisplay(); oled.setTextColor(SSD1306_WHITE); oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.println("ADAS ECU v1");
  oled.println("Connecting WiFi...");
  oled.display();

  P = adasDefaultParams();
  adasReset(&ecu);
  out = ecu.last;

  WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
  while (WiFi.status() != WL_CONNECTED) { delay(200); Serial.print("."); }
  Serial.println("\nWiFi connected");

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(512);
}

void loop() {
  mqttService();
  handleButton();
  updateLeds();
  updateBuzzer();
  if (millis() - lastOled > 150) { lastOled = millis(); updateOled(); }
}
