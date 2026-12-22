/*
  Portable LoRa-Based Agriculture Monitoring and Zone-Controlled Irrigation System
  GATEWAY + CONTROLLER firmware (ESP32 + Ra-02/SX1278 + 4-channel relay)

  NOTE: written from the design specification in the project report (pin tables,
  control rule, Blynk pins, packet format). It has been syntax-checked against stub
  headers only; test it on the hardware and adjust before relying on it.

  Libraries: "LoRa" (Sandeep Mistry), Blynk, ArduinoJson (v6 or v7).
  Copy secrets.h.example to secrets.h and fill it in.
*/
#include "secrets.h"
#define BLYNK_PRINT Serial
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <BlynkSimpleEsp32.h>
#include <ArduinoJson.h>

// ---------- how many zones are wired (1 built and tested, design allows 3) ----------
#define NUM_ZONES 1

// ---------- pins (docs/pin_tables.md) ----------
#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_NSS    5
#define LORA_RST   14
#define LORA_DIO0  27
#define PIN_PUMP   16             // relay IN1
const uint8_t PIN_VALVE[3] = {17, 21, 22};   // relay IN2..IN4
#define LED_GREEN  32
#define LED_YELLOW 33
#define LED_RED    13
#define RELAY_ON   LOW            // opto-isolated relay boards are normally active LOW
#define RELAY_OFF  HIGH

// ---------- LoRa (must match the field nodes) ----------
#define LORA_FREQ 433E6
#define LORA_SYNCWORD 0xA5
#define PKT_START 0xA5
#define ACK_START 0x5A
#define TYPE_DATA 0x01
#define TYPE_ACK  0x02

// ---------- calibration per zone: raw ADC in air/dry soil and in water ----------
// Replace with the values you measured (docs/control_logic.md)
int SOIL_DRY[3] = {2800, 2800, 2800};
int SOIL_WET[3] = {1200, 1200, 1200};

// ---------- control parameters (Table 3.10) ----------
const float STOP_LEVEL   = 44.0;
const float START_HOT    = 36.0;   // T >= 32 C and RH <= 50 %
const float START_NORMAL = 33.0;
const float START_COOL   = 29.0;   // T <= 26 C and RH >= 70 %
const uint32_t MAX_RUN_MS   = 10UL * 60UL * 1000UL;
const uint32_t MIN_REST_MS  = 30UL * 60UL * 1000UL;
const uint32_t EVAL_MS      = 60UL * 1000UL;
const uint32_t WEATHER_MS   = 10UL * 60UL * 1000UL;
const uint32_t VALVE_PUMP_DELAY_MS = 2000;
const uint16_t REPORT_NORMAL_S = 300, REPORT_IRRIG_S = 60;
const uint8_t  STALE_REPORTS = 3;

enum ZState { Z_IDLE, Z_OPENING, Z_RUNNING, Z_CLOSING };
struct Zone {
  bool     seen = false;
  uint32_t lastRx = 0;
  float    moisture = 0, temp = NAN, hum = NAN;
  uint16_t battMv = 0, raw = 0;
  int      rssi = 0;
  float    startLevel = START_NORMAL;
  ZState   state = Z_IDLE;
  uint32_t stateSince = 0, lastStop = 0;
  bool     everRun = false;
  bool     fault = false;
  bool     manualReq = false;
} zone[3];

bool autoMode = true;
uint32_t lastEval = 0, lastWeather = 0, lastBlynk = 0;

// ---------------------------------------------------------------- helpers
uint8_t checksum(const uint8_t *b, int n) { uint8_t s = 0; for (int i = 0; i < n; i++) s += b[i]; return s; }

float soilPercent(int z, uint16_t raw) {
  float p = (float)(SOIL_DRY[z] - raw) / (float)(SOIL_DRY[z] - SOIL_WET[z]) * 100.0f;
  return constrain(p, 0.0f, 100.0f);
}

float startLevelFor(float t, float h) {
  if (isnan(t) || isnan(h)) return START_NORMAL;        // invalid DHT22 -> normal class
  if (t >= 32.0 && h <= 50.0) return START_HOT;
  if (t <= 26.0 && h >= 70.0) return START_COOL;
  return START_NORMAL;
}

int runningZone() {
  for (int z = 0; z < NUM_ZONES; z++) if (zone[z].state != Z_IDLE) return z;
  return -1;
}

void setPump(bool on)        { digitalWrite(PIN_PUMP, on ? RELAY_ON : RELAY_OFF); }
void setValve(int z, bool on){ digitalWrite(PIN_VALVE[z], on ? RELAY_ON : RELAY_OFF); }

// ---------------------------------------------------------------- LoRa receive
void sendAck(uint8_t node, uint8_t seq, uint16_t intervalS) {
  uint8_t a[7] = {ACK_START, node, TYPE_ACK, seq, (uint8_t)(intervalS >> 8), (uint8_t)(intervalS & 0xFF), 0};
  a[6] = checksum(a, 6);
  LoRa.beginPacket(); LoRa.write(a, 7); LoRa.endPacket();
  LoRa.receive();
}

void handleLoRa() {
  int size = LoRa.parsePacket();
  if (size != 13) { while (LoRa.available()) LoRa.read(); return; }
  uint8_t p[13];
  for (int i = 0; i < 13; i++) p[i] = LoRa.read();
  if (p[0] != PKT_START || p[2] != TYPE_DATA || p[12] != checksum(p, 12)) return;   // reject corrupt packets
  int z = (int)p[1] - 1;
  if (z < 0 || z >= NUM_ZONES) return;

  Zone &Z = zone[z];
  Z.raw      = (p[4] << 8) | p[5];
  int16_t t  = (int16_t)((p[6] << 8) | p[7]);
  uint16_t h = (p[8] << 8) | p[9];
  Z.battMv   = (p[10] << 8) | p[11];
  Z.temp     = (t == 0x7FFF) ? NAN : t / 10.0f;
  Z.hum      = (h == 0x7FFF) ? NAN : h / 10.0f;
  Z.moisture = soilPercent(z, Z.raw);
  Z.startLevel = startLevelFor(Z.temp, Z.hum);
  Z.rssi     = LoRa.packetRssi();
  Z.lastRx   = millis();
  Z.seen     = true;
  Z.fault    = false;
  sendAck(p[1], p[3], Z.state == Z_IDLE ? REPORT_NORMAL_S : REPORT_IRRIG_S);
}

bool isStale(int z) {
  uint16_t iv = (zone[z].state == Z_IDLE) ? REPORT_NORMAL_S : REPORT_IRRIG_S;
  return !zone[z].seen || (millis() - zone[z].lastRx) > (uint32_t)STALE_REPORTS * iv * 1000UL;
}

// ---------------------------------------------------------------- irrigation state machine
void startZone(int z) {
  setValve(z, true);                        // valve first
  zone[z].state = Z_OPENING; zone[z].stateSince = millis();
}
void stopZone(int z) {
  setPump(false);                           // pump first, then valve
  zone[z].state = Z_CLOSING; zone[z].stateSince = millis();
}

void runStateMachine() {                    // called every loop, non-blocking
  for (int z = 0; z < NUM_ZONES; z++) {
    Zone &Z = zone[z]; uint32_t now = millis();
    if (Z.state == Z_OPENING && now - Z.stateSince >= VALVE_PUMP_DELAY_MS) {
      setPump(true); Z.state = Z_RUNNING; Z.stateSince = now; Z.everRun = true;
    } else if (Z.state == Z_CLOSING && now - Z.stateSince >= VALVE_PUMP_DELAY_MS) {
      setValve(z, false); Z.state = Z_IDLE; Z.lastStop = now;
    }
  }
}

void evaluate() {
  for (int z = 0; z < NUM_ZONES; z++) {
    Zone &Z = zone[z]; uint32_t now = millis();
    bool stale = isStale(z);
    if (stale) Z.fault = true;
    if (Z.state == Z_RUNNING) {
      bool done = Z.moisture >= STOP_LEVEL;
      bool tooLong = now - Z.stateSince >= MAX_RUN_MS;
      if (done || tooLong || stale || (!autoMode && !Z.manualReq)) stopZone(z);
      continue;
    }
    if (Z.state != Z_IDLE || stale || runningZone() != -1) continue;   // one zone at a time
    bool rested = !Z.everRun || (now - Z.lastStop >= MIN_REST_MS);
    if (!rested) continue;
    if (autoMode && Z.moisture < Z.startLevel) startZone(z);
    else if (!autoMode && Z.manualReq) startZone(z);
  }
}

// ---------------------------------------------------------------- weather (dashboard only)
void fetchWeather() {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  String url = String("http://api.openweathermap.org/data/2.5/weather?q=") + OWM_CITY +
               "&units=metric&appid=" + OWM_API_KEY;
  http.begin(url);
  if (http.GET() == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      float t = doc["main"]["temp"]; float h = doc["main"]["humidity"];
      const char *d = doc["weather"][0]["description"];
      Blynk.virtualWrite(V6, t); Blynk.virtualWrite(V7, h); Blynk.virtualWrite(V8, d ? d : "");
    }
  }
  http.end();
}

// ---------------------------------------------------------------- Blynk
BLYNK_WRITE(V13) { autoMode = param.asInt() == 1; if (autoMode) for (int z = 0; z < 3; z++) zone[z].manualReq = false; }
BLYNK_WRITE(V14) { zone[0].manualReq = param.asInt() == 1; }
BLYNK_WRITE(V15) { if (NUM_ZONES > 1) zone[1].manualReq = param.asInt() == 1; }
BLYNK_WRITE(V16) { if (NUM_ZONES > 2) zone[2].manualReq = param.asInt() == 1; }

void pushBlynk() {
  for (int z = 0; z < NUM_ZONES; z++) {
    Zone &Z = zone[z];
    Blynk.virtualWrite(V0 + z, Z.moisture);
    Blynk.virtualWrite(V3 + z, Z.startLevel);
    Blynk.virtualWrite(V10 + z, Z.state == Z_RUNNING || Z.state == Z_OPENING ? 1 : 0);
    Blynk.virtualWrite(V17 + z, Z.battMv / 1000.0f);
    if (!isnan(Z.temp)) Blynk.virtualWrite(V20 + 2 * z, Z.temp);
    if (!isnan(Z.hum))  Blynk.virtualWrite(V21 + 2 * z, Z.hum);
  }
  Blynk.virtualWrite(V9, digitalRead(PIN_PUMP) == RELAY_ON ? 1 : 0);
}

void updateLeds() {
  bool fault = false;
  for (int z = 0; z < NUM_ZONES; z++) fault |= zone[z].fault;
  digitalWrite(LED_RED, fault);
  digitalWrite(LED_YELLOW, runningZone() != -1);
  digitalWrite(LED_GREEN, !fault);
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  pinMode(PIN_PUMP, OUTPUT); setPump(false);
  for (int z = 0; z < 3; z++) { pinMode(PIN_VALVE[z], OUTPUT); setValve(z, false); }
  pinMode(LED_GREEN, OUTPUT); pinMode(LED_YELLOW, OUTPUT); pinMode(LED_RED, OUTPUT);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) { Serial.println("LoRa init failed"); digitalWrite(LED_RED, HIGH); while (true) delay(1000); }
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setTxPower(17, PA_OUTPUT_PA_BOOST_PIN);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(LORA_SYNCWORD);
  LoRa.enableCrc();
  LoRa.receive();

  Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS);
  Blynk.syncVirtual(V13);
}

void loop() {
  Blynk.run();
  handleLoRa();
  runStateMachine();
  uint32_t now = millis();
  if (now - lastEval >= EVAL_MS)      { lastEval = now; evaluate(); }
  if (now - lastWeather >= WEATHER_MS || lastWeather == 0) { lastWeather = now; fetchWeather(); }
  if (now - lastBlynk >= 5000)        { lastBlynk = now; pushBlynk(); }
  updateLeds();
}
