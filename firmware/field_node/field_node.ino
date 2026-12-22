/*
  Portable LoRa-Based Agriculture Monitoring and Zone-Controlled Irrigation System
  FIELD NODE firmware (ESP32 + Ra-02/SX1278)

  NOTE: written from the design specification in the project report (pin tables,
  LoRa settings, 13-byte packet). It has been syntax-checked against stub headers
  only; test it on the hardware and adjust before relying on it.

  Cycle: wake -> power soil sensor -> read soil (ADC), DHT22, battery -> send packet
         -> wait 1 s for acknowledgement (up to 3 tries) -> deep sleep.

  Libraries: "LoRa" (Sandeep Mistry), "DHT sensor library" (Adafruit).
*/
#include <SPI.h>
#include <LoRa.h>
#include <DHT.h>
#include "esp_sleep.h"

// ---------- set per node ----------
#define NODE_NO 1                 // 1..3, one per zone

// ---------- pins (see docs/pin_tables.md) ----------
#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_NSS    5
#define LORA_RST   14
#define LORA_DIO0  27
#define SOIL_AOUT  34
#define SOIL_VCC   25             // switched supply for the soil sensor
#define DHT_PIN     4
#define BAT_ADC    35             // 2 x 100k divider, ratio 2:1

// ---------- LoRa settings (docs/lora_and_packet.md) ----------
#define LORA_FREQ      433E6
#define LORA_SF        9
#define LORA_BW        125E3
#define LORA_CR        5          // 4/5
#define LORA_TXPOWER   17         // dBm, PA_BOOST
#define LORA_PREAMBLE  8
#define LORA_SYNCWORD  0xA5       // private value: must be identical on the gateway

#define PKT_START   0xA5
#define ACK_START   0x5A
#define TYPE_DATA   0x01
#define TYPE_ACK    0x02
#define DEFAULT_INTERVAL_S 300    // 5 minutes
#define ACK_WINDOW_MS      1000
#define MAX_TRIES          3
#define BAT_DIVIDER_RATIO  2.0f   // adjust after measuring with a multimeter
#define INVALID_DHT        0x7FFF

DHT dht(DHT_PIN, DHT22);
RTC_DATA_ATTR uint8_t  seqNo = 0;
RTC_DATA_ATTR uint16_t reportIntervalS = DEFAULT_INTERVAL_S;

uint16_t readSoilRaw() {
  digitalWrite(SOIL_VCC, HIGH);
  delay(300);                                   // let the sensor settle
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) { sum += analogRead(SOIL_AOUT); delay(5); }
  digitalWrite(SOIL_VCC, LOW);
  return sum / 16;
}

uint16_t readBatteryMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) { sum += analogReadMilliVolts(BAT_ADC); delay(2); }
  return (uint16_t)((sum / 16) * BAT_DIVIDER_RATIO);
}

void put16(uint8_t *b, int i, uint16_t v) { b[i] = v >> 8; b[i + 1] = v & 0xFF; }

uint8_t checksum(const uint8_t *b, int n) {
  uint8_t s = 0;
  for (int i = 0; i < n; i++) s += b[i];
  return s;
}

// Wait for the 7-byte acknowledgement. Returns true if it matches this packet.
bool waitForAck(uint8_t seq) {
  uint32_t t0 = millis();
  while (millis() - t0 < ACK_WINDOW_MS) {
    int size = LoRa.parsePacket();
    if (size == 7) {
      uint8_t a[7];
      for (int i = 0; i < 7; i++) a[i] = LoRa.read();
      if (a[0] == ACK_START && a[1] == NODE_NO && a[2] == TYPE_ACK &&
          a[3] == seq && a[6] == checksum(a, 6)) {
        uint16_t iv = (a[4] << 8) | a[5];
        if (iv >= 30 && iv <= 3600) reportIntervalS = iv;   // gateway sets 300 s or 60 s
        return true;
      }
    }
    delay(5);
  }
  return false;
}

void setup() {
  pinMode(SOIL_VCC, OUTPUT);
  digitalWrite(SOIL_VCC, LOW);
  analogReadResolution(12);
  dht.begin();

  uint16_t soil = readSoilRaw();
  delay(2000);                                   // DHT22 needs about 2 s after power-up
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  uint16_t batt = readBatteryMv();

  uint8_t pkt[13];
  pkt[0] = PKT_START;
  pkt[1] = NODE_NO;
  pkt[2] = TYPE_DATA;
  pkt[3] = seqNo;
  put16(pkt, 4, soil);
  put16(pkt, 6, isnan(t) ? INVALID_DHT : (uint16_t)(int16_t)lroundf(t * 10));
  put16(pkt, 8, isnan(h) ? INVALID_DHT : (uint16_t)lroundf(h * 10));
  put16(pkt, 10, batt);
  pkt[12] = checksum(pkt, 12);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  if (LoRa.begin(LORA_FREQ)) {
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setTxPower(LORA_TXPOWER, PA_OUTPUT_PA_BOOST_PIN);
    LoRa.setPreambleLength(LORA_PREAMBLE);
    LoRa.setSyncWord(LORA_SYNCWORD);
    LoRa.enableCrc();

    for (int attempt = 0; attempt < MAX_TRIES; attempt++) {
      LoRa.beginPacket();
      LoRa.write(pkt, sizeof(pkt));
      LoRa.endPacket();                          // blocks until sent
      LoRa.receive();
      if (waitForAck(seqNo)) break;
    }
    LoRa.sleep();
  }
  seqNo++;

  esp_sleep_enable_timer_wakeup((uint64_t)reportIntervalS * 1000000ULL);
  esp_deep_sleep_start();
}

void loop() {}   // never reached: the node restarts from setup() after every sleep
