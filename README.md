# Portable LoRa-Based Agriculture Monitoring and Zone-Controlled Irrigation System

Final year project, Department of Electrical and Electronic Engineering, University of Ibadan.

- **Student:** Olaniyan David Oluwabusola (Matric No. 231452)
- **Supervisor:** Dr. Oluyemi E. Adetoyi
- **Year:** 2026

## What it does

A portable system that measures soil moisture and air temperature/humidity in each irrigation zone, sends the readings over LoRa to a gateway, and lets the gateway switch a pump and a solenoid valve so that each zone's sprinkler is watered only when that zone needs it. The farmer can watch and control everything from a Blynk dashboard.

> **Status:** one zone (one field node and one valve) was built and tested. The hardware and software are designed to extend to three zones (4-channel relay = 1 pump + 3 valves). Three-zone operation has not been tested.

## How it works

```
 [Field node, zone N]                         [Gateway + controller]                 [Farmer]
 capacitive soil sensor  --+                 ESP32 + SX1278 (Ra-02)                  Blynk app
 DHT22 temp/humidity     --+-> ESP32 -LoRa-> 4-channel relay --> 12 V pump           (monitor,
 18650 cell + solar         + Ra-02  433MHz   relay --> NC solenoid valve (zone)      auto/manual)
                                              Wi-Fi --> Blynk + OpenWeatherMap
```

1. **Field node** wakes every 5 minutes, switches on the soil sensor, reads soil moisture (raw ADC), air temperature, humidity and battery voltage, builds a 13-byte packet and sends it by LoRa. It waits 1 s for an acknowledgement (up to 3 retries) then goes to deep sleep. It is powered by an 18650 cell charged by a small solar panel through a TP4056 and a 5 V boost converter.
2. **Gateway** listens continuously, checks the checksum, acknowledges, converts the raw value to soil moisture % with the zone's calibration, and decides every 60 s whether a zone needs water.
3. **Irrigation control:** a zone starts when its moisture is below the start level (36% hot/dry, 33% normal, 29% cool/humid air) and stops at 44%. Maximum run 10 min, rest 30 min, one zone at a time. The valve opens, then the pump starts 2 s later. If data goes stale (3 missed reports) the zone is stopped and an alert is sent. Details: [docs/control_logic.md](docs/control_logic.md).
4. **Dashboard:** Blynk shows soil moisture, battery, node temperature/humidity, outdoor weather (display only), pump/valve states, and offers auto/manual mode.

## Repository contents

| Folder | Contents |
|---|---|
| `schematics/` | Circuit diagrams of the field node and gateway |
| `docs/` | Pin tables, bill of materials, LoRa settings and packet format, control logic and Blynk pins |
| `firmware/` | Arduino (ESP32) source for the field node and the gateway |
| `pcb/` | PCB design files and Gerbers (see note in folder) |
| `3d/` | 3D design files for enclosures/mounts (see note in folder) |
| `images/` | Photos of the prototype, nodes, gateway and dashboard |
| `results/` | Calibration and LoRa range charts |
| `report/` | Full project report (.docx) |

## Key specifications

- LoRa 433 MHz, SF9, 125 kHz, CR 4/5, 17 dBm, CRC on, private sync word; packet time on air about 165 ms.
- Measured RSSI at 1/5/10/100/250 m: -9/-23/-49/-57/-63 dBm; packet delivery 100/100/99/98/97% (target at least 95%).
- Measured worst-case 12 V load 2.05 A on a 3 A adapter; node average current about 1.82 mA, about 28.7 days on one 2000 mAh cell without charging.

## Build and run

1. Wire the field node and gateway according to [docs/pin_tables.md](docs/pin_tables.md) and the schematics.
2. Install the Arduino IDE with the ESP32 board package and the libraries: LoRa (Sandeep Mistry), DHT sensor library, ArduinoJson, Blynk.
3. Open `firmware/field_node`, set the node number, upload to the field node ESP32.
4. Open `firmware/gateway`, set Wi-Fi, Blynk token, OpenWeatherMap key, the same LoRa sync word, and the per-zone Dry/Wet calibration values; upload to the gateway ESP32.
5. Calibrate: record the ADC reading with the sensor in air (Dry) and in water (Wet) for your soil and enter them in the gateway.

Do not commit real Wi-Fi passwords, Blynk tokens or API keys to this repo.

## Safety

The pump and valves run on 12 V from a fused supply with flyback diodes across each load. Keep electronics away from water and use normally closed valves so a power failure shuts the water off.
