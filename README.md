# Automatic Plant Watering System with ESP32

A single ESP32 board measures temperature, air humidity and soil moisture, decides when to water using a rule table, and sends its data over MQTT to a dashboard that runs in the browser. From the dashboard you can monitor readings, switch the pump on or off, and change the watering rules without reflashing the board.

## Features

- **Automatic watering** based on a 27-rule table (soil moisture × temperature × air humidity).
- **Works offline:** the ESP32 keeps measuring, watering and responding to the button without WiFi.
- **Pump control** from the dashboard or with a physical button.
- **Remote configuration** of thresholds, rules, pump durations and sampling interval (2–3600 seconds), all stored in the ESP32's flash.
- **Plant presets**, plus the option to save your own.
- **Charts, event log, CSV export** and a simulation mode that needs no hardware.
- **Safety limits:** each pump run is capped at 2 minutes, automatic watering is blocked when a sensor fails, and the pump is always off at startup.

## Architecture

```mermaid
flowchart LR
    S[DHT22 + soil moisture sensor] --> E[ESP32]
    N[Push button] --> E
    E --> P[Water pump]
    E <-->|MQTT, port 1883| B[(MQTT broker)]
    B <-->|WebSocket, port 8884| D[Browser dashboard]
```

The ESP32 and the dashboard never connect to each other directly; they communicate through the broker.

## Hardware

- ESP32 board (ESP32 Dev Module)
- DHT22 temperature and humidity sensor
- Soil moisture sensor with analog output
- Water pump, a pump driver (MOSFET or relay) and a separate pump power supply
- Push button

| Component | ESP32 pin | Notes |
|---|---|---|
| DHT22 DATA | GPIO4 | Needs a 10 kΩ pull-up resistor if the module has none |
| Soil sensor AO | GPIO34 | Input voltage must not exceed 3.3 V |
| Pump control signal | GPIO26 | High turns the pump on |
| Push button | GPIO27 | Connect the other side to GND |
| Status LED | GPIO2 | Lit when connected to MQTT |

> **Note:** Do not connect the pump directly to an ESP32 pin. If you use a MOSFET with a separate power supply, its ground must be shared with the ESP32.

## Getting started

### 1. Get the code

You need [PlatformIO](https://platformio.org/install), either as the VS Code extension or the command-line tool.

```bash
git clone https://github.com/Hieu0469/Automatic_Watering_System_2.git
cd Automatic_Watering_System_2
```

### 2. Configure WiFi and MQTT

Copy `include/secrets.example.h` to `include/secrets.h` and fill in:

| Setting | Meaning |
|---|---|
| `WIFI_SSID`, `WIFI_PASS` | WiFi name and password |
| `MQTT_HOST`, `MQTT_PORT` | Broker address, `broker.hivemq.com:1883` by default |
| `MQTT_USER`, `MQTT_PASS` | Leave empty if the broker needs no login |
| `MQTT_TOPIC_PREFIX` | Topic prefix; **change it to a unique string of your own** |

`include/secrets.h` is listed in `.gitignore`, so it is not committed to Git.

### 3. Flash the firmware

```bash
pio run -t upload
pio device monitor
```

If you see `Wrong boot mode detected`, hold the **BOOT** button on the board while `Connecting...` is displayed.

### 4. Open the dashboard

The dashboard interface is in Vietnamese; English meanings are given in parentheses.

1. Open `dashboard/index.html` in a browser. Internet access is required to load the MQTT library.
2. Click **⚙ Cài đặt** (Settings), then enter the broker's WebSocket URL and **the same topic prefix** as in `secrets.h`.
3. Click **Lưu & kết nối** (Save & connect).

To try it without hardware, click **Mô phỏng** (Simulate) or open `dashboard/index.html#demo`.

### 5. Calibrate the soil sensor

Read the `raw` value in the serial monitor, then update these two constants in `src/main.cpp` and flash again:

- `SOIL_DRY_VALUE`: reading with the sensor in open air (default 3500)
- `SOIL_WET_VALUE`: reading with the probe in water (default 1300)

## How watering is decided

At every sampling interval (10 seconds by default), each reading is classified as Low, Medium or High:

| Reading | Low | Medium | High |
|---|---|---|---|
| Soil moisture | < 40% | 40–70% | > 70% |
| Temperature | < 25 °C | 25–32 °C | > 32 °C |
| Air humidity | < 80% | 80–90% | > 90% |

The three levels are then looked up in the default rule table:

| Soil | Temperature | Low humidity | Medium humidity | High humidity |
|---|---|---|---|---|
| Low | Low | Long | Long | Short |
| Low | Medium | Long | Short | None |
| Low | High | Short | None | None |
| Medium | Low | Short | Short | None |
| Medium | Medium | Short | None | None |
| Medium | High | Short | None | None |
| High | Any | None | None | None |

By default, **Short** runs the pump for 2 seconds and **Long** for 4 seconds. All thresholds, rules and durations can be changed under **Luật tưới** (Watering rules) on the dashboard.

## MQTT interface

Every topic starts with `MQTT_TOPIC_PREFIX`. Payloads are JSON, except for `gateway/status`.

**Published by the ESP32**

| Topic | Content | Retained |
|---|---|---|
| `node/1/data` | Readings, sensor status and watering decision | Yes |
| `pump` | Pump state | Yes |
| `gateway/status` | `online` or `offline` | Yes |
| `gateway/config` | Active configuration | Yes |
| `gateway/stats` | Uptime, WiFi signal, reading count, free RAM (every 30 seconds) | No |
| `pump/ack`, `gateway/config/ack` | Command results | No |

**Commands accepted by the ESP32**

| Topic | Example |
|---|---|
| `pump/set` | `{"id":"a1","on":true,"durationMs":5000}` or `{"id":"a2","on":false}` |
| `gateway/config/set` | `{"id":"a3","soilLow":45,"sleepS":60}` |

For `gateway/config/set`, send only the fields you want to change; `sleepS` is the sampling interval in seconds. Never publish `pump/set` with the retain flag, or the pump will run again every time the ESP32 connects.

## Security

The default broker is public and intended for testing only: anyone who knows your topic prefix can read your data and **control your pump**. For real use, switch to a broker that requires a username and password. The firmware currently connects to MQTT without encryption (TLS), so a broker on your local network is the best fit.

## Known limitations

- There is no enforced pause between waterings. With a short sampling interval, the pump may run again before the water has soaked in.
- The first reading after startup may not be sent if MQTT is not connected yet.
- History is recorded only while the dashboard is open. It is stored in the browser and limited to 6000 readings.

## Project structure

```
├── dashboard/index.html        # Dashboard (single file)
├── include/secrets.example.h   # WiFi and MQTT configuration template
├── src/main.cpp                # ESP32 firmware
└── platformio.ini              # Build configuration and libraries
```

## Libraries

- [DHT sensor library](https://github.com/adafruit/DHT-sensor-library) and [Adafruit Unified Sensor](https://github.com/adafruit/Adafruit_Sensor)
- [PubSubClient](https://github.com/knolleary/pubsubclient)
- [ArduinoJson](https://arduinojson.org/)
- [MQTT.js](https://github.com/mqttjs/MQTT.js) (dashboard)
