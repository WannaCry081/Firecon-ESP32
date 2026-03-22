# Firecon ESP32

> An automated fire detection and multi-channel alert system built on the ESP32 microcontroller.

Firecon continuously monitors a premises for fire-related hazards — open flames, combustible gas leaks, and abnormal temperature rises — and responds with graded alarms delivered through visual indicators, audible alerts, SMS, email, and a live IoT dashboard. GPS coordinates are included in every remote alert for fast incident response.

---

## Table of Contents

- [Features](#features)
- [System Overview](#system-overview)
- [Hardware](#hardware)
- [Alarm States](#alarm-states)
- [Architecture](#architecture)
- [Project Structure](#project-structure)
- [Getting Started](#getting-started)
  - [Prerequisites](#prerequisites)
  - [Credentials Setup](#credentials-setup)
  - [Building & Flashing](#building--flashing)
- [Configuration Reference](#configuration-reference)
- [Dependencies](#dependencies)
- [Reference](#reference)

---

## Features

| Feature                          | Description                                                                                                                |
| -------------------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| **Multi-sensor fusion**          | Four flame sensors, MQ6 gas sensor, and DHT11 temperature/humidity — processed together for accurate threat classification |
| **Graded alarm levels**          | Four states (NORMAL, LOW, MEDIUM, HIGH) map to specific sensor combinations, reducing false positives                      |
| **Multi-channel alerts**         | Simultaneous SMS (SIM800L cellular), email (Resend API), and Blynk IoT dashboard push on any alarm                         |
| **GPS location**                 | NEO-6M GPS fix embedded in every remote alert message for precise incident location                                        |
| **Visual & auditory feedback**   | Three-color LED status display and pattern-based buzzer provide at-a-glance system state                                   |
| **Async alert dispatch**         | SMS and email run on dedicated FreeRTOS tasks so sensor monitoring is never blocked                                        |
| **Graceful degradation**         | System operates offline, auto-reinitializes failed sensors, and falls back gracefully when GPS has no fix                  |
| **Secure credential management** | Secrets live in `.env` and are compiled into a generated header — never committed to version control                       |

---

## System Overview

```mermaid
flowchart TD
    A([Power On]) --> B[Initialize Sensors, Alarm & Communication]
    B --> C[Connect to WiFi]
    C --> D[Self-test: All LEDs + Buzzer ON for 1.5 s]
    D --> E[Set status LED\nGreen = online · Yellow+Green = offline]

    E --> F([Main Loop — 10 ms cycle])

    F --> G[Read Sensors\nFlame · Gas · Temperature · GPS]

    G --> H{Hazard\ndetected?}

    H -- Flame OR Gas + Temp --> I[STATE_HIGH\nRed LED · Continuous Buzzer]
    H -- Gas only --> J[STATE_MEDIUM\nYellow LED · Fast Beep]
    H -- Temp only --> K[STATE_LOW\nYellow + Green LED · Slow Beep]
    H -- None --> L[STATE_NORMAL\nGreen LED · Silent]

    I & J & K --> M[Send Alert\nSMS · Email · Blynk]
    M --> N[Repeat alert every 60 s\nwhile hazard persists]

    L --> O[Update Blynk Dashboard]
    N --> O

    O --> F
```

---

## Hardware

### Components

| Component       | GPIO           | Protocol             | Role                                 |
| --------------- | -------------- | -------------------- | ------------------------------------ |
| Flame Sensor ×4 | 25, 26, 27, 32 | Digital — active LOW | Detect IR radiation from open flames |
| DHT11           | 33             | DHT 1-wire           | Ambient temperature & humidity       |
| MQ6 Gas Sensor  | 34             | ADC 10-bit           | Combustible gas concentration        |
| Red LED         | 18             | GPIO                 | HIGH alarm indicator                 |
| Yellow LED      | 19             | GPIO                 | MEDIUM alarm / offline indicator     |
| Green LED       | 21             | GPIO                 | NORMAL / WiFi-connected indicator    |
| Buzzer          | 22             | GPIO                 | Audible alarm patterns               |
| GPS — NEO-6M    | 13 RX / 14 TX  | UART1 @ 9600 baud    | Real-time location tracking          |
| SIM800L         | 16 RX / 17 TX  | UART2 @ 9600 baud    | Cellular SMS delivery                |

### Pin Reference

![ESP32 Pin Diagram](./public/espe32-pins.png)

---

## Alarm States

The system evaluates sensor inputs on every loop cycle and assigns one of four states. Thresholds are hysteretic to prevent state chatter.

| State              | Trigger Condition                         | Red | Yellow | Green | Buzzer Pattern         |
| ------------------ | ----------------------------------------- | :-: | :----: | :---: | ---------------------- |
| `NORMAL` — online  | No hazard detected                        | OFF |  OFF   |  ON   | Silent                 |
| `NORMAL` — offline | No hazard, no WiFi                        | OFF |   ON   |  ON   | Silent                 |
| `LOW`              | Temperature ≥ 60 °C                       | OFF |   ON   |  ON   | 200 ms on / 2.8 s off  |
| `MEDIUM`           | Gas ≥ 500 ADC units                       | OFF |   ON   |  OFF  | 200 ms on / 800 ms off |
| `HIGH`             | Flame detected **or** Gas + Temp together | ON  |  OFF   |  OFF  | Continuous             |

**Hysteresis thresholds:** gas clears below 400 ADC · temperature clears below 55 °C

**Buzzer hold:** when an alarm clears, the buzzer continues its last pattern for 10 seconds before silencing — preventing abrupt silence that could mask a transitional hazard.

---

## Architecture

The firmware is split into three focused library managers. `main.cpp` orchestrates them with a 10 ms control loop.

```
src/main.cpp
├── lib/Sensors/        — SensorManager   (reads all inputs)
├── lib/Alarm/          — AlarmManager    (state machine, LEDs, buzzer)
└── lib/Communication/  — CommunicationManager  (WiFi, Blynk, SMS, email)
```

### Module Responsibilities

**SensorManager**

- Reads four flame sensors with counter-based debouncing (triggers at 3 consecutive detections)
- Reads MQ6 gas via ADC with hysteresis
- Reads DHT11 temperature every 3 s with retry logic and automatic re-initialization after 5 consecutive failures
- Parses NEO-6M GPS NMEA stream continuously; validates fix age < 15 s

**AlarmManager**

- Maps sensor flags to an `AlarmState` enum (NORMAL / LOW / MEDIUM / HIGH)
- Drives LED outputs and buzzer patterns based on current state
- Manages the 10 s buzzer hold on alarm clearance

**CommunicationManager**

- Connects to WiFi and maintains Blynk session with 2 s sensor push interval
- Dispatches SMS via SIM800L AT commands on a dedicated FreeRTOS task (Core 0)
- Sends email via Resend API HTTPS POST on a separate task (Core 1)
- Re-queues alerts every 60 s while an alarm is active

---

## Project Structure

```
firecon-esp32/
├── platformio.ini              # Board, framework, upload speed, library deps
├── .env                        # Secret credentials — gitignored
├── .env.example                # Credential template for new contributors
├── scripts/
│   └── generate-env.py         # Pre-build script: .env → include/env.h
├── src/
│   └── main.cpp                # Entry point: setup() and loop()
├── include/
│   ├── config.h                # GPIO pin assignments, AlarmState enum
│   ├── constants.h             # Sensor thresholds, timing, alert messages, Blynk pins
│   └── env.h                   # Auto-generated at build time — gitignored
├── lib/
│   ├── Sensors/
│   │   ├── Sensors.h
│   │   └── Sensors.cpp
│   ├── Alarm/
│   │   ├── Alarm.h
│   │   └── Alarm.cpp
│   └── Communication/
│       ├── Communication.h
│       └── Communication.cpp
├── test/
│   └── README.md
└── public/
    └── espe32-pins.png
```

---

## Getting Started

### Prerequisites

- [PlatformIO](https://platformio.org/) — CLI or VS Code extension
- Python 3 — for the pre-build credential generation script
- A [Blynk](https://blynk.io/) account with a template configured (virtual pins V0–V5)
- A [Resend](https://resend.com/) account with an API key and verified sender domain
- A SIM card in the SIM800L module with SMS capability

### Credentials Setup

Copy the example file and fill in your values:

```bash
cp .env.example .env
```

```env
# Blynk
BLYNK_TEMPLATE_ID=TMPLxxxxxxxx
BLYNK_AUTH_TOKEN=your_blynk_token

# WiFi
WIFI_SSID=YourNetworkName
WIFI_PASSWORD=YourPassword

# SMS recipients (comma-separated, E.164 format)
PHONE_NUMBERS=+639XXXXXXXXX,+639YYYYYYYYY

# Email — Resend API
RESEND_API_KEY=re_xxxxxxxxxxxxxxxx
SENDER_EMAIL=alerts@yourdomain.com
ALERT_EMAILS=you@example.com,responder@example.com
```

The pre-build script (`scripts/generate-env.py`) reads `.env` at compile time and generates `include/env.h` automatically. **Never commit `.env` or `env.h`** — both are gitignored.

### Building & Flashing

```bash
# Build firmware (pre-build script runs automatically)
pio run

# Flash to connected ESP32
pio run --target upload

# Open serial monitor at 115200 baud
pio device monitor --baud 115200
```

---

## Configuration Reference

All tuneable parameters are in two header files — no changes needed in source code.

### [include/config.h](include/config.h)

- GPIO pin assignments for all sensors, LEDs, buzzer, GPS, and SIM800L
- `AlarmState` enum definition

### [include/constants.h](include/constants.h)

| Constant Group     | Examples                                                                           |
| ------------------ | ---------------------------------------------------------------------------------- |
| Sensor thresholds  | Gas ON ≥ 500, OFF ≤ 400 · Temp ON ≥ 60 °C, OFF ≤ 55 °C · Flame debounce counters   |
| Timing intervals   | DHT read 3000 ms · Blynk push 2000 ms · SMS repeat 60000 ms · Buzzer hold 10000 ms |
| Buzzer patterns    | Duty cycle and interval per alarm level                                            |
| Alert messages     | SMS and email body templates for each alarm level                                  |
| Blynk virtual pins | V0–V5 mapped to sensor values and alarm state                                      |

---

## Dependencies

Managed automatically by PlatformIO via `platformio.ini`.

| Library                                                                | Version | Purpose                            |
| ---------------------------------------------------------------------- | ------- | ---------------------------------- |
| [Blynk](https://github.com/blynkkk/blynk-library)                      | 1.3.2   | IoT dashboard and virtual pin sync |
| [DHT Sensor Library](https://github.com/adafruit/DHT-sensor-library)   | 1.4.6   | DHT11 temperature and humidity     |
| [Adafruit Unified Sensor](https://github.com/adafruit/Adafruit_Sensor) | 1.1.14  | Common sensor abstraction layer    |
| [TinyGPSPlus](https://github.com/mikalhart/TinyGPSPlus)                | 1.1.0   | NMEA GPS stream parsing            |

ESP32 built-in libraries used: `WiFi` · `WiFiClientSecure` · `HTTPClient` · FreeRTOS

---

## Reference

![ESP32 Pin Diagram](./public/espe32-pins.png)
