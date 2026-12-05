# IoT-Based Wearable Epileptic Seizure Detection and Emergency Response System

An ESP32 wearable that detects seizure-like convulsive motion, raises a local alarm, and notifies a caregiver through Telegram, SMS (SIM800L) and a ThingsBoard dashboard with live GPS location.

> **Disclaimer:** This is an assistive monitoring/alert prototype, **not a medical diagnostic device**. Detection thresholds are empirical and have not been clinically validated. Do not rely on it for patient safety.

![Block diagram](docs/block_diagram.png)

## Features
- Dual-core FreeRTOS design (sensing/detection on Core 1, networking/GPS/GSM on Core 0), protected by mutexes.
- Motion detection from MPU6500: high-pass filtered 3-axis magnitude, RMS energy and zero-crossing frequency (2.5-7 Hz band) over a 3 s circular buffer.
- Heart-rate cross-check (MAX30100): a rise of >15 bpm above baseline lowers the confirmation window from 5 to 3.
- Alert lifecycle: `NORMAL -> ALERTING -> COOLDOWN -> NORMAL`, with pulsing buzzer and a cancel button (accepted after 30 s minimum).
- Notifications once per episode: Telegram bot, SMS via SIM800L AT commands, MQTT telemetry to ThingsBoard.
- SSD1306 OLED status display.

## Hardware
| Part | Purpose |
|---|---|
| ESP32 DevKit | MCU |
| MPU6500 | Accelerometer |
| MAX30100 | Heart rate / SpO2 |
| NEO-6M | GPS |
| SIM800L | 2G SMS (needs separate ~4 V supply, 2 A peak, and 2G coverage) |
| SSD1306 OLED (I2C) | Display |
| Buzzer, push button | Local alarm / cancel |

## Pin map
| Signal | GPIO |
|---|---|
| I2C SDA / SCL (MPU6500, MAX30100, OLED) | 21 / 22 |
| GPS RX / TX (UART2) | 16 / 17 |
| GSM RX / TX (UART1) | 26 / 27 |
| Buzzer | 4 |
| Button | 5 |

Share all grounds. Power the SIM800L from the Li-ion cell (via suitable regulation), not the ESP32 3.3 V pin.

## Getting started
1. Install the Arduino ESP32 core and these libraries: `MPU6500_WE`, `MAX30100lib`, `Adafruit SSD1306`, `Adafruit GFX`, `TinyGPS++`, `PubSubClient`, `ArduinoJson`.
2. In `firmware/seizure_monitor/`, copy `secrets.h.example` to `secrets.h` and fill in Wi-Fi, ThingsBoard token, Telegram bot token/chat ID and caregiver phone number. `secrets.h` is git-ignored.
3. Open `seizure_monitor.ino`, select your ESP32 board, upload.
4. Message your Telegram bot once before first use so it can reach your chat.

Standalone test sketches for the GPS and SIM800L modules are in `firmware/tests/`.

## ThingsBoard
Telemetry is published to `v1/devices/me/telemetry` (port 1883, access token as username): heart rate, SpO2, alert state, latitude/longitude. Use a map widget with `latitude`/`longitude` keys; the marker only appears after a GPS fix.

## Known limitations
- Thresholds (RMS 0.35 g, 2.5-7 Hz) are tuned by hand; no clinical validation.
- SIM800L works on 2G only; many regions have shut 2G networks down.
- Telegram uses `setInsecure()` (no certificate pinning).
- Wi-Fi is required for Telegram/MQTT; SMS is the fallback.

## License
MIT
