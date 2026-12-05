/*
  IoT-Based Wearable Epileptic Seizure Detection and Emergency Response System

  Platform : ESP32 (Arduino core) + FreeRTOS
  Sensors  : MPU6500 (accel/gyro), MAX30100 (HR/SpO2), NEO-6M GPS, SSD1306 OLED
  Alerting : ThingsBoard (MQTT), Telegram Bot API, SIM800L SMS, local buzzer + OLED

  Detection pipeline (TaskSeizureDetect):
    high-pass filter -> RMS energy -> zero-crossing-rate frequency estimate
    (2.5-7 Hz band) -> consecutive-window duration check -> optional
    heart-rate cross-check that shortens the required duration.

  Alert lifecycle (AlertState):
    NORMAL -> ALERTING -> COOLDOWN -> NORMAL

  Setup: copy secrets.h.example to secrets.h and fill in your credentials.
  secrets.h is git-ignored and must never be committed.

  Pins:
    I2C  SDA=21 SCL=22   MPU6500, MAX30100, OLED
    UART2 RX=16 TX=17    NEO-6M GPS
    UART1 RX=26 TX=27    SIM800L
    Buzzer GPIO4, Button GPIO5 (INPUT_PULLUP)

  Disclaimer: an assistive monitoring/alert device, NOT a medical diagnostic
  device. Detection thresholds are empirical and not clinically validated.
*/

#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include <MPU6500_WE.h>
#include "MAX30100_PulseOximeter.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

// Credentials live in secrets.h (git-ignored). See secrets.h.example.
#include "secrets.h"

// ---------------- Wi-Fi + ThingsBoard timing ----------------

#define WIFI_CONNECT_TIMEOUT_MS   15000UL   // how long to wait for initial Wi-Fi connect in setup()
#define MQTT_RECONNECT_INTERVAL_MS 5000UL   // don't hammer reconnect attempts faster than this

WiFiClient espWiFiClient;
PubSubClient mqttClient(espWiFiClient);

// ---------------- Telegram timing ----------------
#define TELEGRAM_RETRY_INTERVAL_MS 10000UL  // if a send fails, don't retry faster than this

// ---------------- SIM800L GSM/SMS timing ----------------
#define GSM_AT_TIMEOUT_MS        5000UL   // how long to wait for a response to most AT commands
#define GSM_SMS_SEND_TIMEOUT_MS  15000UL  // sending the actual SMS body can take longer (network dependent)

// ---------------- Pin Definitions ----------------
#define I2C_SDA        21
#define I2C_SCL        22
#define GPS_RX_PIN     16   // ESP32 RX  <- GPS TX
#define GPS_TX_PIN     17   // ESP32 TX  -> GPS RX
#define GSM_RX_PIN     26   // ESP32 RX  <- SIM800L TX
#define GSM_TX_PIN     27   // ESP32 TX  -> SIM800L RX
#define BUZZER_PIN     4
#define BUTTON_PIN     5

// ---------------- Sensor Objects ----------------
#define MPU6500_ADDR 0x68
MPU6500_WE myMPU6500(MPU6500_ADDR);

PulseOximeter pox;
uint32_t lastBeatReportMs = 0;

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);   // UART2
HardwareSerial sim800(1);      // UART1

// ---------------- Alert Lifecycle State Machine ----------------
enum AlertState {
  STATE_NORMAL   = 0,   // monitoring normally, detection active
  STATE_ALERTING = 1,   // seizure detected, buzzer/OLED/notifications active
  STATE_COOLDOWN = 2    // alert acknowledged/cleared, detection suspended briefly
};

// ---------------- Shared Data (protected by dataMutex) ----------------
struct SharedData {
  int heartRate;
  int spo2;
  float hrBaseline;        // slow-moving average HR, used for the HR cross-check
  double gpsLat, gpsLng;
  bool gpsValid;
  int gpsSatellites;
  bool seizureAlert;             // true only while state == STATE_ALERTING (kept for the notification tasks)
  unsigned long alertTimestamp;  // when the CURRENT alert episode first triggered
  int alertState;                // one of AlertState values
  unsigned long stateEnteredTime; // millis() when we entered the current state
};
SharedData sharedData = {0, 0, 0.0f, 0.0, 0.0, false, 0, false, 0, STATE_NORMAL, 0};
SemaphoreHandle_t dataMutex;

// ---------------- Circular Buffer for Accel Magnitude ----------------
#define BUFFER_SIZE 150   // 3 seconds @ 50Hz
float accelMagBuffer[BUFFER_SIZE];      // stores HIGH-PASS FILTERED magnitude
volatile int bufferIndex = 0;
SemaphoreHandle_t bufferMutex;

// ---------------- Seizure Detection Tuning Constants ----------------
// All of these are starting points — tune them during real-world testing
// using simulated seizure-like motion vs normal activity.

#define SAMPLE_RATE_HZ        50.0f   // matches TaskSensorSample's 20ms delay
#define HPF_ALPHA              0.9f   // high-pass filter coefficient (0-1, closer to 1 = more DC removed slowly)

#define RMS_THRESHOLD           0.35f  // minimum filtered-signal RMS (in g) to count as "vigorous motion"
#define NOISE_FLOOR_RMS          0.05f // below this, treat the buffer as sensor noise — skip frequency
                                        // estimation entirely (zero-crossings on pure noise produce
                                        // meaningless/inflated "frequency" readings)
#define ZCR_MIN_HZ               2.5f  // lower bound of qualifying frequency band
#define ZCR_MAX_HZ               7.0f  // upper bound of qualifying frequency band

#define DETECT_WINDOW_MS         200   // how often TaskSeizureDetect evaluates (matches its vTaskDelay)
#define CONSEC_WINDOWS_NEEDED       5  // how many consecutive qualifying windows before alert
                                        // 5 windows * 200ms = ~1 second sustained motion required

#define HR_BASELINE_ALPHA        0.98f // slow-moving average coefficient for resting HR baseline
#define HR_ELEVATED_DELTA           15 // bpm above baseline considered "elevated" for cross-check boost

// ---------------- Alert Lifecycle Timing ----------------
#define ALERT_MIN_DURATION_MS    30000UL  // minimum time an alert stays ACTIVE before it can be
                                           // acknowledged/cleared, even if motion stops sooner
                                           // (covers the post-ictal period, not just the jerking itself)
#define COOLDOWN_DURATION_MS     15000UL  // after clearing, detection is suspended for this long
                                           // to prevent immediately re-triggering on residual motion
#define BUZZER_PULSE_MS             400   // buzzer on/off toggle period during ALERTING (pulsing, not solid tone)

// ---------------- Task Handles ----------------
TaskHandle_t taskSensorHandle, taskDetectHandle, taskGPSHandle,
             taskNetworkHandle, taskGSMHandle, taskDisplayHandle, taskTelegramHandle;

// ============================================================
// Callback: MAX30100 beat detected
// ============================================================
void onBeatDetected() {
  // Kept lightweight on purpose - runs inside pox.update()
  // Serial.println("Beat detected!");
}

// ============================================================
// TASK 1: Sensor Sampling (Core 1, high priority, 50Hz)
// Reads MPU6500 every cycle; reads MAX30100 (pox.update()) every
// cycle too since its internal algorithm needs frequent polling,
// but we only push computed HR/SpO2 into sharedData every ~1s.
//
// A simple single-pole HIGH-PASS FILTER is applied
// to the accel magnitude before it goes into the buffer. This removes
// gravity/slow orientation drift so the buffer contains only
// movement-induced acceleration, which is what the detection
// algorithm actually needs.
// ============================================================
void TaskSensorSample(void *pvParameters) {
  unsigned long lastHRReport = 0;

  // High-pass filter state (only this task touches these — no mutex needed)
  float hpfPrevRaw = 1.0f;     // previous raw magnitude (starts at 1g resting)
  float hpfPrevOut = 0.0f;     // previous filtered output

  // Slow-moving HR baseline (for the HR cross-check boost)
  float hrBaseline = 0.0f;
  bool hrBaselineInit = false;

  for (;;) {
    // ---- MPU6500 read ----
    xyzFloat accel = myMPU6500.getGValues();   // in g
    float rawMag = sqrt(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);

    // ---- High-pass filter: y[n] = alpha * (y[n-1] + x[n] - x[n-1]) ----
    float filtered = HPF_ALPHA * (hpfPrevOut + rawMag - hpfPrevRaw);
    hpfPrevRaw = rawMag;
    hpfPrevOut = filtered;

    if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      accelMagBuffer[bufferIndex] = filtered;
      bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
      xSemaphoreGive(bufferMutex);
    }

    // ---- MAX30100 update (must be called frequently) ----
    pox.update();

    if (millis() - lastHRReport > 1000) {
      int hr = (int)pox.getHeartRate();
      int sp = (int)pox.getSpO2();

      // Update slow HR baseline only when HR reading looks plausible
      // (pox reports 0 when no finger / not locked on yet)
      if (hr > 30 && hr < 200) {
        if (!hrBaselineInit) {
          hrBaseline = hr;
          hrBaselineInit = true;
        } else {
          hrBaseline = HR_BASELINE_ALPHA * hrBaseline + (1.0f - HR_BASELINE_ALPHA) * hr;
        }
      }

      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        sharedData.heartRate = hr;
        sharedData.spo2 = sp;
        sharedData.hrBaseline = hrBaseline;
        xSemaphoreGive(dataMutex);
      }
      lastHRReport = millis();
    }

    vTaskDelay(pdMS_TO_TICKS(20));  // ~50Hz
  }
}

// ============================================================
// TASK 2: Seizure Detection (Core 1, medium priority, 5Hz)
// 
//
// Pipeline per evaluation window:
//   1. Copy the high-pass-filtered accel magnitude buffer (already
//      filtered in TaskSensorSample).
//   2. Compute RMS energy -> confirms motion is strong enough.
//   3. Compute Zero-Crossing Rate (ZCR) -> cheap dominant-frequency
//      estimate. Tonic-clonic seizures typically show rhythmic
//      3-6 Hz oscillation, so we check the ZCR-derived frequency
//      falls in a qualifying band.
//   4. Require BOTH conditions to hold for several CONSECUTIVE
//      windows (duration criterion) before flagging an alert —
//      this rejects single jerks, taps, or brief bumps.
//   5. Optional confidence boost: if heart rate is elevated versus
//      its slow-moving baseline at the same time, we can shorten
//      the required consecutive-window count slightly (motion +
//      tachycardia together is more specific to a seizure event).
// ============================================================
void TaskSeizureDetect(void *pvParameters) {
  float localBuffer[BUFFER_SIZE];
  int consecutiveQualifyingWindows = 0;

  for (;;) {
    // ---- check current alert state first ----
    int currentState;
    unsigned long stateEnteredTime;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      currentState = sharedData.alertState;
      stateEnteredTime = sharedData.stateEnteredTime;
      xSemaphoreGive(dataMutex);
    } else {
      currentState = STATE_NORMAL;
      stateEnteredTime = 0;
    }

    // COOLDOWN auto-expires back to NORMAL after COOLDOWN_DURATION_MS
    if (currentState == STATE_COOLDOWN &&
        (millis() - stateEnteredTime) >= COOLDOWN_DURATION_MS) {
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        sharedData.alertState = STATE_NORMAL;
        sharedData.stateEnteredTime = millis();
        xSemaphoreGive(dataMutex);
      }
      currentState = STATE_NORMAL;
      consecutiveQualifyingWindows = 0;  // start fresh
    }

    // While ALERTING or COOLDOWN, detection is suspended — just keep the
    // buffer filling (TaskSensorSample handles that) and skip evaluation.
    if (currentState != STATE_NORMAL) {
      consecutiveQualifyingWindows = 0;
      vTaskDelay(pdMS_TO_TICKS(DETECT_WINDOW_MS));
      continue;
    }

    if (xSemaphoreTake(bufferMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      memcpy(localBuffer, accelMagBuffer, sizeof(accelMagBuffer));
      xSemaphoreGive(bufferMutex);
    }

    // ---- Feature 1: RMS energy of filtered signal ----
    float sumSq = 0;
    for (int i = 0; i < BUFFER_SIZE; i++) {
      sumSq += localBuffer[i] * localBuffer[i];
    }
    float rms = sqrt(sumSq / BUFFER_SIZE);

    // ---- Feature 2: Zero-Crossing Rate -> estimated dominant frequency ----
    // Only bother computing this if there's enough real signal above the
    // noise floor — on a near-zero buffer (sensor at rest), tiny float
    // noise crosses zero far more often than any real motion would,
    // producing a meaningless "high frequency" reading otherwise.
    float estimatedFreqHz = 0.0f;
    if (rms > NOISE_FLOOR_RMS) {
      int zeroCrossings = 0;
      for (int i = 1; i < BUFFER_SIZE; i++) {
        if ((localBuffer[i - 1] >= 0 && localBuffer[i] < 0) ||
            (localBuffer[i - 1] < 0 && localBuffer[i] >= 0)) {
          zeroCrossings++;
        }
      }
      // Each full oscillation cycle produces 2 zero-crossings.
      float bufferDurationSec = BUFFER_SIZE / SAMPLE_RATE_HZ;
      estimatedFreqHz = (zeroCrossings / 2.0f) / bufferDurationSec;
    }

    // ---- Combine into a per-window "qualifying" decision ----
    bool energyOk = (rms > RMS_THRESHOLD);
    bool freqOk   = (estimatedFreqHz >= ZCR_MIN_HZ && estimatedFreqHz <= ZCR_MAX_HZ);
    bool windowQualifies = energyOk && freqOk;

    // ---- Optional HR cross-check (confidence boost, not a hard requirement) ----
    int currentHR; float hrBaseline;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      currentHR = sharedData.heartRate;
      hrBaseline = sharedData.hrBaseline;
      xSemaphoreGive(dataMutex);
    } else {
      currentHR = 0; hrBaseline = 0;
    }
    bool hrElevated = (hrBaseline > 0 && currentHR > 0 &&
                        (currentHR - hrBaseline) > HR_ELEVATED_DELTA);

    // ---- Duration criterion (debounce) ----
    if (windowQualifies) {
      consecutiveQualifyingWindows++;
    } else {
      consecutiveQualifyingWindows = 0;  // any non-qualifying window resets the count
    }

    int windowsRequired = hrElevated ? max(2, CONSEC_WINDOWS_NEEDED - 2)
                                      : CONSEC_WINDOWS_NEEDED;

    bool detected = (consecutiveQualifyingWindows >= windowsRequired);

    // ---- Debug output (helpful during threshold tuning) ----
    Serial.printf("[Detect] State:%d RMS:%.2f Freq:%.1fHz Qualify:%d Streak:%d HR:%d(base %.0f) Elevated:%d\n",
                  currentState, rms, estimatedFreqHz, windowQualifies, consecutiveQualifyingWindows,
                  currentHR, hrBaseline, hrElevated);

    if (detected) {
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        sharedData.seizureAlert = true;
        sharedData.alertTimestamp = millis();
        sharedData.alertState = STATE_ALERTING;
        sharedData.stateEnteredTime = millis();
        xSemaphoreGive(dataMutex);
      }
      consecutiveQualifyingWindows = 0;  // reset streak so re-entry into NORMAL later starts fresh
    }

    vTaskDelay(pdMS_TO_TICKS(DETECT_WINDOW_MS));
  }
}

// ============================================================
// TASK 3: GPS (Core 0, low priority)
// ============================================================
void TaskGPS(void *pvParameters) {
  for (;;) {
    while (gpsSerial.available() > 0) {
      gps.encode(gpsSerial.read());
    }

    if (gps.location.isUpdated()) {
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        sharedData.gpsLat = gps.location.lat();
        sharedData.gpsLng = gps.location.lng();
        sharedData.gpsValid = true;
        sharedData.gpsSatellites = gps.satellites.value();
        xSemaphoreGive(dataMutex);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

// ============================================================
// TASK 4: Network / MQTT (Core 0, low priority)
// 
// Publishes telemetry to ThingsBoard over MQTT. Wi-Fi/MQTT
// reconnect logic lives here too, non-blocking where possible,
// so a dropped connection doesn't take down other tasks (this
// task runs on Core 0, isolated from the Core 1 sensor/detect
// tasks anyway, but we still avoid long blocking calls).
// ============================================================
bool ensureMQTTConnected() {
  static unsigned long lastAttemptMs = 0;

  if (mqttClient.connected()) return true;

  // Don't spam reconnect attempts
  if (millis() - lastAttemptMs < MQTT_RECONNECT_INTERVAL_MS) return false;
  lastAttemptMs = millis();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[Network] Wi-Fi not connected, skipping MQTT reconnect");
    return false;
  }

  Serial.print("[Network] Connecting to ThingsBoard MQTT... ");
  // ThingsBoard auth: access token goes in the username field, password blank
  String clientId = "ESP32SeizureMonitor-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  if (mqttClient.connect(clientId.c_str(), THINGSBOARD_TOKEN, NULL)) {
    Serial.println("connected");
    return true;
  } else {
    Serial.print("failed, rc="); Serial.println(mqttClient.state());
    return false;
  }
}

void publishTelemetry(int hr, int spo2, double lat, double lng, bool alert, int alertState) {
  if (!ensureMQTTConnected()) {
    Serial.println("[Network] Not connected, telemetry dropped this cycle");
    return;
  }

  StaticJsonDocument<256> doc;
  doc["heartRate"] = hr;
  doc["spo2"] = spo2;
  doc["latitude"] = lat;
  doc["longitude"] = lng;
  doc["seizureAlert"] = alert;
  doc["alertState"] = alertState;   // 0=NORMAL, 1=ALERTING, 2=COOLDOWN

  char payload[256];
  size_t len = serializeJson(doc, payload);

  bool ok = mqttClient.publish("v1/devices/me/telemetry", (uint8_t*)payload, len);
  Serial.printf("[Network] Published (%s): %s\n", ok ? "OK" : "FAILED", payload);
}

void TaskNetwork(void *pvParameters) {
  for (;;) {
    int hr, sp, alertState; double lat, lng; bool alert;

    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      hr = sharedData.heartRate;
      sp = sharedData.spo2;
      lat = sharedData.gpsLat;
      lng = sharedData.gpsLng;
      alert = sharedData.seizureAlert;
      alertState = sharedData.alertState;
      xSemaphoreGive(dataMutex);
    }

    ensureMQTTConnected();
    mqttClient.loop();   // must be called regularly to maintain the MQTT connection/keepalive

    publishTelemetry(hr, sp, lat, lng, alert, alertState);

    vTaskDelay(pdMS_TO_TICKS(alert ? 500 : 3000));  // publish faster during alert
  }
}

// ============================================================
// TASK 5: GSM / SMS (Core 0, low priority, on-demand)
// SIM800L SMS implementation using AT commands.
//
// This runs on Core 0, isolated from the Core 1 sensor/detection
// tasks, so the several-second blocking waits AT commands require
// don't affect seizure detection timing.
// ============================================================

// ---- Helper: send an AT command, wait for a response, log it, return success ----
// Drains any stray bytes first, sends the command + CRLF, then reads
// everything the module sends back until 'expected' substring appears
// or timeoutMs elapses. Returns true if 'expected' was found.
bool sendATCommand(const String &command, const String &expected, unsigned long timeoutMs, String *responseOut = nullptr) {
  // Drain leftover bytes from any previous exchange
  while (sim800.available()) sim800.read();

  sim800.print(command);
  sim800.print("\r\n");

  String response = "";
  unsigned long start = millis();
  bool found = false;

  while (millis() - start < timeoutMs) {
    while (sim800.available()) {
      char c = sim800.read();
      response += c;
      if (response.indexOf(expected) != -1) {
        found = true;
      }
    }
    if (found) break;
    vTaskDelay(pdMS_TO_TICKS(20));  // yield instead of busy-spinning
  }

  Serial.print("[GSM] Sent: "); Serial.print(command);
  Serial.print(" | Response: "); Serial.println(response);

  if (responseOut) *responseOut = response;
  return found;
}

// ---- Helper: listen for a response WITHOUT sending anything new ----
// Used right after we've already sent raw bytes (like the SMS body +
// Ctrl+Z) and just need to wait for the module's reply.
bool waitForGSMResponse(const String &expected, unsigned long timeoutMs, String *responseOut = nullptr) {
  String response = "";
  unsigned long start = millis();
  bool found = false;

  while (millis() - start < timeoutMs) {
    while (sim800.available()) {
      char c = sim800.read();
      response += c;
      if (response.indexOf(expected) != -1) {
        found = true;
      }
    }
    if (found) break;
    vTaskDelay(pdMS_TO_TICKS(20));
  }

  Serial.print("[GSM] Waited for '"); Serial.print(expected);
  Serial.print("' | Response: "); Serial.println(response);

  if (responseOut) *responseOut = response;
  return found;
}

// ---- Real SMS send sequence ----
bool sendEmergencySMS(double lat, double lng) {
  Serial.println("[GSM] Starting SMS send sequence...");

  // 1. Check module is responsive
  if (!sendATCommand("AT", "OK", GSM_AT_TIMEOUT_MS)) {
    Serial.println("[GSM] Module not responding to AT — aborting SMS send");
    return false;
  }

  // 2. Set text mode (as opposed to PDU mode)
  if (!sendATCommand("AT+CMGF=1", "OK", GSM_AT_TIMEOUT_MS)) {
    Serial.println("[GSM] Failed to set text mode — aborting");
    return false;
  }

  // 3. Optional: confirm network registration before attempting to send
  String regResponse;
  sendATCommand("AT+CREG?", "+CREG:", GSM_AT_TIMEOUT_MS, &regResponse);
  if (regResponse.indexOf(",1") == -1 && regResponse.indexOf(",5") == -1) {
    Serial.println("[GSM] Warning: module may not be registered on network yet — attempting send anyway");
  }

  // 4. Build the message
  String message = "SEIZURE ALERT! Possible seizure detected. Location: "
                    "https://maps.google.com/?q=" + String(lat, 6) + "," + String(lng, 6) +
                    " - Please check on the patient immediately.";

  // 5. Open the SMS-send prompt for the caregiver's number
  String cmgsCmd = "AT+CMGS=\"" + String(CAREGIVER_PHONE_NUMBER) + "\"";
  if (!sendATCommand(cmgsCmd, ">", GSM_AT_TIMEOUT_MS)) {
    Serial.println("[GSM] Module didn't return the '>' send-prompt — aborting");
    return false;
  }

  // 6. Send the message body, terminated with Ctrl+Z (0x1A) to actually transmit
  sim800.print(message);
  sim800.write(26);  // Ctrl+Z

  // 7. Wait for confirmation: "+CMGS: <index>" then "OK" on success
  String finalResponse;
  bool sent = waitForGSMResponse("OK", GSM_SMS_SEND_TIMEOUT_MS, &finalResponse);

  if (sent && finalResponse.indexOf("+CMGS") != -1) {
    Serial.println("[GSM] SMS sent successfully");
    return true;
  } else {
    Serial.println("[GSM] SMS send did not confirm — check signal strength (AT+CSQ) and SIM balance/validity");
    return false;
  }
}

void TaskGSM(void *pvParameters) {
  bool smsSent = false;
  unsigned long lastAttemptMs = 0;

  for (;;) {
    bool alert; double lat, lng;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      alert = sharedData.seizureAlert;
      lat = sharedData.gpsLat;
      lng = sharedData.gpsLng;
      xSemaphoreGive(dataMutex);
    }

    if (alert && !smsSent) {
      if (millis() - lastAttemptMs >= GSM_SMS_SEND_TIMEOUT_MS) {
        lastAttemptMs = millis();
        if (sendEmergencySMS(lat, lng)) {
          smsSent = true;
        }
        // if it failed, smsSent stays false and we'll retry after the timeout window
      }
    }
    if (!alert) smsSent = false;  // reset once alert clears, ready for the next episode

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

// ============================================================
// TASK 7: Telegram Bot Alert (Core 0, low priority, on-demand)
// Sends an instant message to the caregiver's Telegram chat when
// a seizure alert triggers. Uses Telegram's Bot HTTPS API directly
// (no external library needed) via HTTPClient + WiFiClientSecure.
//
// Fires ONCE per alert episode (edge-triggered on alert going
// false->true), same pattern as the GSM task, so the caregiver
// doesn't get spammed with a message every 500ms while the state
// stays ALERTING.
// ============================================================
bool sendTelegramAlert(double lat, double lng) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[Telegram] Wi-Fi not connected, cannot send alert");
    return false;
  }

  WiFiClientSecure telegramClient;
  telegramClient.setInsecure();  // skips certificate validation — simplest for a student project;
                                  // for production, pin Telegram's certificate fingerprint instead

  HTTPClient https;
  String message = "SEIZURE ALERT!\n"
                    "Possible seizure detected by wearable monitor.\n"
                    "Location: https://maps.google.com/?q=" + String(lat, 6) + "," + String(lng, 6) + "\n"
                    "Please check on the patient immediately.";

  // URL-encode the message (spaces and newlines need encoding for a GET request)
  message.replace("\n", "%0A");
  message.replace(" ", "%20");

  String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) +
               "/sendMessage?chat_id=" + String(TELEGRAM_CHAT_ID) +
               "&text=" + message;

  bool success = false;
  if (https.begin(telegramClient, url)) {
    int httpCode = https.GET();
    if (httpCode == 200) {
      Serial.println("[Telegram] Alert sent successfully");
      success = true;
    } else {
      Serial.printf("[Telegram] Send failed, HTTP code: %d\n", httpCode);
    }
    https.end();
  } else {
    Serial.println("[Telegram] Unable to connect to Telegram API");
  }
  return success;
}

void TaskTelegram(void *pvParameters) {
  bool alertSent = false;
  unsigned long lastAttemptMs = 0;

  for (;;) {
    bool alert; double lat, lng;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      alert = sharedData.seizureAlert;
      lat = sharedData.gpsLat;
      lng = sharedData.gpsLng;
      xSemaphoreGive(dataMutex);
    }

    if (alert && !alertSent) {
      // Retry-friendly: only re-attempt if the previous attempt failed
      // and enough time has passed, so a slow/failed send doesn't spam retries
      if (millis() - lastAttemptMs >= TELEGRAM_RETRY_INTERVAL_MS) {
        lastAttemptMs = millis();
        if (sendTelegramAlert(lat, lng)) {
          alertSent = true;
        }
        // if it failed, alertSent stays false and we'll retry after the interval
      }
    }
    if (!alert) alertSent = false;  // reset once alert clears, ready for the next episode

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

// ============================================================
// TASK 6: Display / Buzzer (Core 1, low priority)
// Handles all three alert states:
//   NORMAL   -> shows live vitals
//   ALERTING -> pulsing buzzer + big alert text; button only
//               clears it once ALERT_MIN_DURATION_MS has elapsed
//               (prevents an accidental/early button press from
//               cutting off a real event still in progress)
//   COOLDOWN -> shows "monitoring paused" countdown, buzzer off,
//               detection is suspended (handled in TaskSeizureDetect)
// ============================================================
void TaskDisplayAlert(void *pvParameters) {
  for (;;) {
    int state; int hr, sp; bool gpsValid;
    unsigned long stateEnteredTime;

    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      state = sharedData.alertState;
      hr = sharedData.heartRate;
      sp = sharedData.spo2;
      gpsValid = sharedData.gpsValid;
      stateEnteredTime = sharedData.stateEnteredTime;
      xSemaphoreGive(dataMutex);
    } else {
      state = STATE_NORMAL; hr = 0; sp = 0; gpsValid = false; stateEnteredTime = millis();
    }

    unsigned long elapsed = millis() - stateEnteredTime;

    display.clearDisplay();
    display.setCursor(0, 0);
    display.setTextColor(SSD1306_WHITE);

    if (state == STATE_ALERTING) {
      bool canAcknowledge = (elapsed >= ALERT_MIN_DURATION_MS);

      display.setTextSize(2);
      display.println("SEIZURE");
      display.println("ALERT!");
      display.setTextSize(1);
      if (canAcknowledge) {
        display.println("Press button to");
        display.println("acknowledge");
      } else {
        unsigned long remainingSec = (ALERT_MIN_DURATION_MS - elapsed) / 1000;
        display.print("Hold... "); display.print(remainingSec); display.println("s");
      }

      // Pulsing buzzer instead of solid tone
      bool buzzOn = ((millis() / BUZZER_PULSE_MS) % 2) == 0;
      digitalWrite(BUZZER_PIN, buzzOn ? HIGH : LOW);

      // Only accept the acknowledge button once minimum duration has passed
      if (canAcknowledge && digitalRead(BUTTON_PIN) == LOW) {
        if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
          sharedData.seizureAlert = false;
          sharedData.alertState = STATE_COOLDOWN;
          sharedData.stateEnteredTime = millis();
          xSemaphoreGive(dataMutex);
        }
        digitalWrite(BUZZER_PIN, LOW);
      }

    } else if (state == STATE_COOLDOWN) {
      unsigned long remainingSec = (COOLDOWN_DURATION_MS > elapsed)
                                      ? (COOLDOWN_DURATION_MS - elapsed) / 1000 : 0;
      display.setTextSize(1);
      display.println("Alert cleared.");
      display.println("Monitoring paused");
      display.print("Resuming in "); display.print(remainingSec); display.println("s");
      digitalWrite(BUZZER_PIN, LOW);

    } else { // STATE_NORMAL
      display.setTextSize(1);
      display.println("Status: Normal");
      display.print("HR: "); display.print(hr); display.println(" bpm");
      display.print("SpO2: "); display.print(sp); display.println(" %");
      display.print("GPS: "); display.println(gpsValid ? "Fix OK" : "No Fix");
      digitalWrite(BUZZER_PIN, LOW);
    }

    display.display();
    vTaskDelay(pdMS_TO_TICKS(150));  // slightly faster refresh to keep buzzer pulse responsive
  }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(I2C_SDA, I2C_SCL);

  // ---- MPU6500 init ----
  Serial.print("Initializing MPU6500... ");
  if (!myMPU6500.init()) {
    Serial.println("FAILED - check wiring!");
    while (1) delay(10);
  }
  Serial.println("OK");
  Serial.println("Keep sensor still for calibration...");
  delay(1000);
  myMPU6500.autoOffsets();
  myMPU6500.setAccRange(MPU6500_ACC_RANGE_8G);
  myMPU6500.setGyrRange(MPU6500_GYRO_RANGE_500);
  myMPU6500.setAccDLPF(MPU6500_DLPF_6);
  myMPU6500.setSampleRateDivider(4);

  // ---- MAX30100 init ----
  Serial.print("Initializing MAX30100... ");
  if (!pox.begin()) {
    Serial.println("FAILED - check wiring!");
    while (1) delay(10);
  }
  Serial.println("OK");
  pox.setOnBeatDetectedCallback(onBeatDetected);
  pox.setIRLedCurrent(MAX30100_LED_CURR_7_6MA);

  // ---- OLED init ----
  Serial.print("Initializing OLED... ");
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("FAILED - check wiring/address!");
    while (1) delay(10);
  }
  Serial.println("OK");
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Seizure Monitor");
  display.println("Booting...");
  display.display();

  // ---- GPS serial init ----
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS serial started");

  // ---- GSM serial init ----
  sim800.begin(9600, SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);
  Serial.println("GSM serial started");

  // ---- Wi-Fi connect ----
  Serial.print("Connecting to Wi-Fi");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS)) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(" connected, IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println(" FAILED to connect within timeout — will keep retrying in background via TaskNetwork");
  }

  // ---- MQTT client setup ----
  mqttClient.setServer(THINGSBOARD_SERVER, THINGSBOARD_PORT);
  // Note: PubSubClient's default MQTT packet buffer (256 bytes) is enough
  // for our telemetry payload, but if you add more keys later and see
  // publish failures, call mqttClient.setBufferSize(512) here.

  // ---- Mutexes ----
  dataMutex = xSemaphoreCreateMutex();
  bufferMutex = xSemaphoreCreateMutex();

  // ---- Create Tasks ----
  xTaskCreatePinnedToCore(TaskSensorSample,  "SensorSample", 4096, NULL, 3, &taskSensorHandle,  1);
  xTaskCreatePinnedToCore(TaskSeizureDetect, "SeizureDetect",4096, NULL, 2, &taskDetectHandle,  1);
  xTaskCreatePinnedToCore(TaskGPS,           "GPS",          4096, NULL, 1, &taskGPSHandle,     0);
  xTaskCreatePinnedToCore(TaskNetwork,       "Network",      8192, NULL, 1, &taskNetworkHandle, 0);
  xTaskCreatePinnedToCore(TaskGSM,           "GSM",          4096, NULL, 1, &taskGSMHandle,     0);
  xTaskCreatePinnedToCore(TaskDisplayAlert,  "Display",      4096, NULL, 1, &taskDisplayHandle, 1);
  xTaskCreatePinnedToCore(TaskTelegram,      "Telegram",     8192, NULL, 1, &taskTelegramHandle,0);

  Serial.println("All tasks created. System running.");
}

// ============================================================
// LOOP — unused, everything runs in FreeRTOS tasks
// ============================================================
void loop() {
  vTaskDelete(NULL);
}
