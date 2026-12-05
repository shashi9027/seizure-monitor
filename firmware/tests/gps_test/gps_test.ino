/*
  ============================================================
  Standalone NEO-6M GPS Test Sketch
  ============================================================
  Purpose: verify GPS wiring + confirm it's outputting NMEA data,
  BEFORE worrying about whether it has a location fix yet.

  Wiring:
    GPS TX -> ESP32 GPIO16 (RX2)
    GPS RX -> ESP32 GPIO17 (TX2)   [optional, GPS rarely needs commands]
    GPS VCC -> 3.3V or 5V (check your module's spec)
    GPS GND -> GND

  IMPORTANT: Test this OUTDOORS or near a window with sky view.
  Indoors, away from windows, the module will show satellites
  but likely never get a location fix — that's expected, not
  a wiring fault.

  This sketch runs TWO things:
    1. Raw NMEA passthrough - prints exactly what the GPS module
       sends, byte for byte. Use this FIRST to confirm the module
       is alive and talking at all, regardless of fix status.
    2. TinyGPS++ parsed output - shows satellites, HDOP (fix
       quality), lat/lng once available.
  ============================================================
*/

#include <TinyGPS++.h>
#include <HardwareSerial.h>

#define GPS_RX_PIN 16   // ESP32 RX <- GPS TX
#define GPS_TX_PIN 17   // ESP32 TX -> GPS RX
#define GPS_BAUD   9600 // NEO-6M default baud rate

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);  // UART2

unsigned long lastStatusPrint = 0;
unsigned long charsReceived = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("============================================");
  Serial.println("GPS Test Starting");
  Serial.println("============================================");
  Serial.println("Mode: Raw NMEA + Parsed output");
  Serial.println("Waiting for data from GPS module...");
  Serial.println();

  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
}

void loop() {
  // ---- Read raw bytes from GPS, feed to TinyGPS++, and echo raw NMEA ----
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    charsReceived++;
    Serial.write(c);          // print RAW NMEA sentence to Serial Monitor
    gps.encode(c);            // feed to parser
  }

  // ---- Every 5 seconds, print a parsed status summary ----
  if (millis() - lastStatusPrint > 5000) {
    lastStatusPrint = millis();

    Serial.println();
    Serial.println("---------- GPS STATUS ----------");
    Serial.print("Total chars received from module: ");
    Serial.println(charsReceived);

    if (charsReceived == 0) {
      Serial.println("!! NO DATA RECEIVED AT ALL !!");
      Serial.println("Check: wiring (TX/RX not swapped?), baud rate,");
      Serial.println("power (VCC/GND), and that module's status LED is blinking.");
    } else {
      Serial.print("Satellites visible: ");
      Serial.println(gps.satellites.isValid() ? String(gps.satellites.value()) : "unknown");

      Serial.print("HDOP (lower=better fix quality): ");
      Serial.println(gps.hdop.isValid() ? String(gps.hdop.hdop()) : "unknown");

      Serial.print("Location fix: ");
      if (gps.location.isValid()) {
        Serial.println("YES");
        Serial.print("  Latitude: ");  Serial.println(gps.location.lat(), 6);
        Serial.print("  Longitude: "); Serial.println(gps.location.lng(), 6);
        Serial.print("  Age of fix (ms): "); Serial.println(gps.location.age());
      } else {
        Serial.println("NO — still searching (this is normal indoors, or during initial cold start outdoors)");
      }

      Serial.print("Date/Time (UTC): ");
      if (gps.date.isValid() && gps.time.isValid()) {
        Serial.printf("%02d/%02d/%04d %02d:%02d:%02d\n",
                      gps.date.month(), gps.date.day(), gps.date.year(),
                      gps.time.hour(), gps.time.minute(), gps.time.second());
      } else {
        Serial.println("unknown");
      }

      Serial.print("Checksum pass/fail: ");
      Serial.print(gps.passedChecksum());
      Serial.print(" / ");
      Serial.println(gps.failedChecksum());
    }
    Serial.println("---------------------------------");
    Serial.println();
  }
}
