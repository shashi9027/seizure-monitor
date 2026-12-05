/*
  ============================================================
  Standalone SIM800L GSM Module Test Sketch
  ============================================================
  Purpose: verify SIM800L wiring/power BEFORE testing SMS sending
  in the full seizure monitor system.

  Wiring:
    SIM800L TX  -> ESP32 GPIO26 (RX)
    SIM800L RX  -> ESP32 GPIO27 (TX)
    SIM800L VCC -> dedicated 3.7-4.2V supply (Li-ion), NOT from ESP32
    SIM800L GND -> common GND with ESP32 (critical!)
    + 470-1000uF capacitor across SIM800L VCC/GND, close to the module

  This sketch does TWO things:
    1. Runs a few automatic checks on boot (AT, signal quality,
       network registration, SIM card status)
    2. Opens a manual AT-command PASSTHROUGH so you can type any
       command directly into Serial Monitor and see the raw reply

  HOW TO USE THE PASSTHROUGH:
    - Open Serial Monitor, set baud to 115200
    - Set line ending to "Both NL & CR" (important!)
    - Type commands like: AT   or   AT+CSQ   or   AT+CREG?
    - Press Enter, watch for the module's response below
  ============================================================
*/

#include <HardwareSerial.h>

#define GSM_RX_PIN 26   // ESP32 RX <- SIM800L TX
#define GSM_TX_PIN 27   // ESP32 TX -> SIM800L RX
#define GSM_BAUD   9600

HardwareSerial sim800(1);  // UART1

// ---- Helper: send a command, print raw response for a fixed window ----
void testCommand(const String &cmd, unsigned long waitMs) {
  Serial.print(">> Sending: "); Serial.println(cmd);
  while (sim800.available()) sim800.read();  // drain leftovers
  sim800.print(cmd);
  sim800.print("\r\n");

  String response = "";
  unsigned long start = millis();
  while (millis() - start < waitMs) {
    while (sim800.available()) {
      response += (char)sim800.read();
    }
  }
  Serial.print("<< Response: ");
  Serial.println(response.length() > 0 ? response : "(no response)");
  Serial.println("----------------------------------------");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("============================================");
  Serial.println("SIM800L Test Starting");
  Serial.println("============================================");
  Serial.println("Waiting 3s for module to boot...");
  sim800.begin(GSM_BAUD, SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);
  delay(3000);

  Serial.println();
  Serial.println("===== AUTOMATIC CHECKS =====");

  // 1. Basic responsiveness
  testCommand("AT", 2000);

  // 2. Signal quality — AT+CSQ returns "+CSQ: <rssi>,<ber>"
  //    rssi: 0-31 (higher=better), 99=unknown/no signal
  //    Below ~10 is weak; try moving near a window or adding an antenna
  testCommand("AT+CSQ", 2000);

  // 3. SIM card presence/status
  testCommand("AT+CPIN?", 2000);

  // 4. Network registration — "+CREG: <n>,<stat>"
  //    stat: 0=not registered, 1=registered(home), 5=registered(roaming)
  testCommand("AT+CREG?", 2000);

  // 5. Signal carrier/operator info (if registered)
  testCommand("AT+COPS?", 3000);

  // 6. Firmware/module info (confirms module identity)
  testCommand("ATI", 2000);

  Serial.println();
  Serial.println("===== CHECKS COMPLETE =====");
  Serial.println("Review results above:");
  Serial.println("- 'AT' should return OK. If not: check wiring/power/GND.");
  Serial.println("- CSQ value should ideally be >10. If 99 or very low: check antenna/signal location.");
  Serial.println("- CPIN should show 'READY'. If not: check SIM card insertion/PIN lock.");
  Serial.println("- CREG should show 0,1 or 0,5. If 0,0 or 0,2: still searching, wait and recheck.");
  Serial.println();
  Serial.println("===== MANUAL PASSTHROUGH MODE =====");
  Serial.println("Type any AT command below and press Enter.");
  Serial.println("(Serial Monitor: set line ending to 'Both NL & CR')");
  Serial.println();
}

void loop() {
  // Passthrough: anything typed in Serial Monitor -> SIM800L
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) {
      sim800.print(cmd);
      sim800.print("\r\n");
    }
  }

  // Passthrough: anything SIM800L sends -> Serial Monitor
  if (sim800.available()) {
    Serial.write(sim800.read());
  }
}
