// Uno R4 WiFi — find which GPIO drives the light relay.
//
// Sweep: each candidate pin is driven HIGH then LOW for a few seconds while
// Serial prints the pin number. Watch which step turns the lights on/off.
//
// After you know the pin, you can send over USB serial (115200):
//   ON\n   / OFF\n          — drive that pin (edit LIGHT_PIN below)
//   PIN,<n>\n              — set LIGHT_PIN to n and leave it LOW
//   SWEEP\n                — run the sweep again
//
// Flash (inside auv container):
//   arduino-cli compile -b arduino:renesas_uno:unor4wifi /workspaces/mavlab/arduino/uno_light_test
//   arduino-cli upload  -b arduino:renesas_uno:unor4wifi -p /dev/arduino_uno \
//       /workspaces/mavlab/arduino/uno_light_test

#include <Arduino.h>

// Edit after the sweep identifies the relay pin (or use PIN,<n> over serial).
int LIGHT_PIN = -1;

// Skip USB serial pins 0/1. Include D2–D13 and A0–A5 as digital.
const int CANDIDATES[] = {
  2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
  A0, A1, A2, A3, A4, A5,
};
const int N_CANDIDATES = sizeof(CANDIDATES) / sizeof(CANDIDATES[0]);

const unsigned long HOLD_MS = 2500;
const unsigned long GAP_MS = 800;

void allLow() {
  for (int i = 0; i < N_CANDIDATES; i++) {
    pinMode(CANDIDATES[i], OUTPUT);
    digitalWrite(CANDIDATES[i], LOW);
  }
}

void setLight(bool on) {
  if (LIGHT_PIN < 0) {
    Serial.println(F("ERR no LIGHT_PIN set — run SWEEP or PIN,<n>"));
    return;
  }
  pinMode(LIGHT_PIN, OUTPUT);
  digitalWrite(LIGHT_PIN, on ? HIGH : LOW);
  Serial.print(F("LIGHT_PIN "));
  Serial.print(LIGHT_PIN);
  Serial.println(on ? F(" HIGH (ON)") : F(" LOW (OFF)"));
}

void runSweep() {
  Serial.println(F("=== SWEEP start (watch lights) ==="));
  allLow();
  delay(GAP_MS);

  for (int i = 0; i < N_CANDIDATES; i++) {
    int p = CANDIDATES[i];
    Serial.print(F("TRY HIGH pin "));
    Serial.println(p);
    Serial.flush();
    digitalWrite(p, HIGH);
    delay(HOLD_MS);
    digitalWrite(p, LOW);
    Serial.print(F("  LOW  pin "));
    Serial.println(p);
    delay(GAP_MS);
  }

  // Many relay modules are active-LOW — try that pass next.
  Serial.println(F("=== SWEEP active-LOW pass ==="));
  for (int i = 0; i < N_CANDIDATES; i++) {
    digitalWrite(CANDIDATES[i], HIGH);  // idle high
  }
  delay(GAP_MS);
  for (int i = 0; i < N_CANDIDATES; i++) {
    int p = CANDIDATES[i];
    Serial.print(F("TRY LOW  pin "));
    Serial.println(p);
    Serial.flush();
    digitalWrite(p, LOW);
    delay(HOLD_MS);
    digitalWrite(p, HIGH);
    Serial.print(F("  HIGH pin "));
    Serial.println(p);
    delay(GAP_MS);
  }

  allLow();
  Serial.println(F("=== SWEEP done ==="));
  Serial.println(F("Commands: ON | OFF | PIN,<n> | SWEEP"));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    /* wait for USB CDC */
  }
  allLow();
  Serial.println(F("uno_light_test ready"));
  Serial.println(F("Commands: ON | OFF | PIN,<n> | SWEEP"));
  runSweep();
}

void loop() {
  static char buf[48];
  static size_t n = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[n] = '\0';
      n = 0;
      if (strcmp(buf, "ON") == 0) {
        setLight(true);
      } else if (strcmp(buf, "OFF") == 0) {
        setLight(false);
      } else if (strcmp(buf, "SWEEP") == 0) {
        runSweep();
      } else if (strncmp(buf, "PIN,", 4) == 0) {
        int p = atoi(buf + 4);
        LIGHT_PIN = p;
        allLow();
        pinMode(LIGHT_PIN, OUTPUT);
        digitalWrite(LIGHT_PIN, LOW);
        Serial.print(F("LIGHT_PIN set to "));
        Serial.println(LIGHT_PIN);
      } else if (buf[0] != '\0') {
        Serial.print(F("unknown: "));
        Serial.println(buf);
      }
    } else if (n + 1 < sizeof(buf)) {
      buf[n++] = c;
    } else {
      n = 0;
    }
  }
}
