// Uno R4 WiFi — indication lights from Jetson uno_light arbitrator.
//
//   pin 3 = orange (attention / fault)
//   pin 4 = white  (armed / mission)
//
// Serial 115200 — one line sets both patterns:
//   L,<orange>,<white>\n
//   orange/white ∈ { OFF, ON, FAST, MED, SLOW }
//
// Legacy (still accepted): BOTH_ON BOTH_OFF KILL
//
// Flash (inside auv container):
//   arduino-cli compile -b arduino:renesas_uno:unor4wifi /workspaces/mavlab/arduino/uno_lights
//   arduino-cli upload  -b arduino:renesas_uno:unor4wifi -p /dev/ttyACM1 \
//       /workspaces/mavlab/arduino/uno_lights

#include <Arduino.h>

const int PIN_ORANGE = 3;
const int PIN_WHITE  = 4;

enum Pat : uint8_t { PAT_OFF = 0, PAT_ON = 1, PAT_FAST = 2, PAT_MED = 3, PAT_SLOW = 4 };

Pat orangePat = PAT_OFF;
Pat whitePat  = PAT_OFF;
bool orangePhase = false;
bool whitePhase  = false;
unsigned long orangeLastMs = 0;
unsigned long whiteLastMs  = 0;

unsigned long halfMs(Pat p) {
  switch (p) {
    case PAT_FAST: return 100;   // ~5 Hz
    case PAT_MED:  return 250;   // ~2 Hz
    case PAT_SLOW: return 500;   // ~1 Hz pulse
    default:       return 0;
  }
}

void setPin(int pin, bool on) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, on ? HIGH : LOW);
}

Pat parsePat(const char* s) {
  if (strcmp(s, "ON") == 0) return PAT_ON;
  if (strcmp(s, "FAST") == 0) return PAT_FAST;
  if (strcmp(s, "MED") == 0) return PAT_MED;
  if (strcmp(s, "SLOW") == 0) return PAT_SLOW;
  return PAT_OFF;
}

void applyPin(int pin, Pat p, bool* phase, unsigned long* lastMs) {
  if (p == PAT_OFF) {
    setPin(pin, false);
    *phase = false;
    return;
  }
  if (p == PAT_ON) {
    setPin(pin, true);
    *phase = true;
    return;
  }
  unsigned long h = halfMs(p);
  unsigned long now = millis();
  if (now - *lastMs >= h) {
    *lastMs = now;
    *phase = !*phase;
    setPin(pin, *phase);
  }
}

void setPatterns(Pat o, Pat w) {
  orangePat = o;
  whitePat = w;
  orangeLastMs = millis();
  whiteLastMs = millis();
  orangePhase = false;
  whitePhase = false;
  // Apply steady states immediately; blinks start from OFF half.
  if (o == PAT_OFF || o == PAT_ON) applyPin(PIN_ORANGE, o, &orangePhase, &orangeLastMs);
  else setPin(PIN_ORANGE, false);
  if (w == PAT_OFF || w == PAT_ON) applyPin(PIN_WHITE, w, &whitePhase, &whiteLastMs);
  else setPin(PIN_WHITE, false);

  Serial.print(F("L orange="));
  Serial.print((int)o);
  Serial.print(F(" white="));
  Serial.println((int)w);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);
  pinMode(PIN_ORANGE, OUTPUT);
  pinMode(PIN_WHITE, OUTPUT);
  setPatterns(PAT_OFF, PAT_OFF);
  Serial.println(F("uno_lights ready (3=orange, 4=white) L,<o>,<w>"));
}

void loop() {
  applyPin(PIN_ORANGE, orangePat, &orangePhase, &orangeLastMs);
  applyPin(PIN_WHITE, whitePat, &whitePhase, &whiteLastMs);

  static char buf[64];
  static size_t n = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[n] = '\0';
      n = 0;
      if (strncmp(buf, "L,", 2) == 0) {
        char* comma = strchr(buf + 2, ',');
        if (comma) {
          *comma = '\0';
          setPatterns(parsePat(buf + 2), parsePat(comma + 1));
        }
      } else if (strcmp(buf, "BOTH_ON") == 0) {
        setPatterns(PAT_ON, PAT_ON);
      } else if (strcmp(buf, "BOTH_OFF") == 0) {
        setPatterns(PAT_OFF, PAT_OFF);
      } else if (strcmp(buf, "KILL") == 0) {
        setPatterns(PAT_FAST, PAT_OFF);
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
