// Uno R4 WiFi — indication lights from Jetson uno_light arbitrator.
//
//   pin 3 = orange (caution: waiting / safety hold)
//   pin 4 = white  (armed / mission)
//   pin 5 = red    (emergency: KILL / nav fault)
//
// Serial 115200 — one line sets all three patterns:
//   L,<red>,<orange>,<white>\n
//   each field ∈ { OFF, ON, FAST, MED, SLOW }
//
// Legacy 2-field line still accepted as L,<red>,<white> (orange OFF).
// Legacy words: BOTH_ON BOTH_OFF KILL
//
// Flash (inside auv container):
//   arduino-cli compile -b arduino:renesas_uno:unor4wifi /workspaces/mavlab/arduino/uno_lights
//   arduino-cli upload  -b arduino:renesas_uno:unor4wifi -p /dev/ttyACM1 \
//       /workspaces/mavlab/arduino/uno_lights

#include <Arduino.h>

const int PIN_ORANGE = 3;
const int PIN_WHITE  = 4;
const int PIN_RED    = 5;

enum Pat : uint8_t { PAT_OFF = 0, PAT_ON = 1, PAT_FAST = 2, PAT_MED = 3, PAT_SLOW = 4 };

Pat redPat    = PAT_OFF;
Pat orangePat = PAT_OFF;
Pat whitePat  = PAT_OFF;
bool redPhase    = false;
bool orangePhase = false;
bool whitePhase  = false;
unsigned long redLastMs    = 0;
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

void applySteadyOrOff(int pin, Pat p, bool* phase, unsigned long* lastMs) {
  if (p == PAT_OFF || p == PAT_ON) applyPin(pin, p, phase, lastMs);
  else setPin(pin, false);
}

void setPatterns(Pat r, Pat o, Pat w) {
  redPat = r;
  orangePat = o;
  whitePat = w;
  unsigned long now = millis();
  redLastMs = now;
  orangeLastMs = now;
  whiteLastMs = now;
  redPhase = false;
  orangePhase = false;
  whitePhase = false;
  // Apply steady states immediately; blinks start from OFF half.
  applySteadyOrOff(PIN_RED, r, &redPhase, &redLastMs);
  applySteadyOrOff(PIN_ORANGE, o, &orangePhase, &orangeLastMs);
  applySteadyOrOff(PIN_WHITE, w, &whitePhase, &whiteLastMs);

  Serial.print(F("L red="));
  Serial.print((int)r);
  Serial.print(F(" orange="));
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
  pinMode(PIN_WHITE, OUTPUT);
  pinMode(PIN_ORANGE, OUTPUT);
  pinMode(PIN_RED, OUTPUT);
  setPatterns(PAT_OFF, PAT_OFF, PAT_OFF);
  Serial.println(F("uno_lights ready (3=orange, 4=white, 5=red) L,<r>,<o>,<w>"));
}

void loop() {
  applyPin(PIN_RED, redPat, &redPhase, &redLastMs);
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
        char* first = buf + 2;
        char* comma1 = strchr(first, ',');
        if (comma1) {
          *comma1 = '\0';
          char* second = comma1 + 1;
          char* comma2 = strchr(second, ',');
          if (comma2) {
            *comma2 = '\0';
            setPatterns(parsePat(first), parsePat(second), parsePat(comma2 + 1));
          } else {
            // Legacy L,<emergency>,<white>
            setPatterns(parsePat(first), PAT_OFF, parsePat(second));
          }
        }
      } else if (strcmp(buf, "BOTH_ON") == 0) {
        setPatterns(PAT_OFF, PAT_ON, PAT_ON);
      } else if (strcmp(buf, "BOTH_OFF") == 0) {
        setPatterns(PAT_OFF, PAT_OFF, PAT_OFF);
      } else if (strcmp(buf, "KILL") == 0) {
        setPatterns(PAT_FAST, PAT_OFF, PAT_OFF);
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
