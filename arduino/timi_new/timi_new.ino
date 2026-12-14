// timi_new — Mega thruster + depth bridge (no Mega Lumen pins).
//
// Based on timi_pyserial, but:
//   - Removed light1Pin / light2Pin (were mistakenly on Serial0 RX/TX 0/1).
//   - Lumens / relay lights are driven from the Uno, not this board.
//   - On auto/manual (and kill) edges, emits a USB TX line for the Jetson→Uno bridge:
//       MODE,AUTO
//       MODE,MANUAL
//       MODE,KILL
//
// Inbound (Jetson → Mega), same as before:
//   "t0,t1,t2,t3,t4,t5,t6,t7\n"  thruster µs (only while CH5 = AUTO)
//   "L,..." lines are ignored (GUI may still publish /auv/light_cmd)
// Outbound:
//   "S,<pressure_mbar>,<temp_C>,<depth_m>\n"
//   "MODE,AUTO|MANUAL|KILL\n"

#include "FlySkyIBus.h"
#include <Servo.h>
#include <Wire.h>
#include "MS5837.h"

#define BUFFER_SIZE 128

// Channels
int CH1, CH2, CH3, CH4, CH5, CH6, CH7, CH8;

// Pin definitions (thrusters only — do not use 0/1; those are USB Serial RX/TX)
int thrustersbfrPin  = 13;
int thrustersbms1Pin = 12;
int thrustersbms2Pin = 11;
int thrustersbafPin  = 10;
int thrusterpsfrPin  = 2;
int thrusterpsms1Pin = 6;
int thrusterpsms2Pin = 8;
int thrusterpsafPin  = 9;
int indicator        = 16;

Servo thrustersbfr, thrustersbms1, thrustersbms2, thrustersbaf;
Servo thrusterpsfr, thrusterpsms1, thrusterpsms2, thrusterpsaf;

bool first_count = true;
float start_millis, seconds_counter, current_millis;
bool auto_active = false;
unsigned long auto_start_time = 0;
const unsigned long AUTO_TIMEOUT = 120000;

// Last published mode string ("AUTO" / "MANUAL" / "KILL") — edge-triggered TX.
const char* lastModePublished = "";

MS5837 sensor;
bool sensorOK = false;
unsigned long lastSensorRead = 0;
const unsigned long SENSOR_INTERVAL = 1000;

void publishMode(const char* mode) {
  if (lastModePublished != nullptr && strcmp(lastModePublished, mode) == 0) return;
  lastModePublished = mode;
  Serial.print("MODE,");
  Serial.println(mode);
}

int readChannel(byte channelInput, int minLimit, int maxLimit, int defaultValue) {
  uint16_t ch = IBus.readChannel(channelInput);
  if (ch < 5) return defaultValue;
  return map(ch, 1000, 2000, minLimit, maxLimit);
}

void stopAllThrusters() {
  thrusterpsfr.writeMicroseconds(1500);
  thrusterpsaf.writeMicroseconds(1500);
  thrustersbfr.writeMicroseconds(1500);
  thrustersbaf.writeMicroseconds(1500);
  thrusterpsms1.writeMicroseconds(1500);
  thrustersbms1.writeMicroseconds(1500);
  thrusterpsms2.writeMicroseconds(1500);
  thrustersbms2.writeMicroseconds(1500);
}

void RF_MAN(int CH1, int CH2, int CH3, int CH4) {
  if (CH4 < 1530 && CH4 > 1470) {
    thrusterpsfr.writeMicroseconds((CH2 + CH1) / 2);
    thrusterpsaf.writeMicroseconds((CH2 + 3000 - CH1) / 2);
    thrustersbfr.writeMicroseconds((CH2 + 3000 - CH1) / 2);
    thrustersbaf.writeMicroseconds((CH2 + CH1) / 2);
    thrusterpsms1.writeMicroseconds(CH3);
    thrustersbms1.writeMicroseconds(CH3);
    thrusterpsms2.writeMicroseconds(CH3);
    thrustersbms2.writeMicroseconds(CH3);
  } else {
    thrusterpsfr.writeMicroseconds(CH4);
    thrusterpsaf.writeMicroseconds(CH4);
    thrustersbfr.writeMicroseconds(3000 - CH4);
    thrustersbaf.writeMicroseconds(3000 - CH4);
    thrusterpsms1.writeMicroseconds(CH3);
    thrustersbms1.writeMicroseconds(CH3);
    thrusterpsms2.writeMicroseconds(CH3);
    thrustersbms2.writeMicroseconds(CH3);
  }
}

void processThrusterMessage(char* message) {
  String input = String(message);
  int values[8];
  int startIndex = 0, commaIndex = 0;
  for (int i = 0; i < 8; i++) {
    commaIndex = input.indexOf(',', startIndex);
    if (commaIndex == -1) commaIndex = input.length();
    values[i] = input.substring(startIndex, commaIndex).toInt();
    startIndex = commaIndex + 1;
  }

  thrusterpsfr.writeMicroseconds(values[0]);
  thrustersbfr.writeMicroseconds(values[1]);
  thrusterpsaf.writeMicroseconds(values[2]);
  thrustersbaf.writeMicroseconds(values[3]);
  thrusterpsms1.writeMicroseconds(values[4]);
  thrustersbms1.writeMicroseconds(values[5]);
  thrusterpsms2.writeMicroseconds(values[6]);
  thrustersbms2.writeMicroseconds(values[7]);
}

void processMessage(char* message) {
  // Ignore legacy Lumen lines from arduino_ps / GUI — lights are on the Uno now.
  if (message[0] == 'L') return;
  processThrusterMessage(message);
}

void Auto() {
  static char buffer[BUFFER_SIZE];
  static int bufferIndex = 0;

  while (Serial.available() > 0) {
    char incomingChar = Serial.read();

    if (incomingChar == '\n') {
      buffer[bufferIndex] = '\0';
      processMessage(buffer);
      bufferIndex = 0;
    } else if (incomingChar >= ' ') {
      if (bufferIndex < BUFFER_SIZE - 1) {
        buffer[bufferIndex++] = incomingChar;
      } else {
        bufferIndex = 0;
      }
    }
  }
}

void updateSensor() {
  if (!sensorOK) return;

  unsigned long now = millis();
  if (now - lastSensorRead < SENSOR_INTERVAL) return;
  lastSensorRead = now;

  sensor.read();

  Serial.print("S,");
  Serial.print(sensor.pressure());
  Serial.print(",");
  Serial.print(sensor.temperature());
  Serial.print(",");
  Serial.println(sensor.depth());
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  IBus.begin(Serial1);

  Wire.begin();
  if (sensor.init()) {
    sensor.setFluidDensity(1029); // seawater; use 997 for freshwater
    sensorOK = true;
    Serial.println("MS5837 OK");
  } else {
    Serial.println("MS5837 init failed - continuing without sensor");
  }

  pinMode(indicator, OUTPUT);

  thrustersbfr.attach(thrustersbfrPin);
  thrusterpsfr.attach(thrusterpsfrPin);
  thrustersbms1.attach(thrustersbms1Pin);
  thrusterpsms1.attach(thrusterpsms1Pin);
  thrustersbms2.attach(thrustersbms2Pin);
  thrusterpsms2.attach(thrusterpsms2Pin);
  thrustersbaf.attach(thrustersbafPin);
  thrusterpsaf.attach(thrusterpsafPin);

  stopAllThrusters();
  delay(2000);
  publishMode("MANUAL");  // boot default until CH5 says otherwise
}

void loop() {
  IBus.loop();
  CH5 = IBus.readChannel(4);
  CH6 = IBus.readChannel(5);
  CH7 = IBus.readChannel(6);
  CH8 = IBus.readChannel(7);

  digitalWrite(indicator, HIGH);
  updateSensor();

  // ── Kill switch ──────────────────────────────────────────
  if (CH6 == 2000) {
    if (first_count) {
      start_millis = millis();
      seconds_counter = 0;
      first_count = false;
    }
    current_millis = millis();
    if (current_millis - start_millis >= 1000) {
      stopAllThrusters();
    }
    auto_active = false;
    publishMode("KILL");
  }
  // ── Autonomy ─────────────────────────────────────────────
  else if (CH5 == 2000) {
    if (!auto_active) {
      auto_active = true;
      auto_start_time = millis();
      stopAllThrusters();
      delay(500);
      publishMode("AUTO");
    }
    if (millis() - auto_start_time <= AUTO_TIMEOUT) {
      Auto();  // thruster CSV only
    } else {
      stopAllThrusters();
    }
  }
  // ── Manual RF ─────────────────────────────────────────────
  else if (CH5 == 1000) {
    first_count = true;
    auto_active = false;
    publishMode("MANUAL");

    CH1 = readChannel(0, 1300, 1700, 1500);
    CH2 = readChannel(1, 1300, 1700, 1500);
    CH3 = readChannel(2, 1300, 1700, 1500);
    CH4 = readChannel(3, 1300, 1700, 1500);

    RF_MAN(CH1, CH2, CH3, CH4);
  }
}
