#pragma once
#include <Adafruit_VL53L0X.h>
#include <Wire.h>

namespace TofSensors {
constexpr uint8_t pins[] = {7, 15};
constexpr uint8_t addresses[] = {0x30, 0x31};
constexpr int OFFLINE = -2, NO_READING = -1;
constexpr int WEAK_RETURN = -3;  // VL53L0X range status 2: signal below threshold
Adafruit_VL53L0X sensors[2];
bool started[2] = {};
int distanceMm[2] = {OFFLINE, OFFLINE};
uint32_t lastSampleMs[2] = {};

inline uint8_t probe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

inline void begin() {
  // The unused third sensor may still be wired to the shared default address.
  pinMode(6, OUTPUT_OPEN_DRAIN);
  digitalWrite(6, LOW);
  for (uint8_t pin : pins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  delay(10);
  for (unsigned i = 0; i < 2; ++i) {
    if (probe(0x29) == 2 && probe(addresses[i]) == 2) {
      digitalWrite(pins[i], HIGH);
      delay(10);
      started[i] = probe(0x29) == 0 && sensors[i].begin(addresses[i], false, &Wire)
                && probe(addresses[i]) == 0 && probe(0x29) == 2
                && sensors[i].startRangeContinuous(100);
    }
    if (started[i]) {
      distanceMm[i] = NO_READING;
    } else {
      digitalWrite(pins[i], LOW);
      delay(10);
    }
    Serial.printf("# ToF GPIO%u 0x%02X %s\n", pins[i], addresses[i], started[i] ? "ready" : "offline");
  }
}

inline void service() {
  static uint32_t lastPollMs = 0;
  static unsigned next = 0;
  const uint32_t now = millis();
  if (now - lastPollMs < 50) return;
  lastPollMs = now;
  const unsigned i = next;
  next ^= 1;
  if (!started[i]) return;

  auto &sensor = sensors[i];
  if (!sensor.isRangeComplete()) {
    if (now - lastSampleMs[i] >= 500) distanceMm[i] = NO_READING;
    return;
  }
  if (sensor.Status != VL53L0X_ERROR_NONE) {
    distanceMm[i] = OFFLINE;
    return;
  }
  const uint16_t mm = sensor.readRangeResult();
  lastSampleMs[i] = now;
  if (sensor.Status != VL53L0X_ERROR_NONE) distanceMm[i] = OFFLINE;
  else {
    const uint8_t status=sensor.readRangeStatus();
    distanceMm[i] = status==0 ? int(mm) : (status==2 ? WEAK_RETURN : NO_READING);
  }
}
}
