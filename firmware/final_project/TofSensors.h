#pragma once
#include <Adafruit_VL53L0X.h>
#include <Wire.h>

namespace TofSensors {
enum Position : uint8_t { FRONT, LEFT, RIGHT, COUNT };
constexpr uint8_t pins[COUNT] = {6, 15, 7};
constexpr uint8_t addresses[COUNT] = {0x31, 0x30, 0x32};
constexpr uint32_t BUS_HZ = 100000;
constexpr int OFFLINE = -2, NO_READING = -1;
constexpr int WEAK_RETURN = -3;  // VL53L0X range status 2: signal below threshold
Adafruit_VL53L0X sensors[COUNT];
bool started[COUNT] = {};
int distanceMm[COUNT] = {OFFLINE, OFFLINE, OFFLINE};
// Display the driver's latest sample independently of the wall controller.
struct RawSample {
  int mm = NO_READING;
  int status = -1;
};
RawSample raw[COUNT];
uint32_t lastSampleMs[COUNT] = {};

inline uint8_t probe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

inline void holdAllInReset() {
  for (uint8_t pin : pins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  delay(100);
}

inline void begin() {
  delay(100); // Match the tested startup sequence after Wire.begin().
  constexpr Position bootOrder[] = {LEFT, FRONT, RIGHT};
  for (Position i : bootOrder) {
    digitalWrite(pins[i], HIGH);
    delay(100);
    if (sensors[i].begin(0x29, false, &Wire) && sensors[i].setAddress(addresses[i])) {
      delay(20);
      started[i] = probe(addresses[i]) == 0 && sensors[i].startRangeContinuous(100);
    }
    if (started[i]) {
      distanceMm[i] = NO_READING;
    } else {
      digitalWrite(pins[i], LOW);
      delay(100); // Isolate a failed device before releasing the next one at 0x29.
    }
    Serial.printf("# ToF GPIO%u 0x%02X %s\n", pins[i], addresses[i], started[i] ? "ready" : "offline");
  }
}

inline void service() {
  static uint32_t lastPollMs = 0;
  static unsigned next = 0;
  const uint32_t now = millis();
  if (now - lastPollMs < 30) return;
  lastPollMs = now;
  const unsigned i = next;
  next = (next + 1) % COUNT;
  if (!started[i]) return;

  auto &sensor = sensors[i];
  if (!sensor.isRangeComplete()) {
    if (now - lastSampleMs[i] >= 500) {
      distanceMm[i] = NO_READING;
      raw[i] = {};
    }
    return;
  }
  if (sensor.Status != VL53L0X_ERROR_NONE) {
    distanceMm[i] = OFFLINE;
    raw[i] = {};
    return;
  }
  const uint16_t mm = sensor.readRangeResult();
  lastSampleMs[i] = now;
  if (sensor.Status != VL53L0X_ERROR_NONE) {
    distanceMm[i] = OFFLINE;
    raw[i] = {};
  }
  else {
    const uint8_t status=sensor.readRangeStatus();
    raw[i] = {mm == 0xffff ? NO_READING : int(mm), status};
    distanceMm[i] = status==0 ? int(mm) : (status==2 ? WEAK_RETURN : NO_READING);
  }
}
}
