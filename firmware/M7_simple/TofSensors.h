#pragma once
#include <Adafruit_VL53L0X.h>
#include <Wire.h>

namespace TofSensors {
enum Position : uint8_t { FRONT, RIGHT_REAR, RIGHT_FRONT, COUNT };
constexpr uint8_t pins[COUNT] = {6, 15, 7};
constexpr uint8_t addresses[COUNT] = {0x31, 0x30, 0x32};
constexpr uint32_t BUS_HZ = 100000;
constexpr int OFFLINE = -2, NO_READING = -1;
Adafruit_VL53L0X sensors[COUNT];
bool started[COUNT] = {};
int distanceMm[COUNT] = {OFFLINE, OFFLINE, OFFLINE};
// Display the driver's latest sample independently of the wall controller.
struct RawSample {
  int mm = NO_READING;
  int status = -1;
};
// Any numeric range counts, whatever the status (2 = weak signal, 1 = sigma, 3 = min range):
// a weak return off a wall is still that wall. Out of range reads 8190+ and stays NO_READING.
// The sensor bottoms out near 5 mm: pressed against a wall it can read 0 (status 3). That is a
// wall touching the sensor, not "no wall": report it as 1 mm.
inline int controlDistance(const RawSample &sample) {
  if (sample.mm == 0 && sample.status >= 0 && sample.status <= 3) return 1;
  return sample.mm > 0 && sample.mm < 8190 ? sample.mm : NO_READING;
}
RawSample raw[COUNT];
uint32_t lastSampleMs[COUNT] = {};

inline bool frontWeakWithoutRange() {
  return distanceMm[FRONT] == NO_READING && raw[FRONT].status == 2;
}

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
  constexpr Position bootOrder[] = {RIGHT_REAR, FRONT, RIGHT_FRONT};
  for (Position i : bootOrder) {
    digitalWrite(pins[i], HIGH);
    delay(100);
    if (sensors[i].begin(0x29, false, &Wire) && sensors[i].setAddress(addresses[i])) {
      delay(20);
      // Timed ranging every 40 ms (about 25 Hz per sensor) instead of every 100 ms. The Adafruit
      // driver always uses timed mode: the period must stay above the ~33 ms timing budget
      // (0 stalls the sensor and gives no readings at all).
      started[i] = probe(addresses[i]) == 0 && sensors[i].startRangeContinuous(40);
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

// Every 10 ms, check all three sensors and read whichever has a finished measurement
// (before: one sensor per 30 ms, so each was read at most every 90 ms).
inline void serviceOne(unsigned i, uint32_t now);
inline void service() {
  static uint32_t lastPollMs = 0;
  const uint32_t now = millis();
  if (now - lastPollMs < 10) return;
  lastPollMs = now;
  for (unsigned i = 0; i < COUNT; ++i) serviceOne(i, now);
}

inline void serviceOne(unsigned i, uint32_t now) {
  if (!started[i]) return;

  auto &sensor = sensors[i];
  if (!sensor.isRangeComplete()) {
    if (now - lastSampleMs[i] >= 500) {
      distanceMm[i] = NO_READING;
      raw[i] = {};
    }
    return;
  }
  // A single I2C error (motor noise at full PWM) used to mark the sensor OFFLINE at once, and the
  // route stops on the first OFFLINE sample. Keep the last good sample instead; only an error that
  // lasts 300 ms marks it OFFLINE (the route also stops when a sample is older than 350 ms).
  auto ioError = [&]() {
    if (now - lastSampleMs[i] >= 300) {
      distanceMm[i] = OFFLINE;
      raw[i] = {};
    }
  };
  if (sensor.Status != VL53L0X_ERROR_NONE) { ioError(); return; }
  const uint16_t mm = sensor.readRangeResult();
  if (sensor.Status != VL53L0X_ERROR_NONE) {
    ioError();
  }
  else {
    lastSampleMs[i] = now;
    const uint8_t status=sensor.readRangeStatus();
    raw[i] = {mm < 8190 ? int(mm) : NO_READING, status};  // 0 kept: touching (see controlDistance)
    distanceMm[i] = controlDistance(raw[i]);
  }
}
}
