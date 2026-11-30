#pragma once
#include <Arduino.h>

namespace WhiskerServos {
constexpr uint32_t MOVE_MS = 450;
constexpr uint32_t FREQUENCY_HZ = 50;
constexpr uint8_t RESOLUTION = 14;
constexpr uint32_t MIN_PULSE_US = 500;
constexpr uint32_t MAX_PULSE_US = 2500;

struct Servo {
  uint8_t pin;
  bool reversed;
  bool ready = false, active = false;
  uint32_t started = 0, lastSequence = 0;

  void disablePin() {
    ledcDetach(pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    ready = active = false;
  }
  void begin() {
    ready = ledcAttach(pin, FREQUENCY_HZ, RESOLUTION);
    if (ready && !ledcWrite(pin, 0)) disablePin();
  }
  bool move(int angle) {
    if (!ready || angle < -90 || angle > 90) return false;
    const unsigned degrees = 90 + (reversed ? -angle : angle);
    const uint32_t pulseUs = MIN_PULSE_US + (degrees * (MAX_PULSE_US - MIN_PULSE_US) + 90) / 180;
    const uint32_t duty = (pulseUs * (1UL << RESOLUTION) + 10000) / 20000;
    if (!ledcWrite(pin, duty)) { disablePin(); return false; }
    started = millis();
    active = true;
    return true;
  }
  void stop() {
    if (active && !ledcWrite(pin, 0)) disablePin();
    active = false;
  }
};

// Logical zero is the center pulse. Mirror the right arm for paired motion.
static Servo arms[2] = {{8, false}, {3, true}};
}
