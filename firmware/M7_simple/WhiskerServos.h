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
  int minAngle = -90, maxAngle = 90;  // logical range; commands outside it are clamped
  bool ready = false, active = false;
  bool holding = false;  // keep the pulse on past MOVE_MS (gripper clamped on an object) until release
  uint32_t started = 0, lastSequence = 0;

  void disablePin() {
    ledcDetach(pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    ready = active = holding = false;
  }
  void begin() {
    ready = ledcAttach(pin, FREQUENCY_HZ, RESOLUTION);
    if (ready && !ledcWrite(pin, 0)) disablePin();
  }
  bool move(int angle, bool hold = false) {
    if (!ready || angle < -90 || angle > 90) return false;
    angle = constrain(angle, minAngle, maxAngle);
    const unsigned degrees = 90 + (reversed ? -angle : angle);
    const uint32_t pulseUs = MIN_PULSE_US + (degrees * (MAX_PULSE_US - MIN_PULSE_US) + 90) / 180;
    const uint32_t duty = (pulseUs * (1UL << RESOLUTION) + 10000) / 20000;
    if (!ledcWrite(pin, duty)) { disablePin(); return false; }
    started = millis();
    active = true;
    holding = hold;
    return true;
  }
  void stop() {  // no pulse: the servo goes limp (also the release of a hold)
    if (active && !ledcWrite(pin, 0)) disablePin();
    active = holding = false;
  }
};

// Logical zero is the center pulse. Web /servo mask bit i selects arms[i].
// 0, 1: gripper left GPIO8 / right GPIO3 (right mirrored for paired motion).
//       GPIO8 (grip) is limited to -70..-20 deg, GPIO3 (lift) to 30..90 deg (team setting 2026-12-08).
// 2, 3: whisker left GPIO9 / right GPIO11 (GPIO11 reversed: +90 and -90 swapped).
constexpr int COUNT = 4;
static Servo arms[COUNT] = {{8, false, -70, -20}, {3, true, 30, 90}, {9, false}, {11, true}};
}
