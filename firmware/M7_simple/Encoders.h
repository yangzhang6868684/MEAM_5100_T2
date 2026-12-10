#pragma once
// Wheel encoders: left GPIO4, right GPIO21, A-phase rising edges (Lab 4.2.2 wiring).
// One phase cannot tell direction, so each edge takes the sign of the PWM direction
// last applied to that wheel (set from serviceMotors through direction()).
#include <Arduino.h>

namespace Encoders {
constexpr int PINS[2] = {4, 21};
static volatile int32_t signedCount[2] = {}, rawEdges[2] = {}, signs[2] = {};
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR pulse(void* arg) {
  const unsigned wheel = (uintptr_t)arg;
  portENTER_CRITICAL_ISR(&mux);
  rawEdges[wheel] = rawEdges[wheel] + 1;
  signedCount[wheel] = signedCount[wheel] + signs[wheel];
  portEXIT_CRITICAL_ISR(&mux);
}

inline void begin() {
  for (unsigned i = 0; i < 2; ++i) {
    pinMode(PINS[i], INPUT_PULLUP);
    attachInterruptArg(PINS[i], pulse, (void*)(uintptr_t)i, RISING);
  }
}

inline void direction(int wheel, int sign) {
  portENTER_CRITICAL(&mux);
  signs[wheel] = sign;
  portEXIT_CRITICAL(&mux);
}

inline void read(int32_t* signedOut, int32_t* rawOut) {
  portENTER_CRITICAL(&mux);
  for (int i = 0; i < 2; ++i) {
    if (signedOut) signedOut[i] = signedCount[i];
    if (rawOut) rawOut[i] = rawEdges[i];
  }
  portEXIT_CRITICAL(&mux);
}
}  // namespace Encoders
