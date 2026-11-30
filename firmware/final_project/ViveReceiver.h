#pragma once
#include <Arduino.h>

// Pulse widths and J/Y, K/X mapping follow the MEAM 510 Vive510 starter.
// Capture sync and sweep on edges so searching for a station never blocks driving.
namespace ViveReceiver {
constexpr int PIN = 10;
constexpr uint32_t FRESH_US = 120000;
constexpr uint32_t MIN_COORD = 1000, MAX_COORD = 8000;

struct Decoder {
  bool haveRise = false;
  uint32_t rise = 0, syncEnd = 0;
  char axis = 0;
  uint16_t x = 0, y = 0;
  uint32_t xTime = 0, yTime = 0;

  void ARDUINO_ISR_ATTR edge(bool high, uint32_t now) volatile {
    if (high) { rise = now; haveRise = true; return; }
    if (!haveRise) return;
    haveRise = false;
    const uint32_t width = now - rise;
    if (width > 50) {
      axis = 0;
      if (width <= 140) {
        const bool j = width < 75 || (width > 85 && width < 95) ||
                       (width > 106 && width < 117) || (width > 127 && width < 137);
        axis = j ? 'Y' : 'X';
        syncEnd = now;
      }
      return;
    }
    const uint32_t coord = rise - syncEnd;
    if (coord >= MIN_COORD && coord <= MAX_COORD) {
      if (axis == 'X') { x = coord; xTime = now; }
      if (axis == 'Y') { y = coord; yTime = now; }
    }
    axis = 0;  // Each sync pulse belongs to one sweep.
  }

  void expire(uint32_t now) volatile {
    if (now - xTime >= FRESH_US) x = 0;
    if (now - yTime >= FRESH_US) y = 0;
    if (now - syncEnd > MAX_COORD + 50) axis = 0;
  }
};

static volatile Decoder receiver;
static void ARDUINO_ISR_ATTR onEdge() {
  const uint32_t now = micros();
  receiver.edge(digitalRead(PIN) == HIGH, now);
}
static void begin() {
  pinMode(PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN), onEdge, CHANGE);
}
static void snapshot(uint16_t &x, uint16_t &y) {
  noInterrupts();  // ESP32-S2: take both axes from one instant.
  receiver.expire(micros());
  x = receiver.x;
  y = receiver.y;
  interrupts();
}
}
