#pragma once
#include <Arduino.h>
#include "driver/gpio.h"

// Vive (Lighthouse v1) on GPIO10, timed by the RMT peripheral instead of a GPIO interrupt.
// With Wi-Fi on, the single-core ESP32-S2 answers pin interrupts tens of microseconds late,
// which broke the 10 us J/K pulse-width decoding (x read as y, frequent "SYNC_ONLY").
// RMT timestamps every edge in hardware, so Wi-Fi no longer matters.
//
// The S2 RMT only finishes a capture after the line is idle for longer than its idle limit, and
// a Vive signal never idles (gaps are < 8.33 ms). So each capture is time-sliced: listen for
// WINDOW_MS, then disable the pin input; the line reads 0, the capture ends IDLE_US later and
// holds every pulse with its exact timing. Decoding follows the MEAM510 vive510 rules:
// pulse > 50 us is a sync (> 140 us is bad), a shorter pulse is the sweep, and the coordinate
// is sweep rise - sync fall. Each window reports the median x and y.
//
// Axis by alternation: the sync width (J = y, K = x) differs by only ~10 us between axes, so a
// few us of width error sends a sweep to the wrong axis (x/y swapped, or x = y). With one base
// station the axes strictly alternate, one sync every 8.33 ms. So each sync gets a slot number
// from its time, every sync's width votes on which axis the even slots are, and the majority
// decides the axis of all syncs in the window. A single misread width no longer matters.
// If two syncs share a slot (a second base station) or the vote ties, the width decides as before.
namespace ViveReceiver {
constexpr int PIN = 10;
constexpr uint32_t WINDOW_MS = 80;      // about 10 sweeps, 5 per axis
constexpr uint16_t IDLE_US = 9000;      // longer than any gap inside a Vive frame (8.33 ms)
constexpr uint32_t DRAIN_MS = 15;       // capture still open this long after gating = no edges
constexpr uint16_t MIN_COORD = 1000, MAX_COORD = 8000;
constexpr size_t SYMBOLS = 64;          // one RMT memory block
constexpr uint32_t SYNC_PERIOD_US = 8333;  // one sync per sweep, 120 sweeps per second

enum Status { NO_SIGNAL = 0, SYNC_ONLY = 1, RECEIVING = 2 };

static rmt_data_t buf[SYMBOLS];
static size_t received = 0;
static bool ready = false, gated = false;
static uint32_t phaseStart = 0;
static uint16_t x = 0, y = 0;
static uint8_t state = NO_SIGNAL;
static uint32_t frames = 0;             // counts decoded windows, so a reader can tell a new reading

static bool isJ(uint32_t w) {
  return w < 75 || (w > 85 && w < 95) || (w > 106 && w < 117) || (w > 127 && w < 137);
}

static uint16_t median(uint16_t *v, int n) {  // n is small (<= 16): insertion sort
  for (int i = 1; i < n; ++i)
    for (int j = i; j > 0 && v[j] < v[j - 1]; --j) { uint16_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
  return v[n / 2];
}

static void arm() {
  gpio_set_direction((gpio_num_t)PIN, GPIO_MODE_INPUT);
  received = SYMBOLS;
  rmtReadAsync(PIN, buf, &received);
  gated = false;
  phaseStart = millis();
}

// Decode one capture. The first and last pulses are skipped: gating can cut them short.
static void decode() {
  uint16_t xs[16], ys[16];
  int nx = 0, ny = 0, pulses = 0;
  uint32_t t = 0, lastFall = 0;
  char axis = 0;
  bool havePrev = false;
  // Flatten symbols into (level, duration) segments; a zero duration ends the capture.
  uint32_t riseT[2 * SYMBOLS], width[2 * SYMBOLS];
  int count = 0;
  for (size_t i = 0; i < received && i < SYMBOLS; ++i) {
    const uint16_t lv[2] = {buf[i].level0, buf[i].level1};
    const uint16_t du[2] = {buf[i].duration0, buf[i].duration1};
    bool end = false;
    for (int h = 0; h < 2; ++h) {
      if (du[h] == 0) { end = true; break; }
      if (lv[h]) { riseT[count] = t; width[count] = du[h]; ++count; }
      t += du[h];
    }
    if (end) break;
  }
  // Vote: slot = sync time / 8.33 ms; vote[v] counts syncs whose width says "even slots are axis v"
  // (v = 0 for Y/J, 1 for X/K). A slot used twice means more than one base station: no vote.
  int vote[2] = {0, 0};
  bool alternate = true;
  uint32_t t0 = 0, lastSlot = 0;
  bool firstSync = true;
  for (int k = 1; k + 1 < count; ++k) {
    const uint32_t w = width[k];
    if (w <= 50 || w > 140) continue;
    const uint32_t fall = riseT[k] + w;
    if (firstSync) t0 = fall;
    const uint32_t slot = (fall - t0 + SYNC_PERIOD_US / 2) / SYNC_PERIOD_US;
    if (!firstSync && slot == lastSlot) alternate = false;
    vote[(isJ(w) ? 0 : 1) ^ (slot & 1)]++;
    lastSlot = slot;
    firstSync = false;
  }
  if (vote[0] == vote[1]) alternate = false;
  const int evenAxis = vote[1] > vote[0] ? 1 : 0;

  for (int k = 1; k + 1 < count; ++k) {  // skip first and last pulse
    ++pulses;
    const uint32_t w = width[k], rise = riseT[k], fall = rise + w;
    if (w > 50) {                        // sync pulse
      if (w > 140) axis = 0;
      else if (alternate) axis = (evenAxis ^ (((fall - t0 + SYNC_PERIOD_US / 2) / SYNC_PERIOD_US) & 1)) ? 'X' : 'Y';
      else axis = isJ(w) ? 'Y' : 'X';
    } else if (axis && havePrev) {       // sweep pulse
      const uint32_t c = rise - lastFall;
      if (c >= MIN_COORD && c <= MAX_COORD) {
        if (axis == 'X' && nx < 16) xs[nx++] = c;
        if (axis == 'Y' && ny < 16) ys[ny++] = c;
      }
    }
    lastFall = fall;
    havePrev = true;
  }
  ++frames;
  if (nx && ny) { x = median(xs, nx); y = median(ys, ny); state = RECEIVING; }
  else { x = y = 0; state = count ? SYNC_ONLY : NO_SIGNAL; }
}

static void begin() {
  ready = rmtInit(PIN, RMT_RX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000) &&  // 1 tick = 1 us
          rmtSetRxMaxThreshold(PIN, IDLE_US);
  if (ready) arm();
}

static void service() {
  if (!ready) return;
  const uint32_t now = millis();
  if (rmtReceiveCompleted(PIN)) {  // finished: after gating, or a long natural gap
    decode();
    arm();
    return;
  }
  if (!gated && now - phaseStart >= WINDOW_MS) {
    gpio_set_direction((gpio_num_t)PIN, GPIO_MODE_DISABLE);  // input reads 0: line goes idle
    gated = true;
    phaseStart = now;
  } else if (gated && now - phaseStart >= DRAIN_MS) {
    // Capture never started (no edges at all): no light. Keep the same read waiting.
    x = y = 0;
    state = NO_SIGNAL;
    gpio_set_direction((gpio_num_t)PIN, GPIO_MODE_INPUT);
    gated = false;
    phaseStart = now;
  }
}

static uint8_t status() { return state; }
static void snapshot(uint16_t &outX, uint16_t &outY) { outX = x; outY = y; }
}
