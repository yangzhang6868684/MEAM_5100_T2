// ESP32-S2-SOLO-2: Vive digital OUT -> GPIO10, common GND. Serial: 115200.
#include <Arduino.h>

constexpr uint8_t VIVE_PIN = 10;
constexpr uint32_t MIN_COORD_US = 1000, MAX_COORD_US = 8000;
constexpr uint32_t FRESH_US = 120000;

// Only the interrupt handler writes these between reports.
volatile uint32_t edges = 0, syncs = 0, shortPulses = 0, rejected = 0;
volatile bool haveRise = false;
volatile uint32_t riseAt = 0, syncEnd = 0;
volatile char pendingAxis = 0;
volatile uint32_t x = 0, y = 0, xAt = 0, yAt = 0;

void ARDUINO_ISR_ATTR onViveEdge() {
  const uint32_t now = micros();
  edges = edges + 1;
  if (digitalRead(VIVE_PIN) == HIGH) {
    riseAt = now;
    haveRise = true;
    return;
  }
  if (!haveRise) return;
  haveRise = false;
  const uint32_t width = now - riseAt;

  // Match the sync-width bands and axis mapping used by the Final sketch.
  if (width > 50) {
    pendingAxis = 0;
    if (width <= 140) {
      syncs = syncs + 1;
      const bool ySync = width < 75 || (width > 85 && width < 95) ||
                         (width > 106 && width < 117) || (width > 127 && width < 137);
      pendingAxis = ySync ? 'Y' : 'X';
      syncEnd = now;
    }
    return;
  }

  shortPulses = shortPulses + 1;
  const char axis = pendingAxis;
  pendingAxis = 0;
  if (!axis) return;
  const uint32_t coord = riseAt - syncEnd;
  if (coord < MIN_COORD_US || coord > MAX_COORD_US) {
    rejected = rejected + 1;
    return;
  }
  if (axis == 'X') {
    x = coord;
    xAt = now;
  } else {
    y = coord;
    yAt = now;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(VIVE_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(VIVE_PIN), onViveEdge, CHANGE);
  Serial.println("Vive GPIO10 test. X and Y are sweep times in microseconds.");
}

void loop() {
  static uint32_t lastReport = 0;
  const uint32_t nowMs = millis();
  if (nowMs - lastReport < 1000) {
    delay(1);
    return;
  }
  lastReport = nowMs;
  noInterrupts();  // Single-core S2: snapshot input and clear window counters together.
  const uint32_t now = micros();
  const uint32_t e = edges, s = syncs, p = shortPulses, r = rejected;
  edges = 0;
  syncs = 0;
  shortPulses = 0;
  rejected = 0;
  if (now - xAt >= FRESH_US) x = 0;
  if (now - yAt >= FRESH_US) y = 0;
  if (now - syncEnd > MAX_COORD_US + 50) pendingAxis = 0;
  const uint32_t currentX = x, currentY = y;
  interrupts();

  const char* status;
  if (currentX && currentY) status = "LOCKED";
  else if (currentX) status = "X ONLY";
  else if (currentY) status = "Y ONLY";
  else if (!e) status = "NO EDGES";
  else if (!s) status = "NO SYNC";
  else if (!p) status = "SYNC ONLY";
  else status = "NO FRESH PAIR";
  Serial.printf("GPIO10 | edges=%lu sync=%lu short=%lu rejected=%lu | X=%lu Y=%lu us | %s\n",
                (unsigned long)e, (unsigned long)s, (unsigned long)p, (unsigned long)r,
                (unsigned long)currentX, (unsigned long)currentY, status);
}
