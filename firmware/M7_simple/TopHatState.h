#pragma once
#include <stdint.h>

constexpr uint32_t TOPHAT_PERIOD_MS = 500;
constexpr uint32_t TOPHAT_BENCH_MS = 15000;

// Bench-only counter. Time subtraction remains valid across millis() wrap.
struct TestStamina {
  int points = 100;
  uint32_t exhaustedAt = 0;

  void reset() { points = 100; }
  void tick(uint32_t now) {
    if (points == 0 && now - exhaustedAt >= TOPHAT_BENCH_MS) reset();
  }
  void receive(uint32_t now) {
    tick(now);
    if (points > 0 && --points == 0) exhaustedAt = now;
  }
};

struct DriveActions {
  char direction = 'S';
  uint32_t pending = 0;

  constexpr void acceptDirection(char next) {
    if (next != direction) {
      direction = next;
      ++pending;
    }
  }

  constexpr void manualStop() {
    direction = 'S';
    ++pending;
  }

  constexpr uint32_t takeWindow() {
    const uint32_t result = pending;
    pending = 0;
    return result;
  }
};

// Only a fresh successful exchange can permit a new manual arm.
struct TopHatState {
  int sp = -1;
  bool bench = false;
  uint32_t zeroAt = 0;
  uint32_t sampledAt = 0;
  bool writeOK = false;

  constexpr void observe(uint32_t now, bool sent, int received) {
    sp = received;
    sampledAt = now;
    writeOK = sent;
    if (sp == 0 && !bench) {
      bench = true;
      zeroAt = now;
    } else if (bench && sent && sp > 0 && now - zeroAt >= TOPHAT_BENCH_MS) {
      bench = false;
    }
  }

  constexpr uint32_t remainingMs(uint32_t now) const {
    const uint32_t elapsed = now - zeroAt;
    return bench && elapsed < TOPHAT_BENCH_MS ? TOPHAT_BENCH_MS - elapsed : 0;
  }

  // Team rule 2026-12-09: only an SP of 0 read from the TopHat stops the car, and then for the 15 s bench.
  // No reply at all (I2C link down, sp < 0) does not stop it.
  constexpr bool stoppedBySp(uint32_t now) const { return sp == 0 || remainingMs(now) > 0; }

  constexpr bool permitsDrive(uint32_t now) const {
    return writeOK && sp > 0 && !bench && now - sampledAt < 2 * TOPHAT_PERIOD_MS;
  }
};

constexpr uint8_t packetReportByte(uint64_t packets) {
  return packets > UINT8_MAX ? UINT8_MAX : static_cast<uint8_t>(packets);
}
