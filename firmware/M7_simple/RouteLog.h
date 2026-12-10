#pragma once
#include <stdint.h>

namespace RouteLog {
// At most 60 s per run. Reserve an extra slot for the exact stop event.
struct Row {
  uint32_t ms, frontAge, leftAge;
  int16_t front,left,pwmL,pwmR;
  const char* leg;
  const char* reason;
  int16_t right;
  uint32_t rightAge;
  uint16_t viveX, viveY;             // raw Vive reading (us), 0 = no lock
  int16_t navU, navV, navTh, navTu, navTv;   // Vive run: estimated chip position (mm), heading (deg), target (mm)
};
constexpr unsigned CAPACITY=604;
static Row rows[CAPACITY];
static unsigned count=0;
static bool active=false;
static uint32_t startMs=0, sampleMs=0, runId=0;
inline void begin(uint32_t now,uint32_t id) {
  runId=id;
  count=0; active=true; startMs=now; sampleMs=now-100;
}
}
