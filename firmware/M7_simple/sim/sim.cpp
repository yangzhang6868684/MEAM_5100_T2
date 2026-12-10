// Offline check of SimpleWall.h on the ITERATION_017 field model.
// Plant, start poses, gates and contact test follow ITERATION_017/sweep.cpp, so the
// counts are comparable with SimulationResults/M7Scan018-study (363 starts per profile:
// right gap 50..150 mm x heading -16..+16 deg).
//
// Build: g++ -std=c++17 -O2 -static sim.cpp -o sim.exe
// Usage: sim.exe                      summary for profiles 0..17
//        sim.exe <profile>            one line per trial
//        sim.exe <profile> <gap> <deg> trace CSV of one run
#include "scene.hpp"
#include "../SimpleWall.h"
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <algorithm>

struct Result {
  std::string outcome;
  int gates = 0, corners = 0;
  double seconds = 0, x = 0, y = 0, firstCorner = -1;
  std::string detail;
};

// Optional: SIM_FRONT_TILT_DEG=5 tilts the front ToF down (sim-only, to test a remount).
static double frontTiltRad() {
  const char* v = std::getenv("SIM_FRONT_TILT_DEG");
  return v ? std::atof(v) * pi / 180 : 0;
}

// Optional: SIM_ENC_SCALE=0.6 makes the real encoder give 0.6x the edges the firmware assumes
// (wrong edges/rev or wheel radius, or pivot scrub). Optional: SIM_RF_OFFSET_MM adds a fixed
// error to the right-front reading (mounting yaw or offset).
static double envOr(const char* name, double fallback) {
  const char* v = std::getenv(name);
  return v ? std::atof(v) : fallback;
}
// Optional: SIM_LAPS=2 requires two consecutive laps (the firmware keeps running).
Result trial(int prof, int gap, int angle, bool trace) {
  Profile f = profile(prof);
  f.frontTilt = frontTiltRad();
  const double encScale = envOr("SIM_ENC_SCALE", 1.0);
  const int rfOffset = int(envOr("SIM_RF_OFFSET_MM", 0));
  const int lapsWanted = int(envOr("SIM_LAPS", 1));
  const int sideCap = int(envOr("SIM_SIDE_CAP_MM", SimpleWall::WALL_MAX_MM));
  const int dead = int(envOr("SIM_DEAD", 0));
  int laps = 0;
  Scene scene(f);
  scene.scenario(prof);
  const double h = angle * pi / 180;
  double y = gap * .001 - min((front + f.extra) * sin(h), (rear - f.extra) * sin(h)) - (cy - halfw - f.extra) * cos(h);
  if (f.protrusion) {
    double low = (front + .021) * sin(h) + (cy + f.protrusion * (halfw - .018)) * cos(h) - .020;
    y = max(y, gap * .001 - low);
  }
  Pose p{startX, y, h}, start = p;
  SimpleWall::Controller c;
  c.start(0);
  int lastSign[2]{}, zero[2]{-500, -500}, ap[2]{}, gate = 0, stamp = 0, frontStamp = -1;
  double countAcc[2]{}, vel[2]{};
  long counts[2]{}, prevCounts[2]{};
  Samples ranges{-1, -1, -1};
  double prevPolar = atan2(p.y - L / 2, p.x - W / 2), winding = 0;
  const int samples = std::max(1, f.ms / 20);
  const double quantum = 2 * pi * .04 / 823.1;
  Result r;
  r.outcome = "timeout";
  if (trace) printf("s,x,y,h_deg,front,rf,rr,pwm_l,pwm_r,state,corners,est_heading_deg,status\n");
  for (int k = 0; k < 30000; k++) {  // 600 s, as the board's route timeout
    const int ms = k * 20;
    r.seconds = k * dt;
    if (k % samples == 0) { ranges = scene.scan(p, k); stamp = ms; }
    // As on the board: front up to 300 mm, right sensors up to WALL_MAX_MM (SIM_SIDE_CAP_MM overrides).
    auto cap = [](int mm) { return mm > 0 && mm <= 300 ? mm : -1; };
    auto side = [sideCap](int mm) { return mm > 0 && mm <= sideCap ? mm : -1; };
    const int dL = int(counts[0] - prevCounts[0]), dR = int(counts[1] - prevCounts[1]);
    prevCounts[0] = counts[0];
    prevCounts[1] = counts[1];
    const int rfSeen = ranges[1] > 0 ? std::max(1, ranges[1] + rfOffset) : ranges[1];
    // SIM_DEAD=1: front ToF offline, 2: right-rear offline, 3: both (the board passes -1 and goes on).
    SimpleWall::Input in{uint32_t(ms), dead & 1 ? -1 : cap(ranges[0]), side(rfSeen), dead & 2 ? -1 : side(ranges[2]),
                         (dead & 1) || stamp != frontStamp, dL, dR};
    frontStamp = stamp;
    const auto out = c.step(in);
    r.detail = out.status;
    if (c.corners >= 1 && r.firstCorner < 0) r.firstCorner = r.seconds;
    if (out.done) {
      r.outcome = laps + 1 >= lapsWanted && gate >= 5 && winding > 5.0 ? "lap" : "early_stop";
      break;
    }
    // Board behaviour: an all-zero target cuts the PWM at once.
    if (!out.left && !out.right && (ap[0] || ap[1])) { ap[0] = ap[1] = 0; zero[0] = zero[1] = ms; }
    const double grade = f.flat ? 0 : slope(p) * sin(p.h);
    for (int i = 0; i < 2; i++) {
      int target = i ? out.right : out.left;
      if (target * lastSign[i] < 0 && (ap[i] || ms - zero[i] < 250)) target = 0;  // 250 ms pause before reversing
      const int old = ap[i];
      ap[i] += clamp(target - ap[i], -8, 8);  // 4 PWM per 10 ms on the board
      if (!ap[i] && old) zero[i] = ms;
      if (ap[i]) lastSign[i] = ap[i] > 0 ? 1 : -1;
      const double want = ap[i] / 255. * baseSpeed * f.gain * (1 + (i ? 1 : -1) * f.skew) * clamp(1 - .95 * grade, .8, 1.2);
      vel[i] += .24 * (want - vel[i]);
      countAcc[i] += vel[i] * dt / quantum * encScale;
      counts[i] = lround(countAcc[i]);
    }
    if (trace && k % 5 == 0)
      printf("%.2f,%.4f,%.4f,%.1f,%d,%d,%d,%d,%d,%d,%d,%.1f,%s\n", r.seconds, p.x, p.y, p.h * 180 / pi, ranges[0], ranges[1],
             ranges[2], ap[0], ap[1], int(c.state), c.corners, c.heading * 180 / pi, out.status);
    Pose old = p;
    move(p, vel[0] * (1 - (prof >= 2 ? .009 : 0)), vel[1] * (1 - (prof >= 2 ? .013 : 0)));  // slip after counting
    Pose mid{(old.x + p.x) / 2, (old.y + p.y) / 2, old.h + wrap(p.h - old.h) / 2};
    if (scene.contact(p) || scene.contact(mid)) { r.outcome = "contact"; break; }
    const double polar = atan2(p.y - L / 2, p.x - W / 2);
    winding += wrap(polar - prevPolar);
    prevPolar = polar;
    if (gate == 0 && p.x > .78 && p.y > .62) gate++;
    if (gate == 1 && p.x > .78 && p.y > 1.50) gate++;
    if (gate == 2 && p.x > .70 && p.y > 2.28) gate++;
    if (gate == 3 && p.x < rampW - .04 && p.y > L - inset) gate++;
    if (gate == 4 && p.x < rampW && p.y < .75) gate++;
    if (gate == 5 && winding > 5.75 && std::hypot(p.x - start.x, p.y - start.y) < .25) {
      if (++laps >= lapsWanted) { r.outcome = "lap"; break; }
      gate = 0;
      winding = 0;
    }
  }
  if (trace) printf("# outcome %s at %.2f s, gates %d\n", r.outcome.c_str(), r.seconds, gate);
  r.gates = gate;
  r.corners = c.corners;
  r.x = p.x;
  r.y = p.y;
  return r;
}

int main(int argc, char** argv) {
  if (argc == 4) { trial(atoi(argv[1]), atoi(argv[2]), atoi(argv[3]), true); return 0; }
  std::vector<int> profiles;
  const bool perTrial = argc == 2;
  if (perTrial) profiles.push_back(atoi(argv[1]));
  else for (int p = 0; p <= 17; ++p) profiles.push_back(p);
  if (perTrial) puts("profile,gap_mm,angle_deg,outcome,gates,corners,s,first_corner_s,x,y,status");
  else puts("profile,trials,lap,contact,early_stop,timeout,laps_60s,median_lap_s,ref_100mm_0deg,ref_s");
  for (int prof : profiles) {
    int n = 0, lap = 0, contact = 0, early = 0, timeout = 0, fast = 0;
    std::vector<double> times;
    Result ref;
    for (int gap = 50; gap <= 150; gap += 10)
      for (int angle = -16; angle <= 16; angle++) {
        Result r = trial(prof, gap, angle, false);
        ++n;
        if (r.outcome == "lap") { ++lap; times.push_back(r.seconds); if (r.seconds <= 60) ++fast; }
        else if (r.outcome == "contact") ++contact;
        else if (r.outcome == "early_stop") ++early;
        else ++timeout;
        if (gap == 100 && angle == 0) ref = r;
        if (perTrial)
          printf("%d,%d,%d,%s,%d,%d,%.2f,%.2f,%.3f,%.3f,%s\n", prof, gap, angle, r.outcome.c_str(), r.gates, r.corners,
                 r.seconds, r.firstCorner, r.x, r.y, r.detail.c_str());
      }
    if (!perTrial) {
      std::sort(times.begin(), times.end());
      const double median = times.empty() ? 0 : times[times.size() / 2];
      printf("%d,%d,%d,%d,%d,%d,%d,%.2f,%s,%.2f\n", prof, n, lap, contact, early, timeout, fast, median, ref.outcome.c_str(),
             ref.seconds);
    }
  }
}
