// Offline test of ViveNav.h: a simple differential-drive car with motor ramp, coasting, tyre slip
// in turns, Vive noise / delay / bad frames, field walls and one box. Not a physics model: it checks
// the logic, the turn signs and the path round the ramp.
// Build: g++ -std=c++17 -O2 -static nav_sim.cpp -o nav_sim.exe ; run: nav_sim.exe [trace case]
#include "../ViveNav.h"
#include <cstdlib>
#include <vector>

using namespace ViveNav;

static double rnd() { return rand() / (RAND_MAX + 1.0); }
static double noise(double s) { return s * (rnd() + rnd() + rnd() - 1.5) * 1.15; }

// Inverse of the floor fit: field (u, v) -> Vive x / y in us.
static void toVive(double u, double v, int& x, int& y) {
  const double* m = H;
  const double A = m[4] * m[8] - m[5] * m[7], B = -(m[3] * m[8] - m[5] * m[6]), C = m[3] * m[7] - m[4] * m[6];
  const double det = m[0] * A + m[1] * B + m[2] * C;
  const double i[9] = {A / det, -(m[1] * m[8] - m[2] * m[7]) / det, (m[1] * m[5] - m[2] * m[4]) / det,
                       B / det, (m[0] * m[8] - m[2] * m[6]) / det, -(m[0] * m[5] - m[2] * m[3]) / det,
                       C / det, -(m[0] * m[7] - m[1] * m[6]) / det, (m[0] * m[4] - m[1] * m[3]) / det};
  const double w = i[6] * u + i[7] * v + i[8], a = (i[0] * u + i[1] * v + i[2]) / w, b = (i[3] * u + i[4] * v + i[5]) / w;
  x = int(std::lround(std::atan(a) * 8333.3 / PI_ + 4067));
  y = int(std::lround(std::atan(b) * 8333.3 / PI_ + 4067));
}

struct Box { double u0, v0, u1, v1; };
constexpr double RAMP_TOP_BIAS_M = 0.05;   // Vive reads u this much low on the ramp top (see the Vive window below)
// beaconHz 25 / 662: the page's beacon run. The board drives to (tu, tv), the page turns the car left on the
// spot until the IR receiver has read the beacon, then the board scores: 662 Hz high goal, 25 Hz low goal;
// side 0 = the nearer end (blue when the car is in the far half), 1 = red, 2 = blue.
struct Case { const char* name; double u, v, deg, tu, tv; Box box; int goal = -1; double told = 1000; bool wall = false; int beaconHz = 0; int side = 0; bool farEnd = false; };
// Beacon in the middle of the field (team, 2026-12-09). IR receiver along the nose; its half angle of view is
// not measured: SIM_IR_FOV_DEG, default 15. 25 Hz needs three whole periods in view (120..160 ms), 662 Hz 6 ms.
constexpr double BEACON_AT_U = FIELD_W / 2, BEACON_AT_V = FIELD_L / 2;   // told: start heading given to the car (deg), 1000 = none

static bool inBox(const Box& b, double u, double v) { return u > b.u0 && u < b.u1 && v > b.v0 && v < b.v1; }
// Front ToF: distance from the claw tip along the heading to a wall, the ramp side or the box.
// up: the car is on the ramp (high-goal cases), so the ramp itself is not in the way of the beam.
static int frontRange(double au, double av, double th, const Box& box, bool up = false) {
  const double su = au + 0.14 * std::cos(th), sv = av + 0.14 * std::sin(th);
  for (double r = 0; r < 1.2; r += 0.005) {
    const double u = su + r * std::cos(th), v = sv + r * std::sin(th);
    if (u < 0 || u > FIELD_W || v < 0 || v > FIELD_L || inBox(box, u, v) || (!up && onRamp({u, v})) || inGoal({u, v})) return int(r * 1000) + 1;
  }
  return -1;
}

// Right ToF: sensor at (ahead, 0.107 to the right) of the axle, beam to the right, 300 mm range, 3 mm noise.
static int sideRange(double au, double av, double th, double ahead, const Box& box, bool up = false, double maxR = 0.30) {
  const double c = std::cos(th), s = std::sin(th), su = au + ahead * c + 0.107 * s, sv = av + ahead * s - 0.107 * c;
  for (double r = 0; r < maxR; r += 0.002) {
    const double u = su + r * s, v = sv - r * c;
    if (u < 0 || u > FIELD_W || v < 0 || v > FIELD_L || inBox(box, u, v) || (!up && onRamp({u, v})) || inGoal({u, v}))
      return int(r * 1000 + noise(3)) + 1;
  }
  return -1;
}

int main(int argc, char** argv) {
  const int trace = argc > 1 ? atoi(argv[1]) : -1;
  const Box none = {0, 0, 0, 0};
  const std::vector<Case> cases = {
    {"start C1 pocket -> far open floor", 0.25, 0.18, 0, 1.20, 3.00, none},
    {"start C1 pocket -> C4 pocket", 0.25, 0.18, 0, 0.30, 3.50, none},
    {"start C1 pocket -> mid floor", 0.25, 0.18, 0, 1.20, 1.80, none},
    {"open floor -> near target behind", 1.10, 1.00, 90, 1.00, 0.80, none},
    {"facing the wall at start", 1.30, 0.20, -90, 0.90, 2.50, none},
    {"target next to the rail", 1.20, 3.00, 180, 0.70, 2.80, none},
    {"box in the way", 0.25, 0.18, 0, 1.10, 3.30, {0.85, 2.60, 1.15, 2.90}},
    {"C4 pocket -> C1 pocket", 0.30, 3.48, 0, 0.20, 0.15, none},
    {"small correction only", 1.20, 2.00, 45, 1.24, 2.05, none},
    {"past both high goals", 0.90, 1.00, 90, 0.90, 2.80, none},
    {"C1 pocket -> behind the far goal", 0.25, 0.18, 0, 0.85, 2.70, none},
    {"target beside a goal", 1.30, 0.60, 90, 1.05, 1.55, none},
    {"car test 5: to the right wall", 0.72, 2.59, -90, 1.30, 0.60, none},
    {"score red low goal from the start", 0.25, 0.18, 0, 0, 0, none, 0},
    {"score blue low goal from the start", 0.25, 0.18, 0, 0, 0, none, 1},
    {"score red from mid floor", 1.20, 1.80, 90, 0, 0, none, 0},
    {"score blue from right in front", 0.75, 3.20, -90, 0, 0, none, 1},
    {"red high goal from the start", 0.25, 0.18, 0, 0, 0, none, 2},
    {"blue high goal from the start", 0.25, 0.18, 0, 0, 0, none, 3},
    {"red high goal from mid floor", 1.20, 1.80, 90, 0, 0, none, 2},
    {"blue high goal from the far pocket", 0.60, 3.45, 180, 0, 0, none, 3},
    {"red high goal from on the ramp", 0.26, 0.42, 90, 0, 0, none, 2},
    {"blue high goal from on the ramp", 0.26, 0.42, 90, 0, 0, none, 3},
    {"red high goal from the ramp top, past it", 0.30, 2.40, -90, 0, 0, none, 2},
    {"told heading: red high from the centre", 1.15, 1.83, -90, 0, 0, none, 2, -90},
    {"told heading: blue high from the centre", 1.15, 1.83, 90, 0, 0, none, 3, 90},
    {"told heading: red low from the centre", 1.15, 1.83, -90, 0, 0, none, 0, -90},
    {"told heading: blue low from the centre", 1.15, 1.83, 90, 0, 0, none, 1, 90},
    {"told heading 20 deg off: red high", 1.15, 1.83, -70, 0, 0, none, 2, -90},
    {"told heading the wrong way round: red low", 1.15, 1.83, 90, 0, 0, none, 0, -90},
    {"centre line, near end: red low", 0.78, 0.90, -90, 0, 0, none, 0, -90},
    {"centre line, near end: red high", 0.78, 0.90, -90, 0, 0, none, 2, -90},
    {"centre line, far end: blue low", 0.78, 2.80, 90, 0, 0, none, 1, 90},
    {"centre line, far end: blue high", 0.78, 2.80, 90, 0, 0, none, 3, 90},
    {"centre line, far end across: red low", 0.78, 2.80, -90, 0, 0, none, 0, -90},
    {"centre line, far end across: red high", 0.78, 2.80, -90, 0, 0, none, 2, -90},
    {"centre line, near end across: blue high", 0.78, 0.90, 90, 0, 0, none, 3, 90},
    {"red high from the red low goal, nose to the wall", 0.80, 0.30, -90, 0, 0, none, 2, -90},
    {"red high from there, nose to the ramp, told the wall", 0.80, 0.20, 180, 0, 0, none, 2, -90},
    {"red low from there, nose up the field, told the wall", 0.80, 0.40, 90, 0, 0, none, 0, -90},
    {"blue high from the blue low goal, nose to the ramp, told the wall", 0.72, 3.45, 180, 0, 0, none, 3, 90},
    {"exam start: red high, floor near half, nose to the near wall", 1.00, 1.00, -90, 0, 0, none, 2, -90},
    {"exam start by the right wall: red high", 1.30, 0.90, -90, 0, 0, none, 2, -90},
    {"exam start: blue high, floor far half, nose to the far wall", 1.00, 2.70, 90, 0, 0, none, 3, 90},
    {"exam start 10 deg off: red high", 1.00, 1.00, -100, 0, 0, none, 2, -90},
    {"team photo: far half, nose to the far wall, red high, told the near wall", 1.06, 2.45, 90, 0, 0, none, 2, -90},
    {"car test 02:15: near half, nose to the far wall, red high, told the near wall", 0.99, 0.82, 90, 0, 0, none, 2, -90},
    {"far half, nose to the far wall, blue high, told right", 1.06, 2.45, 90, 0, 0, none, 3, 90},
    {"near half, nose to the near wall, blue high, told the far wall", 1.00, 1.00, -90, 0, 0, none, 3, 90},
    {"car test 02:40: red low from beside the blue high goal", 1.06, 2.04, -90, 0, 0, none, 0, -90},
    {"red low, in line, near half", 0.85, 1.10, -90, 0, 0, none, 0, -90},
    {"red low, 20 cm off the line, near half", 1.02, 1.10, -90, 0, 0, none, 0, -90},
    {"blue low from beside the red high goal", 1.06, 1.60, 90, 0, 0, none, 1, 90},
    {"blue low, in line, far half", 0.75, 2.60, 90, 0, 0, none, 1, 90},
    {"from the wall follower: red high, on the ramp beside it", 0.26, 1.40, -90, 0, 0, none, 2, -90, true},
    {"from the wall follower: red high, stopped 6 cm late", 0.26, 1.34, -95, 0, 0, none, 2, -90, true},
    {"from the wall follower: blue high", 0.30, 2.06, -90, 0, 0, none, 3, -90, true},
    {"from the wall follower: red low, along the near wall", 0.77, 0.26, 0, 0, 0, none, 0, 0, true},
    {"from the wall follower: red low, stopped 5 cm late, 8 deg off", 0.82, 0.26, 8, 0, 0, none, 0, 0, true},
    {"from the wall follower: blue low, along the far wall", 0.755, 3.35, 180, 0, 0, none, 1, 180, true},
    {"fixed start: blue low goal, nose to the red end, red low", 0.87, 3.40, -90, 0, 0, none, 0, -90},
    {"fixed start, on the goal line: red low", 0.72, 3.40, -90, 0, 0, none, 0, -90},
    {"fixed start 8 deg off: red low", 0.87, 3.40, -98, 0, 0, none, 0, -90},
    {"fixed start, on the goal line, 25 cm out: red low", 0.715, 3.25, -90, 0, 0, none, 0, -90},
    {"car test 04:00 start (Vive read 0.61, the ToF 0.66..0.79): red low", 0.67, 3.455, -90, 0, 0, none, 0, -90},
    {"car test 04:00 start, 4 cm further back: red low", 0.67, 3.495, -90, 0, 0, none, 0, -90},
    {"car test 04:00 start, 10 deg to the right wall: red low", 0.67, 3.455, -80, 0, 0, none, 0, -90},
    {"start at (0.68, 3.30): red low", 0.68, 3.30, -90, 0, 0, none, 0, -90},
    {"fixed start, on the goal line, 8 deg to the ramp: red low", 0.715, 3.35, -98, 0, 0, none, 0, -90},
    {"fixed start, box on the right wall: red low", 0.87, 3.40, -90, 0, 0, {1.30, 2.80, 1.524, 3.10}, 0, -90},
    {"beacon: red low goal to midfield", 0.80, 0.40, 90, 1.27, 1.90, none, -1, 90},
    {"beacon: blue low goal to midfield", 0.72, 3.20, -90, 1.27, 1.90, none, -1, -90},
    {"beacon run from the blue low goal: 25 Hz, nearer end", 0.72, 3.40, -90, 1.27, 1.90, none, -1, -90, false, 25, 0},
    {"beacon run from the blue low goal: 662 Hz, nearer end", 0.72, 3.40, -90, 1.27, 1.90, none, -1, -90, false, 662, 0},
    {"beacon run from the blue low goal: 25 Hz, red", 0.72, 3.40, -90, 1.27, 1.90, none, -1, -90, false, 25, 1},
    {"beacon run from the blue low goal: 662 Hz, red", 0.72, 3.40, -90, 1.27, 1.90, none, -1, -90, false, 662, 1},
    // Touching the beacon by Vive alone (TA, 2026-12-09: driving into the beacon counts). Beacon taken at the field centre.
    {"beacon touch: blue low goal -> 35 cm right of the centre", 0.72, 3.40, -90, 1.11, 1.83, none, -1, -90},
    {"beacon touch: blue low goal -> 25 cm right of the centre", 0.72, 3.40, -90, 1.01, 1.83, none, -1, -90},
    {"beacon touch: blue low goal -> 15 cm right of the centre", 0.72, 3.40, -90, 0.91, 1.83, none, -1, -90},
    {"beacon touch: blue low goal -> the centre itself", 0.72, 3.40, -90, 0.762, 1.829, none, -1, -90},
    // Beacon read at the start (team, 2026-12-09): the car stands at the blue low goal, nose to the near wall,
    // reads the beacon there, then 25 Hz: straight on to the red low goal; 662 Hz: turn, up the ramp, high goal.
    {"beacon read at the start, 25 Hz: red low", 0.72, 3.40, -90, 0, 0, none, 0, -90},
    {"beacon read at the start, 662 Hz: red high", 0.72, 3.40, -90, 0, 0, none, 2, -90},
    {"beacon read at the start, 662 Hz: red high, 8 deg off", 0.72, 3.40, -98, 0, 0, none, 2, -90},
    {"beacon read at the start, 662 Hz: red high, 5 cm back", 0.70, 3.45, -85, 0, 0, none, 2, -90},
    {"beacon read at the start, 662 Hz: blue high", 0.72, 3.40, -90, 0, 0, none, 3, -90},
    // Team photo 2026-12-09: the car beside the blue tray, about 0.6 m from the beacon, nose at it. The heading
    // told is the bearing to the beacon as the page works it out (the beacon's place is an estimate).
    {"beacon read beside the blue tray, 25 Hz: red low", 1.31, 2.42, -118, 0, 0, none, 0, -118},
    {"beacon read beside the blue tray, 25 Hz: red low, told 18 deg off", 1.31, 2.42, -118, 0, 0, none, 0, -100},
    {"beacon read beside the blue tray, 25 Hz: red low, told 18 deg off the other way", 1.31, 2.42, -118, 0, 0, none, 0, -136},
    {"beacon read beside the blue tray, 662 Hz: red high", 1.31, 2.42, -118, 0, 0, none, 2, -118},
    {"beacon read beside the blue tray, 662 Hz: red high, told 18 deg off", 1.31, 2.42, -118, 0, 0, none, 2, -100},
    {"beacon read beside the blue tray, 662 Hz: red high, told 18 deg off the other way", 1.31, 2.42, -118, 0, 0, none, 2, -136},
    {"beacon read beside the blue tray, no heading told: red low", 1.31, 2.42, -118, 0, 0, none, 0},
    {"beacon read beside the blue tray, no heading told: red high", 1.31, 2.42, -118, 0, 0, none, 2},
    {"beacon read 0.4 m from it, 25 Hz: red low", 1.28, 2.10, -137, 0, 0, none, 0, -137},
    {"beacon read 0.4 m from it, 662 Hz: red high", 1.28, 2.10, -137, 0, 0, none, 2, -137},
    // Car test 2026-12-09 16:40: started here square, nose to the near wall; it turned a dozen times at the
    // point in front of the goal, the heading estimate went wrong and it drove off to the right long wall.
    {"car test 16:00 start, beside the beacon (seen 11 cm to the right): red low", 1.06, 1.71, -90, 0, 0, {0.74, 1.72, 0.845, 1.94}, 0, -90},
    {"car test 16:40 start: red low", 1.10, 2.34, -90, 0, 0, none, 0, -90},
    // Beacon run, 662 Hz (team, 2026-12-09): to the C3-C4 end, up the ramp there, along it to the red high goal.
    {"beacon area, nose to the near wall: red high by the far ramp end", 1.10, 2.34, -90, 0, 0, none, 2, -90, false, 0, 0, true},
    {"beacon area, 5 deg off: red high by the far ramp end", 1.15, 2.30, -85, 0, 0, none, 2, -90, false, 0, 0, true},
    {"beacon area after a turn of 140 deg: red high by the far ramp end", 1.10, 2.34, 130, 0, 0, none, 2, 125, false, 0, 0, true},
    {"beacon area, nose to the near wall: red high by the near ramp end (as before)", 1.10, 2.34, -90, 0, 0, none, 2, -90},
    {"car test 16:40 start, 5 deg off: red low", 1.10, 2.34, -85, 0, 0, none, 0, -90},
    {"car test 16:40 start, 5 deg off the other way: red low", 1.10, 2.34, -95, 0, 0, none, 0, -90},
    // Beacon find (team, 2026-12-10): from the blue side, nose to the near wall, by Vive to the reading
    // 3500 / 4250 = (1.064, 1.918), 13 cm in front of the tray faces.
    {"beacon find point from the blue side", 1.10, 3.20, -90, 1.064, 1.918, none, -1, -90},
    {"beacon find point from the blue side, right lane", 1.25, 3.30, -90, 1.064, 1.918, none, -1, -90},
    {"beacon find point from in front of the blue low goal", 0.72, 3.30, -90, 1.064, 1.918, none, -1, -90},
    {"beacon find point from the blue side, 5 deg off", 1.10, 3.20, -85, 1.064, 1.918, none, -1, -90},
    {"beacon find point from the blue side, 5 deg off the other way", 1.10, 3.20, -95, 1.064, 1.918, none, -1, -90},
    // Beacon score, 662 Hz (team, 2026-12-10): from the find point by Vive to the reading 1727 / 4233 =
    // (1.002, 3.481) at the C3-C4 wall, there square to that wall (nose to the near wall), then the high goal
    // by the far ramp end.
    {"find point to the C3-C4 point, nose to the near wall", 1.064, 1.918, -90, 1.002, 3.481, none, -1, -90},
    {"find point to the C3-C4 point, after a turn of 140 deg", 1.064, 1.918, 130, 1.002, 3.481, none, -1, 125},
    {"find point to the C3-C4 point, nose at the trays", 1.064, 1.918, 180, 1.002, 3.481, none, -1, 180},
    // The same legs from 11 cm farther out from the trays (1.17, 1.918): room for the tail to turn.
    {"11 cm farther out to the C3-C4 point, nose to the near wall", 1.17, 1.918, -90, 1.002, 3.481, none, -1, -90},
    {"11 cm farther out to the C3-C4 point, after a turn of 140 deg", 1.17, 1.918, 130, 1.002, 3.481, none, -1, 125},
    {"11 cm farther out to the C3-C4 point, nose at the trays", 1.17, 1.918, 180, 1.002, 3.481, none, -1, 180},
    {"11 cm farther out: red low, nose to the near wall", 1.17, 1.918, -90, 0, 0, none, 0, -90},
    {"11 cm farther out: red low, after a turn of 140 deg", 1.17, 1.918, 130, 0, 0, none, 0, 125},
    {"find point: red low, nose to the near wall", 1.064, 1.918, -90, 0, 0, none, 0, -90},
    {"find point: red low, after a turn of 140 deg", 1.064, 1.918, 130, 0, 0, none, 0, 125},
    {"find point: red high by the far ramp end, nose to the near wall", 1.064, 1.918, -90, 0, 0, none, 2, -90, false, 0, 0, true},
    {"find point: red high by the far ramp end, after a turn of 140 deg", 1.064, 1.918, 130, 0, 0, none, 2, 125, false, 0, 0, true},
    {"find point: red high by the far ramp end, nose at the trays", 1.064, 1.918, 180, 0, 0, none, 2, 180, false, 0, 0, true},
    {"find point: red high by the near ramp end, nose to the near wall", 1.064, 1.918, -90, 0, 0, none, 2, -90},
    {"find point: red high by the near ramp end, after a turn of 140 deg", 1.064, 1.918, 130, 0, 0, none, 2, 125},
    // Team, 2026-12-10: after the turn that finds the beacon the heading is not known; by Vive alone.
    {"no heading told, find point at -90 deg: to the C3-C4 point", 1.064, 1.918, -90, 1.002, 3.481, none},
    {"no heading told, find point at -90 deg: red low", 1.064, 1.918, -90, 0, 0, none, 0},
    {"no heading told, find point at -90 deg: red high", 1.064, 1.918, -90, 0, 0, none, 2},
    {"no heading told, find point at 130 deg: to the C3-C4 point", 1.064, 1.918, 130, 1.002, 3.481, none},
    {"no heading told, find point at 130 deg: red low", 1.064, 1.918, 130, 0, 0, none, 0},
    {"no heading told, find point at 130 deg: red high", 1.064, 1.918, 130, 0, 0, none, 2},
    {"no heading told, find point at 180 deg: to the C3-C4 point", 1.064, 1.918, 180, 1.002, 3.481, none},
    {"no heading told, find point at 180 deg: red low", 1.064, 1.918, 180, 0, 0, none, 0},
    {"no heading told, find point at 180 deg: red high", 1.064, 1.918, 180, 0, 0, none, 2},
    {"no heading told, find point at 40 deg: to the C3-C4 point", 1.064, 1.918, 40, 1.002, 3.481, none},
    {"no heading told, find point at 40 deg: red low", 1.064, 1.918, 40, 0, 0, none, 0},
    {"no heading told, find point at 40 deg: red high", 1.064, 1.918, 40, 0, 0, none, 2},
    {"no heading told, find point at -20 deg: to the C3-C4 point", 1.064, 1.918, -20, 1.002, 3.481, none},
    {"no heading told, find point at -20 deg: red low", 1.064, 1.918, -20, 0, 0, none, 0},
    {"no heading told, find point at -20 deg: red high", 1.064, 1.918, -20, 0, 0, none, 2},
    {"C3-C4 point squared: red high by the far ramp end", 1.002, 3.481, -90, 0, 0, none, 2, -90, false, 0, 0, true},
    {"C3-C4 point 10 deg off: red high by the far ramp end", 1.02, 3.45, -80, 0, 0, none, 2, -90, false, 0, 0, true},
    {"C3-C4 point 10 deg off the other way: red high by the far ramp end", 0.98, 3.45, -100, 0, 0, none, 2, -90, false, 0, 0, true},
  };
  int index = 0, good = 0;
  for (const Case& c : cases) {
    srand(1234 + index);
    Controller nav;
    int tx, ty;
    toVive(c.tu, c.tv, tx, ty);
    const char* refused = nullptr;
    if (c.goal >= 0) nav.startScore(0, c.goal, c.told != 1000, rad(c.told), c.farEnd); else refused = c.told != 1000 ? nav.startField(0, c.tu, c.tv, true, rad(c.told)) : nav.start(0, tx, ty);
    if (c.wall) nav.fromWall = true;
    if (refused) { printf("%d %-36s refused: %s\n", index++, c.name, refused); continue; }
    // Truth: axle position, heading, wheel speeds; applied PWM with the board's ramp.
    double th = rad(c.deg), au = c.u + CHIP_BACK_M * std::cos(th), av = c.v + CHIP_BACK_M * std::sin(th);
    double speed[2] = {0, 0}, applied[2] = {0, 0}, pauseUntil[2] = {0, 0}, edgeFrac[2] = {0, 0};
    int target[2] = {0, 0}, lastSign[2] = {0, 0};
    std::vector<Pt> chipLog;            // chip truth every ms, for the Vive delay
    double minRampGap = 9;
    int goalHits = 0;
    uint32_t ms = 0, viveNext = 95;
    int dL = 0, dR = 0, vx = 0, vy = 0;
    bool viveNew = false, done = false;
    const char* status = "";
    int goal = c.goal, phase = 0;       // beacon run: 0 drive to midfield, 1 rest, 2 turn and listen, 3 rest, 4 score
    uint32_t phaseMs = 0, pollNext = 0, viewMs = 0, needMs = 0, midMs = 0, readMs = 0;
    long cnt[2] = {0, 0}, firstTurn = 0;
    bool viewing = false, seen = false, noBeacon = false;
    int spinDir = 1;                    // 1 left, -1 right: the short way to the middle of the field (page script)
    double toldDeg = 1000, thSpin0 = 0, midErr = 0, toldErr = 0, spinDeg = 0;
    const double irFov = rad(getenv("SIM_IR_FOV_DEG") ? atof(getenv("SIM_IR_FOV_DEG")) : 15);
    for (; ms < (c.beaconHz ? 130000u : 70000u) && !done; ++ms) {
      const double dt = 0.001;
      if (phase == 1 && ms - phaseMs >= 600) {
        phase = 2; phaseMs = ms; firstTurn = cnt[1] - cnt[0]; thSpin0 = th; pollNext = ms + 150;
        if (!getenv("SIM_BEACON_LEFT") && toldDeg != 1000 && wrap(std::atan2(BEACON_AT_V - nav.pv, BEACON_AT_U - nav.pu) - rad(toldDeg)) < 0) spinDir = -1;
      }
      if (phase == 2) {                 // page: 'L' at 70 % (178), /state every 150 ms or so
        target[0] = -178 * spinDir; target[1] = 178 * spinDir;
        const double off = wrap(std::atan2(BEACON_AT_V - av, BEACON_AT_U - au) - th);
        if (std::fabs(off) > irFov) viewing = false;
        else if (!viewing) { viewing = true; viewMs = ms; needMs = c.beaconHz == 25 ? 120 + uint32_t(rnd() * 40) : 6; }
        else if (ms - viewMs >= needMs) seen = true;        // the board keeps the last confirmed frequency
        if (ms >= pollNext) {
          pollNext = ms + 150;
          if (seen) { phase = 3; phaseMs = ms; readMs = ms; target[0] = target[1] = 0; }
          else if (ms - phaseMs >= 20000) { noBeacon = true; target[0] = target[1] = 0; break; }
        }
      }
      if (phase == 3 && ms - phaseMs >= 600) {              // wheels at rest: heading = midfield heading + the turn by the encoders
        const double turned = (cnt[1] - cnt[0] - firstTurn) / 4115.0 * 360;
        spinDeg = (th - thSpin0) * 180 / PI_;
        const bool blue = c.side == 2 || (c.side == 0 && av - CHIP_BACK_M * std::sin(th) > FIELD_L / 2);
        goal = (c.beaconHz == 662 ? 2 : 0) + (blue ? 1 : 0);
        const double head = toldDeg == 1000 ? 1000 : std::round(wrap(rad(toldDeg + turned)) * 180 / PI_);
        toldErr = head == 1000 ? 0 : wrap(rad(head) - th) * 180 / PI_;
        nav.startScore(ms, goal, head != 1000, rad(head));
        phase = 4; dL = dR = 0; viveNew = false;
        if (index == trace) printf("%6u beacon read after turning %.0f deg; encoders say %.0f; goal %d, heading told %.0f, true %.0f\n", ms, spinDeg, turned, goal, head, wrap(th) * 180 / PI_);
      }
      if (ms % 10 == 0)                 // serviceMotors: ramp 4 per 10 ms up, 16 down, pause before reversing
        for (int i = 0; i < 2; ++i) {
          double want = target[i];
          const int ws = (want > 0) - (want < 0), as = (applied[i] > 0) - (applied[i] < 0);
          if (as && ws && as != ws) want = 0;
          if (!as && ws && lastSign[i] && ws != lastSign[i] && ms < pauseUntil[i]) want = 0;
          const bool slowing = as && ((want > 0) - (want < 0)) == as && std::fabs(want) < std::fabs(applied[i]);
          const double stepMax = slowing ? 16 : 4, before = applied[i];
          applied[i] += clampd(want - applied[i], -stepMax, stepMax);
          if (before != 0 && applied[i] == 0) pauseUntil[i] = ms + 250;
          if (applied[i] != 0) lastSign[i] = applied[i] > 0 ? 1 : -1;
        }
      for (int i = 0; i < 2; ++i) {     // wheel speed: dead band 30 PWM, 0.23 m/s at 255, 80 ms lag
        const double a = std::fabs(applied[i]), wantSpeed = a < 30 ? 0 : 0.23 * (a - 30) / 225 * (applied[i] > 0 ? 1 : -1);
        speed[i] += (wantSpeed - speed[i]) * dt / 0.08;
        edgeFrac[i] += speed[i] * dt / M_PER_EDGE;
        const int e = int(edgeFrac[i]);
        edgeFrac[i] -= e;
        (i ? dR : dL) += e;
        cnt[i] += e;
      }
      // Truth motion: real track 0.1657 m with 30% slip in turns (encoders over-read the turn by ~18%).
      const double om = (speed[1] - speed[0]) / 0.1657 * 0.7, vel = 0.5 * (speed[0] + speed[1]);
      const double thOld = th;
      th += om * dt;
      double nu = au + vel * std::cos(th) * dt, nv = av + vel * std::sin(th) * dt;
      nu = clampd(nu, 0.11, FIELD_W - 0.11);
      nv = clampd(nv, 0.11, FIELD_L - 0.11);
      {   // The claw tip (0.143 m ahead of the axle) cannot go into a wall, except into a low-goal opening:
          // a move or turn that takes it further in does not happen (the wheels slip).
        auto depth = [](double u, double v) {
          auto open = [&](int k) { return std::fabs(u - LOW_GOALS[k].u) < 0.10; };
          double f = std::fmax(0.0, std::fmax(-u, u - FIELD_W));
          if (v < 0) f = std::fmax(f, open(0) && v > -0.08 ? 0.0 : -v);
          if (v > FIELD_L) f = std::fmax(f, open(1) && v < FIELD_L + 0.08 ? 0.0 : v - FIELD_L);
          return f;
        };
        if (depth(nu + 0.143 * std::cos(th), nv + 0.143 * std::sin(th)) >
            depth(au + 0.143 * std::cos(thOld), av + 0.143 * std::sin(thOld)) + 1e-9) { nu = au; nv = av; th = thOld; }
      }
      if (inBox({c.box.u0 - 0.11, c.box.v0 - 0.11, c.box.u1 + 0.11, c.box.v1 + 0.11}, nu, nv)) { nu = au; nv = av; }
      // On the ramp top the rail stops the car where it stood at the marks (chip u about 0.35): before the
      // gripper opens the car pushes against it, which is no collision.
      if (goal >= 2 && au < RAMP_U - 0.107 && av > RAMP_V0 && av < RAMP_V1 && nu > 0.36 + CHIP_BACK_M) { nu = au; nv = av; }
      // High-goal cases drive on the ramp (wheels inside its edge); from the floor its side still stops the car.
      const bool onTop = goal >= 2 && nu < RAMP_U - 0.107 && (au < RAMP_U - 0.107 || av <= RAMP_V0 - 0.11 || av >= RAMP_V1 + 0.11);
      if (!onTop && nu < RAMP_U + 0.11 && nv > RAMP_V0 - 0.11 && nv < RAMP_V1 + 0.11) {   // hits the ramp side
        minRampGap = 0; nu = au; nv = av;
      }
      if (!onTop && nu < GOAL_U + 0.11 && ((nv > GOAL_A0 - 0.11 && nv < GOAL_A1 + 0.11) || (nv > GOAL_B0 - 0.11 && nv < GOAL_B1 + 0.11))) {
        goalHits = 1; nu = au; nv = av;                                          // hits a high goal
      }
      au = nu; av = nv;
      const Pt chip = {au - CHIP_BACK_M * std::cos(th), av - CHIP_BACK_M * std::sin(th)};
      chipLog.push_back(chip);
      if (goal < 2 && chip.v > RAMP_V0 && chip.v < RAMP_V1) minRampGap = std::fmin(minRampGap, chip.u - RAMP_U - 0.107);
      if (ms == viveNext) {             // one Vive window every 95 ms, 60 ms old, 3 mm noise, 6% bad frames
        viveNext += 95;
        const Pt old = chipLog[chipLog.size() > 60 ? chipLog.size() - 60 : 0];
        // On the ramp the chip is above the floor and the floor fit reads u low. 2026-12-09: against the rail
        // (true chip u about 0.35 in this model) the car read 0.247, so 10 cm on the ramp top, less on the slopes.
        const double height = onRamp(old) ? clampd(std::fmin(old.v - RAMP_V0, RAMP_V1 - old.v) / 0.8, 0, 1) : 0;
        toVive(old.u - RAMP_TOP_BIAS_M * height + noise(0.003), old.v + noise(0.003), vx, vy);
        const double r = rnd();
        if (r < 0.03) { const int t = vx; vx = vy; vy = t; }
        else if (r < 0.06) vy = vx;
        else if (r < 0.10) vx = vy = 0;
        viveNew = true;
      }
      if (ms % 20 == 0 && (phase == 0 || phase == 4)) {
        const bool up = goal >= 2 && onRamp({au, av});
        const Output out = nav.step({ms, viveNew, uint16_t(vx), uint16_t(vy), frontRange(au, av, th, c.box, up), dL, dR,
                                     sideRange(au, av, th, 0.03, c.box, up), sideRange(au, av, th, -0.11, c.box, up),
                                     frontRange(au, av, th, c.box, up), sideRange(au, av, th, 0.03, c.box, up, 0.80),
                                     sideRange(au, av, th, -0.11, c.box, up, 0.80)});
        viveNew = false; dL = dR = 0;
        if (!out.left && !out.right) applied[0] = applied[1] = 0;   // the board cuts both wheels at once
        target[0] = out.left; target[1] = out.right;
        limitPwm(target[0], target[1], nav.dock && !nav.high);   // as the board does
        done = out.done;
        if (index == trace && (out.status != status || ms % 500 == 0))
          printf("%6u chip %.3f %.3f th %6.1f | est %.3f %.3f th %6.1f | pwm %4d %4d | %s\n", ms, chip.u, chip.v,
                 th * 180 / PI_, nav.pu, nav.pv, wrap(nav.th) * 180 / PI_, out.left, out.right, out.status);
        status = out.status;
        if (done && c.beaconHz && phase == 0) {             // at midfield: the page takes over
          done = false; phase = 1; phaseMs = midMs = ms;
          midErr = std::hypot(chip.u - c.tu, chip.v - c.tv);
          toldDeg = nav.headingKnown ? wrap(nav.th) * 180 / PI_ : 1000;
          target[0] = target[1] = 0;
          if (index == trace) printf("%6u at midfield, %.0f mm off, heading %.0f (true %.0f)\n", ms, midErr * 1000, toldDeg, wrap(th) * 180 / PI_);
        }
      }
    }
    const Pt chip = chipLog.back();
    double err = std::hypot(chip.u - c.tu, chip.v - c.tv);
    bool ok = done && err <= 0.05 && minRampGap > 0 && !goalHits;
    if (goal >= 2) {   // high goal: on the pose (+-4 cm along the rail), nose towards the rail
      const LowGoal g = HIGH_GOALS[goal - 2];
      err = std::fabs(chip.v - g.v);
      ok = done && nav.atGoal && err <= g.side + 0.01 && std::fabs(wrap(th - g.th)) < rad(15) && std::fabs(chip.u - RAMP_TOP_BIAS_M - g.u) < 0.06 &&
           minRampGap > 0 && !goalHits;
    } else if (goal >= 0) {   // scoring: sideways error at the opening, nose towards the wall
      const LowGoal g = LOW_GOALS[goal];
      err = std::fabs(chip.u - g.u);
      ok = done && nav.atGoal && err <= g.side + 0.005 && std::fabs(wrap(th - g.th)) < rad(15) && std::fabs(chip.v - g.v) < 0.12 &&
           minRampGap > 0 && !goalHits;
    }
    if (c.beaconHz && (noBeacon || phase != 4)) ok = false;
    good += ok;
    if (c.beaconHz) {
      static const char* names[4] = {"red low", "blue low", "red high", "blue high"};
      if (noBeacon) printf("   beacon: at midfield after %.1f s (%.0f mm off), no reading in 20 s of turning\n", midMs / 1000.0, midErr * 1000);
      else if (phase == 4)
        printf("   beacon: at midfield after %.1f s (%.0f mm off), read after %.1f s (turned %.0f deg), heading told %.0f deg off, then the %s goal; total %.1f s\n",
               midMs / 1000.0, midErr * 1000, readMs / 1000.0, spinDeg, toldErr, names[goal], ms / 1000.0);
      else printf("   beacon: did not get to the reading (phase %d)\n", phase);
    }
    printf("%d %-36s %s  true error %5.1f mm  time %5.1f s  ramp gap %5.1f cm  adjusts %d avoids %d  %s[%s]\n", index, c.name,
           ok ? "OK  " : "FAIL", err * 1000, ms / 1000.0, minRampGap > 8 ? 99.0 : minRampGap * 100, nav.attempts, nav.avoids,
           goalHits ? "HIT A GOAL " : "", nav.text);
    ++index;
  }
  printf("%d of %d cases within 5 cm\n", good, int(cases.size()));
  return 0;
}
