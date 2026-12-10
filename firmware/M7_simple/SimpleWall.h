#pragma once
// Team 2 simple right-wall follower.
// Plain C++ with no Arduino calls: the board (M7_simple.ino) and the offline
// simulation (sim/sim.cpp) run this same file.
//
// Sensors: front ToF (GPIO6), right-front ToF (GPIO7), right-rear ToF (GPIO15),
// both right beams pointing to the right. Readings are mm, -1 = no usable reading.
// Steering sign: turn > 0 makes the right wheel faster (left turn).
//
// Who decides (team decision 2026-12-09): the right-front ToF comes first.
//   right-front: wall distance and steering, end of a surface (convex corner), end of every arc.
//                The run needs it; the board stops only when it is lost.
//   front:       only what is ahead (wall ahead -> left arc, too close -> back up, stall).
//   right-rear:  tail guard and "obstacle passed"; it steers only while the right-front has no wall.
// Front and right-rear may be missing (-1 all the time): the follower goes on by the right-front.
// Without the front a wall ahead is found only by bumping it (the board's wheel-stall check).
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace SimpleWall {

// ---------------- Tunable parameters ----------------
constexpr int    MAX_PWM          = 255;   // 8-bit PWM: 255 = 100% duty
constexpr int    CRUISE_PWM       = 255;   // straight driving (100% duty)
constexpr int    SLOW_PWM         = 180;   // when something is ahead within FRONT_SLOW_MM (was 255: no slow-down)
constexpr int    PIVOT_PWM        = 190;   // each wheel, opposite directions, in-place left turn (255 coasted 20-25 deg past)
constexpr double PIVOT_MAX_DEG    = 70;    // pivot after a backup turns at most this far (60 was too little: 4 backups at one corner)
constexpr double PIVOT_MIN_DEG    = 20;    // ... and at least this far
constexpr double PIVOT_TOTAL_DEG  = 80;    // all left turns at one obstacle + pivot: about one corner
// One obstacle: left turns (arc, nudge, backup, pivot) with less than OBSTACLE_GAP_MM of travel
// between them. Their sum stops at OBSTACLE_MAX_DEG; the follower steers back (run 8: 212 deg).
constexpr double OBSTACLE_MAX_DEG = 100;
constexpr double OBSTACLE_GAP_MM  = 400;
// Straight stall (run 8): wheels slip, encoders count 2.4 m, the front reading stays put.
constexpr double STALL_MM         = 200;   // encoder travel with ...
constexpr int    STALL_FRONT_MM   = 30;    // ... less front change than this: stuck, back up
constexpr double PIVOT_COAST_S    = 0.22;  // stop this early x turn rate (run 7: 20-25 deg coast at ~110 deg/s)
constexpr int    BACK_PWM         = 255;   // straight reverse during recovery
constexpr int    BACK_TAIL_PWM    = 150;   // left wheel while reversing with the tail near the right wall
constexpr int    TURN_MAX_PWM     = 70;    // steering limit while following (PD + bias)

constexpr int    TARGET_MM        = 150;   // wanted right ToF reading (sensor face to wall). 150 until 2026-12-08, then 200;
                                           // 150 again on 2026-12-09: the left side has no sensor and its front corner caught
constexpr int    WALL_MAX_MM      = 400;   // right readings farther than this are "no wall". 300 until the target went
                                           // from 150 to 200: with 100 mm to spare the wall was lost while settling
// The right-front is the follower's reference; the right-rear only tells when an obstacle is passed.
constexpr double KD_PWM_PER_MMPS  = 0.6;   // right-front rate damping (10 deg off a wall at 0.23 m/s ~ 40 mm/s)
constexpr uint32_t RF_RATE_WINDOW_MS = 150;  // rate measured over this long (ToF noise)
constexpr double RF_RATE_MAX      = 300;   // mm/s clamp against jumps
constexpr double RF_STEADY_MMPS   = 30;    // slower than this: parallel enough to learn / re-anchor
constexpr int    TOUCH_MM         = 10;    // both right readings at or under this: side pressed on the wall
constexpr int    SAME_WALL_MM     = 40;    // |rf-rr| above this: not one flat wall, the bias does not learn
constexpr int    ANGLE_MAX_MM     = 40;    // angle term limit (rf-rr clamped), about 60 PWM
constexpr double SEEK_AFTER_MM    = 100;   // no right wall for this far -> curve right to find it
constexpr int    SEEK_TURN_PWM    = 60;    // 255 / 135: radius about 0.5 m (30 = about 1.2 m, too weak in run 9)
constexpr double SEEK_MAX_DEG     = 30;    // seeking turns at most this far right of the course, then goes straight
                                           // (2026-12-08: it circled 190 deg to the right with a weak inner wheel)
constexpr int    PARALLEL_MM      = 12;    // |rf-rr| at or below this counts as parallel
constexpr int    RF_TRIM_MM       = 0;     // added to right-front: set to (rr - rf) read with the car parallel to a wall
constexpr double KP_PWM_PER_MM    = 0.4;   // distance error gain (0.6 weaved +-15 deg at 255 on the car)
constexpr double KA_PWM_PER_MM    = 1.5;   // (rf - rr) angle gain
constexpr double KH_PWM_PER_RAD   = 150;   // heading hold when no wall is seen
constexpr double CLEAR_MAX_DEG    = 25;    // steering never takes the car farther than this off course
constexpr int    STEADY_STEPS     = 50;    // 1 s of steady parallel following re-anchors the course
constexpr double REANCHOR_MAX_DEG = 20;    // ... only if within this of the expected course

// PI straight-line trim. The car pulls right (centre of mass), so a constant left bias is needed.
// The bias is the integral of the two-ToF wall error and is learned only on a clean wall.
// It is kept through corners and obstacles (it is a property of the car, not of the wall).
constexpr double KI_PER_S         = 0.5;   // bias grows by this x (PD steering) per second
constexpr double BIAS_MAX_PWM     = 50;

// Plan A (team decision 2026-12-06): boxes are part of the right-hand surface. The car keeps its
// right side on whatever surface is there: a surface ahead is a concave corner (left arc), a
// surface that ends on the right is a convex corner (right arc). A box sticking out of the wall is
// then left, right, right, left. No separate obstacle mode.

constexpr int    FRONT_SLOW_MM    = 300;
constexpr int    FRONT_TURN_MM    = 245;   // FRONT_VOTES fresh front readings below this start the arc
                                           // (2026-12-08: 23 cm lapped in 75 s; 30 cm lost the wall after the turn and circled; 24.5 cm on trial)
constexpr int    FRONT_VOTES      = 2;     // consecutive fresh front readings < FRONT_TURN_MM (~80 ms)
constexpr double CORNER_GAP_MM    = 200;   // travel after a corner before another corner may start
constexpr int    NEAR_MM          = 50;    // right-front below this nudges; right-rear below this: tail close
// Front too close: stop, back up, pivot. 50 until 2026-12-09: at full speed the car still ran on into the
// wall after the stop. A normal corner arc starts at FRONT_TURN_MM and its front reading stays above 120 mm.
constexpr int    FRONT_NEAR_MM    = 70;

constexpr double BACK_MM          = 70;    // reverse distance (encoders)
constexpr uint32_t BACK_MAX_MS    = 1200;
// Corner (team plan, 2026-12-06): arc left without stopping (outer right wheel ARC_OUTER_PWM, inner
// left ARC_INNER_PWM). The right-front ToF ends the arc. While turning it goes
//   1. up:   the beam swings off the old wall          (track the peak)
//   2. down: the beam sweeps onto the new wall / box   (fall RF_FALL_MM below the peak)
//   3. up:   past perpendicular, the car is parallel   (rise RF_RISE_MM above the minimum, or lost)
// and the arc ends at step 3; the heading there is the new wall direction.
// Tail swing (run 5): the axle is near the nose and the tail sticks out 177 mm, so a left arc swings
// the tail right by about 55-75 mm. With the right-rear under TAIL_CLEAR_MM the arc uses the gentle
// inner wheel (radius about 40 cm, tail swing about 20 mm); the old tight 0/255 arc is gone.
// Fallbacks: no right wall at all after NOWALL_MIN_DEG with the front clear;
// heading reaches the new course + CAP_PAST_COURSE_DEG (45..110 deg of arc); ARC_MAX_MS.
// Turn speed limited on 2026-12-08: at 255 / 90 the car ran 16 cm on in 0.5 s, turned 20 deg and hit the
// corner wall. Same radii as before, about 20% slower.
constexpr int    ARC_OUTER_PWM    = 200;
constexpr int    ARC_INNER_PWM    = 90;    // centre radius = 82.85 mm x (200+90)/(200-90), about 22 cm
                                           // (70 stalled the left wheel at the first corner: "left encoder silent" after 0.7 s)
// Left arc at a wall ahead: the left wheel stands still, so the car turns about it (radius 8 cm) and the
// nose runs on only about 8 cm, which fits FRONT_TURN_MM. At 90 the left wheel sometimes turned and
// sometimes stalled (2026-12-08: stalled 24 cm short of a box, "left encoder silent").
constexpr int    ARC_LEFT_INNER_PWM = 0;
constexpr int    ARC_GENTLE_PWM   = 141;   // radius about 48 cm (was 180 with the outer wheel at 255)
constexpr int    TAIL_CLEAR_MM    = 70;
// Jammed: while turning left, the encoders turn JAM_TURN_DEG but every valid ToF reading stays
// within JAM_MM -> the wheels slip and the car does not turn. Back up and try again.
// (Run 10: the old "within 15 mm for 0.8 s" reset on drift and backed up only after 1.5 s.)
constexpr int    JAM_MM           = 30;
constexpr double JAM_TURN_DEG     = 30;
constexpr int    RF_FALL_MM       = 20;
constexpr int    RF_RISE_MM       = 15;    // 10 ended the arcs after about 26 deg (2026-12-08 lap)
constexpr double PATTERN_MIN_DEG  = 20;    // the third step only counts after this much turn
constexpr int    ARC_TIGHT_MM     = 60;
constexpr double NOWALL_MIN_DEG   = 65;    // was 75
constexpr double CAP_PAST_COURSE_DEG = -5;  // the arc stops 5 deg short of the new course (was 5 past it); the follower squares up
constexpr double ARC_MIN_CAP_DEG  = 45;
constexpr double ARC_MAX_DEG      = 110;
constexpr uint32_t ARC_MAX_MS     = 3000;
// Convex corner (right arc). While following, the right-front was on the surface and jumps by
// RF_JUMP_UP_MM or more between two samples (or is lost) while the right-rear still sees the
// surface: the surface has ended at the nose. (Swinging away makes the reading grow gradually,
// not jump.) Then:
//   pass: straight on the course until the right-rear has passed the obstacle too (it leaves the
//         surface or jumps up by RF_JUMP_UP_MM), or PASS_MAX_MM (the two right ToF are about
//         14 cm apart); turning at once would clip the end of the box with the right side. If the
//         right-front finds the surface again at about its old distance it was a dropout: back
//         to following;
//   arc:  outer left wheel ARC_OUTER_PWM, inner right ARC_INNER_PWM. Ends when the right-front has
//         found the next face and its reading rises again after falling (parallel, like the left
//         arc), or when right-front and right-rear agree within PARALLEL_MM x 2; front blocked ->
//         left arc; cap ARC_MAX_DEG / ARC_MAX_MS (course - 90 deg).
// Right-front under ARC_TIGHT_MM during the right arc: the box corner is inside the turn, so
// open the arc (inner wheel ARC_WIDE_PWM).
// 2026-12-08 lap: after the green box the right arc ran 55 deg towards the wall and a left arc had to
// take 53 deg back. The wall goes on in the same direction behind a box, so the right arc stops at
// CONVEX_MAX_DEG and the car closes in on the wall at that angle (seeking) until the right-front sees it.
constexpr double CONVEX_MAX_DEG   = 30;
// A box, not a corner: in a left arc the front reading is gone again (2 fresh readings) after only
// BOX_CLEAR_MIN_DEG..BOX_CLEAR_MAX_DEG of turn. The arc ends there and the course stays. At a field
// corner the front still reads the wall at 35 deg (started under 245 mm: 245 / cos 35 = 299).
constexpr double BOX_CLEAR_MIN_DEG = 20;
constexpr double BOX_CLEAR_MAX_DEG = 35;
constexpr int    RF_JUMP_UP_MM    = 80;
constexpr double PASS_MAX_MM      = 250;
constexpr int    ARC_WIDE_PWM     = 157;   // was 200 with the outer wheel at 255
// Right-front too close: a short forward left arc (same wheels as a corner) until turned NUDGE_DEG
// or the right-front is NUDGE_CLEAR_MM away. A pivot or a straight creep kept the car rubbing the
// wall on the car (both right readings under 50 mm for 11 s).
constexpr double NUDGE_DEG        = 20;
constexpr int    NUDGE_CLEAR_MM   = 80;
constexpr uint32_t NUDGE_MAX_MS   = 1500;
// No U-turn: over the last BUDGET_WINDOW_MM of travel the net left turn stays under TURN_BUDGET_DEG.
// Field corners are over 1 m apart and a box detour is left, right, right, left (net 0), so only
// left arcs chained back to back hit this. A new left arc does not start past TURN_START_MAX_DEG;
// a running one ends at the full budget (course = measured heading, no extra +90).
// Run 7: arc + backup + pivot twice at one box made +200 deg over 1.2 m, past a 0.5 m window.
constexpr double TURN_BUDGET_DEG  = 150;
constexpr double TURN_START_MAX_DEG = 100;
constexpr double BUDGET_STEP_MM   = 50;    // heading sampled every 50 mm
constexpr int    BUDGET_SAMPLES   = 24;    // 24 x 50 mm = 1.2 m window

// Left side caught (2026-12-09: the left-front corner sticks and no sensor looks that way). A jam while
// following with nothing ahead and room on the right is taken as the left side: back up, pivot right
// SNAG_RIGHT_DEG, then run SNAG_SHIFT_MM nearer the right wall for SNAG_HOLD_MM. A second jam at the
// same place (within OBSTACLE_GAP_MM) turns the other way than the last one.
constexpr double SNAG_RIGHT_DEG   = 20;
constexpr int    SNAG_RF_MIN_MM   = 100;   // the right pivot needs this much room at the right-front
constexpr uint32_t SNAG_MAX_MS    = 1000;
// A right pivot points the nose at the right wall, so its angle is limited by the room there:
// (right-front - SNAG_RF_KEEP_MM) x SNAG_DEG_PER_MM, at least 10 deg. 150 mm: 17 deg; 260 mm or no wall: no limit.
// (Scripted test: 37 deg at 150 mm from the wall brought the right-front to 11 mm.)
constexpr int    SNAG_RF_KEEP_MM  = 80;
constexpr double SNAG_DEG_PER_MM  = 0.25;
constexpr int    SNAG_SHIFT_MM    = 40;    // 150 - 40 = 110 mm
// Dead point: the board sees by Vive that the car drives but does not move (deadPoint()). A bigger escape:
// back up DEAD_BACK_MM, pivot DEAD_TURN_DEG (right or left as for a jam), then follow again.
constexpr double DEAD_BACK_MM     = 150;
constexpr double DEAD_TURN_DEG    = 45;
constexpr uint32_t DEAD_BACK_MAX_MS = 2000, DEAD_TURN_MAX_MS = 1500;
constexpr double SNAG_HOLD_MM     = 800;

constexpr int    LAP_CORNERS      = 0;     // stop after this many corners (0 = keep going)
constexpr double LAP_EXIT_MM      = 200;   // straight travel after the last corner before stopping

// Wheel model. 2026-12-06 lifted, powered test: left ~855, right ~800 edges per turn,
// so the 823.1 model stands for both wheels (80 mm wheel).
constexpr double PI_            = 3.14159265358979;
constexpr double MM_PER_EDGE    = 2 * PI_ * 40.0 / 823.1;
// Effective track, not the CAD 165.7 mm: in runs 2-4 the encoder heading read 15-30 deg too
// much per corner (tyre slip), so widen the track ~20%. Refine with a floor pivot test.
constexpr double TRACK_MM       = 200;

// ---------------- Controller ----------------
struct Input {
  uint32_t ms;
  int front, rf, rr;   // mm, -1 = none
  bool frontNew;       // front reading is a new sample since the last call
  int dL, dR;          // signed encoder edges since the last call
};
struct Output { int left, right; const char* status; bool done; };
enum class State : uint8_t { Follow, Backup, Corner, Nudge, Done, Convex, Unsnag };

inline double wrap(double a) { return std::remainder(a, 2 * PI_); }
inline double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
inline bool valid(int mm) { return mm > 0; }
inline bool near(int mm) { return mm > 0 && mm < NEAR_MM; }
inline bool frontNear(int mm) { return mm > 0 && mm < FRONT_NEAR_MM; }
inline bool wallSeen(int mm) { return mm > 0 && mm <= WALL_MAX_MM; }

struct Controller {
  State state = State::Follow;
  uint32_t stateMs = 0;    // entry time of the state (or of the current corner sub-phase)
  uint32_t lastMs = 0;
  double heading = 0;      // rad, encoder estimate since start, CCW positive, not wrapped
  double course = 0;       // rad, expected wall direction
  int steady = 0;          // consecutive steps parallel to one wall
  double travel = 0;       // mm, signed, since start
  double mark = 0;         // heading or travel at state entry
  double cornerTravel = 0;
  int corners = 0, frontVotes = 0, clearVotes = 0;
  double bias = 0;         // PWM, PI integral (positive = left), learned on clean walls
  int rfPeak = 0, rfMin = 0;  // right-front peak (step 1) / minimum (step 2) in the current arc
  uint8_t rfStep = 1;         // 1 rising, 2 falling (on the new wall), see the corner comment
  int rfLast = -1;            // last valid right-front while following
  int rfSurface = -1;         // right-front just before a convex corner started
  int rrSurface = -1;         // right-rear at that moment
  bool passing = false;       // convex corner: still passing the surface end (before the right arc)
  double passMark = 0;
  int convexCorners = 0;
  uint8_t lastCornerEnd = 0;  // 0 none, 1 ToF pattern / parallel, 2 turn budget, 3 no wall / cap
  double headingLog[BUDGET_SAMPLES] = {};  // heading every BUDGET_STEP_MM; [logNext] is the oldest
  int logNext = 0;
  double logTravel = 0;
  double lastWallTravel = 0;     // travel when a right wall was last seen while following
  int jamRef[3] = {-1, -1, -1};  // front, right-front, right-rear when the jam timer started
  double jamHeading = 0;         // rad, heading when the jam readings were taken

  // Left arc; gentle when the tail is near the right wall (see TAIL_CLEAR_MM).
  static Output arcLeft(const Input& in, const char* status) {
    const bool tailNear = valid(in.rr) && in.rr < TAIL_CLEAR_MM;
    return {tailNear ? ARC_GENTLE_PWM : ARC_LEFT_INNER_PWM, ARC_OUTER_PWM, status, false};
  }
  bool fresh = true;       // first call in the current state
  bool pivotTurn = false;  // the current left turn follows a backup: pivot in place
  bool inObstacle = false;     // left turns close together count as one obstacle
  double obstacleHeading = 0;  // rad, heading when the first of them started
  double lastLeftTravel = 0;   // mm, travel at the latest left-turn step
  bool sideTouch = false;      // the current backup started with the whole right side on the wall
  int rfRateRef = -1;          // right-front at the start of the rate window
  uint32_t rfRateMs = 0;
  double rfRate = 0;           // mm/s, + = moving away from the wall
  int stallFront = -1;         // front reading when the stall check started
  double stallTravel = 0;
  double lastHeading = 0;  // rad, heading at the previous step
  double turnRate = 0;     // deg/s, smoothed encoder turn rate (left positive)

  int seenFront = -1, seenRf = -1;   // readings of the latest step (for a jam reported between steps)
  bool snagRight = false;            // the current backup ends with a right pivot (left side caught)
  bool bigEscape = false;            // dead point: longer backup, wider pivot
  double snagDeg = 0;                // angle of the current right pivot
  bool lastRecoveryRight = false;
  double recoveryTravel = -1e9;      // mm, travel at the latest jam
  double snagTravel = -1e9;          // mm, travel when the latest right pivot started

  void start(uint32_t ms) { *this = Controller{}; stateMs = lastMs = ms; }
  void enter(State s, uint32_t ms, double m) { state = s; stateMs = ms; mark = m; fresh = true; }
  // A jam: which way to turn after the backup (see SNAG_RIGHT_DEG). Call before entering Backup.
  void planRecovery() {
    const bool room = !valid(seenRf) || seenRf >= SNAG_RF_MIN_MM;
    const bool again = std::abs(travel - recoveryTravel) < OBSTACLE_GAP_MM;
    bigEscape = false;
    snagRight = room && (again ? !lastRecoveryRight : state == State::Follow && !valid(seenFront));
    lastRecoveryRight = snagRight;
    recoveryTravel = travel;
  }
  // The board saw a driven wheel stand still: back up, then pivot (not a turn: no first stop needed).
  void jam(uint32_t ms) { sideTouch = false; planRecovery(); enter(State::Backup, ms, travel); }
  // The board saw by Vive that the car drives forward and stays in one place.
  void deadPoint(uint32_t ms) { sideTouch = false; planRecovery(); bigEscape = true; enter(State::Backup, ms, travel); }
  double turnedDeg() const { return (heading - mark) * 180 / PI_; }
  void leaveTurn(uint32_t ms) {
    pivotTurn = false;
    bigEscape = false;
    rfRateRef = -1;  // no rate across a turn
    rfRate = 0;
    steady = 0;
    frontVotes = 0;
    rfLast = -1;
    lastWallTravel = travel;
    enter(State::Follow, ms, travel);
  }

  Output finishCorner(uint8_t end, uint32_t ms) {
    ++corners;
    cornerTravel = travel;
    lastCornerEnd = end;
    // Square to the wall by ToF (1): the measured heading is the wall direction. Otherwise
    // (overshoot, no wall, cap) field corners are right angles: +90 deg, and the follower steers back.
    // A box (4): the wall direction has not changed.
    course = end == 3 ? course + PI_ / 2 : end == 4 ? course : heading;
    const bool pivoted = pivotTurn;
    leaveTurn(ms);
    // A pivot must stop dead: ramping one wheel from -255 to +255 kept the car turning ~45 deg
    // past the end (run 6). All-zero makes the board cut both wheels at once.
    if (pivoted) return {0, 0, "Simple: pivot done", false};
    return {CRUISE_PWM, CRUISE_PWM, "Simple: corner done", false};  // keep rolling, no stop
  }

  Output step(Input in) {
    if (valid(in.rf) && RF_TRIM_MM) in.rf = in.rf + RF_TRIM_MM > 0 ? in.rf + RF_TRIM_MM : 1;
    seenFront = in.front;
    seenRf = in.rf;
    const double sl = in.dL * MM_PER_EDGE, sr = in.dR * MM_PER_EDGE;
    heading += (sr - sl) / TRACK_MM;  // continuous (not wrapped): a lap is about +360 deg
    travel += 0.5 * (sl + sr);
    if (travel - logTravel >= BUDGET_STEP_MM) {
      headingLog[logNext] = heading;
      logNext = (logNext + 1) % BUDGET_SAMPLES;
      logTravel = travel;
    }
    const double leftDeg = (heading - headingLog[logNext]) * 180 / PI_;  // net left over the last 0.5 m
    if (in.frontNew) frontVotes = (valid(in.front) && in.front < FRONT_TURN_MM) ? frontVotes + 1 : 0;
    if (in.frontNew) clearVotes = valid(in.front) ? 0 : clearVotes + 1;
    const double dt = clampd((in.ms - lastMs) * 0.001, 0, 0.1);
    lastMs = in.ms;
    if (dt > 0) turnRate = 0.6 * turnRate + 0.4 * (heading - lastHeading) * 180 / PI_ / dt;
    lastHeading = heading;
    const uint32_t age = in.ms - stateMs;
    const bool first = fresh;
    fresh = false;

    // Jam check while turning: the readings must change if the car really turns.
    // Left turns only: around a box corner (right arc) the right-rear stays put by design (run 9).
    const bool turning = state == State::Corner || state == State::Nudge;
    const int now3[3] = {in.front, in.rf, in.rr};
    bool moved = !turning || first, held = false;
    for (int i = 0; i < 3 && !moved; ++i) {
      if (!valid(now3[i]) && !valid(jamRef[i])) continue;
      if (!valid(now3[i]) || !valid(jamRef[i]) || std::abs(now3[i] - jamRef[i]) > JAM_MM) moved = true;
      else held = true;
    }
    if (moved || !held) {  // a reading changed, or none to judge by: start over from here
      for (int i = 0; i < 3; ++i) jamRef[i] = now3[i];
      jamHeading = heading;
    } else if (std::abs(heading - jamHeading) * 180 / PI_ >= JAM_TURN_DEG) {
      jamHeading = heading;
      planRecovery();
      enter(State::Backup, in.ms, travel);
      return {0, 0, "Simple: jammed, backing up", false};
    }

    // One obstacle = left turns with less than OBSTACLE_GAP_MM of travel between them.
    const bool leftTurning = state == State::Corner || state == State::Nudge || state == State::Backup;
    if (leftTurning) {
      if (!inObstacle) { inObstacle = true; obstacleHeading = heading; }
      lastLeftTravel = travel;
    } else if (inObstacle && travel - lastLeftTravel >= OBSTACLE_GAP_MM) {
      inObstacle = false;
    }
    const double obstacleDeg = inObstacle ? (heading - obstacleHeading) * 180 / PI_ : 0;

    // Straight stall: encoders say the car moved, the front reading says it did not.
    if (state == State::Backup || state == State::Done || !valid(in.front) || stallFront < 0 ||
        std::abs(in.front - stallFront) > STALL_FRONT_MM) {
      stallFront = (state == State::Backup || state == State::Done) ? -1 : in.front;
      stallTravel = travel;
    } else if (travel - stallTravel >= STALL_MM) {
      stallFront = -1;
      planRecovery();
      enter(State::Backup, in.ms, travel);
      return {0, 0, "Simple: stalled, backing up", false};
    }

    switch (state) {
      case State::Done:
        return {0, 0, "Simple: lap complete", true};

      case State::Backup: {
        if (first) return {0, 0, "Simple: stop before backing", false};
        // A tail near the wall ends the reverse, except when the whole side was on the wall:
        // then the tail-out reverse below is what frees it.
        if (mark - travel >= (bigEscape ? DEAD_BACK_MM : BACK_MM) || age >= (bigEscape ? DEAD_BACK_MAX_MS : BACK_MAX_MS) ||
            (near(in.rr) && !sideTouch)) {
          sideTouch = false;
          if (snagRight) {   // left side caught: pivot right, away from it
            snagRight = false;
            snagTravel = travel;
            snagDeg = bigEscape ? DEAD_TURN_DEG : SNAG_RIGHT_DEG;
            if (valid(in.rf)) snagDeg = clampd((in.rf - SNAG_RF_KEEP_MM) * SNAG_DEG_PER_MM, 10, snagDeg);
            enter(State::Unsnag, in.ms, heading);
            return {0, 0, "Simple: backed up, left side caught", false};
          }
          enter(State::Corner, in.ms, heading);
          pivotTurn = true;  // after a backup: turn hard in place, not a slow arc
          return {0, 0, "Simple: backed up", false};
        }
        // Tail near the right wall: reverse with the right wheel faster, which swings the tail
        // away from the wall so the following pivot has room.
        if (valid(in.rr) && in.rr < TAIL_CLEAR_MM)
          return {-BACK_TAIL_PWM, -BACK_PWM, "Simple: backing up, tail out", false};
        return {-BACK_PWM, -BACK_PWM, bigEscape ? "Simple: dead point, backing up" : "Simple: backing up", false};
      }

      case State::Corner: {  // arc left, no stop; mark = heading at the arc start
        if (first) { rfPeak = 0; rfMin = 0; rfStep = 1; }
        const double total = turnedDeg();
        const int rfNow = valid(in.rf) ? in.rf : WALL_MAX_MM + 1;  // lost counts as "very far"
        if (rfStep == 1) {                               // 1. up: off the old wall
          if (rfNow > rfPeak) rfPeak = rfNow;
          if (valid(in.rf) && in.rf <= rfPeak - RF_FALL_MM) { rfStep = 2; rfMin = in.rf; }
        } else {                                         // 2. down: onto the new wall
          if (valid(in.rf) && in.rf < rfMin) rfMin = in.rf;
          if (total >= PATTERN_MIN_DEG && rfNow >= rfMin + RF_RISE_MM)
            return finishCorner(1, in.ms);               // 3. up again: parallel, done
        }
        if (!pivotTurn && total >= BOX_CLEAR_MIN_DEG && total < BOX_CLEAR_MAX_DEG && clearVotes >= FRONT_VOTES)
          return finishCorner(4, in.ms);                 // only a box: the way ahead is clear again
        if (leftDeg >= TURN_BUDGET_DEG) return finishCorner(2, in.ms);  // never chain into a U-turn
        if (!pivotTurn && obstacleDeg >= OBSTACLE_MAX_DEG) return finishCorner(2, in.ms);
        const bool frontClear = !valid(in.front) || in.front >= FRONT_TURN_MM + 30;
        const bool noWall = !wallSeen(in.rf) && !wallSeen(in.rr);
        // Cap counted from the expected new course; the car may start the arc already turned.
        const double capDeg = clampd((course + PI_ / 2 - mark) * 180 / PI_ + CAP_PAST_COURSE_DEG,
                                     ARC_MIN_CAP_DEG, ARC_MAX_DEG);
        if (total >= NOWALL_MIN_DEG && frontClear && noWall) return finishCorner(3, in.ms);
        if (total >= capDeg || age >= ARC_MAX_MS) return finishCorner(3, in.ms);
        // The arc ran into something: back up, then pivot. A pivot stays on the spot, so a close front
        // does not end it (2026-12-08 far corner: backup and pivot cancelled each other 4 times in 3.6 s).
        if (frontNear(in.front) && !pivotTurn) {
          enter(State::Backup, in.ms, travel);
          return {0, 0, "Simple: front too close", false};
        }
        if (pivotTurn) {
          // Only turn far enough to clear the obstacle; the right-wall follower (box face, convex
          // right arc, seeking) brings the car back to the wall.
          // Stop early by the coast: the car keeps turning about turnRate x PIVOT_COAST_S after the
          // cut (encoders keep counting it). The course is where the coast will leave the car.
          // Only the rest of the turn: an arc that already turned 40 deg leaves a 40 deg pivot.
          const double coastDeg = (turnRate > 0 ? turnRate : 0) * PIVOT_COAST_S;
          const double beforeDeg = obstacleDeg - total;  // this obstacle's left turns before the pivot
          const double pivotDeg = clampd(PIVOT_TOTAL_DEG - beforeDeg, bigEscape ? DEAD_TURN_DEG : PIVOT_MIN_DEG, PIVOT_MAX_DEG);
          if (total + coastDeg >= pivotDeg) {
            const Output out = finishCorner(1, in.ms);
            course += coastDeg * PI_ / 180;
            return out;
          }
          return {-PIVOT_PWM, PIVOT_PWM, "Simple: pivot after backup", false};
        }
        return arcLeft(in, "Simple: arc turn");
      }

      case State::Unsnag: {  // left side caught: pivot right on the spot, then follow nearer the right wall
        const double coastDeg = (turnRate < 0 ? -turnRate : 0) * PIVOT_COAST_S;
        if (-turnedDeg() + coastDeg >= snagDeg ||
            age >= (bigEscape ? DEAD_TURN_MAX_MS : SNAG_MAX_MS) || (valid(in.rf) && in.rf < NUDGE_CLEAR_MM)) {
          leaveTurn(in.ms);
          lastWallTravel = travel - SEEK_AFTER_MM;  // no wall in sight: seek it on the right at once
          return {0, 0, "Simple: right pivot done", false};  // all-zero: a pivot must stop dead
        }
        return {PIVOT_PWM, -PIVOT_PWM, "Simple: pivot right, left side caught", false};
      }

      case State::Nudge: {  // short forward left arc away from the right wall
        if (frontNear(in.front)) {
          enter(State::Backup, in.ms, travel);
          return {0, 0, "Simple: front too close", false};
        }
        if (turnedDeg() >= NUDGE_DEG || (valid(in.rf) && in.rf >= NUDGE_CLEAR_MM) || age >= NUDGE_MAX_MS ||
            leftDeg >= TURN_BUDGET_DEG || obstacleDeg >= OBSTACLE_MAX_DEG) {
          leaveTurn(in.ms);
          return {CRUISE_PWM, CRUISE_PWM, "Simple: nudge done", false};
        }
        return arcLeft(in, "Simple: nudge left");
      }

      case State::Convex: {  // surface ended on the right: pass its end, then arc right around it
        if (frontNear(in.front)) {
          enter(State::Backup, in.ms, travel);
          return {0, 0, "Simple: front too close", false};
        }
        if (frontVotes >= FRONT_VOTES) {  // a surface ahead wins: left arc
          enter(State::Corner, in.ms, heading);
          return arcLeft(in, "Simple: wall ahead, arc");
        }
        if (passing) {
          if (wallSeen(in.rf) && std::abs(in.rf - rfSurface) <= 40) {  // only a dropout
            leaveTurn(in.ms);
            return holdCourse("Simple: surface back");
          }
          // The right-rear tells when the car body has passed the end of the obstacle: it leaves the
          // surface (lost, beyond WALL_MAX_MM, or jumps up to a farther wall behind the box).
          const bool rearPassed = !wallSeen(in.rr) || (rrSurface > 0 && in.rr - rrSurface >= RF_JUMP_UP_MM);
          if (rearPassed || travel - passMark >= PASS_MAX_MM) {
            passing = false;
            mark = heading;
            stateMs = in.ms;
            rfStep = 1;
            rfMin = 0;
            return {ARC_OUTER_PWM, ARC_INNER_PWM, "Simple: right arc", false};
          }
          return holdCourse("Simple: passing surface end");
        }
        const double total = -turnedDeg();  // right turn, positive
        const int rfNow = valid(in.rf) ? in.rf : WALL_MAX_MM + 1;
        if (rfStep == 1) {                  // wait for the right-front to find the next face
          if (valid(in.rf)) { rfStep = 2; rfMin = in.rf; }
        } else {                            // falling onto it, then rising again: parallel
          if (valid(in.rf) && in.rf < rfMin) rfMin = in.rf;
          if (total >= PATTERN_MIN_DEG && rfNow >= rfMin + RF_RISE_MM) return finishConvex(1, in.ms);
        }
        if (total >= PATTERN_MIN_DEG && wallSeen(in.rf) && wallSeen(in.rr) && std::abs(in.rf - in.rr) <= 2 * PARALLEL_MM)
          return finishConvex(1, in.ms);
        if (total >= CONVEX_MAX_DEG || age >= ARC_MAX_MS) return finishConvex(3, in.ms);
        if (valid(in.rf) && in.rf < ARC_TIGHT_MM)  // the box corner is inside the turn: open the arc
          return {ARC_OUTER_PWM, ARC_WIDE_PWM, "Simple: right arc, wide", false};
        return {ARC_OUTER_PWM, ARC_INNER_PWM, "Simple: right arc", false};
      }

      case State::Follow:
      default:
        break;
    }

    // ---------------- Follow ----------------
    if (LAP_CORNERS && corners >= LAP_CORNERS && travel - cornerTravel >= LAP_EXIT_MM) {
      enter(State::Done, in.ms, travel);
      return {0, 0, "Simple: lap complete", true};
    }
    if (frontNear(in.front)) {  // head-on: back up, then turn the corner
      enter(State::Backup, in.ms, travel);
      return {0, 0, "Simple: front too close", false};
    }
    if (valid(in.rf) && valid(in.rr) && in.rf <= TOUCH_MM && in.rr <= TOUCH_MM) {
      // Whole right side pressed on the wall: driving on only scrapes and jams. Back up (tail out),
      // then pivot left.
      enter(State::Backup, in.ms, travel);
      sideTouch = true;
      return {0, 0, "Simple: side on wall, backing up", false};
    }
    if (near(in.rf)) {     // nose rubbing the right wall: short forward left arc
      enter(State::Nudge, in.ms, heading);
      return arcLeft(in, "Simple: right-front too close");
    }
    if (frontVotes >= FRONT_VOTES && travel - cornerTravel >= CORNER_GAP_MM && leftDeg < TURN_START_MAX_DEG &&
        obstacleDeg < OBSTACLE_MAX_DEG) {
      enter(State::Corner, in.ms, heading);
      // Straight into the arc: an all-zero output would make the board cut both wheels at once.
      return arcLeft(in, "Simple: wall ahead, arc");
    }

    const bool rfWall = wallSeen(in.rf), rrWall = wallSeen(in.rr);

    // Right-front rate of change over RF_RATE_WINDOW_MS: the follower's damping term.
    if (!rfWall) {
      rfRateRef = -1;
      rfRate = 0;
    } else if (rfRateRef < 0) {
      rfRateRef = in.rf;
      rfRateMs = in.ms;
    } else if (in.ms - rfRateMs >= RF_RATE_WINDOW_MS) {
      const double r = (in.rf - rfRateRef) * 1000.0 / (in.ms - rfRateMs);
      rfRate = 0.5 * rfRate + 0.5 * clampd(r, -RF_RATE_MAX, RF_RATE_MAX);
      rfRateRef = in.rf;
      rfRateMs = in.ms;
    }

    // Convex corner: the surface ends at the nose (right-front jumps up or is lost, right-rear still on it).
    if (rfLast > 0 && rfLast <= WALL_MAX_MM && rrWall && (!valid(in.rf) || in.rf - rfLast >= RF_JUMP_UP_MM)) {
      rfSurface = rfLast;
      rrSurface = in.rr;
      passing = true;
      passMark = travel;
      enter(State::Convex, in.ms, heading);
      rfLast = -1;
      return holdCourse("Simple: surface ends, passing");
    }
    if (valid(in.rf)) rfLast = in.rf;

    double turn;
    bool learn = false, fenced = true;
    const char* status;
    if (rfWall || rrWall) lastWallTravel = travel;
    // After the left side was caught: nearer the right wall for a while.
    const int target = travel - snagTravel < SNAG_HOLD_MM ? TARGET_MM - SNAG_SHIFT_MM : TARGET_MM;
    if (rfWall) {
      // The right-front is the reference: hold it at the target both ways, damped by its rate.
      turn = KP_PWM_PER_MM * (target - in.rf) - KD_PWM_PER_MMPS * rfRate;
      learn = std::abs(rfRate) <= RF_STEADY_MMPS;  // the bias learns while parallel only
      // The wall is the reference: after a steady parallel stretch the course follows it.
      steady = (learn && std::abs(target - in.rf) < 40) ? steady + 1 : 0;
      if (steady >= STEADY_STEPS) course = heading;
      fenced = false;
      status = "Simple: following wall";
    } else {
      steady = 0;
      if (rrWall) {
        // Right-front off the wall (a gap or the nose angled away), right-rear still on it: keep
        // the wall by the rear, both ways (run 9: steering only away let the car drift off).
        turn = KP_PWM_PER_MM * (target - in.rr);
        fenced = false;
        status = "Simple: wall by right-rear";
      } else if (travel - lastWallTravel >= SEEK_AFTER_MM) {
        // No wall for a while: the outer wall is always on the right, so curve right to find it.
        const double limit = course - SEEK_MAX_DEG * PI_ / 180;   // no U-turn to the right
        turn = heading > limit ? -SEEK_TURN_PWM : KH_PWM_PER_RAD * (limit - heading);
        fenced = false;
        status = "Simple: seeking wall";
      } else {
        turn = KH_PWM_PER_RAD * wrap(course - heading);
        status = "Simple: holding heading";
      }
    }
    // Heading fence (partial wall / heading hold only): stay within CLEAR_MAX_DEG of the course.
    if (fenced) {
      const double fence = CLEAR_MAX_DEG * PI_ / 180;
      turn = clampd(turn, KH_PWM_PER_RAD * (course - fence - heading), KH_PWM_PER_RAD * (course + fence - heading));
    }
    // PI: integrate the wall error on a clean wall only (no windup at the steering limit).
    if (learn && std::abs(turn + bias) < TURN_MAX_PWM) bias = clampd(bias + KI_PER_S * turn * dt, -BIAS_MAX_PWM, BIAS_MAX_PWM);
    turn = clampd(turn + bias, -TURN_MAX_PWM, TURN_MAX_PWM);
    // Right side nearer than the target and the nose not pointing away: no right turn (run 5: a
    // fake heading pushed the car into the wall). Nose away (rf > rr): turning right is the fix.
    int rightNear = valid(in.rf) ? in.rf : -1;
    if (valid(in.rr) && (rightNear < 0 || in.rr < rightNear)) rightNear = in.rr;
    const bool noseAway = valid(in.rf) && valid(in.rr) && in.rf > in.rr;
    if (rightNear > 0 && rightNear < target && turn < 0 && !noseAway) turn = 0;

    int v = CRUISE_PWM;
    if (valid(in.front) && in.front < FRONT_SLOW_MM) v = SLOW_PWM;
    if (near(in.rr)) { v = 90; turn = -20; status = "Simple: tail close"; }  // slight right swings the tail out
    return mix(v, turn, status);
  }

  // Wheel PWM for speed v and steering turn (> 0 = left). At full cruise one wheel would exceed 255:
  // slow both by the excess so the steering difference survives.
  static Output mix(int v, double turn, const char* status) {
    int left = int(std::lround(v - turn)), right = int(std::lround(v + turn));
    const int over = (left > right ? left : right) - MAX_PWM;
    if (over > 0) { left -= over; right -= over; }
    if (left < -MAX_PWM) left = -MAX_PWM;
    if (right < -MAX_PWM) right = -MAX_PWM;
    return {left, right, status, false};
  }
  // Straight on the expected course (encoder heading) with the learned straight-line bias.
  Output holdCourse(const char* status) const {
    return mix(CRUISE_PWM, clampd(KH_PWM_PER_RAD * wrap(course - heading) + bias, -TURN_MAX_PWM, TURN_MAX_PWM), status);
  }
  Output finishConvex(uint8_t end, uint32_t ms) {
    ++convexCorners;
    lastCornerEnd = end;
    // ToF pattern / parallel: the measured heading is the new surface direction. Cap: the wall goes on
    // as before; seek it at once (SEEK_MAX_DEG right of the course) instead of first steering back.
    if (end == 1) course = heading;
    leaveTurn(ms);
    if (end != 1) lastWallTravel = travel - SEEK_AFTER_MM;
    return {CRUISE_PWM, CRUISE_PWM, "Simple: right arc done", false};
  }
};

}  // namespace SimpleWall
