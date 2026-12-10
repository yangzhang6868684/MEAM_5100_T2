#pragma once
// Team 2 Vive go-to-target navigation (floor only, never onto the ramp).
// Plain C++ with no Arduino calls: the board (M7_simple.ino) and the offline test
// (sim/nav_sim.cpp) run this same file.
//
// Strategy (team decision 2026-12-07): plan a path, drive it at 100% duty, stop, check the
// position with Vive, and correct at 50% duty until the chip is on the target.
// Obstacles (team decision 2026-12-08): the car just drives. It backs up and goes round on the left
// only when the front ToF is under FRONT_AVOID_MM, a right ToF is under SIDE_AVOID_MM (both: nearer
// than the walls the map knows), or the Vive position stays put for STUCK_MS while driving.
//
// Frame: u from the outer wall (0..1.524 m), v from the near wall (0..3.6576 m). Heading is
// atan2(dv, du), a left turn is positive. All positions are the Vive chip position, so the target
// is reached when the car's Vive reading equals the target reading.
// Position: wheel encoders between Vive readings, every good Vive reading pulls it back.
// Heading: wheel encoders, corrected from the Vive track on every straight HEADING_LEG_M, and from
// the two right ToF whenever they see a wall of the map (their difference is the angle to the wall,
// the Vive position tells which wall). Beside a wall the heading is known before the car moves.
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace ViveNav {

// ---------------- Tunable parameters ----------------
// Team 2026-12-09: Vive driving at 70% duty, not 100%. The controller works with the values below as
// before; limitPwm() scales the two wheel outputs together so that the faster wheel is at most
// NAV_MAX_PWM. The ratio of the wheels, and with it the turning radius, stays as tested
// (cruise with full steering 95 / 255 becomes 66 / 178).
constexpr int    NAV_MAX_PWM    = 178;
// Team 2026-12-09: on a low-goal run the straight legs (both wheels the same way) go at 80% duty (85% for one build, not run); turns on
// the spot and every other Vive run stay at 70%.
constexpr int    NAV_LOW_MAX_PWM = 204;
constexpr int    CRUISE_PWM     = 255;   // path legs: full request, 70% duty after limitPwm()
constexpr int    ADJUST_PWM     = 128;   // last 30 cm and position corrections: 50% duty
constexpr int    PIVOT_PWM      = 180;   // in-place turns on the path
constexpr int    BACK_PWM       = 200;   // reverse away from an obstacle
constexpr int    STEER_MAX_PWM  = 80;
constexpr double STEER_PWM_PER_RAD = 150;
constexpr double ARRIVE_M       = 0.04;  // done when the stopped car is inside this circle round the target
                                         // (exam allows 0.05; team 2026-12-08: 0.025 kept the car correcting;
                                         // at rest the Vive reading flips between two values ~2.5 cm apart)
constexpr int    SETTLE_FIXES   = 6;     // Vive readings averaged with the car stopped
constexpr double STOP_LEAD_M    = 0.02;  // cut the wheels this early: the car rolls on (car test: 3 cm over)
constexpr double FIRST_LEG_M    = 0.12;  // shorter track for the very first heading (corrected later)
constexpr int    MAX_ADJUSTS    = 6;
// Correction (50% duty). Error along the heading: straight forward or back, no turn. Sideways error:
// a pivot on the spot only moves the chip round the target, so back off RUN_IN_M and drive in again.
constexpr double SIDE_OK_M      = 0.015; // sideways error small enough for a straight correction
constexpr double RUN_IN_M       = 0.22;  // back-off distance before the new run-in (under REVERSE_M)
constexpr double ADJUST_LEAD_M  = 0.01;  // stop lead at 50% duty for the short straight correction
constexpr double SLOW_M         = 0.30;  // 50% duty inside this distance of the target
constexpr double FREEZE_M       = 0.12;  // closer than this the bearing is noise: hold the heading
constexpr double WAYPOINT_M     = 0.10;  // an intermediate point counts as passed
constexpr double WAYPOINT_SLOW_M = 0.15; // 50% duty this close to an intermediate point (less overshoot)
constexpr double RAIL_RUN_M     = 0.45;  // a target beside the rail is approached along the rail from this far
constexpr double TURN_FIRST_DEG = 15;    // pivot before a leg if the heading is off by more
constexpr double RETURN_DEG     = 30;    // re-pivot during a leg if the heading is off by more
constexpr double REVERSE_M      = 0.30;  // a target this close behind the car is reached in reverse
constexpr double PIVOT_COAST_S  = 0.22;  // the car keeps turning about this long after the cut
constexpr double HEADING_LEG_M  = 0.18;  // straight Vive track used for one heading correction
constexpr int    FRONT_STOP_MM  = 200;   // front ToF this close: turn the heading search round, end a sidestep
constexpr int    FRONT_AVOID_MM = 100;   // front ToF under this: go round
constexpr int    SIDE_AVOID_MM  = 50;    // right-front or right-rear ToF under this: go round
constexpr double WALL_MARGIN_M  = 0.10;  // a reading this much shorter than the known wall is an obstacle
// Start heading told by the page (car test 2026-12-09: the car set off into a wall although the box was
// left on its default). The car stands square, so it faces the told way or a quarter / half turn from
// it: the three ToF readings (up to TOF_CHECK_MAX_MM) are compared with the map for the four headings
// and another one is taken if it fits TOF_CHECK_GAIN_M better. On the way, a waypoint too near a mapped
// wall for the nose counts as reached when the front ToF has that wall within WALL_STOP_MM (not the last one).
// Car test 2026-12-09 02:15: the nose pointed to the far wall, the page said the near wall, the ToF check
// missed it by 5 mm and the car believed a heading 180 deg wrong for 13 s. Now the run starts with a
// straight PROBE_M ahead (the team: the nose always points along the first straight): if the Vive track
// of it is more than PROBE_OFF_DEG from the told heading, the track is believed (taken as square to the
// field if within 25 deg of it). Not done with something within PROBE_FRONT_MM ahead.
// High goal: the car then takes the ramp end its nose points to (team photo of the planned route).
// Car test 2026-12-09 02:40 (red low goal from beside the blue high goal): the start was inside the
// keep-out block round the high goals, so the path began with a point 11 cm to the side: a 90 deg turn on
// the spot, an overshoot, two more turns, and the heading from the encoders was then about 110 deg wrong.
// Team: the car is put down square, it should just drive on and steer. With a known start heading the
// path now starts where the car stands (beside the high goals: first straight along the field until
// past them) and the car turns on the spot only if a leg is more than SIMPLE_TURN_DEG off its nose
// (SIMPLE_RETURN_DEG while driving); up to that it steers while driving.
constexpr double SIMPLE_TURN_DEG = 50, SIMPLE_RETURN_DEG = 65;
// Wall-following help on the open floor (team 2026-12-09): the right-front ToF under SIDE_KEEP_MM steers
// the car left, like the wall follower, so it does not rub a high goal or the ramp side on its right.
constexpr int    SIDE_KEEP_MM = 90;
constexpr double SIDE_KEEP_PWM_PER_MM = 1.5;
// Low goal reached along its end wall by the wall follower: the car stands about 0.3 m from the wall,
// side on. It turns to the goal and first backs off WALL_DOCK_BACK_M: the turn on the spot is not exact
// (simulation: 5..9 cm to the side after a 20 cm run-in), the longer run-in lets Vive correct it.
constexpr double WALL_DOCK_BACK_M = 0.15;
constexpr double PROBE_M = 0.20, PROBE_OFF_DEG = 45;
constexpr int    PROBE_PWM = 180, PROBE_FRONT_MM = 250;
constexpr uint32_t PROBE_MS = 3000;
constexpr int    TOF_CHECK_MAX_MM = 800;
constexpr double TOF_CHECK_GAIN_M = 0.15;
constexpr int    WALL_STOP_MM     = 70;
constexpr double NOSE_M         = 0.183; // front ToF / claw tip ahead of the chip
constexpr double HALF_WIDTH_M   = 0.107; // right ToF faces from the car centre line
constexpr double TOF_BASE_M     = 0.14;  // right-front to right-rear ToF along the car (measure on the car);
                                         // taken as half ahead of the chip and half behind it
constexpr int    WALL_TOF_MAX_MM = 250;  // wall heading: both right ToF nearer than this ...
constexpr double WALL_SKEW_DEG  = 25;    // ... the car within this of parallel to the wall ...
constexpr double WALL_MATCH_M   = 0.06;  // ... and the measured wall distance this close to the map's
constexpr double WALL_BLEND     = 0.2;   // share of the ToF heading taken per step while driving
constexpr double AVOID_BACK_M   = 0.12, AVOID_SIDE_M = 0.45, AVOID_PASS_M = 0.50, AVOID_TURN_DEG = 65;
constexpr int    MAX_AVOIDS     = 8;
constexpr uint32_t STUCK_MS     = 1500;  // driving but the Vive position moves under 3 cm: go round
constexpr uint32_t STUCK_START_MS = 2500;  // ... judged this long after a leg starts: stopping, the pause before
                                         // reversing and the ramp take over a second at 50% duty
constexpr uint32_t TIMEOUT_MS   = 60000;
constexpr double JUMP_M         = 0.12;  // one Vive reading this far off is a bad frame (x/y swap)

constexpr double FIELD_W = 1.524, FIELD_L = 3.6576;
// Ramp and high-goal rail: u < RAMP_U between RAMP_V0 and RAMP_V1. The chip keeps KEEP_U / KEEP_V
// away (car half width 0.107 m). Paths go round the ramp ends through the two gate points.
constexpr double RAMP_U = 0.55, RAMP_V0 = 0.34, RAMP_V1 = 3.25;
constexpr double KEEP_U = 0.72, KEEP_V0 = 0.24, KEEP_V1 = 3.35;
constexpr double LANE_U = 0.80, POCKET_V0 = 0.17, POCKET_V1 = 3.49, GATE_U = 0.84;
// High goals: two trays over the floor beside the rail, u from RAMP_U to GOAL_U, v GOAL_A0..GOAL_A1
// and GOAL_B0..GOAL_B1 (official field drawing, about +-3 cm; the car was stopped by them on
// 2026-12-08). The gap between them is too narrow for the car, so the chip keeps out of one block:
// u < GOAL_KEEP_U between GOAL_KEEP_V0 and GOAL_KEEP_V1. Paths pass on the open side through the
// two corner points (GOAL_LANE_U, GOAL_CORNER_V0 / V1).
// 2026-12-09: 0.93 was changed to 0.75 for four hours on the evidence of Vive positions; the base station
// had moved and the map was 20..30 cm off. With the fit of 04:35 the same run (car at u 1.19, right ToF
// 17..22 cm) puts the tray faces at 0.86..0.91, so 0.93 stands.
constexpr double GOAL_U = 0.93, GOAL_A0 = 1.35, GOAL_A1 = 1.70, GOAL_B0 = 1.95, GOAL_B1 = 2.29;
// GOAL_KEEP_U 1.06 -> 1.10 on 2026-12-09: a straight line from the red low goal to the beacon point passed
// the corner of the block with 3 mm to spare and was taken; in the simulation the car then stuck on the tray.
constexpr double GOAL_KEEP_U = 1.10, GOAL_KEEP_V0 = 1.22, GOAL_KEEP_V1 = 2.42;
constexpr double GOAL_LANE_U = 1.12, GOAL_CORNER_V0 = 1.14, GOAL_CORNER_V1 = 2.50;

// Beacon search: the car turns on the spot here (midfield on the right lane, map grid point 3432 / 4881,
// marked by the team on the field map 2026-12-09).
constexpr double BEACON_U = 1.27, BEACON_V = 1.90;

constexpr double PI_         = 3.14159265358979;
// Low goals: openings in the end walls. Chip position with the claw in the opening, measured with
// the car pushed in by hand on 2026-12-08 (red = near wall, blue = far wall; they are not mirrored).
// Red: centre of the release range marked on 2026-12-08 23:15 with the new fit (chip u 0.815..0.835,
// v 0.13 claw 5 cm in .. 0.17 claw tip at the wall); the gripper opens once the chip is inside it.
// Blue: centre of the range marked at 23:35 (chip u 0.675..0.74, both at v 3.43, claw in the opening).
// Scoring: go to the point DOCK_RUN_M in front, face the wall, push in at 50% duty until the chip is
// there or the car stops against the wall, then the board opens the gripper.
struct LowGoal { double u, v, th, side; };   // side: sideways error allowed at the goal
// Red, 2026-12-09 00:15: cube held in the goal with the car straight, 33 deg right and about 30 deg left
// (chip u 0.783 / 0.672 / 0.882, v 0.16..0.17): the cube was at u 0.77..0.78. With the 23:15 marks
// (0.815, 0.835) and a run that ended in the goal at 0.816, the cube may be anywhere in u 0.765..0.855.
// Blue, 00:25, same three poses (chip u 0.750 / 0.865 / 0.630, v 3.47..3.49): the cube was at u 0.75, 1 cm
// past the 23:35 marks (0.675..0.74). Range u 0.67..0.76. In all four angled poses the chip was 10..12 cm
// to the side: about 33..41 deg off straight with the cube NOSE_M ahead of the chip.
// Red, 2026-12-09 06:10, fit of 04:35 (after the base station moved): the car at the two edges of the opening
// read chip u 0.781 (left edge) and 0.717 (right edge), both at v 0.11 (front ToF 53 mm at the right edge).
// Goal = the middle, u 0.75; side = nearly the whole range. Depth 0.12: the gripper opens at v <= 0.15 (claw
// tip 3 cm inside). The 12-08 values (0.81, 0.15) were on the old map and lay 3 cm outside the left edge.
// Side 0.03 -> 0.025 -> 0.028 the same morning (team decisions: nearer the middle of the opening, then a little wider).
// Marked again at 07:40 (team): left edge u 0.711, right edge u 0.651, both v 0.12 (front ToF 49 mm at the right
// edge). Both edges read 7 cm lower in u than at 06:10 (0.781 / 0.717); why is not known (base station, or other
// edges chosen). The later marks stand: u 0.68, side 0.03 = the whole marked range (team decision).
// Blue: still the 12-08 marks, not checked against the new map.
// 15:10: the same marks with the new fit: left edge (0.840, 0.165), right edge (0.780, 0.164).
// 15:40: the car put in the middle by the team: X 6070 / Y 3790 = (0.816, 0.160); left edge read again 0.850.
// Red: that middle mark (team decision).
// 16:45, new fit: both edges read again at 16:35 (front ToF 49 mm as before): left (0.823, 0.163), right
// (0.773, 0.165). Red: their middle; side 0.025 = the marked range.
// Evening fit: edges read again: left (0.827, 0.166), right (0.764, 0.166), front ToF 52 mm at the right one.
// 20:30 fit: edges read again: left (0.812, 0.173), right (0.753, 0.174), front ToF 54 mm at the right one.
constexpr LowGoal LOW_GOALS[2] = {{0.782, 0.173, -PI_ / 2, 0.03}, {0.715, 3.43, PI_ / 2, 0.045}};
// High goals: trays beside the rail, scored from the ramp top with the claw over the rail (chip pose
// with the car pushed in by hand on 2026-12-08, nose towards the rail). Up there the floor fit reads
// u about 5-12 cm low, so the poses are used as measured. Route: into the pocket at the ramp end
// nearer the goal, straight up the ramp to HIGH_RUN_M short of the pose, face the rail, push in.
// Nothing is avoided on the ramp. A lowered claw scrapes on the ramp, so the board keeps the lift up
// for the climb and lowers it only in the lift zone: the rectangle on the ramp top between the two
// high-goal ranges (HIGH_ZONE_V0..V1, team decision 2026-12-09 on the field map), as soon as the car on
// its way up the ramp is inside it. At the pose the board opens the gripper.
// Red: centre of the range marked on 2026-12-08 23:45 with the new fit (chip v 1.27..1.42 at u 0.347).
// Blue: centre of the range marked at 23:55 (chip v 1.925..2.11 at u 0.323).
// Side tolerance (along the ramp): nearly the whole marked range, 0.5 cm kept at each end (the trays are
// wide, team decision 2026-12-09). Red v 1.275..1.415, blue v 1.933..2.103.
// Red, 2026-12-09 05:30: the TA's Vive chip on the red high-goal boundary read X 4722..3500 at Y 3461. With
// the fit of 04:35 that is v 1.205..1.941 at u 0.505..0.525 (the rail). The old marks (v 1.27..1.42) were
// taken with the map of 12-08, before the base station moved, and sit at the near end of that range.
// For one hour red was the middle of the TA's range (v 1.57). 06:25, same fit: the car itself at the two
// edges, against the rail (front ToF 39 mm both times), read chip u 0.247 at v 1.194 and v 1.344. The car's
// own marks decide: red = (0.247, 1.27), side 0.07 (0.5 cm kept at each end). v 1.57 lay 23 cm outside this
// range, and u 0.347 was 10 cm past the rail: stopped by the rail the car would never have opened the gripper.
// Blue: still the 12-08 marks, not checked against the new map.
// Edge 1 marked again at 08:30: X 4759 / Y 3013 = (0.195, 1.194): v as before, u 5 cm lower (the Y reading
// drifts down today; the red low goal read 7 cm lower too). Edge 2 at 08:40: X 4460 / Y 3024 = (0.208, 1.378).
// Red: middle of the two new marks; side 0.07 -> 0.04 (team: keep to the middle of the goal).
// 15:10: the same marks with the new fit: edge 1 (0.308, 1.262), edge 2 (0.317, 1.448).
constexpr LowGoal HIGH_GOALS[2] = {{0.324, 1.385, 0, 0.04},   /* red: 20:30 fit, edges (0.323, 1.310) and (0.324, 1.460), front ToF 40..43 mm */ {0.323, 2.018, 0, 0.085}};   // red, blue
constexpr double HIGH_RUN_M   = 0.13;   // the turn on the ramp top is this far back from the pose (ramp middle)
constexpr double HIGH_ZONE_V0 = 1.25, HIGH_ZONE_V1 = 2.13;   // lift zone along the ramp: from the red range to the blue range
constexpr double RAMP_LANE_U  = 0.28;   // ramp centre line at the ramp start (marks D1..D4: chip u 0.11..0.45)
// Way into the ramp end for the high goals. Car test 2026-12-09 01:50: the old way went straight at the
// end wall to a point in front of the low goal (GATE_U, POCKET_V0), the claw went into the low-goal
// opening, the turn there jammed and 54 of the 60 s were spent on the floor. Now: to an approach point
// well clear of the end wall (ENTRY_A_U, ENTRY_A_DV from the pocket line), at an angle to the pocket
// mouth (ENTRY_M_U, ENTRY_M_DV), along the pocket to the ramp centre line, turn and climb with no stop
// to check the position (Vive drops out in the pocket). From the mouth on: 50% duty, points passed
// within ENTRY_PASS_M. Wheels or Vive position still for JAM_MS: back JAM_BACK_M and take the next leg.
// Mouth point 10 cm before the pocket and nearly on its centre line: the car is straight before its body
// is between the end wall and the ramp end (5 cm to spare on each side). A jam is retried JAM_RETRIES
// times before the leg is given up; the climb starts only from inside the pocket.
constexpr double ENTRY_A_U = 1.10, ENTRY_A_DV = 0.28, ENTRY_M_U = 0.76, ENTRY_M_DV = 0.04, ENTRY_PASS_M = 0.04;
constexpr int    JAM_RETRIES = 2;
constexpr double JAM_M = 0.01, JAM_BACK_M = 0.06;
constexpr uint32_t JAM_MS = 1200;
constexpr double DOCK_RUN_M   = 0.30;   // straight run into the opening
constexpr double DOCK_PRE_M   = 0.08;   // close enough to the point in front: the run-in steers onto the line
constexpr double DOCK_DEPTH_M = 0.03;   // in the opening when the chip is this close to the measured depth (red: v <= 0.18, blue: v >= 3.40)
// 2026-12-09 red low goal run: the car stood in the goal (front ToF 45-51 mm, as at the marked pose) but the
// averaged Vive depth was about 3 cm short (the reading jumps by 2.5 cm there), so it never opened the
// gripper. The front ToF this close also counts as being against the goal, like a stalled push.
constexpr int    DOCK_NOSE_MM = 80;
// High goal, car test 2026-12-09: the gripper opened 3 cm short of the rail (front ToF 66 mm; 37..39 mm
// at the marks). Before it opens, the car pushes straight on until the front ToF reads PUSH_FRONT_MM or
// less, the wheels stop (under PUSH_STALL_M of travel in PUSH_STALL_MS), or PUSH_MAX_MS.
constexpr int    PUSH_FRONT_MM = 45;
constexpr double PUSH_STALL_M = 0.005;
constexpr uint32_t PUSH_STALL_MS = 400, PUSH_MAX_MS = 1500;
// Car test 2026-12-09: the car stopped at the rail and opened, the cube stayed on the rail edge; a push by
// hand sent it in. Now (team): push for PUSH_HOLD_MS whatever the ToF says, open the gripper, then
// PUSH_AGAIN times: back up for PUSH_BACK_MS and push again for PUSH_HOLD_MS.
constexpr uint32_t PUSH_HOLD_MS = 2000, PUSH_BACK_MS = 400;
constexpr int    PUSH_AGAIN = 2;
// Same day: the car came in at an angle from the left, the cube was in the goal but the chip was 11 cm to
// the side, so it kept correcting and never let go. The cube is at the claw tip (NOSE_M ahead of the chip):
// the tip inside the range counts as well, if the car is within DOCK_SKEW_DEG of facing the goal.
constexpr double DOCK_SKEW_DEG = 50;
// In the three-pose check the angled poses read 2 cm shallower than the geometry says (Vive jumps by
// 2.5 cm there), so a car more than DOCK_SKEW_MIN_DEG off straight gets this depth tolerance for the tip.
constexpr double DOCK_SKEW_MIN_DEG = 15;
constexpr double DOCK_SKEW_DEPTH_M = 0.05;
// Car test 2026-12-09 16:00, red low goal: the car stood 6 cm to the side and 12 deg off straight, the claw tip
// worked out inside the range, the gripper opened and the cube hit the edge of the goal. A low goal now counts
// only when the chip itself is inside the range and the car is within DOCK_SQUARE_DEG of straight; otherwise
// it backs out and runs in again. (The tip rule stays for the high goals.)
constexpr double DOCK_SQUARE_DEG = 8;
constexpr double DOCK_LEG_M   = 0.10;   // straight Vive track for one heading correction during a run-in
constexpr double DOCK_TOUCH_M = 0.06;   // stopped against the goal counts only this close to the measured depth
constexpr double DOCK_STEER_RAD_PER_M = 4;  // run-in: heading offset per metre off the centre line (max 25 deg)
constexpr uint32_t DOCK_STUCK_MS = 1200; // pushing but not moving: the car is against the wall
constexpr double M_PER_EDGE  = 2 * PI_ * 0.040 / 823.1;
constexpr double TRACK_M     = 0.200;    // effective track (tyre slip), same as SimpleWall
constexpr double CHIP_BACK_M = 0.040;    // Vive chip behind the axle

// Floor fit: [u w, v w, w] = H x [tan(ax), tan(ay), 1]. 2026-12-09 04:35, four OUT corner poses
// (ViveCalibration/data/corners_20261209.json). The base station had moved since the fit of 2026-12-08
// 23:05: the old fit put C3 31 cm and C4 29 cm towards the outer wall.
// The base station moves between sessions: the web page can send a newer fit (POST /fit).
// Fit of 2026-12-09 15:10 (four OUT corners read again: the 04:35 map had drifted 4..13 cm at the corners).
// 16:45: the corners had moved again in an hour (6..12 cm): fit from the four OUT corners read at 16:40..16:45.
// 18:xx: the readings jumped after a loss of lock (corners 5..26 cm off): fit from the four OUT corners read again.
// 20:30: corners read once more (1..2 cm from the fit before): fit from these.
inline double H[9] = {0.014779, 1.603686, 0.890377, -1.598017, -0.041208, 1.585213, -0.011614, -0.041938, 1};   // 2026-12-10 10:34, four OUT corners

inline void toField(double xUs, double yUs, double& u, double& v) {
  const double a = std::tan((xUs - 4067) * PI_ / 8333.3), b = std::tan((yUs - 4067) * PI_ / 8333.3);
  const double w = H[6] * a + H[7] * b + H[8];
  u = (H[0] * a + H[1] * b + H[2]) / w;
  v = (H[3] * a + H[4] * b + H[5]) / w;
}
// The decoder tells the two sweeps apart by the sync pulse width and sometimes hands them out exchanged
// (calibration 2026-12-09: 14 to 77 of about 110 frames, depending on the corner). A pair that lies off
// the field while the exchanged pair lies on it is exchanged back. Not used for /calib-state: a
// calibration must see the raw values.
inline bool onField(double u, double v) { return u > -0.10 && u < 1.624 && v > -0.10 && v < 3.7576; }
inline void unswap(uint16_t& x, uint16_t& y) {
  if (!x || !y) return;
  double u, v;
  toField(x, y, u, v);
  if (onField(u, v)) return;
  toField(y, x, u, v);
  if (onField(u, v)) { const uint16_t t = x; x = y; y = t; }
}

struct Input {
  uint32_t ms;
  bool viveNew;        // a new Vive window was decoded since the last call
  uint16_t vx, vy;     // us, 0 = no lock
  int front;           // front ToF mm, -1 = none
  int dL, dR;          // signed encoder edges since the last call
  int rf = -1, rr = -1;  // right-front / right-rear ToF mm, -1 = none
  int farFront = -1, farRf = -1, farRr = -1;   // the same three with the sensors' full range (start heading check)
};
struct Output { int left, right; const char* status; bool done; };
struct Pt { double u, v; };

inline double wrap(double a) { return std::remainder(a, 2 * PI_); }
inline double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
// Wheel outputs of the Vive controller, scaled together to at most NAV_MAX_PWM (70% duty).
inline void limitPwm(int& left, int& right, bool lowGoal = false) {
  const int top = std::abs(left) > std::abs(right) ? std::abs(left) : std::abs(right);
  const int most = lowGoal && (left > 0) == (right > 0) && left && right ? NAV_LOW_MAX_PWM : NAV_MAX_PWM;
  if (top <= most) return;
  left = int(std::lround(left * double(most) / top));
  right = int(std::lround(right * double(most) / top));
}
inline double rad(double deg) { return deg * PI_ / 180; }
inline bool onRamp(Pt p) { return p.u < RAMP_U && p.v > RAMP_V0 && p.v < RAMP_V1; }
inline bool inGoal(Pt p) {
  return p.u < GOAL_U && ((p.v > GOAL_A0 && p.v < GOAL_A1) || (p.v > GOAL_B0 && p.v < GOAL_B1));
}
inline bool goalKeep(Pt p) { return p.u < GOAL_KEEP_U && p.v > GOAL_KEEP_V0 && p.v < GOAL_KEEP_V1; }
inline bool keepOut(Pt p) { return (p.u < KEEP_U && p.v > KEEP_V0 && p.v < KEEP_V1) || goalKeep(p); }
// Nearest point outside the keep-out areas: beside the goals, into an end pocket, or out to the
// open-floor lane.
inline Pt escape(Pt p) {
  if (!keepOut(p)) return p;
  if (goalKeep(p)) return {GOAL_LANE_U, p.v};
  if (p.v < RAMP_V0 + 0.02) return {p.u, POCKET_V0};
  if (p.v > RAMP_V1 - 0.02) return {p.u, POCKET_V1};
  return {LANE_U, p.v};
}
inline bool blocked(Pt a, Pt b) {
  const int n = int(std::hypot(b.u - a.u, b.v - a.v) / 0.02) + 1;
  for (int i = 0; i <= n; ++i)
    if (keepOut({a.u + (b.u - a.u) * i / n, a.v + (b.v - a.v) * i / n})) return true;
  return false;
}

// Distance from (u, v) along heading th to the nearest field wall, ramp face or high-goal face.
inline double wallAhead(double u, double v, double th) {
  const double c = std::cos(th), s = std::sin(th);
  double best = 9;
  auto hitU = [&](double wallU, double v0, double v1) {
    if (std::fabs(c) < 1e-6) return;
    const double r = (wallU - u) / c, hv = v + r * s;
    if (r > 0 && r < best && hv >= v0 && hv <= v1) best = r;
  };
  auto hitV = [&](double wallV, double u0, double u1) {
    if (std::fabs(s) < 1e-6) return;
    const double r = (wallV - v) / s, hu = u + r * c;
    if (r > 0 && r < best && hu >= u0 && hu <= u1) best = r;
  };
  hitU(0, 0, FIELD_L); hitU(FIELD_W, 0, FIELD_L); hitV(0, 0, FIELD_W); hitV(FIELD_L, 0, FIELD_W);
  hitU(RAMP_U, RAMP_V0, RAMP_V1); hitV(RAMP_V0, 0, RAMP_U); hitV(RAMP_V1, 0, RAMP_U);
  hitU(GOAL_U, GOAL_A0, GOAL_A1); hitV(GOAL_A0, RAMP_U, GOAL_U); hitV(GOAL_A1, RAMP_U, GOAL_U);
  hitU(GOAL_U, GOAL_B0, GOAL_B1); hitV(GOAL_B0, RAMP_U, GOAL_U); hitV(GOAL_B1, RAMP_U, GOAL_U);
  return best;
}

struct Controller {
  enum class State : uint8_t { Locate, FindHeading, Turn, Pause, Drive, Back, Sidestep, Settle, Done, BackOff, Push, Probe };
  State state = State::Done, next = State::Drive;
  uint32_t startMs = 0, stateMs = 0, lastMs = 0, lastFixMs = 0;
  double tu = 0, tv = 0;            // target (chip), m
  double pu = 0, pv = 0, th = 0;    // chip position (m) and heading (rad, not wrapped)
  double turnRate = 0;              // rad/s, smoothed
  double travel = 0, mark = 0;      // m, signed encoder travel; mark = travel at state entry
  bool poseKnown = false, headingKnown = false, adjust = false, rev = false, frozen = false;
  int fixes = 0, far = 0, attempts = 0, avoids = 0, findTries = 0;
  Pt wp[10] = {};
  double probeU = 0, probeV = 0, probeTh = 0, rawU = 0, rawV = 0;   // first straight: start pose, last Vive reading
  int probeFix = 0, probeHits = 0;
  bool endChosen = false;           // high goal: ramp end picked
  bool swing = false;               // far ramp end behind the car: first a point out from the trays (see entryPath)
  bool fromWall = false;            // the wall follower stopped the car beside the goal: only turn to it and run in
  int jams = 0;                     // jams on the current leg
  int tightFrom = -1;               // ramp entrance: waypoints from this one on are taken slowly and exactly
  double jamMark = 0;               // travel and time of the last wheel movement on a leg
  uint32_t jamMs = 0;
  int wpCount = 0, wpNext = 0;
  double goalTh = 0, legU = 0, legV = 0;
  bool anchorOn = false, anchorRev = false;   // start of the straight Vive track for the heading
  double anchorU = 0, anchorV = 0, anchorTh = 0;
  double stuckU = 0, stuckV = 0;
  uint32_t stuckMs = 0;
  double sumU = 0, sumV = 0;        // Vive readings averaged while stopped
  int sumN = 0;
  double errorM = -1;               // last measured stopped distance to the target
  // Pivots: the tyres slip, so the encoders misread the turn. The first Vive heading after a pivot
  // shows by how much; turnScale (real turn / encoder turn) learns it.
  double turnScale = 1, pivotStartTh = 0, pivotTurned = 0;
  bool pivotKnown = false, pivotCheck = false, bigOnce = false;
  double offDist = 0;               // correction: how far to back off before the run-in
  bool straightFix = false;         // correction: straight along the heading, no steering to the target
  double avoidTh = 0;               // heading when the obstacle was met
  bool passing = false;             // going round: second part, past the obstacle on the old heading
  double avoidSide = 1;             // +1 left, -1 right; left first, the other side if that one is blocked
  bool dock = false, docking = false, touched = false, atGoal = false;   // low-goal scoring
  double dockU = 0, dockV = 0, dockTh = 0, dockSide = 0.03, dockRun = DOCK_RUN_M;
  int squareTries = 0;              // extra short turns to square up before a run into a goal
  double pushMark = 0;              // high goal, push to the rail: travel and time of the last movement
  int pushStep = 0;                 // 0 first push, odd: backing up, even: pushing again
  bool release = false;             // set once after the first push: the board opens the gripper and clears it
  uint32_t pushMs = 0;
  bool simple = false;              // start heading given: no heading search, no going round
  double startTh = 0;               // the start heading after the ToF check (for the log)
  bool high = false;                // high goal: stage 0 to the ramp end, stage 1 up the ramp and in
  int stage = 0;
  char text[56] = "Idle";

  // Returns nullptr when started, else why the target is refused.
  const char* start(uint32_t ms, int xUs, int yUs) {
    double u, v;
    toField(xUs, yUs, u, v);
    if (!(u >= 0 && u <= FIELD_W && v >= 0 && v <= FIELD_L)) return "Target is outside the field";
    if (onRamp({u, v})) return "Target is on the ramp";
    if (inGoal({u, v})) return "Target is inside a high goal";
    *this = Controller{};
    tu = u; tv = v;
    state = State::Locate;
    startMs = stateMs = lastMs = ms;
    return nullptr;
  }

  // To a field point (m). known / heading as in startScore.
  const char* startField(uint32_t ms, double u, double v, bool known = false, double heading = 0) {
    if (!(u >= 0 && u <= FIELD_W && v >= 0 && v <= FIELD_L) || onRamp({u, v}) || inGoal({u, v})) return "Target is not on the open floor";
    *this = Controller{};
    tu = u; tv = v;
    simple = known;
    if (known) { th = heading; headingKnown = true; }
    state = State::Locate;
    startMs = stateMs = lastMs = ms;
    return nullptr;
  }

  // Score in goal 0 (red low, near wall), 1 (blue low, far wall), 2 (red high) or 3 (blue high).
  // known: the car was put down square with its nose along `heading` (rad). Then there is no drive to
  // find the heading and nothing is gone round: straight legs along the planned path (team decision
  // 2026-12-09 after a run that set off the wrong way and kept backing off the wall and a box).
  // farEnd (high goal): climb from the far ramp end (C3-C4), whichever way the nose points (beacon run).
  void startScore(uint32_t ms, int goal, bool known = false, double heading = 0, bool farEnd = false) {
    const bool up = goal >= 2;
    const LowGoal g = up ? HIGH_GOALS[goal == 3] : LOW_GOALS[goal == 1];
    *this = Controller{};
    simple = known;
    if (known) { th = heading; headingKnown = true; }
    dock = true; high = up; dockU = g.u; dockV = g.v; dockTh = g.th; dockSide = g.side;
    dockRun = up ? HIGH_RUN_M : DOCK_RUN_M;
    tu = g.u - dockRun * std::cos(g.th); tv = g.v - dockRun * std::sin(g.th);
    if (up) { tu = RAMP_LANE_U; tv = goal == 3 || farEnd ? POCKET_V1 : POCKET_V0; endChosen = farEnd; }   // first to the ramp end
    state = State::Locate;
    startMs = stateMs = lastMs = ms;
  }

  void enter(State s, uint32_t ms) { state = s; stateMs = ms; mark = travel; anchorOn = false; jamMark = travel; jamMs = ms; }
  // Map distance along direction dir from the point (ahead, right) of the chip, car heading h.
  double mapRange(double ahead, double right, double h, double dir) const {
    const double c = std::cos(h), s = std::sin(h);
    return wallAhead(clampd(pu + ahead * c + right * s, 0.01, FIELD_W - 0.01),
                     clampd(pv + ahead * s - right * c, 0.01, FIELD_L - 0.01), dir);
  }
  // The told start heading or the square heading that fits the three ToF and the map clearly better.
  double tofHeading(const Input& in, double told) const {
    auto misfit = [&](double h) {
      auto one = [&](int mm, double pred) {
        if (mm > 0 && mm <= TOF_CHECK_MAX_MM) return std::fmin(std::fabs(mm * 0.001 - pred), 0.30);
        return pred < 0.50 ? 0.15 : 0.0;   // nothing seen where the map has a wall near by (the front ToF
                                           // often reads nothing at a low-goal opening)
      };
      return one(in.farFront, mapRange(NOSE_M, 0, h, h)) +
             one(in.farRf, mapRange(TOF_BASE_M / 2, HALF_WIDTH_M, h, h - PI_ / 2)) +
             one(in.farRr, mapRange(-TOF_BASE_M / 2, HALF_WIDTH_M, h, h - PI_ / 2));
    };
    double best = told, fit = misfit(told) - TOF_CHECK_GAIN_M;
    for (int k = 1; k < 4; ++k) {
      const double m = misfit(told + k * PI_ / 2);
      if (m < fit) { fit = m; best = told + k * PI_ / 2; }
    }
    return best;
  }
  // Heading from the two right ToF on a wall of the map. The wall direction k x 90 deg is the one
  // with the wall on the right; it must lie where the map has a wall, ramp side or goal face at the
  // measured distance. False if none fits, or (heading still unknown) more than one does.
  bool wallHeading(const Input& in, double& out) const {
    if (!poseKnown || in.rf <= 0 || in.rr <= 0 || in.rf > WALL_TOF_MAX_MM || in.rr > WALL_TOF_MAX_MM) return false;
    const double skew = std::atan2((in.rf - in.rr) * 0.001, TOF_BASE_M);   // + = nose away from the wall
    if (std::fabs(skew) > rad(WALL_SKEW_DEG)) return false;
    const double gap = 0.0005 * (in.rf + in.rr) * std::cos(skew) + HALF_WIDTH_M;   // car centre line to the wall
    int found = 0;
    for (int k = 0; k < 4; ++k) {
      const double along = k * PI_ / 2;
      if (headingKnown && std::fabs(wrap(along + skew - th)) > rad(30)) continue;
      if (std::fabs(wallAhead(pu, pv, along - PI_ / 2) - gap) > WALL_MATCH_M) continue;
      if (!headingKnown) {   // two walls can fit (a pocket): the front ToF must agree with the map too
        const double ahead = mapRange(NOSE_M, 0, along + skew, along + skew);
        if (in.front > 0 ? std::fabs(ahead - in.front * 0.001) > 0.08 : ahead < 0.20) continue;
      }
      out = along + skew;
      ++found;
    }
    return found == 1;
  }
  // Run-in heading: square to the wall, leaning towards the centre line of the opening.
  double dockWant() const {
    const double side = (tv - pv) * std::cos(dockTh) - (tu - pu) * std::sin(dockTh);
    return dockTh + clampd(DOCK_STEER_RAD_PER_M * side, -rad(25), rad(25));
  }
  double distTo(Pt p) const { return std::hypot(p.u - pu, p.v - pv); }
  // The car is in front of the goal and about to run in: the lift may be set now. High goals: only
  // on the way up the ramp (stage 1), inside the rectangle between the two high goals.
  bool liftZone() const {
    if (!high) return docking;
    return stage == 1 && poseKnown && pu < RAMP_U && pv >= HIGH_ZONE_V0 && pv <= HIGH_ZONE_V1;
  }
  Output finish(const char* what) {
    if (errorM >= 0) snprintf(text, sizeof(text), "Nav: %s, error %d mm", what, int(errorM * 1000 + 0.5));
    else snprintf(text, sizeof(text), "Nav: %s", what);
    state = State::Done;
    return {0, 0, text, true};
  }
  // Speed v and steering turn (> 0 = left); keep the steering difference at full duty.
  static Output mix(int v, double turn, const char* status) {
    int left = int(std::lround(v - turn)), right = int(std::lround(v + turn));
    const int over = (left > right ? left : right) - 255, under = -255 - (left < right ? left : right);
    if (over > 0) { left -= over; right -= over; }
    if (under > 0) { left += under; right += under; }
    return {left, right, status, false};
  }

  // Path from the current position to the target round the ramp and the high goals: the shortest
  // chain of free straight legs through the corner points of the keep-out areas (two ramp-end
  // gates, two goal corners). Straight if that is free.
  void plan() {
    const Pt from = {pu, pv}, target = {tu, tv};
    Pt a = escape(from);
    // Simple mode makes no step to the side. Beside the high goals: straight on past them. In the strip
    // along the ramp (the fixed start at the blue low goal, u 0.715, is 5 mm inside it): the path is
    // planned from the free point beside the car, and the car steers to the first point after it.
    // Before 2026-12-09 the start node stayed in the strip, every leg from it counted as blocked, and
    // the car went straight for the target into the blue high goal (simulation).
    bool skipStart = false;
    if (simple) {
      if (goalKeep(from)) { a = from; a.v = tv < pv ? GOAL_KEEP_V0 - 0.02 : GOAL_KEEP_V1 + 0.02; }
      else {
        // Car test 2026-12-09 04:00, start read as (0.61, 3.46): after the first straight the free point
        // was taken in the far pocket behind the car, the car turned round on the spot to reach it, lost
        // its heading and ran along the far wall. On the floor beside the ramp the free point is the lane
        // beside the car, never a point behind it.
        skipStart = true;
        a = pu > RAMP_U - 0.10 && pu < LANE_U ? Pt{LANE_U, pv} : from;
      }
    }
    Pt b = escape(target);
    // Target beside the rail or a goal: nose-first the claw would hit it, so come in alongside.
    if (b.u != target.u)
      b.v = clampd(tv + (a.v < tv ? -RAIL_RUN_M : RAIL_RUN_M), 0.15, FIELD_L - 0.15);
    constexpr int N = 6;   // node 0 = start, 5 = end, 1..4 = corner points
    const Pt node[N] = {a, {GATE_U, POCKET_V0}, {GATE_U, POCKET_V1},
                        {GOAL_LANE_U, GOAL_CORNER_V0}, {GOAL_LANE_U, GOAL_CORNER_V1}, b};
    double dist[N];
    int prev[N];
    bool done[N] = {};
    for (int i = 0; i < N; ++i) { dist[i] = 1e9; prev[i] = -1; }
    dist[0] = 0;
    for (int round = 0; round < N; ++round) {   // Dijkstra over six nodes
      int k = -1;
      for (int i = 0; i < N; ++i) if (!done[i] && (k < 0 || dist[i] < dist[k])) k = i;
      if (k < 0 || dist[k] >= 1e9) break;
      done[k] = true;
      for (int i = 0; i < N; ++i) {
        if (done[i] || blocked(node[k], node[i])) continue;
        const double d = dist[k] + std::hypot(node[i].u - node[k].u, node[i].v - node[k].v);
        if (d < dist[i]) { dist[i] = d; prev[i] = k; }
      }
    }
    int chain[N], count = 0;
    if (prev[N - 1] >= 0) for (int i = prev[N - 1]; i > 0; i = prev[i]) chain[count++] = i;   // no path: go straight
    wpCount = wpNext = 0;
    auto add = [&](Pt p) {
      const Pt last = wpCount ? wp[wpCount - 1] : from;
      if (std::hypot(p.u - last.u, p.v - last.v) > 0.05) wp[wpCount++] = p;
    };
    if (!skipStart) add(a);
    for (int i = count - 1; i >= 0; --i) add(node[chain[i]]);
    add(b);
    if (!wpCount || std::hypot(tu - wp[wpCount - 1].u, tv - wp[wpCount - 1].v) > 1e-6) wp[wpCount++] = target;
    else wp[wpCount - 1] = target;
  }

  // Known start heading, open floor: steer while driving, no exact turns on the spot.
  bool easy() const { return simple && !docking && !adjust && !(tightFrom >= 0 && wpNext >= tightFrom) && !(high && stage == 1); }
  // Start the leg to wp[wpNext]: pivot first if the heading is off, reverse if it is close behind.
  void beginLeg(uint32_t ms) {
    const Pt p = wp[wpNext];
    const double bearing = docking ? dockWant() : std::atan2(p.v - pv, p.u - pu), off = std::fabs(wrap(bearing - th));
    rev = !docking && distTo(p) < REVERSE_M && off > rad(adjust ? 90 : 100);   // into a goal: always nose first
    const double e = wrap(bearing + (rev ? PI_ : 0) - th);
    const double d = distTo(p);
    legU = d > 1e-6 ? (p.u - pu) / d : 0;
    legV = d > 1e-6 ? (p.v - pv) / d : 0;
    if (docking) { legU = std::cos(dockTh); legV = std::sin(dockTh); }
    frozen = false;
    straightFix = false;
    squareTries = 0;
    stuckU = pu; stuckV = pv; stuckMs = ms;
    if (std::fabs(e) > rad(easy() ? SIMPLE_TURN_DEG : TURN_FIRST_DEG)) { goalTh = th + e; next = State::Drive; beginTurn(ms); }
    else enter(State::Drive, ms);
  }
  // High goal, stage 1: straight along the ramp to just behind the pose. The turn there is about the
  // axle, CHIP_BACK_M ahead of the chip: aim so that the axle ends on the line into the goal and the
  // chip ends dockRun behind the pose. fromLow: the car comes from the near (low v) end.
  void rampLeg(bool fromLow) {
    stage = 1;
    tu = dockU - dockRun + CHIP_BACK_M;
    tv = dockV + (fromLow ? -CHIP_BACK_M : CHIP_BACK_M);
    attempts = 0;
    adjust = false;
  }
  // Start driving to the target: on the ramp straight at it, elsewhere by the planned path.
  void path() {
    tightFrom = -1;
    if (high && stage == 1 && !docking) { wp[0] = {tu, tv}; wpCount = 1; wpNext = 0; }
    else if (high && stage == 0) {
      if (simple && !endChosen) {   // the ramp end the nose points to; nose across the field: the nearer one
        const double s = std::sin(th);
        tv = (std::fabs(s) > 0.5 ? s > 0 : pv > FIELD_L / 2) ? POCKET_V1 : POCKET_V0;
        endChosen = true;
      }
      entryPath();
    }
    else plan();
  }
  void route(uint32_t ms) { path(); beginLeg(ms); }
  // High goal, stage 0: approach point, pocket mouth, ramp centre line in the pocket (see ENTRY_*).
  void entryPath() {
    const Pt q = {tu, tv};
    const double s = tv < FIELD_L / 2 ? 1 : -1;   // near end: the field is on the +v side of the pocket
    const Pt a = {ENTRY_A_U, tv + s * ENTRY_A_DV}, m = {ENTRY_M_U, tv + s * ENTRY_M_DV};
    wpCount = wpNext = 0;
    if (!(pu < m.u + 0.05 && s * (pv - m.v) < 0.08)) {        // not in the pocket yet
      if (s * (pv - a.v) > 0.10) { tu = a.u; tv = a.v; plan(); tu = q.u; tv = q.v; }
      // Turned round beside the trays (beacon run): the turn on the spot ends up to 20 deg short and the car
      // then ran onto the blue tray (simulation). First a point further out from the trays.
      if (swing && wpCount < 6 && pv < GOAL_KEEP_V1 + 0.10 && pv + 0.30 < a.v) {
        for (int i = wpCount; i > 0; --i) wp[i] = wp[i - 1];
        wp[0] = {clampd(pu + 0.15, 1.20, 1.32), pv + 0.30};
        ++wpCount;
      }
      swing = false;
      tightFrom = wpCount;
      wp[wpCount++] = m;
    } else tightFrom = 0;
    wp[wpCount++] = q;
  }
  void setDock() {
    docking = true;
    tu = dockU; tv = dockV;
    attempts = 0;
    adjust = true;
    wp[0] = {tu, tv};
    wpCount = 1; wpNext = 0; tightFrom = -1;
  }
  void startDock(uint32_t ms) { setDock(); beginLeg(ms); }   // in front of the goal: the run into it
  void backOut(uint32_t ms) {   // jammed: a little back, then the leg to wp[wpNext]
    rev = true; offDist = JAM_BACK_M; goalTh = th;
    stuckU = pu; stuckV = pv; stuckMs = ms;
    enter(State::BackOff, ms);
  }
  void beginTurn(uint32_t ms) { pivotStartTh = th; pivotKnown = headingKnown; pivotCheck = false; enter(State::Turn, ms); }
  Output startAvoid(uint32_t ms, const char* why) {
    if (++avoids > MAX_AVOIDS) return finish("blocked");
    if (state == State::Drive) avoidTh = th;   // a repeat while going round keeps the first heading
    enter(State::Back, ms);
    return {0, 0, why, false};
  }

  // One accepted Vive position (raw fit output, m).
  void fix(double u, double v, uint32_t ms) {
    rawU = u; rawV = v;
    if (!poseKnown || far >= 3) {            // first reading, or three far-off in a row: the car is there
      pu = u; pv = v; poseKnown = true; fixes = 1; far = 0; anchorOn = false;
    } else {
      pu += 0.6 * (u - pu); pv += 0.6 * (v - pv); ++fixes;
    }
    lastFixMs = ms;
    if (std::hypot(u - stuckU, v - stuckV) > 0.03) { stuckU = u; stuckV = v; stuckMs = ms; }
    if (state == State::Settle && ms - stateMs >= 450) { sumU += u; sumV += v; ++sumN; }
    // Heading from the Vive track of a straight stretch.
    const bool straight = state == State::Drive || state == State::FindHeading || state == State::Sidestep ||
                          state == State::BackOff;
    if (!straight) { anchorOn = false; return; }
    if (!anchorOn || anchorRev != rev || std::fabs(th - anchorTh) > rad(45)) {  // an arc is fine: chord = mean heading
      anchorOn = true; anchorRev = rev; anchorU = u; anchorV = v; anchorTh = th;
      return;
    }
    const double du = u - anchorU, dv = v - anchorV;
    // Into a goal the runs are short (13 cm on the ramp top): take the heading from a shorter track.
    if (std::hypot(du, dv) < (headingKnown && !docking ? HEADING_LEG_M : docking ? DOCK_LEG_M : FIRST_LEG_M)) return;
    const double viveTh = std::atan2(dv, du) + (rev ? PI_ : 0);
    double correction = wrap(viveTh - 0.5 * (th + anchorTh));  // track direction = mean heading
    // A sudden large correction is more likely a bad Vive frame: believe it only the second time, and
    // from a new track. (Keeping the suspect reading as the start of the next track made one bad frame
    // count twice: simulation 2026-12-09, heading 31 deg wrong, car into a high goal.)
    if (headingKnown && std::fabs(correction) > rad(25) && !bigOnce) {
      bigOnce = true; anchorOn = false;
      return;
    }
    bigOnce = false;
    if (pivotCheck) {
      const double ratio = (pivotTurned + correction) / pivotTurned;
      if (ratio > 0.5 && ratio < 1.5) turnScale = clampd(turnScale * (1 + 0.6 * (ratio - 1)), 0.6, 1.4);
      pivotCheck = false;
    } else if (headingKnown) correction *= 0.8;
    th += correction;
    goalTh += correction;
    headingKnown = true;
    anchorU = u; anchorV = v; anchorTh = th;
  }

  Output step(const Input& in) {
    if (state == State::Done) return {0, 0, text, true};
    const double dt = clampd((in.ms - lastMs) * 0.001, 0, 0.1);
    lastMs = in.ms;
    // Odometry. The chip sits CHIP_BACK_M behind the axle, so a pivot moves it sideways.
    const double sl = in.dL * M_PER_EDGE, sr = in.dR * M_PER_EDGE, ds = 0.5 * (sl + sr);
    const double dth = (sr - sl) / TRACK_M * (sl * sr < 0 ? turnScale : 1);
    th += dth;
    travel += ds;
    pu += ds * std::cos(th) + CHIP_BACK_M * dth * std::sin(th);
    pv += ds * std::sin(th) - CHIP_BACK_M * dth * std::cos(th);
    if (dt > 0) turnRate = 0.6 * turnRate + 0.4 * dth / dt;

    if (in.viveNew && in.vx && in.vy) {
      double u, v;
      toField(in.vx, in.vy, u, v);
      const bool inside = u > -0.05 && u < FIELD_W + 0.05 && v > -0.05 && v < FIELD_L + 0.05;
      if (inside) {
        if (poseKnown && std::hypot(u - pu, v - pv) > JUMP_M) ++far; else far = 0;
        if (!far || far >= 3) fix(u, v, in.ms);
      }
    }
    if (in.ms - startMs >= TIMEOUT_MS) return finish("timeout");
    const uint32_t age = in.ms - stateMs;
    const bool frontNear = in.front > 0 && in.front < FRONT_STOP_MM;
    if (in.ms - lastFixMs > 500) stuckMs = in.ms;   // no Vive: cannot judge, drive on by encoders
    auto stuck = [&] { return in.ms - stuckMs >= STUCK_MS; };   // asked where it is used: a state change restarts stuckMs
    // Something very close that is not a wall of the map: ahead, or on the right side.
    const bool frontHit = in.front > 0 && in.front < FRONT_AVOID_MM &&
        in.front * 0.001 < mapRange(NOSE_M, 0, th, th) - WALL_MARGIN_M;
    auto sideNear = [&](int mm, double ahead) {
      return mm > 0 && mm < SIDE_AVOID_MM && mm * 0.001 < mapRange(ahead, HALF_WIDTH_M, th, th - PI_ / 2) - WALL_MARGIN_M;
    };
    const bool sideHit = sideNear(in.rf, TOF_BASE_M / 2) || sideNear(in.rr, -TOF_BASE_M / 2);

    switch (state) {
      case State::Locate:
        if (fixes >= 3) {
          if (fromWall && dock && headingKnown) {   // beside the goal already: turn to it and run in
            if (high) { stage = 1; startDock(in.ms); break; }
            setDock();                      // low goal: face it, back off a little, run in
            rev = true; offDist = WALL_DOCK_BACK_M;
            goalTh = th + wrap(dockTh - th);
            next = State::BackOff;
            beginTurn(in.ms);
            break;
          }
          // Started on the ramp (car test 2026-12-09: it tried to get back down to the ramp end and took
          // the rail for an obstacle until the timeout): go straight along the ramp.
          if (high && stage == 0 && onRamp({pu, pv})) rampLeg(pv < dockV);
          if (std::hypot(tu - pu, tv - pv) <= ARRIVE_M) { enter(State::Settle, in.ms); sumU = sumV = 0; sumN = 0; break; }
          if (headingKnown) {                          // start heading given by the page
            if (simple) {
              // The told heading stands (team, 2026-12-09: "the heading is as I put the car down, do not waste
              // time"). Until then the three ToF could turn it by 90 or 180 deg when another square heading
              // fitted the map better: car test 16:00, beside the beacon (not on the map), -90 became +90 and the
              // car wandered for 4 s. The first straight still checks the heading against the Vive track.
              startTh = th;
              // Far ramp end asked for with the nose the other way: no first straight away from it.
              const bool away = high && endChosen && std::sin(th) < -0.5;
              swing = away;
              if (!(in.front > 0 && in.front < PROBE_FRONT_MM) && !(high && stage == 1) && !away) {
                probeU = pu; probeV = pv; probeTh = goalTh = th; probeFix = fixes; probeHits = 0;
                enter(State::Probe, in.ms);
                break;
              }
            }
            route(in.ms);
            break;
          }
          double wallTh;
          if (wallHeading(in, wallTh)) {          // beside a wall: the heading is known without moving
            th = wallTh; headingKnown = true;
            route(in.ms);
            break;
          }
          rev = in.front > 0 && in.front < 300;   // facing a wall: find the heading in reverse
          goalTh = th;
          enter(State::FindHeading, in.ms);
          // The stopped position is the start of the heading track.
          anchorOn = true; anchorRev = rev; anchorU = pu; anchorV = pv; anchorTh = th;
          stuckU = pu; stuckV = pv; stuckMs = in.ms;
          break;
        }
        if (age >= 3000) return finish("no Vive signal");
        return {0, 0, "Nav: waiting for Vive", false};

      case State::Probe: {  // first straight: the Vive track shows which way the nose really points
        const double du = rawU - probeU, dv = rawV - probeV;
        if (fixes != probeFix) { probeFix = fixes; probeHits = std::hypot(du, dv) >= PROBE_M ? probeHits + 1 : 0; }
        if (probeHits >= 2) {
          const double turned = th - probeTh, track = std::atan2(dv, du) - 0.5 * turned;   // heading at its start
          if (std::fabs(wrap(track - probeTh)) > rad(PROBE_OFF_DEG)) {
            const double square = std::round(track / (PI_ / 2)) * (PI_ / 2);
            th = (std::fabs(wrap(track - square)) <= rad(25) ? square : track) + turned;
          }
          pu = rawU; pv = rawV;
          startTh = th - turned;
          route(in.ms);
          break;
        }
        if ((in.front > 0 && in.front < PROBE_FRONT_MM) || age >= PROBE_MS) { route(in.ms); break; }
        return mix(PROBE_PWM, clampd(STEER_PWM_PER_RAD * wrap(goalTh - th), -STEER_MAX_PWM, STEER_MAX_PWM), "Nav: first straight");
      }

      case State::FindHeading: {  // straight until the Vive track gives the heading
        if (headingKnown) { route(in.ms); break; }
        // Other way if blocked ahead, or the wheels turn but the Vive position stays (against a wall).
        if (std::fabs(travel - mark) > 0.5 || (!rev && frontNear) || age >= 4000 || in.ms - stuckMs >= 1000) {
          if (++findTries >= 3) return finish("heading not found");
          rev = !rev;
          enter(State::FindHeading, in.ms);
          stuckMs = in.ms;
          return {0, 0, "Nav: finding heading", false};
        }
        return mix(rev ? -CRUISE_PWM : CRUISE_PWM, clampd(STEER_PWM_PER_RAD * wrap(goalTh - th), -STEER_MAX_PWM, STEER_MAX_PWM),
                   "Nav: finding heading");
      }

      case State::Turn: {  // pivot to goalTh, stop early by the coast
        if (age == 0) return {0, 0, "Nav: turning", false};   // cut both wheels, then pivot from rest
        const double e = wrap(goalTh - th), coast = std::fabs(turnRate) * PIVOT_COAST_S;
        if (std::fabs(e) <= rad(3) + coast || age >= 4000) {
          const State after = next;
          enter(State::Pause, in.ms);
          next = after;
          return {0, 0, "Nav: turn done", false};
        }
        const int p = adjust && !docking ? ADJUST_PWM : PIVOT_PWM;   // squaring up to a goal is a big turn
        return {e > 0 ? -p : p, e > 0 ? p : -p, "Nav: turning", false};
      }

      case State::Pause:   // let the pivot coast out before the next leg
        if (age < 200) return {0, 0, "Nav: turn done", false};
        pivotTurned = th - pivotStartTh;
        pivotCheck = pivotKnown && std::fabs(pivotTurned) > rad(30);
        {
          double wallTh;                          // beside a wall: the true heading after the pivot
          if (wallHeading(in, wallTh)) { th += wrap(wallTh - th); pivotCheck = false; }
        }
        if (docking && next == State::Drive && squareTries < 2 && std::fabs(wrap(dockWant() - th)) > rad(10)) {
          ++squareTries;                  // the turn stopped short or ran over: square up before the run in
          goalTh = th + wrap(dockWant() - th);
          beginTurn(in.ms);
          break;
        }
        enter(next, in.ms);
        stuckMs = in.ms;
        break;

      case State::Back:
        if (mark - travel >= AVOID_BACK_M || age >= 1200) {
          goalTh = avoidTh + avoidSide * rad(AVOID_TURN_DEG);
          passing = false;
          rev = false;
          next = State::Sidestep;
          beginTurn(in.ms);
          return {0, 0, "Nav: backed up", false};
        }
        return {-BACK_PWM, -BACK_PWM, "Nav: backing up to go round", false};

      case State::Sidestep:
        if (stuck()) {
          if (!passing) avoidSide = -avoidSide;   // stuck on the way sideways: that side is blocked, try the other
          return startAvoid(in.ms, "Nav: stuck again");
        }
        // Sideways part: anything close ahead (a wall too) ends it early; then pass on the old heading.
        if (travel - mark >= (passing ? AVOID_PASS_M : AVOID_SIDE_M) || age >= 3500 || (!passing && frontNear)) {
          if (passing) { passing = false; route(in.ms); break; }
          passing = true;             // sideways done: back on the old heading to get past it
          goalTh = th + wrap(avoidTh - th);
          next = State::Sidestep;
          beginTurn(in.ms);
          break;
        }
        return mix(CRUISE_PWM, clampd(STEER_PWM_PER_RAD * wrap(goalTh - th), -STEER_MAX_PWM, STEER_MAX_PWM),
                   "Nav: going round");

      case State::Settle: {  // stopped: average the Vive position, then finish or correct at 50%
        // No Vive reading at all (02:40: it went on from a position 20 cm wrong): wait for one up to 5 s.
        if ((sumN < SETTLE_FIXES && age < 2000) || (!sumN && age < 5000)) return {0, 0, "Nav: checking position", false};
        if (sumN) { pu = sumU / sumN; pv = sumV / sumN; }
        errorM = std::hypot(tu - pu, tv - pv);
        if (high && stage == 0 && (errorM <= DOCK_PRE_M || attempts >= MAX_ADJUSTS)) {
          rampLeg(tv < dockV);            // at the ramp end: straight up the ramp to just behind the pose
          route(in.ms);
          break;
        }
        // In front of the goal. On the ramp top there is no room to correct: go straight in.
        if (dock && !docking && (!high || stage == 1) && (high || errorM <= DOCK_PRE_M || attempts >= MAX_ADJUSTS)) {
          startDock(in.ms);               // in front of the goal: now the run into the opening
          break;
        }
        if (docking) {
          const double gc = std::cos(dockTh), gs = std::sin(dockTh);
          const double ahead = (tu - pu) * gc + (tv - pv) * gs;
          const double side = (tv - pv) * gc - (tu - pu) * gs;
          // Claw tip (where the cube is) against the tip of the marked pose.
          const double du = tu + NOSE_M * gc - (pu + NOSE_M * std::cos(th)), dv = tv + NOSE_M * gs - (pv + NOSE_M * std::sin(th));
          const double tipAhead = du * gc + dv * gs, tipSide = dv * gc - du * gs;
          const bool nose = in.front > 0 && in.front <= DOCK_NOSE_MM;
          auto inGoal = [&](double a, double sd, double depth) {
            return std::fabs(sd) <= dockSide && (a <= depth || ((touched || nose) && a <= DOCK_TOUCH_M));
          };
          const double skew = std::fabs(wrap(th - dockTh));
          const bool square = high || skew <= rad(DOCK_SQUARE_DEG);
          if (high ? inGoal(ahead, side, DOCK_DEPTH_M) ||
                     (skew <= rad(DOCK_SKEW_DEG) && inGoal(tipAhead, tipSide, skew >= rad(DOCK_SKEW_MIN_DEG) ? DOCK_SKEW_DEPTH_M : DOCK_DEPTH_M))
                   : square && inGoal(ahead, side, DOCK_DEPTH_M)) {
            // High goal: push to the rail, open, push twice more. Low goal (team, 2026-12-09): push on for
            // PUSH_HOLD_MS, then the board opens the gripper.
            pushMark = travel; pushMs = in.ms; pushStep = 0; enter(State::Push, in.ms); break;
            atGoal = true;
            return finish("at goal");
          }
          if (attempts >= MAX_ADJUSTS) return finish("stopped");
          ++attempts;
          touched = false;
          if (std::fabs(side) <= dockSide && square) { beginLeg(in.ms); break; }   // on the line, not in yet
          rev = true;                     // off to the side: back out straight and run in again
          offDist = dockRun;
          goalTh = th;
          stuckU = pu; stuckV = pv; stuckMs = in.ms;
          enter(State::BackOff, in.ms);
          break;
        }
        if (errorM <= ARRIVE_M) return finish("arrived");
        if (attempts >= MAX_ADJUSTS) return finish("stopped");
        ++attempts;
        adjust = true;
        wp[0] = {tu, tv};
        wpCount = 1; wpNext = 0;
        const double off = wrap(std::atan2(tv - pv, tu - pu) - th);
        const double along = errorM * std::cos(off), side = errorM * std::sin(off);
        goalTh = th;
        stuckU = pu; stuckV = pv; stuckMs = in.ms;
        if (std::fabs(side) <= SIDE_OK_M) {          // straight forward or back along the heading
          rev = along < 0;
          legU = std::cos(th) * (rev ? -1 : 1); legV = std::sin(th) * (rev ? -1 : 1);
          frozen = true; straightFix = true;
          enter(State::Drive, in.ms);
          break;
        }
        // Back off until the target is RUN_IN_M ahead (or, with no room behind, behind), then run in.
        const double roomBack = wallAhead(pu, pv, th + PI_) - 0.11;
        rev = RUN_IN_M - along <= roomBack;
        offDist = rev ? RUN_IN_M - along : RUN_IN_M + along;
        enter(State::BackOff, in.ms);
        break;
      }

      case State::Push: {  // high goal, in range: up to the rail, then the board opens the gripper
        if (pushStep % 2) {             // backing up a little between two pushes
          if (age >= PUSH_BACK_MS) { ++pushStep; enter(State::Push, in.ms); break; }
          return mix(-ADJUST_PWM, 0, "Nav: backing up to push again");
        }
        if (age >= PUSH_HOLD_MS) {
          if (high && pushStep == 0) release = true;
          if (!high || pushStep >= 2 * PUSH_AGAIN) { atGoal = true; return finish("at goal"); }
          ++pushStep; enter(State::Push, in.ms); break;
        }
        return mix(ADJUST_PWM, clampd(STEER_PWM_PER_RAD * wrap(dockTh - th), -STEER_MAX_PWM, STEER_MAX_PWM),
                   high ? "Nav: pushing to the rail" : "Nav: pushing into the goal");
      }

      case State::BackOff:
        if (std::fabs(travel - mark) >= offDist || age >= 3000 || in.ms - stuckMs >= 1000) {
          straightFix = false;
          beginLeg(in.ms);
          break;
        }
        return mix(rev ? -ADJUST_PWM : ADJUST_PWM, clampd(STEER_PWM_PER_RAD * wrap(goalTh - th), -STEER_MAX_PWM, STEER_MAX_PWM),
                   "Nav: backing off to correct");

      default: break;
    }

    if (state == State::Drive) {
      double wallTh;
      if (wallHeading(in, wallTh)) th += WALL_BLEND * wrap(wallTh - th);
      const Pt p = wp[wpNext];
      const double d = distTo(p), along = (p.u - pu) * legU + (p.v - pv) * legV;
      const bool last = wpNext == wpCount - 1;
      const bool entry = high && stage == 0 && !docking, tight = tightFrom >= 0 && wpNext >= tightFrom;
      const bool wallStop = (simple || entry) && !docking && !rev && in.front > 0 && in.front <= WALL_STOP_MM &&
                            mapRange(NOSE_M, 0, th, th) < 0.20;   // nose at a wall of the map
      if (std::fabs(travel - jamMark) > JAM_M) { jamMark = travel; jamMs = in.ms; }
      const bool jam = entry && age >= JAM_MS && (in.ms - jamMs >= JAM_MS || (age >= STUCK_START_MS && stuck()));
      const bool passed = d < (tight ? ENTRY_PASS_M : WAYPOINT_M) || along <= 0 || wallStop || jam;
      if (entry ? passed || (last && along <= STOP_LEAD_M) : !last && passed) {
        const bool retry = jam && (++jams <= JAM_RETRIES || (last && pu > RAMP_U));   // same leg again
        if (!retry) {
          jams = 0;
          if (!last) ++wpNext;
          else { rampLeg(tv < dockV); path(); }   // on the ramp centre line in the pocket: turn and climb
        }
        if (jam) backOut(in.ms); else beginLeg(in.ms);
        return step({in.ms, false, 0, 0, in.front, 0, 0, in.rf, in.rr});
      }
      if (docking && age >= STUCK_START_MS && in.ms - lastFixMs <= 500 && in.ms - stuckMs >= DOCK_STUCK_MS) touched = true;
      if (touched || (last && (d < STOP_LEAD_M || along <= (docking ? 0 : straightFix ? ADJUST_LEAD_M : STOP_LEAD_M)))) {
        straightFix = false;
        enter(State::Settle, in.ms);
        sumU = sumV = 0; sumN = 0;
        return {0, 0, "Nav: checking position", false};
      }
      if (!frozen && d < FREEZE_M) { frozen = true; goalTh = th + wrap(std::atan2(p.v - pv, p.u - pu) + (rev ? PI_ : 0) - th); }
      const double want = docking ? dockWant() : frozen ? goalTh : std::atan2(p.v - pv, p.u - pu) + (rev ? PI_ : 0);
      const double e = wrap(want - th);
      if (!frozen && std::fabs(e) > rad(easy() ? SIMPLE_RETURN_DEG : RETURN_DEG) && d > 0.15) { beginLeg(in.ms); return {0, 0, "Nav: turning", false}; }
      const bool free = !simple && !docking && !tight && !(high && stage == 1);   // not into a goal, not on the ramp: may go round
      if (stuck() && age >= STUCK_START_MS && !touched && free) return startAvoid(in.ms, "Nav: stuck");
      if (!rev && free && frontHit && d > in.front * 0.001 + 0.22) return startAvoid(in.ms, "Nav: obstacle ahead");
      if (!rev && free && sideHit) return startAvoid(in.ms, "Nav: obstacle on the right");
      const int v = (adjust || tight || d < (last ? SLOW_M : WAYPOINT_SLOW_M)) ? ADJUST_PWM : CRUISE_PWM;
      double steer = clampd(STEER_PWM_PER_RAD * e, -STEER_MAX_PWM, STEER_MAX_PWM);
      if (easy() && !rev && in.rf > 0 && in.rf < SIDE_KEEP_MM)
        steer = clampd(steer + SIDE_KEEP_PWM_PER_MM * (SIDE_KEEP_MM - in.rf), -STEER_MAX_PWM, STEER_MAX_PWM);
      return mix(rev ? -v : v, steer,
                 adjust ? "Nav: correcting position" : tight ? "Nav: into the ramp end" : entry ? "Nav: to the ramp end" :
                 high && stage == 1 && !docking ? "Nav: up the ramp" : "Nav: driving to target");
    }
    return step({in.ms, false, 0, 0, in.front, 0, 0, in.rf, in.rr});  // state changed: act on it now
  }
};

}  // namespace ViveNav
