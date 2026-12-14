# M7_simple: final demo firmware (right-wall follower)

ESP32-S2 firmware used for the Team 2 final demo. It keeps the driving page, TopHat reporting, IR beacon, Vive capture, ToF driver, safety stops and CSV export of the M7 build, and drives laps with a map-free right-wall follower in [SimpleWall.h](SimpleWall.h). The encoders are used only for local heading and travel, not for a global pose.

**Status.** This source compiles for ESP32-S2. It has not been flashed. The robot still runs an older build with bench-test SP and no L3 enable. The physical TopHat SP gate, the L3 enable and the gripper hold at SP 0 are therefore untested on the car.

## Build

- Arduino IDE or arduino-cli, esp32 core 4.0.0, library Adafruit_VL53L0X 1.2.5.
- FQBN `esp32:esp32:esp32s2:FlashSize=8M,PartitionScheme=default_8MB,PSRAM=enabled,CDCOnBoot=default,UploadMode=default` (ESP32S2 Dev Module, 8 MB flash, default 8 MB partitions, PSRAM enabled).
- Open the whole `M7_simple` folder. [wifi_secrets.h](wifi_secrets.h) is committed as required by the course; `USE_AP_MODE = true` uses only its AP fields.

## Hardware

| Function | Pins |
|---|---|
| Front ToF | XSHUT GPIO6, I²C address 0x31 |
| Right-front ToF | XSHUT GPIO7, 0x32 (beam pointing right) |
| Right-rear ToF | XSHUT GPIO15, 0x30 (beam pointing right) |
| I²C (ToF and TopHat) | SDA GPIO1, SCL GPIO2. ToF at 100 kHz; each TopHat transaction at 40 kHz. TopHat address 0x28 |
| Wheel encoders | Left GPIO4, right GPIO21 (A-phase rising edges; direction from the applied PWM sign) |
| Motors | Left PWM 18, IN 16/17; right PWM 14, IN 12/13; 10 kHz, 8-bit |
| Gripper servos | GPIO8 (grip, limited to −90…−30°), GPIO3 (lift, limited to −90…0°) |
| Striking arm servos | GPIO9, GPIO11 (GPIO11 reversed) |
| IR beacon | GPIO38 (25 Hz / 662 Hz) |
| Vive | GPIO10 (shown on the page; not used for driving) |

## Driving page

Join the robot's AP and open http://192.168.4.1/. Press **Enable control** first. Hold an arrow button to drive at the duty set by the slider (default 25%); release to stop. Space bar or **STOP** stops and disarms. Manual driving stops if no fresh command arrives for 700 ms.

Xbox controller through the browser Gamepad API:

| Input | Action |
|---|---|
| L3 (press left stick) | Enable control |
| Left stick | Forward / backward / turn left / turn right at the slider duty; released = stop |
| Y / A | Lift GPIO3 to 0° / −90° |
| X | Grip GPIO8 to −90° |
| B | Grip GPIO8 to −30° and keep holding |
| R3 (press right stick) | Release the GPIO8 hold |
| LT / LB | Striking arm GPIO9 to +90° / −90° |
| RT / RB | Striking arm GPIO11 to +90° / −90° (direction reversed in hardware) |

A servo move lasts 450 ms and then the pulse stops, except a B hold, which keeps clamping until R3 or a disarm.

## Stamina (SP)

`AUTONOMOUS_BENCH_TEST = false`: motion is gated by the physical TopHat. The board reports received HTTP requests every 500 ms and reads back SP. Driving is allowed only after a fresh successful exchange with SP above 0. At SP 0 the TopHat benches the robot for 15 s. When SP is not available (0, benched, no reply or a stale report) the board disarms: the motors and the other servos stop, but a gripper that is holding stays clamped so a cube is not dropped. Set `AUTONOMOUS_BENCH_TEST = true` only for bench tests; motion then uses a local test SP that the page can reset to 100.

## Autonomous route: simple right wall

**Start selected route** starts the follower. It needs control enabled, no manual driving, TopHat SP and fresh readings from all three ToF. It runs until STOP (`LAP_CORNERS = 0`) or the 10-minute route timeout. All route PWM is 255 (100% duty); wall target 150 mm from the right ToF; readings beyond 300 mm count as no wall.

The car keeps its right side on whatever surface is there. A surface ahead is a concave corner (left arc); a surface that ends on the right is a convex corner (right arc). A box sticking out of the wall is therefore left, right, right, left.

| State | Starts when | Does |
|---|---|---|
| Follow | Default | PD on the right-front distance (`KP 0.4`, `KD 0.6` on its rate) plus a learned straight-line bias (PI, up to ±50 PWM). Right-front lost but right-rear on the wall: hold the wall by the rear. No wall for 100 mm: curve right to find it. Otherwise hold the encoder heading within 25° of the expected course. |
| Corner (left arc) | 2 consecutive fresh front readings under 230 mm, at least 200 mm after the last corner | Arc left without stopping (left 90, right 255; left 180 when the right-rear is under 70 mm). Ends when the right-front rises, falls onto the new wall, then rises again (car parallel), after at least 20°. Fallbacks: no wall and front clear after 75°, a heading cap of 45–110°, or 3 s. |
| Convex (right arc) | Right-front jumps up by 80 mm or more (or is lost) while the right-rear still sees the surface | Drive straight until the right-rear also passes the end (at most 250 mm), then arc right (left 255, right 90; wider if the box corner is within 60 mm). Ends on the same rise–fall–rise pattern or when both right readings agree; a wall ahead switches to a left arc. |
| Nudge | Right-front under 50 mm | Short forward left arc until 20° turned, right-front at 80 mm or 1.5 s |
| Backup | Front under 50 mm, the whole right side on the wall, a jam (encoders turn 30° but no reading changes) or a stall (200 mm of encoder travel with the front reading unchanged) | Stop, reverse 70 mm (1.2 s max), then pivot left in place 20–70° |

Limits: the net left turn over the last 1.2 m stays under 150° (no U-turn), and the left turns at one obstacle stop at 100°. All parameters are at the top of [SimpleWall.h](SimpleWall.h) with units in their names. `TRACK_MM = 200` is an estimate (CAD 165.7 mm) that compensates tyre slip in encoder heading; `RF_TRIM_MM` corrects a right-front mounting offset.

The board also stops the route when a ToF sample is older than 350 ms, an encoder is silent for 650 ms while its PWM is at least 65, a control step is late by more than 350 ms, Wi-Fi is lost, on STOP, or on serial `s` / `0`.

## Web endpoints and logs

- `/state`: board state as JSON.
- `/m7-state` (same as `/simple-state`): encoder `edges` and `signed_counts`, follower `state` (0 Follow, 1 Backup, 2 Corner, 3 Nudge, 4 Done, 5 Convex), `corners`, `heading_deg` (cumulative, about +360 per lap), `travel_mm`, `last_corner_end`, `max_update_us`.
- `/route-log.csv` (after STOP): last route at 10 Hz, columns `elapsed_ms,leg,front_mm,right_rear_mm,front_age_ms,right_rear_age_ms,vive_x_us,vive_y_us,applied_pwm_l,applied_pwm_r,state,right_front_mm,right_front_age_ms`. The Vive columns are left empty.
- `/vive-collect`: Vive point sampling page.

## Offline simulator (`sim/`)

[sim/sim.cpp](sim/sim.cpp) includes the same `SimpleWall.h` and runs it on the ITERATION_017 field model: 363 starts per profile (right gap 50–150 mm × heading −16° to +16°), 18 profiles.

~~~powershell
g++ -std=c++17 -O2 -static sim.cpp -o sim.exe
.\sim.exe            # summary for profiles 0..17
.\sim.exe 2          # one line per trial for profile 2
.\sim.exe 0 100 0    # trace CSV: profile 0, 100 mm gap, 0 deg
~~~

Environment variables: `SIM_FRONT_TILT_DEG` (front ToF tilted down), `SIM_ENC_SCALE`, `SIM_RF_OFFSET_MM`, `SIM_LAPS`.

**The model does not match this controller version.** With the current `SimpleWall.h`, every one of the 363 starts in all 18 profiles ends in contact at the first left arc after about 5–6 s, with the front ToF level or tilted 5°. The robot itself has completed laps with this wall follower. Treat simulator results as unvalidated until the field model is checked against the car; no result files are kept here.

## Before running on the car

1. **Front ToF sees the fence.** Face the fence at 300, 250, 200 and 150 mm and watch `Front ToF (GPIO6)`. Within 230 mm it needs steady readings, or corners will not start.
2. **Right ToF offset.** With the car parallel to a wall 10 cm away, set `RF_TRIM_MM` to right-rear minus right-front.
3. **Encoders.** Push the car 1 m: each side's `edges` in `/m7-state` should be about 3,275 (823.1 edges per wheel turn, 80 mm wheel).
4. Start with the car 8–15 cm from the right wall and parallel to it.

## Update 2026-12-10

This revision differs from the description above in these points.

- **Vive navigation.** [ViveNav.h](ViveNav.h) converts the Vive sweep times to field metres with a four-corner floor fit (corners read 2026-12-10 10:34) and drives to goals and points. [FieldMapPage.h](FieldMapPage.h) draws the field map on the page. Goal poses are stored in field metres, so a new fit moves them with it.
- **Beacon task.** Find: drive by Vive to the find point, then turn once; the run stops and the page reports as soon as a beacon frequency is identified. Score: the low goal is reached by Vive to its stopping point and then the low-goal steps; the high goal goes to a point by the C3-C4 wall, squares up to that wall, then runs the high-goal steps.
- **SP.** Competition setting: `UNLIMITED_SP = false`, `SP_COUNTS_ACTIONS_ONLY = true`, `DRIVE_WITHOUT_TOPHAT = false`. Only manual actions are reported as Wi-Fi use; the car drives only while the TopHat answers with SP above 0.
- **Wall follower.** The lap uses the three ToF sensors and the encoders only; Vive is not read during a lap. `SLOW_PWM` is 180.

**Status.** Compiles for ESP32-S2 (1138147 bytes). This is the firmware the team used for the graded evaluation on 2026-12-10. As reported by the team: the manual tasks, the three Vive locations, the full-circuit wall follow, the autonomous low goal, finding and reading the beacon, and reading the beacon then scoring the active goal all worked. The autonomous high goal worked on 2026-12-09 and failed on 2026-12-10 with the same code; the team attributes this to the Vive calibration, which was redone that morning while the high-goal pose came from earlier marks. Finding and scoring three cubes was not attempted (no sensor on the robot can tell a cube from a wall). `sim/nav_sim.cpp` is the host simulation of the Vive navigation (107 of 141 cases within 5 cm). A later competition setting (2026-12-12, automatic stops removed) is not part of this repository.
