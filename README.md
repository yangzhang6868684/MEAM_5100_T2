# MEAM_5100_T2

MEAM 5100 Team 2 final project — ESP32-controlled differential-drive robot.

- [Software plan](docs/software_plan.md) — architecture, modules, modes, milestones
- [Firmware skeleton](firmware/src/) — module interfaces (no implementation yet)
- [TopHat module plan](docs/tophat_module.md) — responsibilities, interfaces, and integration stages
- [M7_simple](firmware/M7_simple/README.md) — final demo firmware: right-wall follower with Xbox controller and gripper servos
- [Z5 cube detection](z5_vision/README.md) — off-board Nikon Z 5 live view and OpenCV cube test (Windows)

Based on the original [MEAM5100Team2](https://github.com/linqizhe07/MEAM5100Team2) framework.

## ESP32-S2 driving firmware (local SP test build)

Open [final_project.ino](firmware/final_project/final_project.ino) for the AP build used on the robot. It includes web driving, Vive capture, ToF ranging, IR beacon detection, whisker servos and the wall-following route logger.

**ToF and wall following.** Three VL53L0X sensors: front on XSHUT GPIO6, left on GPIO15, right on GPIO7. The ToF bus runs at 100 kHz; each TopHat transaction temporarily drops it to 40 kHz. The left-wall route uses a 12 cm wall target at 50% duty. Two front readings at or below 25 cm start a right probe; the car then either turns at a wall or passes the obstacle on the right (needs at least 12 cm right clearance) and returns to the left wall. Route decisions use ToF only; Vive is shown on the page but not used for driving. Manual left/right commands pivot in place. The route CSV keeps the `vive_x_us`/`vive_y_us` columns empty and adds `right_mm` and `right_age_ms`.

**Motion uses local test SP.** With `AUTONOMOUS_BENCH_TEST = true`, the ESP32 uses its local SP counter to authorize driving. The web page can reset that counter to 100. The physical TopHat still receives Wi-Fi usage reports over I²C every 500 ms. Use this build for bench and route testing.

1. [wifi_secrets.h](firmware/final_project/wifi_secrets.h) holds the team's AP and lab station settings and is committed as required by the course. `USE_AP_MODE = true` in the sketch uses only the AP fields.
2. Select **ESP32S2 Dev Module** in Arduino IDE. The robot uses 8 MB flash, the default 8 MB partition scheme, and enabled PSRAM. Install **Adafruit VL53L0X** and its dependencies, then verify the sketch.
3. After upload, connect to the configured hotspot (default SSID `MEAM5100_Team2`). Open [the driving page](http://192.168.4.1/) or [Vive sampling](http://192.168.4.1/vive-collect).

### Hardware issues observed on November 29, 2026

The third ToF sensor and the Vive receiver were both working normally before 6 p.m. on November 29. A video from that working session was shared in the team chat.

- **Third ToF sensor:** The third sensor has stopped providing distance readings.
- **Vive tracking:** At the robot’s normal mounting height near the field edge, position readings are now intermittent or absent. Raising the receiver at the same location and keeping its orientation fixed gives stable X/Y readings.

The cause of each issue is still under investigation.

### Vive field calibration

**Calibrated points:** 1, 2, 3, 4, and 7. **Pending:** 5 and 6.

The hand-drawn arrows show the route around the field. Point 7 is directly beneath the Vive base station and serves as the reference point.

![Team 2’s hand-drawn Vive calibration map with numbered field locations and arrows showing the route](docs/vive-field-map-points-1-7.jpg)

#### Recorded calibration data

[View the corrected calibration CSV](docs/calibration/vive-points-2026-11-29-corrected.csv) · [Download the raw CSV](https://raw.githubusercontent.com/yangzhang6868684/MEAM_5100_T2/main/docs/calibration/vive-points-2026-11-29-corrected.csv)

The November 29 file contains six 30-second runs covering points **1, 2, 3, 4 and 7**. Point 3 was measured twice. Use the corrected point labels in this file when comparing runs. **Points 5 and 6 are the next measurements to collect.**

#### Record points 5 and 6 on the robot

1. Power the robot, leave it stopped, and connect your phone or laptop to its Wi-Fi hotspot (default `MEAM5100_Team2`). Open [Vive point sampling](http://192.168.4.1/vive-collect). This address is served by the robot and works on its network. The driving page can stay open in another tab.
2. Click **New session** once for the pair. Move the robot to point **5** on the field map. Keep the Vive receiver at its normal mounted height and use the same robot orientation on repeat runs. Under **Field position**, select **Point 5** and check **Live position (GPIO10)** for both X and Y.
3. Click **Record for 30 seconds**. Keep the robot still, the sampling tab open and the screen awake until the run appears under **Completed runs**. Check **Both axes locked in … of … frames**. If few frames have both axes or the stationary readings jump between widely separated values, repeat the same point as a new take.
4. Move to point **6** in the **same recording session**, select **Point 6**, and repeat. Check the point selector before each recording, especially when repeating a run.
5. Click **Download points 5 and 6 (CSV)** once both points have a run with received frames. **Download all runs (CSV)** exports every run in the selected session, including repeats. Completed runs are stored in that browser. Download and share the CSV with the team so others can use it.

**Reading the CSV.** `point` and `take` identify the location and repeat. `start_utc` is the run start time and `elapsed_ms` is time since recording began. `x_us` and `y_us` are sweep times in microseconds. Use rows marked `xy` for a coordinate pair. Keep `x_only`, `y_only` and `no_lock` when assessing reception. Missing axes have empty cells; `start` and `end` mark run boundaries.

### Standalone diagnostics

Each diagnostic is a separate Arduino sketch. Uploading one replaces the running driving firmware. Open Serial Monitor at **115200 baud**.

- [Vive GPIO10 test](diagnostics/vive_gpio10_test/vive_gpio10_test.ino) prints edge and sync counts, rejected sweeps, X/Y sweep times and lock status once per second.
- [I²C bus test](diagnostics/i2c_bus_test/i2c_bus_test.ino) scans SDA GPIO1 and SCL GPIO2 at 40 kHz with GPIO15 XSHUT first low, then released. Send `x` for both scans or `s` for one scan. The default ToF address is `0x29`. Other devices using that address must be isolated to attribute an ACK to the GPIO15 sensor.
