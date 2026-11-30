# MEAM_5100_T2

MEAM 5100 Team 2 final project — ESP32-controlled differential-drive robot.

- [Software plan](docs/software_plan.md) — architecture, modules, modes, milestones
- [Firmware skeleton](firmware/src/) — module interfaces (no implementation yet)
- [TopHat module plan](docs/tophat_module.md) — responsibilities, interfaces, and integration stages

Based on the original [MEAM5100Team2](https://github.com/linqizhe07/MEAM5100Team2) framework.

## ESP32-S2 driving firmware (local SP test build)

Open [final_project.ino](firmware/final_project/final_project.ino) for the AP build used on the robot. It includes web driving, Vive capture, ToF ranging, IR beacon detection, whisker servos and the wall-following route logger.

**Motion uses local test SP.** With `AUTONOMOUS_BENCH_TEST = true`, the ESP32 uses its local SP counter to authorize driving. The web page can reset that counter to 100. The physical TopHat still receives Wi-Fi usage reports over I²C every 500 ms. Use this build for bench and route testing.

1. Copy [wifi_secrets.example.h](firmware/final_project/wifi_secrets.example.h) to `wifi_secrets.h` in the same sketch folder. Set your AP password (8–63 characters). Leave the station fields empty for AP mode. Git ignores the local header.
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

### Standalone diagnostics

Each diagnostic is a separate Arduino sketch. Uploading one replaces the running driving firmware. Open Serial Monitor at **115200 baud**.

- [Vive GPIO10 test](diagnostics/vive_gpio10_test/vive_gpio10_test.ino) prints edge and sync counts, rejected sweeps, X/Y sweep times and lock status once per second.
- [I²C bus test](diagnostics/i2c_bus_test/i2c_bus_test.ino) scans SDA GPIO1 and SCL GPIO2 at 40 kHz with GPIO15 XSHUT first low, then released. Send `x` for both scans or `s` for one scan. The default ToF address is `0x29`. Other devices using that address must be isolated to attribute an ACK to the GPIO15 sensor.
