# Nikon Z 5 cube detection (off-board test tool)

Windows-only tools that read live-view JPEGs from an original Nikon Z 5 over USB through Windows Portable Devices (WPD), record them, and test a simple color-based cube detector with OpenCV. The detector runs on the laptop and only draws on screen. It does not send anything to the robot.

All commands run in PowerShell from this folder.

## Setup

64-bit Windows with Python 3.13:

~~~powershell
python -m venv .venv
& .\.venv\Scripts\python.exe -m pip install -r requirements.txt
~~~

Power on the Z 5, connect its USB data cable and extend a retractable lens. Close any other program that may hold the camera (for example a webcam preview or Nikon Webcam Utility). The tools look for USB VID 04B0 / PID 0448 and expect exactly one such camera.

## Test cube detection

~~~powershell
& .\.venv\Scripts\python.exe cube_test.py
~~~

With a cube in view, press **C**, drag a tight box around one whole cube in the frozen frame and press **Enter**. Green boxes then mark cube candidates with their center in pixels from the top-left. Remove the cube to check for false positives. **C** resamples, **Q** quits. Similar-colored square objects can also be detected, so keep lighting and the camera position steady.

The default input is the Z 5 live view at about 15 Hz. If a recording is running (below), the detector reads its latest frame instead. To replay a recording:

~~~powershell
& .\.venv\Scripts\python.exe cube_test.py --video "runs\<run>\video.mkv"
~~~

## Record and review

~~~powershell
$py = '.\.venv\Scripts\python.exe'
& $py camera.py start --seconds 30 --fps 15 --sample 2
~~~

Omit `--seconds` for continuous recording. `--sample 0` disables the extra stills. Each run creates a UTC-named folder in `runs\` (ignored by Git) with `video.mkv`, `frames.csv`, `metrics.json`, `latest.jpg` and `samples\`. While it runs, a second terminal in this folder can use:

~~~powershell
& $py camera.py capture
& $py camera.py preview --seconds 10
& $py camera.py stop
~~~

To extract frames, build a contact sheet, or re-check a finished run:

~~~powershell
$run = Get-ChildItem .\runs -Directory | Where-Object { Test-Path (Join-Path $_.FullName 'metrics.json') } | Sort-Object Name -Descending | Select-Object -First 1
& $py camera.py extract "$($run.FullName)\video.mkv" --begin 5 --end 12 --every 1 --out "$($run.FullName)\interval"
& $py camera.py sheet "$($run.FullName)\interval" --out "$($run.FullName)\interval.jpg"
& $py audit_recording.py $run.FullName
~~~

`frames.csv` maps each packet's elapsed milliseconds to the laptop's UTC arrival time. Robot logs on their own clock need separate synchronization.

## Measured performance (December 5–6, 2026, local runs)

| Item | Observed |
|---|---|
| Frame rate | 15.0 fps sustained at the 15 Hz setting (2-minute benchmark: 1,799 frames, 14.98 fps). 12 fps runs up to 4 minutes held 12.0 fps. |
| Frame gaps | Typically under 100 ms at 15 fps; one 569 ms gap seen in about 60 runs. No repeated frames. |
| WPD request time | 12–30 ms median, 20–45 ms p95, per frame |
| Resolution | 640 × 360 or 1024 × 576 (the camera chose; the cause was not isolated) |
| Failures | One early run stopped after 71 frames with device-busy 0x800700AA (the reader now retries for 3 s). A few starts produced no frames and needed a restart. |
| Not measured | Exposure-to-laptop latency; cube detection accuracy; pixel-to-field mapping |

Nikon Webcam Utility is a separate path and behaved worse in testing: the first frames were black, FFmpeg dropped frames with "real-time buffer too full", and timestamps drifted unless `-use_wallclock_as_timestamps 1` was used. These tools use WPD instead.

Check battery, camera temperature and disk space for long runs (about 360 MiB per minute at 1024 × 576).
