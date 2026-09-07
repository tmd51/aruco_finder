# CLAUDE.md

This file provides guidance to Claude when working with code in this repository.

## Project overview

`aruco_finder` is the software for a Raspberry Pi 5 (Ubuntu) mecanum-wheel robot that navigates
using ArUco markers, a 360° LiDAR, ToF distance sensors, and an IMU. Motor control is offloaded to
a Raspberry Pi Pico running MicroPython, talking to the Pi 5 over USB serial. This is a hardware
robotics project, not a web/app codebase — most scripts drive real motors, cameras, and sensors and
are run manually/interactively on the robot itself. There is no build system, package manifest, or
test suite; correctness is verified by running scripts against the physical robot.

The end goal (robotics challenge): explore an arena, detect ArUco tags on the floor and map their
positions and point values, then compute and drive a route that maximizes collected point value
within a time limit before returning to the home coordinate. The arena is a black floor with 2-inch
white walls as perimeter and obstacles.

## Version control

This directory **is** a git repository (`master` branch, `user.name = tmd`, `user.email =
tmd5902@gmail.com`).

Remote: `git@github.com:tmd51/aruco_finder.git` (SSH, first pushed 2026-09-07). As of that date
the working tree is clean and `master` is fully pushed.

**The July commits describe a file that no longer exists.** Commits 1–6 were all made on
2026-07-19 and track `main_common_PID.py`, the pre-PIO firmware. That file was later replaced by
`main.py` and deleted, but `main.py` went untracked until 2026-09-07 — so for seven weeks the
history described a removed file and knew nothing about its successor. Consequences:

- **Read the source, not the history, to learn how something currently works.** The last July
  commit says "Re-enable closed-loop PID control"; the firmware actually on the robot is open-loop
  (see "Firmware is open-loop" below). The commit is not wrong — it just refers to a different file.
- Everything deleted in `fabd4fe` is still retrievable: `git show cc73848:<path>`. That includes
  `main_common_PID.py`, which is **the only working closed-loop PID implementation in the project**
  and the reference to start from if a velocity loop is put back into `main.py`.

Committed history, oldest to newest:

```
44ee604  Initial commit                                              2026-07-19
10ad9dc  Sync main_common_PID.py with live v16 Pico firmware          2026-07-19
1422150  Replace GPIO-interrupt encoder decode with PIO hardware decode
5e64486  Recalibrate ENCODER_CPR for PIO decode (1500 -> 3418)
233e696  Fix PIO encoder FIFO-overflow stall; recalibrate MAX_RPM (130 -> 92)
cc73848  Re-enable closed-loop PID control (BYPASS_PID=False)         2026-07-19
3b9ee3f  Update CLAUDE.md: firmware file, TB6612FNG, open-loop, CPR   2026-09-07
210937e  Add main.py PIO firmware and Aug 21 snapshot                 2026-09-07
84c239e  Add main.py PIO firmware, Aug 21 snapshot, encoder/PWM notes 2026-09-07
fabd4fe  Remove superseded pre-PIO scripts; commit current Pi 5 edits 2026-09-07
```

Note the constants in the July commit subjects (`ENCODER_CPR 3418`, `MAX_RPM 92`) belong to the old
firmware and do **not** match the current `main.py` — see the firmware config table below.

`~/aruco - backup/aruco_finder/` is **not** a backup in any useful sense: it is a copy of the
post-cleanup state, so it contains the same files as the live tree and none of the deleted ones.
GitHub is the offsite copy; that folder is not.

`.gitignore` covers `venv/`, `__pycache__/`, `.claude/settings.local.json`, `*.pyc`, the two
vendored build trees, `cam_test/`, and `.lgd-nfy0`. It also has two stray junk lines at the end
(`^C` and `w`) from a mistyped terminal session — harmless but meaningless as patterns.

## Environment / running scripts

A Python 3.12 venv lives at `venv/` with the project's dependencies pre-installed (opencv-contrib,
numpy, pyserial, adafruit-blinka + CircuitPython device drivers for the IMU/ToF sensors, lgpio).
There is no `requirements.txt`; treat the venv as the source of truth for what's available.

```bash
source venv/bin/activate
python3 <script>.py
```

Most top-level scripts are meant to be run from `~/aruco_finder/` with the venv active (stated
explicitly in several script docstrings, e.g. `square_test.py`, `drive_and_turn.py`).

Scripts under `cam_scripts/` (e.g. `aruco_robot_pose.py`) resolve their config/JSON paths relative
to the script's own directory, so they can be run from either `cam_scripts/` or elsewhere.

There are no lint/test/build commands — verification means running the relevant script against the
hardware (or at minimum importing it) and checking behavior/console output.

## Architecture

### Two-processor split: Pi 5 (Python) + Pico (MicroPython)

**`main.py` at the repo root is the MicroPython firmware that runs on the Raspberry Pi Pico**, not
on the Pi 5. It auto-runs on boot. Two things about this file are easy to get wrong:

- It is *not* the Pi 5 entry point. Nothing on the Pi 5 imports or runs it. Editing it changes
  nothing until it is copied onto the Pico (via Thonny/mpremote) as `main.py`.
- It is mirrored at `~/pico_files/main.py`, outside this repo. As of 2026-09-07 the two copies are
  byte-identical (12,391 bytes, same mtime). `~/pico_files/` is the scratch area where the Pico
  work happened — it also holds the PIO development scripts the current firmware was built from
  (`pio_quad_test.py`, `pio_quad4x_test.py`, `four_wheel_drive_pio_test.py`, `fl_drive_pio_test.py`)
  and `main.py  old`. **When changing firmware, keep both copies in sync or the next deploy from
  `~/pico_files/` will silently revert the change.**

`main_common_PID.py` — referenced by the git history and by older notes — **no longer exists**
anywhere in the tree. `main.py` superseded it.

#### Firmware is currently OPEN-LOOP

Despite the final commit message ("Re-enable closed-loop PID control"), the current `main.py`
contains **no PID controller at all** — no `PID` class, no `BYPASS_PID`, no `MAX_RPM`/`MAX_CPS`.
Twist commands map straight through mecanum IK to PWM duty. Encoders are read and reported in
odometry, but they do not close a velocity loop. Any per-wheel velocity regulation currently has to
happen on the Pi 5 side, or be reintroduced into the firmware.

`FIRMWARE_ID = "TB6612FNG-PIO4x-2026-08-B"` — check this string against a running Pico to confirm
which firmware is actually flashed before debugging motion behavior.

#### Firmware config (read from `main.py`, Sep 2026)

| Constant | Value | Note |
|---|---|---|
| `CMD_TIMEOUT_MS` | 500 | safety stop if no twist received in time |
| `LOOP_HZ` | 50 | main control loop |
| `ODOM_HZ` | 15 | odometry publish rate |
| `COUNTS_PER_REV` | 2514 | measured Aug 2026, full-4x PIO decode (FL 2542.8, FR 2491.2, RL 2496.2, RR 2527.5) |
| `PWM_FREQ` | 20000 | |
| `MOTOR_REVERSED` | `[True, False, True, False]` | `[FL, FR, RL, RR]`, mirrored motor mounting |
| `ENCODER_REVERSED` | `[True, False, True, False]` | PIO-specific — **opposite sign convention to the old IRQ decode; never copy IRQ-era values here** |

#### Motor drivers: TB6612FNG, not DRV8835

The robot uses **2× TB6612FNG** dual motor drivers with a **shared STBY on GPIO 6**, driven as
PWM + IN1/IN2 per channel. Older project notes and the original parts list say Pololu DRV8835 —
that is out of date; the firmware pin map and `set_motor()` are written for TB6612FNG.

#### Pico pin map

```
STBY (both boards) : GPIO 6

Motors (PWM, IN1, IN2)
  FL :  0,  1,  2
  FR :  3,  4,  5
  RL :  7, 16, 17
  RR : 18, 19, 20

Encoders (A, B) — PIO, full 4x quadrature
  FL :  8,  9
  FR : 10, 11
  RL : 12, 13
  RR : 14, 15
```

#### Serial protocol (USB CDC, 115200 baud)

Pi 5 talks to the Pico on `/dev/ttyACM0`, falling back to `/dev/ttyACM1`.

```
Pi 5 -> Pico : {"type":"twist","vx":<f>,"vy":<f>,"omega":<f>}
               sent continuously (~20 Hz) — a zero command IS the stop signal
Pico -> Pi 5 : {"type":"odom","ms":..,"enc":[4],"rpm":[4],"vel":[4],
                "pwm_pct":[4],"loop_ms":[min,max,avg]}
```

All arrays are ordered `[FL, FR, RL, RR]`.

#### Firmware invariants — do not violate without explicit instruction

These are stated in the `main.py` header and have each been the cause of a real bug:

- **Serial reader uses `read(1)` char-by-char, never `readline()`** — `readline()` blocks the
  MicroPython loop.
- **Mecanum IK is the standard formula with no sign patches on the outputs:**
  ```
  fl = vx - vy - omega
  fr = vx + vy + omega
  rl = vx + vy - omega
  rr = vx - vy + omega
  ```
  A wheel spinning the wrong way gets fixed in `MOTOR_REVERSED` / `ENCODER_REVERSED` / wiring —
  **never** by altering these four lines.
- **PIO push is BLOCKING on purpose.** It applies backpressure rather than silently dropping
  encoder transitions if Python falls behind. This was a real FIFO-overflow bug found in Phase 3
  bench testing. Blocking stalls the PIO state machine waiting for FIFO room; it does not block the
  Python main loop.
- Invalid/noisy quadrature transitions are no-op'd (contribute 0) rather than corrupting position.
  Noise scales with motor current; small filter caps on all 8 encoder GPIOs brought it from a few
  percent to <0.1% at full duty under 4-wheel load.

### Pi 5 side: motion scripts

All of these open the serial link directly and speak the twist/odom protocol above; there is no
shared client module yet (each script re-implements connect + reader thread).

- `pico_motor_control.py` — interactive keyboard drive client. `w/s/a/d` translate, `q/e` rotate,
  `x` stop, `1`–`9` set speed 10–90%, or type an exact percent. The most recently edited Pi 5-side
  file (2026-09-05).
- `wheel_test.py` — spins one wheel at a time (`1`–`4`) at fixed 50% and reports encoder counts.
  First thing to reach for when a wheel behaves oddly.
- `drive_and_turn.py` — diagnostic: drive 20 in forward reporting LEFT (FL+RL) vs RIGHT (FR+RR)
  encoder sums to expose drift, then a 90° CCW turn reporting per-wheel deltas to expose a motor
  reversing mid-turn.
- `square_test.py` — 0.5 m square pattern; validates encoder distance control and IMU-assisted 90°
  turns.
- `LD_19_lidar_test.py`, `tof_test.py`, `basic_cam_test.py` — per-sensor bring-up scripts.

### Sensor drivers: background-thread + non-blocking `get_state()` pattern

`imu.py`, `lidar.py`, and `tof.py` all follow the same shape — construct, `start()` a background
thread, poll `get_state()` (non-blocking, returns the latest cached reading), `stop()` on shutdown.
Follow this pattern for any new sensor driver so it composes with the existing diagnostic scripts.

- `imu.py` — Adafruit LSM6DSOX 6-DoF IMU, I2C address 0x6A on I2C1 (SDA GPIO 2 / pin 3, SCL
  GPIO 3 / pin 5). Heading/pitch/roll integrated from the gyro. Note the heading sign convention in
  the header: gyro-Z positive = CCW = heading *decreases*, but robot heading is defined to increase
  clockwise. Also exposes `reset_heading()` / `set_heading()`.
- `lidar.py` — STL-19P (D500) over `/dev/ttyUSB0` at 230400 baud; DTOF binary protocol, 49-byte
  packets, 12 points each, CRC8, parsed in pure Python. **Angle convention: 180° = forward, 0° =
  rear, 90° = right, 270° = left**, with wrap-safe sector queries (`get_sector_max()`,
  `get_all_sectors()`). Get this wrong and every downstream distance query is silently off. Handles
  upside-down mounting via angle remapping.
- `tof.py` — 3× VL53L4CD sharing one I2C bus, addresses assigned at init via XSHUT: left
  (XSHUT GPIO17, 0x30), right (GPIO27, 0x31), rear (GPIO22, 0x32). **Forward is covered by LiDAR —
  there is no forward ToF.** `get_state()` returns RAW mm. Only the lateral offset is confirmed
  (L/R sensors 2.19 in from centerline, via `correct_lateral()`); the fore/aft offset of the L/R
  sensors and the lateral offset of the rear sensor are **open items**.

### Camera / ArUco pose pipeline (`cam_scripts/`)

- Camera capture goes through `rpicam-vid` (spawned as a subprocess, MJPEG over stdout) rather than
  `picamera2`, because this is the Pi 5 **Ubuntu** camera path (see
  `cam_scripts/pi5_ubuntu_camera_setup.md` / `rpi_cam_setup_ubuntu.md` for why). The vendored
  `libcamera/` and `rpicam-apps/` source trees at the repo root are the upstream projects built
  locally to support this — they're build dependencies, not application code; don't edit them as
  part of feature work, and don't count them when reasoning about repo size.
- Camera is an IMX708 Wide (120° FOV) mounted angled ~35° down.
- `cam_scripts/camera_utils.py` is the shared layer: `RPiCamMJPEGStream` (reads/decodes the
  `rpicam-vid` MJPEG stream) and `build_aruco_detector`/`detect_markers` (OpenCV ArUco wrappers).
  Both `aruco_robot_pose.py` and `basic_cam_test.py` build on this rather than duplicating
  camera-handling code.
- `aruco_robot_pose.py` detects ArUco markers, estimates pose per marker via `solvePnP` (a
  hand-rolled replacement for `cv2.aruco.estimatePoseSingleMarkers`, removed in OpenCV 4.7+),
  transforms camera-frame pose into robot-frame pose using the camera's mounting offset/rotation,
  and streams `POSE,<id>,<timestamp_ms>,<x_m>,<y_m>,<yaw_deg>,<dist_m>,<qual>` lines out over a
  *separate* UART (`/dev/serial0` by default) to a downstream consumer.
  - Regular markers use `marker_robot_pose()`; markers listed in `wall_tag_ids` (mounted vertically)
    use `wall_tag_robot_pose()` — same math currently, kept as separate functions since the two
    marker orientations are expected to diverge (e.g. different axis conventions) as the project
    matures.
  - Camera geometry lives in `camera_intrinsics.json` (from checkerboard calibration —
    `camera_cal_data.py` + `cal_images/`, 50 images from 2026-05-23) and `camera_extrinsics.json`
    (camera mounting offset/pitch/yaw/roll relative to robot frame). Marker/detector behavior lives
    in `aruco_config.json` (dictionary, marker size, valid/wall-tag IDs, selection policy, UART
    target). **Changing camera mounting or swapping markers means updating these JSON files, not
    code.**
  - `selection_policy` (`nearest` / `lowest_id` / `all`) controls which detected marker(s) get
    sent when multiple are visible in one frame — check this before assuming only one POSE line
    is emitted per frame.
  - `aruco_robot_pose._Karl.py` is an alternate/older variant kept alongside the working file.

## Known inconsistencies to watch for

These are live discrepancies in the tree, not things to "fix" blindly — verify against hardware
before changing a constant.

- **Watchdog timeout.** `square_test.py`'s docstring says the Pico's `CMD_TIMEOUT` is 2000 ms. The
  firmware says 500 ms. The firmware is authoritative; the keep-alive cadence in Pi 5 scripts must
  beat 500 ms, not 2000 ms.
- **Counts-per-inch.** `drive_and_turn.py` uses `COUNTS_PER_IN = 227`; `square_test.py` derives
  `SIDE_COUNTS` from "511 counts/in". Both predate the Aug 2026 recalibration to
  `COUNTS_PER_REV = 2514`, and they disagree with each other. Any distance-based motion is suspect
  until this is re-derived from the current CPR and the measured wheel circumference.
- **Duplicate `main.py`.** The repo root, `~/pico_files/`, and `main py August 21/` each hold a
  `main.py`. Root and `~/pico_files/` are currently identical; `main py August 21/main.py` (8,727 B)
  is an older snapshot. Confirm which one you're editing.

## File naming: versioned copies, not a changelog

Some files exist as manually saved ad hoc snapshots rather than git history — e.g.
`pico_motor_control.py` alongside `pico_motor_control.py v1`, `main.py` alongside
`main py August 21/main.py`, `aruco_robot_pose.py` alongside `aruco_robot_pose._Karl.py`, and in
`~/pico_files/`, `main.py` alongside `main.py  old`. When asked to fix or extend one of these,
check filenames and mtimes (`ls -la`) to confirm which copy is actually in use before editing, and
don't assume the plain undated name is automatically the current one. Files named `old`/`copy of`
or living in a dated folder are reference only unless told otherwise.

Since the tree is now under git, prefer a commit over a new `name v5` file for anything going
forward.
