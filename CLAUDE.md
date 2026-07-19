# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

`aruco_finder` is the software for a Raspberry Pi 5 (Ubuntu) mecanum-wheel robot that navigates
using ArUco markers, a 360° LiDAR, ToF distance sensors, and an IMU. Motor control is offloaded to
a Raspberry Pi Pico running MicroPython, talking to the Pi 5 over USB serial. This is a hardware
robotics project, not a web/app codebase — most scripts drive real motors, cameras, and sensors and
are run manually/interactively on the robot itself. There is no build system, package manifest, or
test suite; correctness is verified by running scripts against the physical robot.

This directory is **not** a git repository — there is no commit history or version control safety
net, so be extra cautious with destructive file operations (see "File naming" below).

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

- **`main_common_PID.py`** is MicroPython **firmware that runs on the Raspberry Pi Pico itself**,
  not on the Pi 5. It drives 4 mecanum wheels via 2× DRV8835 drivers, closes a PID velocity loop
  per wheel from quadrature encoders, and exposes a JSON-lines protocol over USB serial (CDC):
  - Pi 5 → Pico: `{"type":"twist","vx":...,"vy":...,"omega":...}`
  - Pico → Pi 5: `{"type":"odom","enc":[FL,FR,RL,RR],...}` at ~20 Hz, plus `{"type":"info",...}`
  - The file's docstring mentions ROS2/SLAM as context for a wiring decision (why the IMU is *not*
    routed through the Pico) — the actual Pi 5-side code in this repo does not use ROS2/rclpy; it's
    plain Python with threads and pyserial.
  - Pin assignments, encoder decode logic, and DRV8835 phase/enable behavior are documented in the
    file header — read it before touching motor wiring/firmware logic.
  - Deploying a firmware change means flashing/copying this file onto the Pico (e.g. via
    Thonny/mpremote), not just editing it in this repo.
- Pi 5-side scripts talk to the Pico over `/dev/ttyACM0` (falling back to `/dev/ttyACM1`), sending
  twist commands and reading odometry back. `pico_motor_control.py` is the minimal interactive
  keyboard-drive client for this link; `drive_and_turn.py`, `square_test.py`,
  `motion_sensor_validate.py` build on the same protocol for scripted/diagnostic motion.

### Sensor drivers: background-thread + non-blocking `get_state()` pattern

`imu.py`, `lidar.py`, and `tof.py` all follow the same shape — construct, `start()` a background
thread, poll `get_state()` (non-blocking, returns the latest cached reading), `stop()` on shutdown.
Follow this pattern for any new sensor driver so it composes with the existing validation/diagnostic
scripts.

- `imu.py` — Adafruit LSM6DSOX 6-DoF IMU over I2C1; heading/pitch/roll integrated from gyro. Note
  the heading sign convention documented in the header (gyro-Z positive = CCW = heading decreases,
  but robot heading is defined to increase clockwise).
- `lidar.py` — STL-19P (D500) LiDAR over `/dev/ttyUSB0` at 230400 baud, custom binary protocol
  parsed in pure Python. Angle convention (180°=forward, 0°=rear, wrap-safe sector queries) is
  documented in the header — get this wrong and every downstream distance query is silently off.
- `tof.py` — 3× VL53L4CD ToF sensors (left/right/rear; forward is covered by LiDAR instead) sharing
  an I2C bus, differentiated by XSHUT-controlled address assignment at init.

`motion_sensor_validate.py` and `sensor_validate(1).py` cross-check these three sensors plus
encoders against each other during a driven motion sequence — useful as a reference for how the
sensor coordinate frames/units relate to each other, and as a template for future calibration work.

### Camera / ArUco pose pipeline (`cam_scripts/`)

- Camera capture goes through `rpicam-vid` (spawned as a subprocess, MJPEG over stdout) rather than
  `picamera2`, because this is the Pi 5 **Ubuntu** camera path (see
  `cam_scripts/pi5_ubuntu_camera_setup.md` / `rpi_cam_setup_ubuntu.md` for why). The vendored
  `libcamera/` and `rpicam-apps/` source trees at the repo root are the upstream projects built
  locally to support this — they're build dependencies, not application code; don't edit them as
  part of feature work.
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
    `camera_cal_data.py` + `cal_images/`) and `camera_extrinsics.json` (camera mounting
    offset/pitch/yaw/roll relative to robot frame). Marker/detector behavior lives in
    `aruco_config.json` (dictionary, marker size, valid/wall-tag IDs, selection policy, UART
    target). Changing camera mounting or swapping markers means updating these JSON files, not code.
  - `selection_policy` (`nearest` / `lowest_id` / `all`) controls which detected marker(s) get
    sent when multiple are visible in one frame — check this before assuming only one POSE line
    is emitted per frame.

### File naming: versioned copies, not a changelog

Several scripts exist as multiple ad hoc copies at the top level (e.g. `max_speed_test.py` alongside
`max_speed_test.py v3`, `max_speed_test.py v4`, `max_speed_test_old.py`; `pico_motor_control.py`
alongside `pico_motor_control.py 7-19` and `pico_motor_control.py v1`). These are manually saved
snapshots, not managed by version control (there is no git repo here). When asked to fix or extend
one of these, check filenames and mtimes (`ls -la`) to confirm which copy is the one actually in use
before editing, and don't assume the extensionless/undated name is automatically the current one.
`old test development files/` and files prefixed `old `/`copy of ` are explicitly superseded —
treat them as reference only unless told otherwise.
