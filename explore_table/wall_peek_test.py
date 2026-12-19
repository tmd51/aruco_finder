#!/usr/bin/env python3
"""
wall_peek_test.py — tag-search test 1: how well the camera sees a floor tag
over a 2 in wall
=============================================================================
The robot faces North with a wall ahead and a tag on the floor beyond it.
The camera runs the whole time; every frame is logged with the tag position
two ways:
  ray  — line from the camera through the tag's centre pixel to the floor
         (doesn't depend on the tag's size; the method the search will use)
  pnp  — the existing aruco_robot_pose.py estimate, for comparison
The nose gap comes from the front LiDAR, so the truth is measured, not assumed.

Modes
  step    Start with the nose ~10 mm from the wall. Look, back off --step-mm,
          look again ... until the gap passes --max-gap or --steps run out.
          The robot only ever moves AWAY from the wall.
  strafe  Nose 10-20 mm from a long wall, tag ahead and off to one side. The
          robot strafes --strafe-mm left or right at --duty with the camera
          running, then reports detection and error against where the tag
          was relative to the robot at each frame.
  still   No driving: camera calibration. Robot stopped facing the wall,
          LiDAR mount --first-gap-mm from it. Place the tag, type its position
          in INCHES (b = past the base of the wall, l = left of the robot's
          centreline, - for right), Enter = look. After 'q' it fits the
          camera's forward/side position, height, tilt and yaw to all the
          looks and prints values for camera_extrinsics.json.
  sweep   Tom's test (16 Oct). Several tags beyond a W-E wall, each at its own
          distance from the wall. Robot starts at the East end (--start-end),
          side 1 in from the East wall, nose ~10 mm from the wall ahead, and
          strafes West --sweep-in; then backs off to the next gap in --gaps
          and sweeps back East, and so on, alternating. Every tag's position
          is known (--tag), so each pass reports, per tag: detected or not,
          over what side-to-side window, and the position error. Front LiDAR
          readings are shown where it has them, but the gap itself comes from
          --first-gap-mm (set by hand) plus the encoders: at these short
          ranges the LiDAR is blind (16 Oct). The side ToF fixes the position
          along the wall whenever the robot is back at the start end.

Tag position (for the error columns) — measure with a ruler:
  --tag-beyond-mm  wall's NEAR face (the robot's side) to the tag centre
  --tag-left-mm    tag centre left of the robot centreline (+ left, - right),
                   at the START of the run

    cd ~/aruco_finder/explore_table && source ../venv/bin/activate
    python3 wall_peek_test.py step   --tag-beyond-mm 90 --tag-id 3
    python3 wall_peek_test.py strafe --tag-beyond-mm 90 --tag-left-mm 200 \\
                                     --strafe-dir left --strafe-mm 400 --duty 0.20
    python3 wall_peek_test.py still  --tag-beyond-mm 150 --tag-left-mm 60
    python3 wall_peek_test.py sweep  --label d3to4 --tag 1,8,3 --tag 2,16,3.5 \\
                                     --tag 3,24,4 --tag 4,32,4.5

  sweep --tag ID,ALONG_IN,BEYOND_IN  (inches, one --tag per tag, all on one line)
    ALONG_IN   start wall (East by default) to the tag centre, along the wall
    BEYOND_IN  base of the wall on the robot's side to the tag centre

SPACE BAR stops the robot at any time. Results go to
~/aruco_data/explore_table/peek_<mode>_<stamp>/ (steps.csv, detections.jsonl,
summary.json).
"""

import argparse
import csv
import json
import math
import os
import signal
import statistics
import sys
import threading
import time
from collections import Counter

VERSION = "wall-peek-test-v15"

# Measured on the robot (Tom, 16 Oct), from the wheel centre line. The test uses
# these, not robot_geometry.json, so the Oct 24 code's file stays untouched.
LIDAR_FWD_MM = 3.25 * 25.4          # LiDAR centre ahead of the wheel centre
NOSE_FROM_LIDAR_MM = 1.5 * 25.4     # front-most surface (LiDAR mount) ahead of the LiDAR
                                    # centre; the camera lens sits right above it
HOME_DIR = os.path.expanduser("~")
DEF_CS_DIR = os.path.join(HOME_DIR, "aruco_finder", "oct24 competition")
DEF_CAM_DIR = os.path.join(HOME_DIR, "aruco_finder", "cam_scripts")
DEF_DATA = os.path.join(HOME_DIR, "aruco_data", "explore_table")


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", nargs="?", default="sweep",
                    choices=("step", "strafe", "still", "sweep"),
                    help="test to run (default: sweep)")
    ap.add_argument("--tag-beyond-mm", type=float, default=None,
                    help="wall near face to tag centre, mm (for the error columns)")
    ap.add_argument("--tag-left-mm", type=float, default=0.0,
                    help="tag centre left of the robot centreline at the start, mm")
    ap.add_argument("--tag-id", type=int, default=None, help="only this tag ID (default: any)")
    ap.add_argument("--steps", type=int, default=12, help="step mode: number of looks")
    ap.add_argument("--step-mm", type=float, default=10.0, help="step mode: back-off per step")
    ap.add_argument("--max-gap", type=float, default=150.0,
                    help="step mode: stop once the nose gap passes this, mm")
    ap.add_argument("--look-s", type=float, default=1.5, help="seconds of frames per look")
    ap.add_argument("--settle", type=float, default=0.5, help="seconds still before a look")
    ap.add_argument("--strafe-dir", choices=("left", "right"), default="left")
    ap.add_argument("--strafe-mm", type=float, default=400.0)
    ap.add_argument("--duty", type=float, default=0.20,
                    help="drive duty (0.20 = speed code 2); strafe min is 0.15")
    ap.add_argument("--bin-mm", type=float, default=20.0, help="strafe report bin width")
    ap.add_argument("--tag", action="append", default=[],
                    help="sweep: ID,ALONG_IN,BEYOND_IN for one tag (repeat per tag); ALONG from "
                         "the start wall, BEYOND from the base of the wall on the robot's side")
    ap.add_argument("--start-end", choices=("east", "west"), default="east",
                    help="sweep: which end the robot starts at (ALONG is measured from that wall)")
    ap.add_argument("--gaps", default="10,30,50,75,100",
                    help="sweep: nose gaps for the passes, mm, in order (first set by hand)")
    ap.add_argument("--sweep-in", type=float, default=34.0, help="sweep: strafe length, in")
    ap.add_argument("--start-in", type=float, default=1.0,
                    help="sweep: robot's side to the start wall, in "
                         "(used only if the side ToF can't see the wall)")
    ap.add_argument("--hold", choices=("lidar", "encoders"), default="encoders",
                    help="sweep: hold the gap during a strafe on the encoders (default) or the "
                         "front LiDAR (only if it reads the wall at these short gaps)")
    ap.add_argument("--first-gap-mm", type=float, default=10.0,
                    help="sweep: the gap you set by hand before pass 1, LiDAR mount to wall, mm. "
                         "Later gaps come from the encoders (the LiDAR is blind this close)")
    ap.add_argument("--save-every", type=int, default=0,
                    help="save every Nth camera frame, annotated (0 = none)")
    ap.add_argument("--cs-dir", default=DEF_CS_DIR,
                    help="folder with circle_survey.py (drive code, robot geometry)")
    ap.add_argument("--cam-dir", default=DEF_CAM_DIR,
                    help="folder with camera_utils.py, aruco_robot_pose.py and the camera JSONs")
    ap.add_argument("--data-dir", default=DEF_DATA)
    ap.add_argument("--pico-port", default="/dev/ttyACM0")
    ap.add_argument("--no-pico-reset", action="store_true",
                    help="don't restart the Pico's main.py before the run")
    ap.add_argument("--lidar-fwd-in", type=float, default=3.25,
                    help="LiDAR centre ahead of the wheel centre, in")
    ap.add_argument("--nose-from-lidar-in", type=float, default=1.5,
                    help="front-most surface ahead of the LiDAR centre, in")
    ap.add_argument("--label", default=None,
                    help="name for this run's folder, e.g. near3in (default: run01, run02, ...)")
    return ap.parse_args()


# ============================================================================
# geometry helpers
# ============================================================================

def diag_centre(pts):
    """Tag centre in the image = where the diagonals cross (the corner mean is
    off-centre under perspective)."""
    (x1, y1), (x2, y2), (x3, y3), (x4, y4) = pts
    # diagonal A: corner 0 -> 2, diagonal B: corner 1 -> 3
    d = (x1 - x3) * (y2 - y4) - (y1 - y3) * (x2 - x4)
    if abs(d) < 1e-9:
        return float(sum(p[0] for p in pts) / 4.0), float(sum(p[1] for p in pts) / 4.0)
    a = x1 * y3 - y1 * x3
    b = x2 * y4 - y2 * x4
    return ((a * (x2 - x4) - (x1 - x3) * b) / d,
            (a * (y2 - y4) - (y1 - y3) * b) / d)


def floor_point(px, py, K, D, R_rc, t_rc, np, cv2):
    """Robot-frame (x forward, y left) floor point under pixel (px, py), metres.
    Robot frame origin is the wheel centre on the floor (t_rc z = camera height)."""
    pt = cv2.undistortPoints(np.array([[[px, py]]], dtype=np.float64), K, D)
    d_c = np.array([pt[0, 0, 0], pt[0, 0, 1], 1.0])
    d_r = R_rc @ d_c
    if d_r[2] > -1e-6:
        return None
    s = -t_rc[2] / d_r[2]
    p = t_rc + s * d_r
    return float(p[0]), float(p[1])


def med(v):
    v = [x for x in v if x is not None]
    return statistics.median(v) if v else None


def spread(v):
    v = [x for x in v if x is not None]
    return (max(v) - min(v)) if len(v) > 1 else None


def fmt(v, f="%.0f", none="-"):
    return none if v is None else f % v


# ============================================================================
# camera thread
# ============================================================================

class Camera:
    """Runs the detector on every frame in a background thread. Each frame is
    logged with its time and an encoder snapshot; each detection with both
    position estimates."""

    def __init__(self, cam_dir, tag_id, robot, save_dir=None, save_every=0, gap_fn=None):
        import numpy as np
        import cv2
        import aruco_robot_pose as arp
        # aruco_robot_pose sets its own Ctrl-C handler on import; put Python's
        # back so Ctrl-C still stops this script
        signal.signal(signal.SIGINT, signal.default_int_handler)
        signal.signal(signal.SIGTERM, signal.SIG_DFL)
        from camera_utils import RPiCamMJPEGStream, build_aruco_detector, detect_markers
        self.np, self.cv2, self.arp = np, cv2, arp
        self.detect_markers = detect_markers

        def load(name):
            with open(os.path.join(cam_dir, name)) as fh:
                return json.load(fh)
        cfg, intr, extr = load("aruco_config.json"), load("camera_intrinsics.json"), \
            load("camera_extrinsics.json")
        self.extr = extr
        self.K = np.array(intr["camera_matrix"], dtype=np.float64)
        self.D = np.array(intr["dist_coeffs"], dtype=np.float64).flatten()
        self.t_rc = np.array([extr["camera_x_r_m"], extr["camera_y_r_m"], extr["camera_z_r_m"]],
                             dtype=np.float64)
        self.R_rc = arp.build_rotation_rc(float(extr["pitch_deg"]),
                                          float(extr.get("yaw_deg", 0.0)),
                                          float(extr.get("roll_deg", 0.0)))
        if self.t_rc[2] <= 0.05 or abs(float(extr["pitch_deg"])) < 1.0:
            raise RuntimeError("camera_extrinsics.json looks unset (z %.3f m, pitch %.1f) — "
                               "the floor ray needs the real values" % (self.t_rc[2], extr["pitch_deg"]))
        self.marker_len = float(cfg["marker_length_m"])
        self.aruco_dict, self.detector, self.params, self.legacy = build_aruco_detector(
            str(cfg["dictionary"]), dict(cfg.get("detector_params", {})))
        self.equalize = bool(cfg.get("preprocess_equalize", False))
        w = int(cfg.get("camera_width", intr["image_size"][0]))
        h = int(cfg.get("camera_height", intr["image_size"][1]))
        self.fps = float(cfg.get("fps_target", 5))
        self.warmup = float(cfg.get("warmup_s", 2.0))
        self.stream = RPiCamMJPEGStream(width=w, height=h, hz=self.fps, device="0")
        self.tag_id = tag_id
        self.robot = robot
        self.gap_fn = gap_fn
        self.side_fn = None        # set by the sweep: LiDAR distance to the start wall
        self.save_dir, self.save_every = save_dir, save_every
        self.frames = []          # (t, enc, nose gap mm)
        self.records = []         # detection dicts
        self.lock = threading.Lock()
        self.run = False
        self.n = 0
        self.err = None
        print("  camera %dx%d @ %.0f Hz, extrinsics x %.3f y %.3f z %.3f m pitch %.1f yaw %.1f deg"
              % (w, h, self.fps, self.t_rc[0], self.t_rc[1], self.t_rc[2], float(extr["pitch_deg"]),
                 float(extr.get("yaw_deg", 0.0))))

    def start(self):
        self.stream.start()
        time.sleep(max(0.0, self.warmup))
        self.run = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def stop(self):
        self.run = False
        try:
            self.th.join(timeout=2.0)
        except Exception:
            pass
        try:
            self.stream.stop()
        except Exception:
            pass

    def _loop(self):
        np, cv2 = self.np, self.cv2
        while self.run:
            try:
                frame = self.stream.get_latest_frame(timeout=1.0)
                if frame is None:
                    continue
                t = time.monotonic()
                enc = list(self.robot.enc()) if self.robot is not None else None
                gap = None
                if self.gap_fn is not None:
                    try:
                        gap = self.gap_fn()
                    except Exception:
                        gap = None
                side = None
                if self.side_fn is not None:
                    try:
                        side = self.side_fn()
                    except Exception:
                        side = None
                self.n += 1
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                if self.equalize:
                    gray = cv2.equalizeHist(gray)
                gray = np.ascontiguousarray(gray, dtype=np.uint8)
                corners, ids = self.detect_markers(gray, self.aruco_dict, self.detector,
                                                   self.params, self.legacy)
                recs = []
                if ids is not None and len(ids):
                    rvecs, tvecs = self.arp.estimate_pose_single_markers_manual(
                        corners, self.marker_len, self.K, self.D)
                    for i, mid in enumerate(ids.flatten().tolist()):
                        if self.tag_id is not None and mid != self.tag_id:
                            continue
                        pts = corners[i].reshape(4, 2).astype(float)
                        cx, cy = diag_centre(pts)
                        fp = floor_point(cx, cy, self.K, self.D, self.R_rc, self.t_rc, np, cv2)
                        rec = dict(t=t, frame=self.n, id=int(mid), enc=enc, gap=gap, side=side,
                                   px=round(cx, 1), py=round(cy, 1),
                                   area=round(float(cv2.contourArea(pts.astype(np.float32))), 0),
                                   x_ray=None if fp is None else fp[0] * 1000.0,
                                   y_ray=None if fp is None else fp[1] * 1000.0,
                                   x_pnp=None, y_pnp=None, yaw=None)
                        if rvecs is not None and rvecs[i] is not None:
                            x, y, yaw, _ = self.arp.marker_robot_pose(tvecs[i], rvecs[i],
                                                                      self.R_rc, self.t_rc)
                            rec.update(x_pnp=x * 1000.0, y_pnp=y * 1000.0,
                                       yaw=math.degrees(yaw))
                        recs.append(rec)
                with self.lock:
                    self.frames.append((t, enc, gap, side))
                    self.records.extend(recs)
                if self.save_dir and self.save_every and self.n % self.save_every == 0:
                    if ids is not None and len(ids):
                        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                    cv2.imwrite(os.path.join(self.save_dir, "f_%06d.jpg" % self.n), frame,
                                [cv2.IMWRITE_JPEG_QUALITY, 80])
            except Exception as e:          # keep the thread alive, report once
                if self.err is None:
                    self.err = repr(e)
                    print("\n  camera thread error: %r" % e, flush=True)
                time.sleep(0.05)

    def window(self, t0, t1):
        with self.lock:
            fr = [f for f in self.frames if t0 <= f[0] <= t1]
            rc = [r for r in self.records if t0 <= r["t"] <= t1]
        return fr, rc


# ============================================================================
# robot
# ============================================================================

def ports_in_use(paths):
    """{path: 'pid command'} for anything holding these device files."""
    busy = {}
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            fds = os.listdir("/proc/%s/fd" % pid)
        except OSError:
            continue
        for fd in fds:
            try:
                tgt = os.readlink("/proc/%s/fd/%s" % (pid, fd))
            except OSError:
                continue
            if tgt in paths:
                try:
                    with open("/proc/%s/cmdline" % pid, "rb") as fh:
                        cmd = fh.read().replace(b"\0", b" ").decode(errors="replace").strip()
                except OSError:
                    cmd = "?"
                busy[tgt] = "PID %s  %s" % (pid, cmd[:100])
    return busy


def pico_ready(port, reset=True):
    """Before opening the robot: make sure nothing else holds the Pico, LiDAR or
    camera, then restart main.py on the Pico (Thonny / mpremote leave it stopped
    at the prompt, which looks like a silent Pico). True when it's OK to go on."""
    import glob
    import subprocess
    devs = [port] + sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/video*"))
    busy = ports_in_use(set(devs))
    # desktop services (pipewire etc.) often sit on /dev/video*; only another
    # python program there (e.g. aruco_robot_pose.py) is a real clash
    busy = {d: w for d, w in busy.items()
            if not d.startswith("/dev/video") or "python" in w.lower()}
    if busy:
        print("  These programs are holding the robot's devices — close them first:")
        for d, who in busy.items():
            print("    %-14s %s" % (d, who))
        if any("thonny" in w.lower() for w in busy.values()):
            print("  (Thonny: close the Thonny window.)")
        return False
    if not reset:
        return True
    if not os.path.exists(port):
        print("  %s not found — is the Pico plugged in?" % port)
        return False
    print("  restarting main.py on the Pico (mpremote reset) ...", flush=True)
    try:
        subprocess.run(["mpremote", "connect", port, "reset"], timeout=15,
                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except FileNotFoundError:
        print("  mpremote not found — skipping the reset")
        return True
    except subprocess.TimeoutExpired:
        print("  mpremote reset timed out — unplug the Pico's USB for 5 s and try again")
        return False
    t_end = time.monotonic() + 10.0          # the USB port drops and comes back
    time.sleep(1.0)
    while time.monotonic() < t_end and not os.path.exists(port):
        time.sleep(0.2)
    time.sleep(3.0)                           # let main.py boot
    return True

def open_robot(cs, log, msgs, outdir, stamp):
    """Pico, IMU, ToF, LiDAR and heading hold, set up the way race_runner does
    it. Returns the Survey object (its drive() is the proven move code)."""
    robot = cs.RealRobot(log, msgs)
    cs.correct_sensors(robot)
    msgs.clock = robot.clock
    if msgs.refusals():
        return None
    import heading_hold as hh_mod
    walls = cs.Walls.__new__(cs.Walls)          # no wall file: no map checks in drive()
    walls.ok, walls.rects, walls.labels, walls.size, walls.name = False, [], [], None, None
    sargs = argparse.Namespace(no_side_hold=True, no_wall_end=True, correct=False, dwell=None)
    s = cs.Survey(robot, None, walls, sargs, msgs, log, outdir, stamp)
    s.preflight_drift = cs.hardware_preflight(robot, s, msgs, robot.clock)
    cs.lidar_handedness(s, msgs)
    if msgs.refusals():
        return None
    s.imu = cs.DriftImu(robot.imu_dev, robot.clock)
    try:
        s.hh = hh_mod.HeadingHold(s.imu)
    except hh_mod.NotCalibrated as e:
        print("  heading hold not calibrated: %s" % e)
        return None
    s.imu.reset_heading()
    if abs(s.preflight_drift or 0.0) < 0.2:
        s.imu.set_rate(s.preflight_drift or 0.0)
    robot.clock.sleep(0.1)
    s.hh.set_target(0.0)
    return s


def wall_ahead_mm(cs, scan):
    """Distance from the LiDAR centre to a wall straight ahead. Uses the beam
    straight ahead when it has a reading; otherwise the beams 25-65 deg either
    side, each converted to its straight-ahead distance (d x cos angle). Close
    to a wall the straight-ahead beam is inside the LiDAR's minimum range
    (~50 mm, 16 Oct), but the angled beams still see it. At a 0.5 in gap the
    nearest returns are ~60 deg off ahead (17 Oct: 88 mm at 120 / 240 deg)."""
    if not scan:
        return None
    v = cs.lidar_cone(scan, cs.LIDAR_FRONT)
    if v:
        return v
    proj = []
    for p in scan:
        if not p.get("distance"):
            continue
        off = abs(((p["angle"] - cs.LIDAR_FRONT + 180.0) % 360.0) - 180.0)
        if 25.0 <= off <= 65.0:
            proj.append(p["distance"] * math.cos(math.radians(off)))
    if len(proj) < 3:
        return None
    proj.sort()
    low = proj[: max(3, len(proj) // 2)]      # the wall ahead is the nearest thing
    return statistics.median(low)


def nose_gap(cs, s, seconds=0.6):
    """Front LiDAR (bias-corrected) minus the LiDAR-to-nose offset: the gap
    between the robot's front-most point and the wall face. (gap, spread) mm."""
    vals, last = [], None
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        st = s.r.lidar_state()
        if st and st.get("scan") and st.get("timestamp") != last:
            last = st.get("timestamp")
            v = wall_ahead_mm(cs, st["scan"])
            if v:
                vals.append(v)
        time.sleep(0.03)
    if not vals:
        return None, None
    return statistics.median(vals) - NOSE_FROM_LIDAR_MM, max(vals) - min(vals)


def truth_x(cs, gap, beyond):
    """Tag distance ahead of the wheel centre, from the measured gap."""
    if gap is None or beyond is None:
        return None
    return LIDAR_FWD_MM + NOSE_FROM_LIDAR_MM + gap + beyond


# ============================================================================
# one look
# ============================================================================

STEP_COLS = ["look", "nose_gap_mm", "gap_spread_mm", "frames", "frames_detected", "detect_pct",
             "ids", "truth_x_mm", "truth_y_mm", "ray_x_mm", "ray_y_mm", "ray_err_x_mm",
             "ray_err_y_mm", "ray_spread_x_mm", "pnp_x_mm", "pnp_y_mm", "pnp_err_x_mm",
             "pnp_err_y_mm", "yaw_deg", "area_px"]


def summarise(label, gap, gsp, frames, recs, tx, ty):
    n = len(frames)
    det_frames = len({r["frame"] for r in recs})
    ids = Counter(r["id"] for r in recs)
    rx, ry = med([r["x_ray"] for r in recs]), med([r["y_ray"] for r in recs])
    qx, qy = med([r["x_pnp"] for r in recs]), med([r["y_pnp"] for r in recs])
    d = lambda a, b: None if a is None or b is None else a - b
    return dict(look=label, nose_gap_mm=gap, gap_spread_mm=gsp, frames=n,
                frames_detected=det_frames,
                detect_pct=round(100.0 * det_frames / n, 0) if n else None,
                ids=" ".join("%d:%d" % kv for kv in sorted(ids.items())),
                truth_x_mm=tx, truth_y_mm=ty, ray_x_mm=rx, ray_y_mm=ry,
                ray_err_x_mm=d(rx, tx), ray_err_y_mm=d(ry, ty),
                ray_spread_x_mm=spread([r["x_ray"] for r in recs]),
                pnp_x_mm=qx, pnp_y_mm=qy, pnp_err_x_mm=d(qx, tx), pnp_err_y_mm=d(qy, ty),
                yaw_deg=med([r["yaw"] for r in recs]), area_px=med([r["area"] for r in recs]))


def print_head():
    print("\n  %-5s %5s %6s %5s %-8s %6s %6s %6s %6s %5s %6s %6s %6s"
          % ("look", "gap", "frames", "det%", "ids", "ray x", "ray y", "err x", "err y",
             "sprd", "pnp x", "pnpErr", "yaw"))


def print_row(r):
    print("  %-5s %5s %6s %5s %-8s %6s %6s %6s %6s %5s %6s %6s %6s"
          % (r["look"], fmt(r["nose_gap_mm"]), "%d/%d" % (r["frames_detected"], r["frames"]),
             fmt(r["detect_pct"]), r["ids"][:8] or "-", fmt(r["ray_x_mm"]), fmt(r["ray_y_mm"]),
             fmt(r["ray_err_x_mm"], "%+.0f"), fmt(r["ray_err_y_mm"], "%+.0f"),
             fmt(r["ray_spread_x_mm"]), fmt(r["pnp_x_mm"]), fmt(r["pnp_err_x_mm"], "%+.0f"),
             fmt(r["yaw_deg"], "%+.1f")), flush=True)


def look(cs, s, cam, label, args, beyond, left):
    s.wait(args.settle)
    gap, gsp = nose_gap(cs, s)
    t0 = time.monotonic()
    s.wait(args.look_s)
    frames, recs = cam.window(t0, time.monotonic())
    return summarise(label, gap, gsp, frames, recs, truth_x(cs, gap, beyond), left), recs


# ============================================================================
# modes
# ============================================================================

def run_step(cs, s, cam, args):
    rows, recs_all = [], []
    print_head()
    for i in range(args.steps):
        row, recs = look(cs, s, cam, str(i), args, args.tag_beyond_mm, args.tag_left_mm)
        rows.append(row)
        recs_all += recs
        print_row(row)
        if row["nose_gap_mm"] is not None and row["nose_gap_mm"] > args.max_gap:
            print("  gap past %.0f mm — done" % args.max_gap)
            break
        if i < args.steps - 1:
            mv = cs.Move("S", args.step_mm, None, None, [], None, "back %d" % i)
            s.drive(mv, args.duty, "out", "wall peek", record=False)
    return rows, recs_all


def run_still(cs, s, cam, args):
    """Camera calibration: tag at hand-measured spots, robot not moving."""
    rows, recs_all, looks = [], [], []
    IN = cs.IN
    beyond_in, left_in = None, 0.0
    gap = args.first_gap_mm
    s.space.stop()                     # input() needs the normal terminal
    print("\n  Gap (LiDAR mount to wall) fixed at %.0f mm. Positions in INCHES." % gap)
    print("  e.g.  b4.5 l0   (4.5 in past the wall, on the centreline), then Enter to look.")
    k = 0
    while True:
        a = input("\n  [past wall %s in, left %s in]  b<in> l<in> Enter=look q=finish: "
                  % (fmt(beyond_in, "%.2f"), fmt(left_in, "%.2f"))).strip().lower()
        if a.startswith("q"):
            break
        if a:
            try:
                for tok in a.replace(",", " ").split():
                    if tok.startswith("b"):
                        beyond_in = float(tok[1:])
                    elif tok.startswith("l"):
                        left_in = float(tok[1:])
                    else:
                        raise ValueError
            except ValueError:
                print("  e.g. b4.5 l-2   (b = past the wall, l = left, minus = right)")
            continue
        if beyond_in is None:
            print("  set the position first, e.g. b4.5 l0")
            continue
        tx = LIDAR_FWD_MM + NOSE_FROM_LIDAR_MM + gap + beyond_in * IN
        ty = left_in * IN
        s.wait(args.settle)
        t0 = time.monotonic()
        s.wait(args.look_s)
        frames, recs = cam.window(t0, time.monotonic())
        gl, gsp = nose_gap(cs, s)
        row = summarise(str(k), gap, gsp, frames, recs, tx, ty)
        row["note"] = "past wall %.2f in, left %.2f in, LiDAR gap %s" % (beyond_in, left_in, fmt(gl))
        rows.append(row)
        recs_all += recs
        print_head()
        print_row(row)
        if recs:
            looks.append(dict(px=med([r["px"] for r in recs]), py=med([r["py"] for r in recs]),
                              tx=tx, ty=ty, n=len(recs)))
        k += 1
    if len(looks) >= 4:
        fit_extrinsics(cam, looks)
    elif looks:
        print("\n  %d looks — need at least 4 (better 9+) spread around the view to fit "
              "the camera." % len(looks))
    return rows, recs_all


def fit_extrinsics(cam, looks):
    """Least-squares fit of camera x, y, z, pitch, yaw so the floor rays of the
    measured pixels land on the measured tag positions."""
    np, cv2, arp = cam.np, cam.cv2, cam.arp
    e = cam.extr
    p0 = np.array([e["camera_x_r_m"] * 1000.0, e.get("camera_y_r_m", 0.0) * 1000.0,
                   e["camera_z_r_m"] * 1000.0, float(e["pitch_deg"]), float(e.get("yaw_deg", 0.0))])
    roll = float(e.get("roll_deg", 0.0))
    T = np.array([[l["tx"], l["ty"]] for l in looks])

    def predict(p):
        R = arp.build_rotation_rc(p[3], p[4], roll)
        t = np.array([p[0], p[1], p[2]]) / 1000.0
        out = []
        for l in looks:
            fp = floor_point(l["px"], l["py"], cam.K, cam.D, R, t, np, cv2)
            out.append([1e9, 1e9] if fp is None else [fp[0] * 1000.0, fp[1] * 1000.0])
        return np.array(out)

    def resid(p):
        return (predict(p) - T).ravel()

    p = p0.copy()
    steps = np.array([0.5, 0.5, 0.5, 0.05, 0.05])
    for _ in range(50):                     # Gauss-Newton, numerical Jacobian
        r = resid(p)
        J = np.zeros((r.size, p.size))
        for i in range(p.size):
            dp = np.zeros(p.size)
            dp[i] = steps[i]
            J[:, i] = (resid(p + dp) - r) / steps[i]
        delta, *_ = np.linalg.lstsq(J, -r, rcond=None)
        p = p + delta
        if np.all(np.abs(delta) < steps * 0.01):
            break
    before, after = predict(p0) - T, predict(p) - T
    rms = lambda d: float(np.sqrt(np.mean(np.sum(d ** 2, axis=1))))
    print("\n  CAMERA FIT from %d looks" % len(looks))
    print("  %-10s %9s %9s" % ("", "now", "fitted"))
    for i, (name, unit) in enumerate((("x fwd", "mm"), ("y left", "mm"), ("z height", "mm"),
                                      ("pitch", "deg"), ("yaw", "deg"))):
        print("  %-10s %9.1f %9.1f %s" % (name, p0[i], p[i], unit))
    print("  position error (rms): now %.0f mm  ->  fitted %.0f mm" % (rms(before), rms(after)))
    print("  per look (fitted): " + "  ".join("%+.0f/%+.0f" % (d[0], d[1]) for d in after))
    print("\n  camera_extrinsics.json values:")
    print('    "camera_x_r_m": %.3f, "camera_y_r_m": %.3f, "camera_z_r_m": %.3f, '
          '"pitch_deg": %.1f, "yaw_deg": %.1f' % (p[0] / 1000, p[1] / 1000, p[2] / 1000, p[3], p[4]))
    if rms(after) > 10:
        print("  (rms still over 10 mm — check the measurements, or the roll trim)")


def run_strafe(cs, s, cam, args):
    s.wait(args.settle)
    gap, gsp = nose_gap(cs, s)
    print("  nose gap %s mm (spread %s) — strafing %s %.0f mm at %.2f"
          % (fmt(gap), fmt(gsp), args.strafe_dir, args.strafe_mm, args.duty), flush=True)
    if gap is None or gap > 60.0:
        print("  NOTE: the over-wall view needs the nose within ~25 mm of the wall")
    base = list(s.r.enc())
    t0 = time.monotonic()
    key = "A" if args.strafe_dir == "left" else "D"
    seg = s.drive(cs.Move(key, args.strafe_mm, None, None, [], None, "strafe"),
                  args.duty, "out", "wall peek strafe", record=False)
    t1 = time.monotonic()
    gap_end, _ = nose_gap(cs, s)
    frames, recs = cam.window(t0, t1)
    tx = truth_x(cs, gap, args.tag_beyond_mm)

    def tag_y(enc):         # tag lateral position relative to the robot at this frame
        moved_left = cs.lateral_counts(enc, base) / cs.COUNTS_PER_MM_LAT
        return args.tag_left_mm - moved_left

    bins = {}
    for f in frames:
        b = round(tag_y(f[1]) / args.bin_mm) * args.bin_mm
        bins.setdefault(b, dict(frames=0, det=0, ex=[], ey=[]))["frames"] += 1
    seen = set()
    for r in recs:
        ty = tag_y(r["enc"])
        b = round(ty / args.bin_mm) * args.bin_mm
        e = bins.setdefault(b, dict(frames=0, det=0, ex=[], ey=[]))
        if r["frame"] not in seen:
            e["det"] += 1
            seen.add(r["frame"])
        if r["x_ray"] is not None and tx is not None:
            e["ex"].append(r["x_ray"] - tx)
        if r["y_ray"] is not None:
            e["ey"].append(r["y_ray"] - ty)
        r["truth_y_mm"] = ty
    print("\n  strafe took %.1f s, peak %s mm/s; nose gap %s -> %s mm"
          % (seg["time_s"], fmt(seg.get("peak_mm_s")), fmt(gap), fmt(gap_end)))
    print("\n  %8s %7s %5s %7s %7s" % ("tag y", "frames", "det%", "err x", "err y"))
    rows = []
    for b in sorted(bins, reverse=True):
        e = bins[b]
        pct = 100.0 * e["det"] / e["frames"] if e["frames"] else None
        print("  %+8.0f %3d/%-3d %5s %7s %7s" % (b, e["det"], e["frames"], fmt(pct),
                                                fmt(med(e["ex"]), "%+.0f"),
                                                fmt(med(e["ey"]), "%+.0f")))
        rows.append(dict(tag_y_bin_mm=b, frames=e["frames"], frames_detected=e["det"],
                         detect_pct=None if pct is None else round(pct, 0),
                         ray_err_x_mm=med(e["ex"]), ray_err_y_mm=med(e["ey"])))
    det = [b for b in bins if bins[b]["det"]]
    if det:
        print("\n  tag detected from y %+.0f to %+.0f mm (robot centreline = 0, + left)"
              % (min(det), max(det)))
    else:
        print("\n  tag never detected during the strafe")
    return rows, recs


def parse_tags(specs, IN):
    tags = []
    for sp in specs:
        p = [x.strip() for x in sp.split(",") if x.strip()]    # a stray trailing comma is fine
        if len(p) != 3:
            raise SystemExit("--tag wants ID,ALONG_IN,BEYOND_IN, got %r" % sp)
        tags.append(dict(id=int(p[0]), along_mm=float(p[1]) * IN, beyond_mm=float(p[2]) * IN))
    if len({t["id"] for t in tags}) != len(tags):
        raise SystemExit("each --tag needs its own ID")
    return tags


def centre_from_wall(cs, s, side, seconds=0.5):
    """Robot centreline's distance from the side wall ('left' = West wall,
    'right' = East wall when facing North), from that side's ToF
    (bias-corrected), or None when the wall isn't in its trusted range."""
    vals = []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        v = s.r.tof_state().get(side)
        if v is not None and cs.TOF_VALID[0] <= v <= cs.SIDE_TOF_TRUST:
            vals.append(v)
        time.sleep(0.03)
    if len(vals) < 3:
        return None
    return statistics.median(vals) + cs.TOF_SIDE_OFF


SWEEP_COLS = ["pass", "direction", "gap_start_mm", "gap_end_mm", "gap_lidar_mm", "centre_start_mm",
              "centre_source", "tag_id", "along_mm", "beyond_mm", "frames_detected",
              "lat_window_min_mm", "lat_window_max_mm", "ray_err_x_mm", "ray_err_y_mm",
              "ray_err_y_lidar_mm",
              "ray_spread_x_mm", "ray_spread_y_mm", "pnp_err_x_mm", "pnp_err_y_mm",
              "wrong_ids"]


def run_sweep(cs, s, cam, args):
    tags = parse_tags(args.tag, cs.IN)
    if not tags:
        print("  sweep needs at least one --tag ID,ALONG_IN,BEYOND_IN")
        return [], []
    ids = {t["id"] for t in tags}
    cam.tag_id = None                         # log every ID so misreads show up
    try:
        gaps = [float(g) for g in args.gaps.split(",") if g.strip()]
    except ValueError:
        raise SystemExit("--gaps wants numbers in mm, e.g. 10,30,50,75,100")
    L = args.sweep_in * cs.IN
    # gap hold during the strafes: front LiDAR (wall ahead) or plain encoders
    s.pick_track_source = (lambda mv: ("lidar" if args.hold == "lidar" else "encoders")
                           if mv.axis == "X" else None)

    st = {}
    # k_end: +1 = start at the West wall (ALONG measured East), -1 = start at the East
    # wall (ALONG measured West). lateral_counts is + to the LEFT (West, facing North).
    k_end = 1 if args.start_end == "west" else -1
    side = "left" if args.start_end == "west" else "right"
    first_dir = "east" if args.start_end == "west" else "west"
    wall_name = args.start_end.capitalize()

    # LiDAR on the centreline: its beam to the start wall IS the centreline's
    # distance from that wall (raw reading; the start comparison shows the bias)
    # which LiDAR angle faces the start wall is decided at the start by matching
    # the start-side ToF (preflight's left/right guess can be wrong, 17 Oct)
    st["lid_ang"] = None

    def lidar_side():
        if st.get("lid_ang") is None:
            return None
        sc = (s.r.lidar_state() or {}).get("scan")
        return cs.lidar_cone(sc, st["lid_ang"]) if sc else None
    cam.side_fn = lidar_side

    def lidar_at(ang, seconds=0.6):
        vals, last = [], None
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            stt = s.r.lidar_state()
            if stt and stt.get("scan") and stt.get("timestamp") != last:
                last = stt.get("timestamp")
                v = cs.lidar_cone(stt["scan"], ang)
                if v:
                    vals.append(v)
            time.sleep(0.03)
        return statistics.median(vals) if vals else None

    def pick_lidar_side(expect):
        """The angle (90 or 270) whose reading matches the expected distance to the
        start wall; None if neither is within 40 mm."""
        a90, a270 = lidar_at(90.0), lidar_at(270.0)
        best = None
        for ang, v in ((90.0, a90), (270.0, a270)):
            if v is not None and abs(v - expect) < 40.0 and (best is None or abs(v - expect) < best[1]):
                best = (ang, abs(v - expect))
        print("  LiDAR 90 deg %s mm, 270 deg %s mm; expected ~%.0f -> %s"
              % (fmt(a90), fmt(a270), expect,
                 ("start wall is at %.0f deg" % best[0]) if best else "no match, LiDAR not used"))
        return best[0] if best else None

    def lidar_side_med(seconds=0.6):
        if st.get("lid_ang") is None:
            return None
        vals, last = [], None
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            stt = s.r.lidar_state()
            if stt and stt.get("scan") and stt.get("timestamp") != last:
                last = stt.get("timestamp")
                v = cs.lidar_cone(stt["scan"], st["lid_ang"])
                if v:
                    vals.append(v)
            time.sleep(0.03)
        return statistics.median(vals) if vals else None

    def fix_position():
        # 17 Oct: raw LiDAR (107) matched the right ToF with Tom's 2.25 in offset
        # (50.5 + 57 = 107.5); robot_geometry.json's 2.5 in ToF offset gave 114.
        # So the start position comes from the raw LiDAR, ToF as fallback.
        tof_c = centre_from_wall(cs, s, side)
        if "lid_picked" not in st:
            st["lid_picked"] = True
            st["lid_ang"] = pick_lidar_side(tof_c if tof_c is not None
                                            else args.start_in * cs.IN + cs.HALF_W)
        lid = lidar_side_med()
        if lid is not None and 30.0 < lid < 800.0:
            c, src = lid, "LiDAR"
        elif tof_c is not None:
            c, src = tof_c, "%s ToF" % side
        else:
            if st:
                return None, None
            c, src = args.start_in * cs.IN + cs.HALF_W, "--start-in"
        st["c0"], st["base"], st["lid0"] = c, list(s.r.enc()), lid
        if "printed" not in st:
            st["printed"] = True
            hand = args.start_in * cs.IN + cs.HALF_W
            print("\n  START — centreline distance from the %s wall, by each method:" % wall_name)
            print("    your placement (%.2f in + half width %.0f mm)  %6.0f mm" % (args.start_in, cs.HALF_W, hand))
            print("    %s ToF (+ %.1f mm offset)                     %s mm"
                  % (side, cs.TOF_SIDE_OFF, fmt(tof_c, "%6.0f")))
            print("    LiDAR %s deg, raw                             %s mm"
                  % (fmt(st.get("lid_ang"), "%3.0f"), fmt(st["lid0"], "%6.0f")))
            print("    LiDAR + %.0f mm 'reads short' bias               %s mm"
                  % (cs.LIDAR_BIAS, fmt(None if st["lid0"] is None else st["lid0"] + cs.LIDAR_BIAS, "%6.0f")))
            print("    -> using: %s" % src)
        return c, src

    def centre_lidar(lid):  # robot centreline from the start wall, tracked by the LiDAR
        if lid is None or st.get("lid0") is None:
            return None
        return st["c0"] + (lid - st["lid0"])

    def centre(enc):        # robot centreline from the start wall, along the wall
        return st["c0"] - k_end * cs.lateral_counts(enc, st["base"]) / cs.COUNTS_PER_MM_LAT

    print("\n  tags (from the %s wall / beyond the base of the wall ahead):" % wall_name)
    for t in tags:
        print("    ID %d  along %.0f mm (%.2f in)  beyond %.0f mm (%.2f in)"
              % (t["id"], t["along_mm"], t["along_mm"] / cs.IN, t["beyond_mm"],
                 t["beyond_mm"] / cs.IN))
    print("  start at the %s end; passes at nose gaps %s mm, %.0f mm (%.1f in) each, "
          "alternating, hold: %s" % (wall_name, ", ".join("%.0f" % g for g in gaps), L,
                                     args.sweep_in, args.hold))

    # what the LiDAR sees straight ahead this close (raw, before the bias correction)
    raw = []
    ls = s.r.lidar_state() or {}
    for pnt in ls.get("scan") or []:
        if abs(((pnt["angle"] - cs.LIDAR_FRONT + 180.0) % 360.0) - 180.0) <= 15.0:
            raw.append(pnt["distance"] - cs.LIDAR_BIAS if pnt["distance"] else 0)
    good = [d for d in raw if d > 0]
    print("  LiDAR within 15 deg of ahead: %d points, %d with a distance%s"
          % (len(raw), len(good), (" (raw %.0f-%.0f mm)" % (min(good), max(good))) if good else ""))

    base_fwd = list(s.r.enc())

    def gap_enc(enc):       # gap from the hand-set first gap plus forward/back driven since
        return args.first_gap_mm - cs.forward_counts(enc, base_fwd) / cs.COUNTS_PER_MM_FWD

    rows, recs_all, matrix = [], [], {}
    direction = first_dir
    for k, target in enumerate(gaps):
        s.wait(args.settle)
        gap = gap_enc(list(s.r.enc()))
        if k > 0:                             # first gap is set by hand
            d = target - gap
            if d > 3.0:
                s.drive(cs.Move("S", d, None, None, [], None, "gap %.0f" % target),
                        args.duty, "out", "wall peek", record=False)
            elif d < -3.0 and target >= 8.0:
                s.drive(cs.Move("W", -d, None, None, [], None, "gap %.0f" % target),
                        args.duty, "out", "wall peek", record=False)
            s.wait(args.settle)
            gap = gap_enc(list(s.r.enc()))
        gap_lidar, _ = nose_gap(cs, s)
        if direction == first_dir or not st:
            c, src = fix_position()
            if c is None:
                src = "encoders"
        else:
            src = "encoders"
        c_start = centre(list(s.r.enc()))
        print("\n  PASS %d  %s  gap %.0f mm by encoders (target %.0f, LiDAR says %s)  centreline "
              "%.0f mm from the %s wall (%s)" % (k + 1, direction.upper(), gap, target,
                                                 fmt(gap_lidar), c_start, wall_name, src),
              flush=True)
        t0 = time.monotonic()
        key = "D" if direction == "east" else "A"
        stop_err = None
        try:
            s.drive(cs.Move(key, L, None, None, [], None, "sweep %d" % (k + 1)),
                    args.duty, "out", "wall peek sweep", record=False)
        except cs.StopRun as e:          # e.g. WALL_CLOSE: report what was seen, then stop
            s.r.set_twist(0.0, 0.0, 0.0)
            stop_err = e
        t1 = time.monotonic()
        if stop_err is not None:
            moved = abs(centre(list(s.r.enc())) - c_start)
            print("  PASS %d STOPPED after %.0f mm (%.1f in): %s — results up to the stop:"
                  % (k + 1, moved, moved / cs.IN, stop_err), flush=True)
        gap_end = gap_enc(list(s.r.enc()))
        frames, recs = cam.window(t0, t1)
        for r in recs:
            r["pass"] = k + 1
            r["centre_mm"] = centre(r["enc"])
            r["centre_lidar_mm"] = centre_lidar(r.get("side"))
        c_end_enc = centre(list(s.r.enc()))
        c_end_lid = centre_lidar(lidar_side_med(0.4))
        print("  moved: encoders %.0f mm, LiDAR %s mm   (at the end: encoders say %.0f mm from the "
              "%s wall, LiDAR %s)" % (abs(c_end_enc - c_start),
                                     fmt(None if c_end_lid is None else abs(c_end_lid - c_start)),
                                     c_end_enc, wall_name, fmt(c_end_lid)))
        recs_all += recs
        wrong = Counter(r["id"] for r in recs if r["id"] not in ids)
        print("  %d frames in %.1f s, nose gap %s -> %s mm%s"
              % (len(frames), t1 - t0, fmt(gap), fmt(gap_end),
                 ("   UNKNOWN IDs: %s" % dict(wrong)) if wrong else ""))
        print("  %4s %7s %5s %13s %7s %7s %7s %6s %7s %7s"
              % ("ID", "beyond", "det", "seen y (mm)", "ray ex", "ray ey", "ey lid", "sprdX",
                 "pnp ex", "pnp ey"))
        for t in tags:
            tr = [r for r in recs if r["id"] == t["id"]]
            ex, ey, px, py, ys, eyl = [], [], [], [], [], []
            for r in tr:
                if r.get("centre_lidar_mm") is not None and r["y_ray"] is not None:
                    eyl.append(r["y_ray"] - k_end * (r["centre_lidar_mm"] - t["along_mm"]))
                ty = k_end * (r["centre_mm"] - t["along_mm"])   # + = tag left of the robot
                g = gap_enc(r["enc"]) if r["enc"] is not None else gap
                tx = truth_x(cs, g, t["beyond_mm"])
                ys.append(ty)
                if tx is not None and r["x_ray"] is not None:
                    ex.append(r["x_ray"] - tx)
                if r["y_ray"] is not None:
                    ey.append(r["y_ray"] - ty)
                if tx is not None and r["x_pnp"] is not None:
                    px.append(r["x_pnp"] - tx)
                if r["y_pnp"] is not None:
                    py.append(r["y_pnp"] - ty)
            ndet = len({r["frame"] for r in tr})
            matrix[(t["id"], k)] = ndet
            row = dict(pass_=k + 1, direction=direction, gap_start_mm=round(gap, 1),
                       gap_end_mm=round(gap_end, 1), gap_lidar_mm=gap_lidar,
                       centre_start_mm=round(c_start, 1), centre_source=src, tag_id=t["id"],
                       along_mm=round(t["along_mm"], 1), beyond_mm=round(t["beyond_mm"], 1),
                       frames_detected=ndet,
                       lat_window_min_mm=min(ys) if ys else None,
                       lat_window_max_mm=max(ys) if ys else None,
                       ray_err_x_mm=med(ex), ray_err_y_mm=med(ey), ray_err_y_lidar_mm=med(eyl),
                       ray_spread_x_mm=spread(ex), ray_spread_y_mm=spread(ey),
                       pnp_err_x_mm=med(px), pnp_err_y_mm=med(py),
                       wrong_ids=" ".join("%d:%d" % kv for kv in sorted(wrong.items())))
            row["pass"] = row.pop("pass_")
            rows.append(row)
            print("  %4d %7.0f %5d %13s %7s %7s %7s %6s %7s %7s"
                  % (t["id"], t["beyond_mm"], ndet,
                     ("%+.0f..%+.0f" % (min(ys), max(ys))) if ys else "not seen",
                     fmt(med(ex), "%+.0f"), fmt(med(ey), "%+.0f"), fmt(med(eyl), "%+.0f"),
                     fmt(spread(ex)),
                     fmt(med(px), "%+.0f"), fmt(med(py), "%+.0f")), flush=True)
        if stop_err is not None:
            break
        direction = "west" if direction == "east" else "east"

    if matrix:
        n = 1 + max(k for _, k in matrix)
        print("\n  DETECTED FRAMES  (rows: tag, beyond the wall; columns: pass nose gap)")
        print("  %-16s" % "" + "".join("%7s" % ("%.0f" % gaps[k]) for k in range(n)))
        for t in tags:
            print("  ID %-3d %6.0f mm " % (t["id"], t["beyond_mm"])
                  + "".join("%7d" % matrix.get((t["id"], k), 0) for k in range(n)))
    return rows, recs_all


# ============================================================================
# main
# ============================================================================

def main():
    args = parse_args()
    global LIDAR_FWD_MM, NOSE_FROM_LIDAR_MM
    LIDAR_FWD_MM = args.lidar_fwd_in * 25.4
    NOSE_FROM_LIDAR_MM = args.nose_from_lidar_in * 25.4
    for p in (args.cam_dir, args.cs_dir):
        if not os.path.isdir(p):
            print("  folder not found: %s" % p)
            return 2
    sys.path.insert(0, args.cam_dir)
    sys.path.insert(0, args.cs_dir)
    import circle_survey as cs
    cs.load_geometry()

    print("=" * 76)
    print("  wall_peek_test.py   [%s]   mode: %s" % (VERSION, args.mode))
    print("  drive code: %s  [%s]" % (args.cs_dir, cs.SCRIPT_VERSION))
    print("  geometry  : nose %.1f mm, LiDAR %.1f mm ahead of the wheel centre (measured 16 Oct)"
          % (LIDAR_FWD_MM + NOSE_FROM_LIDAR_MM, LIDAR_FWD_MM))
    print("  sensor bias from %s (LiDAR reads %.0f mm short)" % (cs.GEOMETRY_SOURCE, cs.LIDAR_BIAS))
    print("=" * 76)
    if args.mode == "strafe" and args.duty < 0.15:
        print("  strafe duty must be at least 0.15")
        return 2

    if args.mode == "sweep":
        parse_tags(args.tag, cs.IN)        # bad --tag values stop here, before the robot starts
        if not args.tag:
            print("  sweep needs at least one --tag ID,ALONG_IN,BEYOND_IN")
            return 2
    stamp = time.strftime("%Y%m%d_%H%M%S")
    os.makedirs(args.data_dir, exist_ok=True)
    if not args.label:                 # next free run number for this mode
        n = 1 + sum(1 for d in os.listdir(args.data_dir) if d.startswith("peek_%s_run" % args.mode))
        args.label = "run%02d" % n
    label = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.label)
    outdir = os.path.join(args.data_dir, "peek_%s_%s_%s" % (args.mode, label, stamp))
    print("  RUN %s  ->  %s" % (label, outdir))
    os.makedirs(outdir, exist_ok=True)
    save_dir = None
    if args.save_every:
        save_dir = os.path.join(outdir, "frames")
        os.makedirs(save_dir, exist_ok=True)
    log = cs.SniffLogger.make(os.path.join(outdir, "log.jsonl"))
    msgs = cs.Messages(log=log)
    s = cam = None
    rows, recs = [], []
    try:
        print("\n  PREFLIGHT")
        if not pico_ready(args.pico_port, reset=not args.no_pico_reset):
            return 2
        s = open_robot(cs, log, msgs, outdir, stamp)
        if s is None:
            print("\n  Refused at preflight — see above.")
            return 2
        def gap_now():
            ls = s.r.lidar_state() or {}
            v = wall_ahead_mm(cs, ls.get("scan"))
            return None if v is None else round(v - NOSE_FROM_LIDAR_MM, 1)
        cam = Camera(args.cam_dir, args.tag_id, s.r, save_dir, args.save_every, gap_fn=gap_now)
        cam.start()

        print("\n  SET UP: robot facing North, wall ahead, tag on the floor beyond it.")
        if args.mode == "step":
            print("  Nose about 10 mm from the wall. The robot backs off %.0f mm per look."
                  % args.step_mm)
        elif args.mode == "strafe":
            print("  Nose 10-20 mm from a wall long enough for the whole %.0f mm %s strafe."
                  % (args.strafe_mm, args.strafe_dir))
        elif args.mode == "sweep":
            print("  %s end: robot's side %.1f in from the %s wall, LiDAR mount %.0f mm from the "
                  "wall ahead (--first-gap-mm;\n  measure it). The wall ahead must run the whole "
                  "%.0f in sweep." % (args.start_end.capitalize(), args.start_in,
                                      args.start_end.capitalize(), args.first_gap_mm,
                                      args.sweep_in))
        if args.mode != "sweep":
            print("  tag beyond the wall face: %s mm, left of centreline: %s mm"
                  % (fmt(args.tag_beyond_mm), fmt(args.tag_left_mm)))
        input("  Press Enter to start (SPACE BAR stops the robot) ")

        s.space.start()
        try:
            if args.mode == "step":
                rows, recs = run_step(cs, s, cam, args)
            elif args.mode == "strafe":
                rows, recs = run_strafe(cs, s, cam, args)
            elif args.mode == "sweep":
                rows, recs = run_sweep(cs, s, cam, args)
            else:
                rows, recs = run_still(cs, s, cam, args)
        except cs.OperatorStop:
            print("\n  stopped by the operator")
        except cs.StopRun as e:
            print("\n  stopped: %s" % e)
        except KeyboardInterrupt:
            print("\n  Ctrl-C")
        finally:
            s.r.set_twist(0.0, 0.0, 0.0)
            s.space.stop()
    finally:
        if cam:
            cam.stop()
        if s:
            try:
                s.r.set_twist(0.0, 0.0, 0.0)
            except Exception:
                pass
            try:
                s.led.off()
            except Exception:
                pass
            s.r.close()
        log.close()

        # ---------------------------------------------------- save
        if rows:
            cols = (STEP_COLS + ["note"] if args.mode in ("step", "still")
                    else SWEEP_COLS if args.mode == "sweep" else list(rows[0].keys()))
            with open(os.path.join(outdir, "steps.csv"), "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
                w.writeheader()
                w.writerows(rows)
        with open(os.path.join(outdir, "detections.jsonl"), "w") as fh:
            for r in recs:
                fh.write(json.dumps(r) + "\n")
        with open(os.path.join(outdir, "summary.json"), "w") as fh:
            json.dump(dict(version=VERSION, mode=args.mode, args=vars(args),
                           nose_fwd_mm=LIDAR_FWD_MM + NOSE_FROM_LIDAR_MM, lidar_fwd_mm=LIDAR_FWD_MM,
                           camera_extrinsics=getattr(cam, "extr", None),
                           camera_error=getattr(cam, "err", None),
                           rows=rows, messages=msgs.items), fh, indent=1, default=str)
        # every sweep run appends to one table, so runs can be compared side by side
        if args.mode == "sweep" and rows:
            allp = os.path.join(args.data_dir, "sweep_all_runs.csv")
            new = not os.path.exists(allp)
            with open(allp, "a", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=["run", "stamp"] + SWEEP_COLS,
                                   extrasaction="ignore")
                if new:
                    w.writeheader()
                for r in rows:
                    w.writerow(dict(r, run=label, stamp=stamp))
            print("  added to: %s" % allp)
        print("\n  RUN %s saved: %s" % (label, outdir))
    return 0


if __name__ == "__main__":
    sys.exit(main())
