#!/usr/bin/env python3
"""cam_calib_wide.py — calibrate the camera in its full-width mode and make a
separate camera folder for it (the original cam_scripts folder is NOT touched,
so the Oct 24 code keeps its camera files).

Why (sim, 22 Oct): at 1296x972 the camera sees a floor patch ~190-430 mm ahead
and +-60-120 mm wide (60 deg across). In 2304x1296 it uses the whole 120 deg
lens: ~170-550 mm ahead, +-160-200 mm wide, about 4x the floor per look. In the
simulated competition layout that raised the share of tag spots seen in a 240 s
survey from ~45 % to ~70-75 %.

Use: the same 9 x 6 checkerboard (25 mm squares) as the May calibration.
  cd ~/aruco_finder/explore_table && source ../venv/bin/activate
  python3 cam_calib_wide.py                      # 2304x1296, 40 pictures
Hold the board in front of the camera (the robot can stay on the table) and
move it: near / far, left / right / corners of the picture, tilted. A picture
is kept automatically when the board is found and has moved since the last one.
Cover the EDGES and CORNERS of the picture — that's where the wide lens bends
most and where the floor tags will be seen. Ctrl-C stops early (>= 15 kept).

Writes ~/aruco_finder/cam_wide/:
  camera_intrinsics.json   new, for this mode
  aruco_config.json        copied, camera_width / camera_height set to this mode
  camera_extrinsics.json   copied (the mount hasn't moved)
  camera_utils.py, aruco_robot_pose.py  copied (the camera code imports them)
  calib_pictures/          the kept pictures
Then run the survey with  --cam-dir ~/aruco_finder/cam_wide
"""
import argparse
import json
import math
import os
import shutil
import sys
import time

VERSION = "cam-calib-wide-v1"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--width", type=int, default=2304)
    ap.add_argument("--height", type=int, default=1296)
    ap.add_argument("--fps", type=float, default=5.0)
    ap.add_argument("--n", type=int, default=40, help="pictures to keep")
    ap.add_argument("--cols", type=int, default=9, help="inner corners across")
    ap.add_argument("--rows", type=int, default=6, help="inner corners down")
    ap.add_argument("--square-mm", type=float, default=25.0)
    ap.add_argument("--src", default=os.path.expanduser("~/aruco_finder/cam_scripts"),
                    help="existing camera folder (config, extrinsics, camera code)")
    ap.add_argument("--out", default=os.path.expanduser("~/aruco_finder/cam_wide"))
    ap.add_argument("--move-px", type=float, default=60.0, help="board must move this much between pictures")
    a = ap.parse_args()

    import numpy as np
    import cv2
    sys.path.insert(0, a.src)
    from camera_utils import RPiCamMJPEGStream

    os.makedirs(os.path.join(a.out, "calib_pictures"), exist_ok=True)
    pattern = (a.cols, a.rows)
    objp = np.zeros((a.cols * a.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square_mm
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    print("  %s   camera %dx%d @ %.0f Hz   board %dx%d inner corners, %.0f mm"
          % (VERSION, a.width, a.height, a.fps, a.cols, a.rows, a.square_mm))
    stream = RPiCamMJPEGStream(width=a.width, height=a.height, hz=a.fps, device="0")
    stream.start()
    time.sleep(2.0)
    objpts, imgpts, kept = [], [], []
    last = None
    zones = set()
    t0 = time.monotonic()
    try:
        while len(kept) < a.n:
            frame = stream.get_latest_frame(timeout=2.0)
            if frame is None:
                continue
            h, w = frame.shape[:2]
            if (w, h) != (a.width, a.height):
                print("  WARNING: frames are %dx%d, asked for %dx%d" % (w, h, a.width, a.height))
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            ok, corners = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH +
                                                    cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK)
            if not ok:
                if time.monotonic() - t0 > 5.0:
                    print("    (no board in view)   kept %d/%d" % (len(kept), a.n))
                    t0 = time.monotonic()
                continue
            c = corners.reshape(-1, 2)
            ctr = c.mean(axis=0)
            if last is not None and np.linalg.norm(ctr - last) < a.move_px:
                continue
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
            objpts.append(objp)
            imgpts.append(corners)
            last = ctr
            zx, zy = int(3 * ctr[0] / w), int(3 * ctr[1] / h)
            zones.add((zx, zy))
            fn = os.path.join(a.out, "calib_pictures", "calib_%02d.jpg" % len(kept))
            cv2.imwrite(fn, frame)
            kept.append(fn)
            print("    kept %2d/%d   board centre (%4.0f, %4.0f) px   picture areas covered %d/9%s"
                  % (len(kept), a.n, ctr[0], ctr[1], len(zones),
                     "" if len(zones) >= 9 else "   (missing: %s)" % " ".join(
                         "%s%s" % ("TMB"[y_], "LCR"[x_]) for y_ in range(3) for x_ in range(3)
                         if (x_, y_) not in zones)))
    except KeyboardInterrupt:
        print("\n  stopped with %d pictures" % len(kept))
    finally:
        try:
            stream.stop()
        except Exception:
            pass
    if len(kept) < 15:
        print("  too few pictures (%d) — run again" % len(kept))
        return 1
    rms, K, D, rv, tv = cv2.calibrateCamera(objpts, imgpts, (a.width, a.height), None, None)
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    hfov = 2 * math.degrees(math.atan(a.width / 2.0 / fx))
    vfov = 2 * math.degrees(math.atan(a.height / 2.0 / fy))
    print("\n  CALIBRATION  rms %.2f px   fx %.1f  fy %.1f  cx %.1f  cy %.1f   view %.0f x %.0f deg"
          % (rms, fx, fy, cx, cy, hfov, vfov))
    print("  dist %s" % " ".join("%.4f" % v for v in D.ravel()))
    if rms > 1.0:
        print("  rms over 1 px: check the pictures (blur, board not flat) and run again")
    intr = dict(camera_matrix=K.tolist(), dist_coeffs=D.ravel().tolist(), image_size=[a.width, a.height],
                rms_px=float(rms), pattern_rows=a.rows, pattern_cols=a.cols, square_mm=a.square_mm,
                num_images=len(kept), timestamp=time.strftime("%Y-%m-%dT%H:%M:%S"), version=VERSION,
                _note="camera_matrix is [[fx,0,cx],[0,fy,cy],[0,0,1]]. dist_coeffs is [k1,k2,p1,p2,k3].")
    with open(os.path.join(a.out, "camera_intrinsics.json"), "w") as fh:
        json.dump(intr, fh, indent=2)
    with open(os.path.join(a.src, "aruco_config.json")) as fh:
        cfg = json.load(fh)
    cfg["camera_width"], cfg["camera_height"] = a.width, a.height
    with open(os.path.join(a.out, "aruco_config.json"), "w") as fh:
        json.dump(cfg, fh, indent=2)
    for name in ("camera_extrinsics.json", "camera_utils.py", "aruco_robot_pose.py"):
        src = os.path.join(a.src, name)
        if os.path.exists(src) and not os.path.exists(os.path.join(a.out, name)):
            shutil.copy2(src, os.path.join(a.out, name))
    print("  saved to %s  (use --cam-dir %s)" % (a.out, a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
