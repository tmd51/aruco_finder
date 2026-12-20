"""camera.py - the wide camera: its calibration files, pictures and tags. No ROS.

Uses the files in aruco_finder/cam_wide, so a new calibration is picked up here too.
"""
import json
import math
import os
import subprocess
import threading
import time

import cv2
import numpy as np

from .survey_map import build_rotation

CAM_DIR = '~/aruco_finder/cam_wide'


def load(cam_dir=CAM_DIR):
    """The three json files as one dict, the way survey_map.CamView wants it."""
    def read(n):
        with open(os.path.join(os.path.expanduser(cam_dir), n)) as fh:
            return json.load(fh)
    cfg, i, e = read('aruco_config.json'), read('camera_intrinsics.json'), read('camera_extrinsics.json')
    k = i['camera_matrix']
    if e['camera_z_r_m'] < 0.05 or abs(e['pitch_deg']) < 1.0:
        raise RuntimeError('camera_extrinsics.json is not filled in')
    return dict(fx=k[0][0], fy=k[1][1], cx=k[0][2], cy=k[1][2], w=i['image_size'][0], h=i['image_size'][1],
                dist=tuple((list(np.ravel(i['dist_coeffs'])) + [0.0] * 5)[:5]),
                x=e['camera_x_r_m'], y=e['camera_y_r_m'], z=e['camera_z_r_m'],
                pitch=e['pitch_deg'], yaw=e.get('yaw_deg', 0.0), roll=e.get('roll_deg', 0.0),
                dictionary=cfg['dictionary'])


class TagFinder:
    def __init__(self, cam):
        self.K = np.array([[cam['fx'], 0, cam['cx']], [0, cam['fy'], cam['cy']], [0, 0, 1]], float)
        self.D = np.array(cam['dist'], float)
        self.R = build_rotation(cam['pitch'], cam['yaw'], cam['roll'])
        self.t = np.array([cam['x'], cam['y'], cam['z']]) * 1000.0
        a = cv2.aruco
        self.dict = a.getPredefinedDictionary(getattr(a, cam['dictionary']))
        if hasattr(a, 'ArucoDetector'):                         # OpenCV 4.7 and later
            self.find = a.ArucoDetector(self.dict, a.DetectorParameters()).detectMarkers
        else:                                                   # Ubuntu 24.04 has 4.6
            p = a.DetectorParameters_create()
            self.find = lambda g: a.detectMarkers(g, self.dict, parameters=p)

    def floor(self, u, v):
        """Picture point -> floor point, robot frame: mm ahead, mm left. None above the horizon."""
        q = cv2.undistortPoints(np.array([[[u, v]]], float), self.K, self.D).ravel()
        d = self.R @ np.array([q[0], q[1], 1.0])
        if d[2] > -1e-3:
            return None
        s = -self.t[2] / d[2]
        return float(self.t[0] + s * d[0]), float(self.t[1] + s * d[1])

    def tags(self, gray):
        """[(id, mm ahead, mm left)] for the tags in a picture."""
        corners, ids, _ = self.find(gray)
        out = []
        for c, i in zip(corners, [] if ids is None else np.ravel(ids)):
            (x1, y1), (x2, y2), (x3, y3), (x4, y4) = c.reshape(4, 2)
            # where the diagonals cross is the true centre, also seen at an angle
            den = (x1 - x3) * (y2 - y4) - (y1 - y3) * (x2 - x4)
            if abs(den) < 1e-6:
                continue
            p, q = x1 * y3 - y1 * x3, x2 * y4 - y2 * x4
            f = self.floor((p * (x2 - x4) - (x1 - x3) * q) / den, (p * (y2 - y4) - (y1 - y3) * q) / den)
            if f is not None and math.hypot(*f) < 900.0:
                out.append((int(i), f[0], f[1]))
        return out


class Pictures:
    """rpicam-vid in the background. Only the newest picture is kept, undecoded,
    with the time it arrived."""

    def __init__(self, w, h, fps, clock=time.time):
        lib = '/usr/local/lib/aarch64-linux-gnu'
        env = dict(os.environ, LIBCAMERA_IPA_MODULE_PATH=lib + '/libcamera/ipa',
                   LD_LIBRARY_PATH=(lib + ':' + os.environ.get('LD_LIBRARY_PATH', '')).rstrip(':'))
        self.clock, self.new, self.last, self.ended = clock, threading.Condition(), None, False
        self.count = 0
        self.proc = subprocess.Popen(
            ['/usr/local/bin/rpicam-vid', '--codec', 'mjpeg', '--framerate', str(int(fps)), '--width', str(w),
             '--height', str(h), '--nopreview', '-t', '0', '--camera', '0', '--flush', '-o', '-'],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = bytearray()
        while True:
            part = self.proc.stdout.read(65536)
            if not part:
                break
            buf += part
            while True:
                a = buf.find(b'\xff\xd8')
                b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1
                if b < 0:
                    if a < 0 or len(buf) > 8000000:
                        buf.clear()
                    break
                with self.new:
                    self.last, self.count = (self.clock(), bytes(buf[a:b + 2])), self.count + 1
                    self.new.notify()
                del buf[:b + 2]
        with self.new:
            self.ended = True
            self.new.notify()

    def get(self, timeout=1.0):
        """(time, grey picture) not handed out before, or None."""
        with self.new:
            if self.last is None and not self.ended:
                self.new.wait(timeout)
            last, self.last = self.last, None
        if last is None:
            return None
        img = cv2.imdecode(np.frombuffer(last[1], np.uint8), cv2.IMREAD_GRAYSCALE)
        return None if img is None else (last[0], img)

    def close(self):
        self.proc.terminate()
        try:
            self.proc.wait(2.0)
        except subprocess.TimeoutExpired:
            self.proc.kill()
