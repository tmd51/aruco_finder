"""tracker.py - your grid_snap localiser, run while driving. No ROS in here.

Frame: the table. x = East, y = North, metres, origin at the inside of the SW
corner; yaw counter-clockwise from East, so a robot facing North has yaw +90 deg.

Odometry carries the position. Every few LiDAR turns the walls seen in the last
WINDOW turns are matched to the perimeter and the 7 in grid (grid_snap.py, an
unchanged copy of grid_snap_test.py v5) and the odometry is nudged toward that.
Each beam is placed using where the robot was when that beam was fired, so a
moving robot doesn't smear the walls.
"""
import argparse
import math
from collections import deque

import numpy as np

from . import grid_snap as gs

WINDOW = 4                  # LiDAR turns used per fix
SWEEP_START = math.pi / 2   # the LD19's zero mark: a turn starts at the robot's left
LIDAR_X = 0.08255
TOF_TILT = math.radians(15.0)     # use a ToF reading when within this of square to a wall
TOF = {'left': (0.0, 0.0572, math.pi / 2), 'right': (0.0, -0.0572, -math.pi / 2),
       'rear': (-0.09525, 0.0, math.pi)}


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


SIZES = {'test': (46.75, 93.12)}    # inside, measured by Tom 20 Dec 2026


def table_cfg(table='test', width_in=0.0, length_in=0.0):
    w, h = SIZES.get(table, (0.0, 0.0))
    width_in, length_in = width_in or w, length_in or h
    ns = argparse.Namespace(table=table, table_w_in=width_in or None, table_l_in=length_in or None,
                            grid_in=7.0, wall_in=0.5, lidar_fwd_in=3.25, lidar_left=90.0,
                            min_mm=60.0, max_mm=1000.0)
    return gs.make_cfg(ns, 0.0, 95.25, 57.2)


def residual_heading(pts, span=5.0):
    """Same score as grid_snap.find_heading (walls line up with the axes), in numpy."""
    x, y = pts[:, 0], pts[:, 1]

    def score(p):
        s, c = math.sin(math.radians(p)), math.cos(math.radians(p))
        out = 0
        for v in (-s * x - c * y, c * x - s * y):
            k = np.floor(v / 4.0).astype(np.int64)
            h = np.bincount(k - k.min())
            out += int((h * h).sum())
        return out
    n = int(span / 0.2)
    p0 = max((score(k * 0.2), -abs(k), k * 0.2) for k in range(-n, n + 1))[2]
    return max((score(p0 + k * 0.04), -abs(k), p0 + k * 0.04) for k in range(-5, 6))[2]


class Tracker:
    def __init__(self, cfg, gate_mm=50.0):
        self.cfg, self.gate = cfg, gate_mm
        self.off = (0.0, 0.0, 0.0)          # table <- odom
        self.odom = deque(maxlen=400)       # (t, x, y, yaw)
        self.turns = deque(maxlen=WINDOW)
        self.since = 0
        self.tof = {}                       # name -> (t, metres)
        self.t_fix = {'x': None, 'y': None}
        self.last = None

    def set_pose(self, pose):
        """Say where the robot is now, in the table frame."""
        o = self.odom[-1][1:] if self.odom else (0.0, 0.0, 0.0)
        self.off = compose(pose, inverse(o))
        self.turns.clear()

    def pose(self):
        p = compose(self.off, self.odom[-1][1:])
        return p[0], p[1], wrap(p[2])

    def add_odom(self, t, x, y, yaw):
        self.odom.append((t, x, y, yaw))

    def add_tof(self, name, t, m):
        self.tof[name] = (t, m)

    def odom_covers(self, t):
        return bool(self.odom) and self.odom[-1][0] >= t

    def add_turn(self, t_end, ranges, angle_min, step, turn_s=0.1):
        """One LiDAR turn that finished at t_end. Returns a fix dict now and then."""
        r = np.asarray(ranges, dtype=float)
        k = np.nonzero(np.isfinite(r) & (r < self.cfg['max_mm'] / 1000.0))[0]
        if len(k) < 20 or len(self.odom) < 2:
            return None
        th, r = angle_min + k * step, r[k]
        frac = np.mod(th - SWEEP_START, 2.0 * math.pi) / (2.0 * math.pi)
        t = t_end - turn_s * (1.0 - frac)
        T = np.array([o[0] for o in self.odom])
        if T[0] > t.min():
            return None
        O = np.array([o[1:] for o in self.odom])
        ox, oy, oa = (np.interp(t, T, O[:, i]) for i in range(3))
        bx, by = LIDAR_X + r * np.cos(th), r * np.sin(th)
        c, s = np.cos(oa), np.sin(oa)
        self.turns.append(np.column_stack((ox + c * bx - s * by, oy + s * bx + c * by, r * 1000.0)))
        self.since += 1
        if len(self.turns) < WINDOW or self.since < 2:
            return None
        self.since = 0
        return self._fix()

    def _speed(self):
        a, b = self.odom[max(0, len(self.odom) - 6)], self.odom[-1]
        dt = max(1e-3, b[0] - a[0])
        return math.hypot(b[1] - a[1], b[2] - a[2]) / dt, abs(b[3] - a[3]) / dt

    def _fix(self):
        now, o = self.odom[-1][0], self.odom[-1][1:]
        est = compose(self.off, o)
        v, w = self._speed()
        if w > 0.5:
            return None                     # turning fast: the gyro is better than this
        # points relative to the robot, turned so "forward" is North by our estimate
        a = self.off[2] - math.pi / 2.0
        c, s = math.cos(a), math.sin(a)
        rel = []
        for pts in self.turns:
            dx, dy = pts[:, 0] - o[0], pts[:, 1] - o[1]
            rel.append(np.column_stack(((c * dx - s * dy) * 1000.0, (s * dx + c * dy) * 1000.0, pts[:, 2])))
        psi = residual_heading(np.vstack(rel)[:, :2])
        srel = [gs.to_world_rel(p[:, :2].tolist(), psi) for p in rel]
        srng = [p[:, 2].tolist() for p in rel]
        fe, fn = gs.find_faces(srel, srng, 0), gs.find_faces(srel, srng, 1)
        te, tn = self._tof_faces(now, est[2] + math.radians(psi))
        cfg, prior = self.cfg, (est[0] * 1000.0, est[1] * 1000.0)
        sx = gs.snap_axis(fe + te, prior[0], cfg['W'], cfg['lines_x'], cfg['wall'], self.gate)
        sy = gs.snap_axis(fn + tn, prior[1], cfg['L'], cfg['lines_y'], cfg['wall'], self.gate)
        still = v < 0.01 and w < 0.03
        err = [0.0, 0.0]
        for i, (key, f) in enumerate((('x', sx), ('y', sy))):
            if f is None:
                continue
            g = (0.4 if still else 0.25) if f['perimeter'] else (0.2 if still else 0.12)
            err[i] = g * (f['pos'] - prior[i]) / 1000.0
            self.t_fix[key] = now
        dyaw = 0.0
        if (fe or fn) and abs(psi) < 4.5:
            dyaw = math.radians(psi) * (0.3 if still else 0.15)
        new = (est[0] + err[0], est[1] + err[1], est[2] + dyaw)
        self.off = compose(new, inverse(o))
        self.last = dict(t=now, psi=psi, x=None if sx is None else sx['pos'] / 1000.0,
                         y=None if sy is None else sy['pos'] / 1000.0)
        return self.last

    def _tof_faces(self, now, yaw):
        """ToF hits as wall faces, when the robot is roughly square to the walls."""
        te, tn = [], []
        for k, (t, m) in self.tof.items():
            if now - t > 0.3 or not math.isfinite(m) or not 0.015 <= m <= 0.25:
                continue
            x, y, a = TOF[k]
            d = yaw + a
            q = round(d / (math.pi / 2.0))
            if abs(wrap(d - q * math.pi / 2.0)) > TOF_TILT:
                continue
            hx, hy = x + m * math.cos(a), y + m * math.sin(a)
            e = (math.cos(yaw) * hx - math.sin(yaw) * hy) * 1000.0
            n = (math.sin(yaw) * hx + math.cos(yaw) * hy) * 1000.0
            (te if q % 2 == 0 else tn).append((e if q % 2 == 0 else n, WINDOW, 0.0))
        return te, tn
