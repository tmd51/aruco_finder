#!/usr/bin/env python3
"""table_sim.py — a simple LD19 simulator for planning tests off the robot.

Walls come from a wall file (centre lines, inches); the simulator ray-casts
them like the real LiDAR: 60..300 deg (forward = 180, left = 90), about 1.5 deg
apart, the rear 120 deg blind (the robot's own body), +-5 mm noise.
Returns raw scans in the same [[angle, dist], ...] form grid_snap_test reads.
"""
import json
import math
import random

IN = 25.4
VERSION = "table-sim-v1"


class Table:
    def __init__(self, walls_path, wall_t_in=None):
        w = json.load(open(walls_path))
        self.W, self.L = w["table_in"][0] * IN, w["table_in"][1] * IN
        t = (wall_t_in if wall_t_in is not None else w.get("wall_thickness_in", 0.5)) * IN
        self.rects = []
        for x1, y1, x2, y2 in w["walls_in"]:
            xa, xb = sorted((x1 * IN, x2 * IN))
            ya, yb = sorted((y1 * IN, y2 * IN))
            self.rects.append((xa - t / 2, ya - t / 2, xb + t / 2, yb + t / 2))
        self.walls_in = w["walls_in"]

    def ray(self, ox, oy, dx, dy, max_d=12000.0):
        best = max_d
        # perimeter (inside faces)
        for t in ((-ox / dx) if dx < 0 else None, ((self.W - ox) / dx) if dx > 0 else None,
                  (-oy / dy) if dy < 0 else None, ((self.L - oy) / dy) if dy > 0 else None):
            if t is not None and 0 < t < best:
                best = t
        for xa, ya, xb, yb in self.rects:
            # slab test
            tmin, tmax = -1e18, 1e18
            ok = True
            for o, d, lo, hi in ((ox, dx, xa, xb), (oy, dy, ya, yb)):
                if abs(d) < 1e-12:
                    if o < lo or o > hi:
                        ok = False
                        break
                else:
                    t1, t2 = (lo - o) / d, (hi - o) / d
                    if t1 > t2:
                        t1, t2 = t2, t1
                    tmin, tmax = max(tmin, t1), min(tmax, t2)
            if ok and tmax >= tmin and 0 < tmin < best:
                best = tmin
        return best

    def scan(self, pose, cfg, n_scans=5, noise=5.0, step=1.5, seed=None):
        rnd = random.Random(seed)
        x, y, psi = pose
        s, c = math.sin(math.radians(psi)), math.cos(math.radians(psi))
        fwd, left = (-s, c), (-c, -s)
        lx, ly = x + fwd[0] * cfg["lidar_fwd"], y + fwd[1] * cfg["lidar_fwd"]
        out = []
        for k in range(n_scans):
            sc = []
            a = 60.0 + rnd.uniform(0, step)
            while a < 300.0:
                th = math.radians(180.0 - a)          # lidar_left = 90 convention
                dx = fwd[0] * math.cos(th) + left[0] * math.sin(th)
                dy = fwd[1] * math.cos(th) + left[1] * math.sin(th)
                d = self.ray(lx, ly, dx, dy)
                d = d + rnd.gauss(0, noise) - cfg["bias"]       # raw reads short by the bias
                sc.append([a, d if d < 12000 else 0.0])
                a += step
            out.append(sc)
        return out

    def tof(self, pose, cfg):
        """Left / right / rear ToF (corrected mm, None beyond 250)."""
        x, y, psi = pose
        res = {}
        for key, (dx, dy, off) in {"left": (-1, 0, cfg["half_w"]), "right": (1, 0, cfg["half_w"]),
                                   "rear": (0, -1, cfg["rear"])}.items():
            ox, oy = x + dx * off, y + dy * off
            d = self.ray(ox, oy, dx, dy)
            res[key] = d if d <= 250 else None
        return res

    def collides(self, box):
        xa, ya, xb, yb = box
        if xa < 0 or ya < 0 or xb > self.W or yb > self.L:
            return True
        return any(xa < r[2] and xb > r[0] and ya < r[3] and yb > r[1] for r in self.rects)
