#!/usr/bin/env python3
"""cam_cover.py — which floor the CAMERA has seen (where a tag could still hide).

The LiDAR map says where the walls are; tags lie flat on the floor and only the
camera can find them. The camera looks forward and down, so its floor patch is
a trapezoid roughly 180-470 mm ahead of the wheel centre (17 Oct calibration:
x 0.131, z 0.105 m, pitch 40.5, yaw 3.4 deg; 1296x972, fx 1121). It can see over
a 2 in wall when the wall is close (17 Oct: a tag 2.5-8.5 in beyond a wall the
nose was 13 mm from).

CamCover keeps a 20 mm grid of floor cells the camera has seen with a whole tag
in view, and can say how many new cells a view from a pose would add.
"""
import math

VERSION = "cam-cover-v1.2"   # v1.2: the tag's near edge must clear a wall by 20 mm; v1.1   # v1.1: skip_mm square at the start corner is not searched
IN = 25.4

DEFAULT_CAM = dict(fx=1121.04, fy=1124.67, cx=623.12, cy=490.37, w=1296, h=972,
                   x=0.131, y=0.001, z=0.105, pitch=40.5, yaw=3.4, roll=0.0)


def rotation_rc(pitch_deg, yaw_deg, roll_deg):
    """Same as aruco_robot_pose.build_rotation_rc: camera -> robot frame."""
    p, yw, r = math.radians(pitch_deg), math.radians(yaw_deg), math.radians(roll_deg)
    base = [[0.0, -math.sin(p), math.cos(p)],
            [-1.0, 0.0, 0.0],
            [0.0, -math.cos(p), -math.sin(p)]]
    ry = [[math.cos(yw), -math.sin(yw), 0.0], [math.sin(yw), math.cos(yw), 0.0], [0.0, 0.0, 1.0]]
    rr = [[1.0, 0.0, 0.0], [0.0, math.cos(r), -math.sin(r)], [0.0, math.sin(r), math.cos(r)]]

    def mul(a, b):
        return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return mul(ry, mul(rr, base))


class CamCover:
    WALL_H = 2.0 * IN      # wall height, mm
    WALL_CLEAR = 20.0      # mm the sight line must pass above the wall top (was 5: 23 Oct wide1)
    TAG_HALF = 25.0        # mm: half a 2 in tag — its near edge must be in sight too
    MARGIN_PX = 45         # a 2 in tag must fit in the picture: keep its centre this far in
    MAX_RANGE = 560.0      # mm ahead of the wheel centre: farther tags decode poorly

    def __init__(self, emap, cam=None, cell=20.0):
        self.m = emap
        c = dict(DEFAULT_CAM)
        c.update(cam or {})
        self.c = c
        self.cell = cell
        self.nx, self.ny = emap.nx, emap.ny
        self.seen = [[False] * self.nx for _ in range(self.ny)]
        self.views = 0
        self.footprint = self._footprint()

    # ------------------------------------------------------------ geometry
    def _footprint(self):
        """Robot-frame floor points (fwd, left, mm) whose image lies inside the
        picture with MARGIN_PX to spare, on a 20 mm grid."""
        c = self.c
        R = rotation_rc(c["pitch"], c["yaw"], c["roll"])
        t = (c["x"] * 1000.0, c["y"] * 1000.0, c["z"] * 1000.0)
        pts = []
        st = self.cell
        fx_ = st / 2.0
        while fx_ <= self.MAX_RANGE:
            ly = -500.0
            while ly <= 500.0:
                d = (fx_ - t[0], ly - t[1], 0.0 - t[2])
                # robot -> camera: R^T d
                X = R[0][0] * d[0] + R[1][0] * d[1] + R[2][0] * d[2]
                Y = R[0][1] * d[0] + R[1][1] * d[1] + R[2][1] * d[2]
                Z = R[0][2] * d[0] + R[1][2] * d[1] + R[2][2] * d[2]
                if Z > 1.0:
                    u = c["fx"] * X / Z + c["cx"]
                    v = c["fy"] * Y / Z + c["cy"]
                    mgn = self.MARGIN_PX
                    if mgn <= u <= c["w"] - mgn and mgn <= v <= c["h"] - mgn:
                        pts.append((fx_, ly))
                ly += st
            fx_ += st
        return pts

    def _cells(self, x, y, psi):
        """World cells the camera sees from pose (x, y, psi deg CCW from North),
        skipping floor hidden behind a wall."""
        m = self.m
        s, co = math.sin(math.radians(psi)), math.cos(math.radians(psi))
        fwd, left = (-s, co), (-co, -s)
        cam_f = self.c["x"] * 1000.0
        camx, camy = x + fwd[0] * cam_f, y + fwd[1] * cam_f
        zc = self.c["z"] * 1000.0
        rects = m.wall_rects()
        # only walls that can lie between the camera and some floor point of this
        # view (the footprint's box plus the camera): 22 Oct, the wide camera mode
        # made this the explorer's main cost
        if not hasattr(self, "_fp_box"):
            fs = [p[0] for p in self.footprint]
            ls = [p[1] for p in self.footprint]
            self._fp_box = (min(fs), max(fs), min(ls), max(ls))
        f0, f1, l0, l1 = self._fp_box
        xs_, ys_ = [camx], [camy]
        for f_ in (f0, f1):
            for l_ in (l0, l1):
                xs_.append(x + fwd[0] * f_ + left[0] * l_)
                ys_.append(y + fwd[1] * f_ + left[1] * l_)
        bx0, bx1, by0, by1 = min(xs_), max(xs_), min(ys_), max(ys_)
        rects = [r for r in rects if not (r[2] < bx0 or r[0] > bx1 or r[3] < by0 or r[1] > by1)]
        out = []
        for f_, l_ in self.footprint:
            wx = x + fwd[0] * f_ + left[0] * l_
            wy = y + fwd[1] * f_ + left[1] * l_
            if not (0.0 < wx < m.W and 0.0 < wy < m.L):
                continue
            i, j = int(wx // self.cell), int(wy // self.cell)
            if not (0 <= i < self.nx and 0 <= j < self.ny):
                continue
            # the whole tag must clear the wall: test its near edge, not its centre
            # (23 Oct wide1: ID4 sat 6.7 in beyond the y35 wall; from 8.5 in short of
            # the wall the centre cleared it by 5 mm on paper, the camera never saw
            # the tag; from 6.75 in short, 21 Oct, it did)
            dxc, dyc = wx - camx, wy - camy
            dd = math.hypot(dxc, dyc)
            ex_, ey_ = (wx - dxc / dd * self.TAG_HALF, wy - dyc / dd * self.TAG_HALF) if dd > self.TAG_HALF else (wx, wy)
            if rects and self._hidden(camx, camy, zc, ex_, ey_, rects):
                continue
            out.append((i, j))
        return out

    def _hidden(self, cx, cy, zc, px, py, rects):
        """Line from the camera down to the floor point passes through a wall
        below its top?"""
        S = math.hypot(px - cx, py - cy)
        if S < 1.0:
            return False
        for r in rects:
            # quick reject: wall not between camera and point
            if max(cx, px) < r[0] or min(cx, px) > r[2] or max(cy, py) < r[1] or min(cy, py) > r[3]:
                continue
            # entry distance along the line into the rect (slab method)
            t0, t1 = 0.0, 1.0
            ok = True
            for o, dlt, lo, hi in ((cx, px - cx, r[0], r[2]), (cy, py - cy, r[1], r[3])):
                if abs(dlt) < 1e-9:
                    if o < lo or o > hi:
                        ok = False
                        break
                else:
                    a, b = (lo - o) / dlt, (hi - o) / dlt
                    if a > b:
                        a, b = b, a
                    t0, t1 = max(t0, a), min(t1, b)
            if not ok or t0 > t1:
                continue
            # line height where it meets the wall (it falls from zc to 0)
            if zc * (1.0 - t1) < self.WALL_H + self.WALL_CLEAR:
                return True
        return False

    # ------------------------------------------------------------- record
    def add_view(self, x, y, psi=0.0):
        for i, j in self._cells(x, y, psi):
            self.seen[j][i] = True
        self.views += 1

    def add_path(self, p0, p1, psi=0.0, step=40.0):
        n = max(1, int(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / step))
        for k in range(n + 1):
            u = k / float(n)
            self.add_view(p0[0] + (p1[0] - p0[0]) * u, p0[1] + (p1[1] - p0[1]) * u, psi)

    def gain(self, x, y, psi, floor, counted=None):
        """New floor cells a view would show. floor[j][i]: cell can hold a tag."""
        g = 0
        for i, j in self._cells(x, y, psi):
            if self.seen[j][i] or not floor[j][i]:
                continue
            if counted is not None:
                if (i, j) in counted:
                    continue
                counted.add((i, j))
            g += 1
        return g

    def floor_grid(self):
        """Cells a tag could be on: not a wall, and
        either seen floor or not yet known (unknown floor may hold a tag too)."""
        m = self.m
        fl = [[True] * self.nx for _ in range(self.ny)]
        for r in m.wall_rects():
            i0, j0 = m.ij(r[0], r[1])
            i1, j1 = m.ij(r[2], r[3])
            for j in range(max(0, j0), min(self.ny - 1, j1) + 1):
                for i in range(max(0, i0), min(self.nx - 1, i1) + 1):
                    fl[j][i] = False
        # a tag's centre is at least 1 in from a wall face (3 in circle): skip the
        # perimeter rim
        # the start corner holds no tag (Tom, 22 Oct): not floor to search
        sk = getattr(self, "skip_mm", 0.0)
        if sk > 0:
            k = int(sk // self.cell)
            for j in range(min(self.ny, k)):
                for i in range(min(self.nx, k)):
                    fl[j][i] = False
        rim = int(math.ceil(25.0 / self.cell))
        for j in range(self.ny):
            for i in range(self.nx):
                if i < rim or j < rim or i >= self.nx - rim or j >= self.ny - rim:
                    fl[j][i] = False
        return fl

    def unseen(self, floor=None):
        fl = floor or self.floor_grid()
        return sum(1 for j in range(self.ny) for i in range(self.nx) if fl[j][i] and not self.seen[j][i])

    def fraction(self, floor=None):
        fl = floor or self.floor_grid()
        tot = sum(1 for row in fl for v in row if v)
        got = sum(1 for j in range(self.ny) for i in range(self.nx) if fl[j][i] and self.seen[j][i])
        return got / float(tot or 1)
