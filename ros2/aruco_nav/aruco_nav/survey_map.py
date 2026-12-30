"""survey_map.py - the wall map and the floor the camera has searched. No ROS.

Table frame, millimetres: x East, y North from the inside of the SW corner, yaw
counter-clockwise from East (radians). 20 mm cells, arrays are [row = y, col = x].
Built while driving: one LiDAR turn or one picture at a time.
"""
import math

import numpy as np
from scipy import ndimage

CELL = 20.0
LIDAR_X = 82.55
NEAR = 500.0            # a return counts as a wall only this close: farther ones can be
                        # the floor (22 Oct: ~585 mm; 30 Dec race at HOME: 11,000 returns
                        # at 525-600 mm on open floor, which walled HOME in) or land off
FREE_RANGE = 1000.0
WALL_H = 50.8


class SurveyMap:
    HIT_MIN, HIT_FRAC = 4, 0.35

    def __init__(self, width, length):
        self.W, self.L = width, length
        self.nx, self.ny = int(math.ceil(width / CELL)), int(math.ceil(length / CELL))
        z = lambda t: np.zeros((self.ny, self.nx), t)       # noqa: E731
        self.free, self.hit, self.stood = z(np.int32), z(np.int32), z(bool)
        self.block = z(bool)                # something stopped the robot here
        self.noturn = z(bool)               # a turn here was refused by the live readings
        self.cx = (np.arange(self.nx) + 0.5) * CELL
        self.cy = (np.arange(self.ny) + 0.5) * CELL
        self.X, self.Y = np.meshgrid(self.cx, self.cy)
        self.tags = []                      # tag centres: their white paper is not a wall
        self.turns = 0

    def _ij(self, x, y):
        i, j = np.floor(np.asarray(x) / CELL).astype(int), np.floor(np.asarray(y) / CELL).astype(int)
        return i, j, (i >= 0) & (j >= 0) & (i < self.nx) & (j < self.ny)

    def add_turn(self, lx, ly, ang, r):
        """One LiDAR turn. lx, ly: where the LiDAR was for each beam; ang: beam
        direction in the table frame; r: range, inf for nothing."""
        ok = np.isfinite(r) & (r > 50.0)
        lx, ly, ang, r = lx[ok], ly[ok], ang[ok], r[ok]
        c, s = np.cos(ang), np.sin(ang)
        # free floor: every 10 mm along the beam, stopping short of the return
        stop = np.minimum(r - 18.0, FREE_RANGE)
        d = np.arange(5.0, FREE_RANGE, 10.0)
        D = np.broadcast_to(d, (len(r), len(d)))
        use = D < stop[:, None]
        i, j, inn = self._ij(lx[:, None] + c[:, None] * D, ly[:, None] + s[:, None] * D)
        k = (j * self.nx + i)[use & inn]
        # a beam counts once per cell it crosses
        b = np.broadcast_to(np.arange(len(r))[:, None], D.shape)[use & inn]
        key = np.unique(b.astype(np.int64) * (self.nx * self.ny) + k)
        self.free += np.bincount(key % (self.nx * self.ny), minlength=self.nx * self.ny
                                 ).reshape(self.ny, self.nx).astype(np.int32)
        near = r < NEAR
        # push the point 3 mm into the wall so a face on a cell edge lands on one side
        hx, hy = lx[near] + c[near] * (r[near] + 3.0), ly[near] + s[near] * (r[near] + 3.0)
        i, j, inn = self._ij(hx, hy)
        # the perimeter is known; returns there need no cells
        inn &= (hx > 25.0) & (hy > 25.0) & (hx < self.W - 25.0) & (hy < self.L - 25.0)
        np.add.at(self.hit, (j[inn], i[inn]), 1)
        self.turns += 1

    def _under(self, x, y, yaw, front, rear, half):
        dx, dy = self.X - x, self.Y - y
        c, s = math.cos(yaw), math.sin(yaw)
        f, l = c * dx + s * dy, -s * dx + c * dy
        return (f < front) & (f > -rear) & (np.abs(l) < half)

    def stand(self, x, y, yaw):
        """The robot is here, so this is floor (drawn 15 mm inside its outline)."""
        self.stood |= self._under(x, y, yaw, 105.0, 80.0, 60.0)

    def mark_block(self, x, y, yaw, side):
        """The robot could not go on. side: direction of travel relative to its nose."""
        d = {0: (155.0, 0.0), 1: (0.0, 110.0), 2: (-130.0, 0.0), 3: (0.0, -110.0)}[side]
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x + c * d[0] - s * d[1], y + s * d[0] + c * d[1]
        self.block |= (np.abs(self.X - px) < 25.0) & (np.abs(self.Y - py) < 25.0)

    def walls(self):
        h = self.hit
        w = (h >= self.HIT_MIN) & (h >= self.HIT_FRAC * (h + self.free)) & ~self.stood
        for tx, ty in self.tags:
            # LiDAR sees a tag's white paper (21 Oct: a "wall" exactly over tag 2).
            # Near a tag keep only cells in line with more wall outside the patch
            zone = (np.abs(self.X - tx) < 95.0) & (np.abs(self.Y - ty) < 95.0)
            if not (w & zone).any():
                continue
            ring = (np.abs(self.X - tx) < 175.0) & (np.abs(self.Y - ty) < 175.0) & ~zone
            out = w & ring
            rows, cols = out.sum(1) >= 2, out.sum(0) >= 2
            w &= ~zone | rows[:, None] | cols[None, :]
        return w | self.block

    def known(self):
        return (self.free > 0) | self.stood | self.walls()


def build_rotation(pitch, yaw, roll):
    """Same as aruco_robot_pose.build_rotation_rc: camera axes -> robot axes."""
    p, y, r = math.radians(pitch), math.radians(yaw), math.radians(roll)
    base = np.array([[0, -math.sin(p), math.cos(p)], [-1, 0, 0], [0, -math.cos(p), -math.sin(p)]], float)
    ry = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    rr = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    return ry @ rr @ base


# cam_wide calibration, 23 Oct 2026
WIDE = dict(fx=1046.14, fy=1047.47, cx=1138.31, cy=675.51, w=2304, h=1296,
            dist=(-0.245097, 0.0644417, -0.000644564, 0.000402205, -0.00833895),
            x=0.131, y=0.001, z=0.105, pitch=40.5, yaw=3.4, roll=0.0)


class CamView:
    """Which floor one picture shows well enough to read a tag lying there."""
    MAX_RANGE = 560.0       # mm from the wheel centre; 9 in 10 sightings were within 500
    TAG_FIT = 33.0          # mm: the whole tag and a white rim, at any angle, must be in the picture
    OVER = 20.0             # mm the sight line must clear a wall top by (23 Oct)
    TAG_HALF = 25.0
    RES = 10.0

    def __init__(self, m, cam=None):
        self.m, c = m, dict(WIDE, **(cam or {}))
        self.z, self.cam = c['z'] * 1000.0, (c['x'] * 1000.0, c['y'] * 1000.0)
        n = int(self.MAX_RANGE / self.RES)
        f = (np.arange(n) + 0.5) * self.RES
        l = (np.arange(-n, n) + 0.5) * self.RES
        F, Lf = np.meshgrid(f, l, indexing='ij')
        P = np.stack([F - self.cam[0], Lf - self.cam[1], np.full(F.shape, -self.z)], -1) \
            @ build_rotation(c['pitch'], c['yaw'], c['roll'])
        with np.errstate(divide='ignore', invalid='ignore'):
            a, b = P[..., 0] / P[..., 2], P[..., 1] / P[..., 2]
        r2 = a * a + b * b
        k1, k2, p1, p2, k3 = c['dist']
        q = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        u = c['fx'] * (a * q + 2 * p1 * a * b + p2 * (r2 + 2 * a * a)) + c['cx']
        v = c['fy'] * (b * q + p1 * (r2 + 2 * b * b) + 2 * p2 * a * b) + c['cy']
        inside = (P[..., 2] > 1) & (r2 < 2.2) & (u > 8) & (u < c['w'] - 8) & (v > 8) & (v < c['h'] - 8)
        k = int(self.TAG_FIT // self.RES) + 1
        o = np.arange(-k, k + 1) * self.RES
        inside = ndimage.binary_erosion(inside, np.hypot(*np.meshgrid(o, o)) <= self.TAG_FIT, border_value=1)
        self.mask = inside & (np.hypot(F, Lf) < self.MAX_RANGE)
        self.n = n

    def kernel(self, h):
        """The view from a cell centre facing heading h (quarter turns from East),
        as a mask of cells around it."""
        k = int(self.MAX_RANGE // CELL) + 1
        o = np.arange(-k, k + 1) * CELL
        dx, dy = np.meshgrid(o, o)
        return self._lookup(dx, dy, h * math.pi / 2.0)

    def _lookup(self, dx, dy, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        f, l = c * dx + s * dy, -s * dx + c * dy
        i, j = np.floor(f / self.RES).astype(int), np.floor(l / self.RES).astype(int) + self.n
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < 2 * self.n)
        out = np.zeros(dx.shape, bool)
        out[ok] = self.mask[i[ok], j[ok]]
        return out

    def seen(self, x, y, yaw, walls):
        """Flat indices of the cells this pose shows, walls in the way allowed for."""
        m, R = self.m, self.MAX_RANGE
        i0, i1 = max(0, int((x - R) // CELL)), min(m.nx, int((x + R) // CELL) + 1)
        j0, j1 = max(0, int((y - R) // CELL)), min(m.ny, int((y + R) // CELL) + 1)
        X, Y = m.X[j0:j1, i0:i1], m.Y[j0:j1, i0:i1]
        jj, ii = np.nonzero(self._lookup(X - x, Y - y, yaw))
        if not len(jj):
            return np.zeros(0, int)
        px, py = X[jj, ii], Y[jj, ii]
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = x + c * self.cam[0] - s * self.cam[1], y + s * self.cam[0] + c * self.cam[1]
        dx, dy = px - cx, py - cy
        d = np.hypot(dx, dy)
        g = np.maximum(0.0, 1.0 - self.TAG_HALF / np.maximum(d, 1.0))       # the tag's near edge
        # the sight line is low enough to meet a wall only past this share of the way
        t0 = 1.0 - (WALL_H + self.OVER) / self.z
        T = t0 + (1.0 - t0) * (np.arange(14) + 0.5) / 14
        i, j = ((cx + dx[:, None] * g[:, None] * T) // CELL).astype(int), \
            ((cy + dy[:, None] * g[:, None] * T) // CELL).astype(int)
        np.clip(i, 0, m.nx - 1, out=i)
        np.clip(j, 0, m.ny - 1, out=j)
        ok = ~walls[j, i].any(1)
        return (jj[ok] + j0) * m.nx + ii[ok] + i0


class Cover:
    """Floor searched so far. Kept as the list of views, so a wall found later
    takes back the floor that was hidden behind it."""

    def __init__(self, m, view, skip=0.0):
        self.m, self.view, self.skip = m, view, skip
        self.views = []
        self.grid = np.zeros((m.ny, m.nx), bool)

    def add(self, x, y, yaw, walls):
        self.views.append((x, y, yaw))
        self.grid.ravel()[self.view.seen(x, y, yaw, walls)] = True

    def refresh(self, walls):
        keep, last = [], None
        for v in list(self.views):          # thin out views that are nearly the same
            if last is None or math.hypot(v[0] - last[0], v[1] - last[1]) > 25.0 or abs(v[2] - last[2]) > 0.08:
                keep.append(v)
                last = v
        g = np.zeros(self.m.nx * self.m.ny, bool)
        for v in keep:
            g[self.view.seen(*v, walls)] = True
        self.grid = g.reshape(self.m.ny, self.m.nx)

    def todo(self, walls):
        """Floor where a tag could still lie unseen."""
        m = self.m
        # a 2 in tag doesn't fit on the cells against a wall
        near = ndimage.binary_dilation(walls, np.ones((3, 3), bool))
        floor = ~near & (m.X > 20.0) & (m.Y > 20.0) & (m.X < m.W - 20.0) & (m.Y < m.L - 20.0)
        floor &= ~((m.X < self.skip) & (m.Y < self.skip))
        return floor & ~self.grid, floor
