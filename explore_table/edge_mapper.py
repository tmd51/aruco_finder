#!/usr/bin/env python3
"""edge_mapper.py — the robot's own wall map, built from LiDAR (and ToF) looks.

Library used by drive/explore scripts, plus an offline replay:

    python3 edge_mapper.py --replay ~/aruco_data/explore_table/gridsnap_spots_.../gridsnap.json
    python3 edge_mapper.py --replay ~/aruco_data/explore_table/drivesnap_drive7_.../drivesnap.json

What the map holds (world frame, mm, origin = inside SW corner, +x East, +y North):

  * an occupancy grid (20 mm cells): every LiDAR ray marks the cells it passes
    through as FREE and its end cell as HIT; cells never crossed stay UNKNOWN.
    The perimeter is known (table size), so the outer ring is always a wall.
  * wall FACES: straight axis-aligned segments from each look, merged across
    looks — position, extent, how often seen, and which side the robot saw them
    from. These are what we print and compare with the real layout.

Routing (Router in drive_snap_test) asks `blocked(box)`: a swept body box is
blocked if it touches a wall cell (inflated by the margin) or — conservative
mode — any cell nobody has seen yet. Cells the robot itself has stood on are
free whatever the LiDAR saw (its rear arc is blind).
"""
import argparse
import json
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import grid_snap_test as gs          # noqa: E402

VERSION = "edge-mapper-v16"   # v16: relaxed start may sit in the perimeter edge band; weak far-only faces crossed by many beams dropped (floor returns at x30 from HOME); v15: floor within 200 mm of a tag counts as seen (circle shadow); tag zones never cut a wall span (a tag against a wall erased it); v14   # v14: wall ends stretched up to the first clear cell; v13: LiDAR returns ignored over detected tags; v12: wall spans cut where near beams crossed with no return; v11: rear ToF junk ignored on clear floor; v10: constant-range arcs dropped (explore1 phantom); v9 (20 Oct): loose hits ignored only within 65 mm of the perimeter (was 120: hid the stub)
IN = 25.4
UNKNOWN, FREE, WALL = 0, 1, 2


class EdgeMap:
    def __init__(self, W, L, cell=20.0, wall_t=0.5 * IN, free_range=1000.0, near_hit=500.0):
        self.W, self.L, self.cell = W, L, cell
        self.nx, self.ny = int(math.ceil(W / cell)), int(math.ceil(L / cell))
        self.free = [[0] * self.nx for _ in range(self.ny)]
        self.hit = [[0] * self.nx for _ in range(self.ny)]
        self.free_near = [[0] * self.nx for _ in range(self.ny)]  # crossed by a beam within near_hit
        self.fhit = [[0] * self.nx for _ in range(self.ny)]     # far hits: not trusted as
                                                               # walls, but not floor either
        self.stood = [[False] * self.nx for _ in range(self.ny)]
        self.wall_t = wall_t
        self.free_range = free_range
        self.wedge_deg = 8.0
        self.face_range = 750.0
        self.near_hit = near_hit   # raw hits count as wall cells only this close (far
                                   # oblique returns made diagonal ghosts, 19 Oct);
                                   # far walls come from the straight faces instead
        self.faces = []            # dict(axis, pos, a, b, n, side)
        self.blockers = set()      # (i, j) cells that stopped a drive: plan around them
        self.tag_zones = []        # detected tag centres (see set_tag_zones)
        self.looks = []

    # ------------------------------------------------------------- grid basics
    def ij(self, x, y):
        return int(math.floor(x / self.cell)), int(math.floor(y / self.cell))

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def state(self, i, j):
        if not self.inside(i, j):
            return WALL
        h, f = self.hit[j][i], self.free[j][i]
        if h >= self.HIT_MIN and h >= self.HIT_FRAC * (h + f):
            return WALL
        if self.stood[j][i] or f >= 1:
            return FREE
        return UNKNOWN

    def _ray(self, x0, y0, x1, y1, end_hit, count_hit=True):
        """Mark cells from (x0,y0) to (x1,y1) free; the end cell a hit if end_hit."""
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(L / (self.cell * 0.5)))
        last = None
        stop = n - 1 if end_hit else n          # leave the end cell to the hit
        for k in range(stop + 1):
            t = k / n
            i, j = self.ij(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
            if (i, j) != last and self.inside(i, j):
                self.free[j][i] += 1
                if L * t <= self.near_hit:
                    self.free_near[j][i] += 1
                last = (i, j)
        if end_hit:
            i, j = self.ij(x1, y1)
            if self.inside(i, j):
                if count_hit:
                    self.hit[j][i] += 1
                else:
                    self.fhit[j][i] += 1

    HIT_FRAC = 0.4        # ...and at least this share of the rays that reached the cell
    HIT_MIN = 4           # LiDAR returns in a cell before it counts as "something there"
                          # (19 Oct map3: one stray cell with 2 returns closed the route)
    FAR_HIT_PAD = 30.0    # plans keep the body this far from a learned blocker cell
    STOOD_SHRINK = 25.0   # mm: the pose is only good to ~15 mm, so only the inner part
                          # of the outline is certain floor (19 Oct sim: a full-size
                          # footprint covered a wall end's hits and hid it)

    def mark_footprint(self, x, y, front=4.75 * IN, rear=95.25, half=75.0):
        """The robot stood here, so its outline is floor (the LiDAR can't see behind)."""
        s = self.STOOD_SHRINK
        for j in range(self.ij(0, y - rear + s)[1], self.ij(0, y + front - s)[1] + 1):
            for i in range(self.ij(x - half + s, 0)[0], self.ij(x + half - s, 0)[0] + 1):
                if self.inside(i, j):
                    self.stood[j][i] = True

    def mark_path(self, p0, p1, **kw):
        """Axis move from p0 to p1: the swept body was floor."""
        self._paths = getattr(self, "_paths", 0) + 1
        n = max(1, int(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / 20.0))
        for k in range(n + 1):
            t = k / n
            self.mark_footprint(p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t, **kw)

    # ------------------------------------------------------------------ a look
    def add_look(self, scans, pose, cfg, tof=None, sub=2):
        """scans: raw [[angle, dist]...] per scan; pose = (x, y, psi_deg CCW)."""
        x, y, psi = pose
        s, c = math.sin(math.radians(psi)), math.cos(math.radians(psi))
        fwd = (-s, c)                              # (E, N) of robot forward
        left = (-c, -s)
        lx, ly = x + fwd[0] * cfg["lidar_fwd"], y + fwd[1] * cfg["lidar_fwd"]
        self.mark_footprint(x, y)
        def cast_free(a, dd):
            th = math.radians(180.0 - a) if cfg["lidar_left"] == 90.0 else math.radians(a - 180.0)
            ex = lx + (fwd[0] * math.cos(th) + left[0] * math.sin(th)) * dd
            ey = ly + (fwd[1] * math.cos(th) + left[1] * math.sin(th)) * dd
            self._ray(lx, ly, ex, ey, False)

        # an arc found in any scan of this look marks the same beams in every scan
        # (20 Oct explore1: found in 9 of 15 scans; the other 6 alone made a "wall")
        look_arcs = [run for sc in scans for run in self.arc_runs(sc, cfg["bias"])]
        for sc in scans:
            # the LD19 sends 12-point chunks with angle gaps between them (18 Oct):
            # fill each gap up to `wedge_deg` with free rays as long as the
            # shorter neighbour, so the floor between beams isn't left "unseen"
            good = []
            for a, d in sorted(sc):
                if d and d + cfg["bias"] >= cfg["min_mm"]:
                    good.append((a, min(d + cfg["bias"], self.free_range)))
            for (a1, d1), (a2, d2) in zip(good, good[1:]):
                if 1.0 < a2 - a1 <= self.wedge_deg:
                    dd = min(d1, d2) - 20.0
                    a = a1 + 1.0
                    while a < a2 and dd > 0:
                        cast_free(a, dd)
                        a += 1.0
            # returns that run straight out along the beam (range jumping between
            # neighbouring angles far more than the arc between them) are streaks,
            # not surfaces — 19 Oct map7 / 20 Oct map12: a ~150 mm streak out from
            # the west wall at P2 made "obstacle" cells next to the P2 spot. Those
            # rays still count as seen floor up to the shorter range, but not as hits.
            srt = sorted(sc)
            arcs = set(a for a, d in sc if d for lo, hi, rm in look_arcs
                       if lo - 1.0 <= a <= hi + 1.0 and abs(d + cfg["bias"] - rm) < 25.0)
            if arcs:
                self.n_arc = getattr(self, "n_arc", 0) + len(arcs)
            streak = set(k for k, (a, d) in enumerate(srt) if a in arcs)
            for q in range(1, len(srt)):
                (a1, d1), (a2, d2) = srt[q - 1], srt[q]
                if d1 and d2 and 0 < a2 - a1 <= 2.0:
                    arc = max(1.0, min(d1, d2) * math.radians(a2 - a1))
                    if abs(d2 - d1) > self.STREAK_RATIO * arc and abs(d2 - d1) < 300.0:
                        streak.add(q - 1)
                        streak.add(q)
            for k, (a, d) in enumerate(srt):
                if k in streak:
                    if d:
                        cast_free(a, max(0.0, min(d + cfg["bias"], self.free_range) - 60.0))
                    continue
                if k % sub:
                    continue
                th = math.radians(180.0 - a) if cfg["lidar_left"] == 90.0 else math.radians(a - 180.0)
                if not d:
                    continue
                d = d + cfg["bias"]
                if d < cfg["min_mm"]:
                    continue
                rx, ry = cfg["lidar_fwd"] + d * math.cos(th), d * math.sin(th)
                if -cfg["rear"] - 15 < rx < cfg["lidar_fwd"] + 75 and abs(ry) < self.SELF_HALF_W:
                    continue                       # the robot itself (wheels stick out past the body)
                hit = d <= self.free_range
                near = d <= self.near_hit
                dd = min(d, self.free_range)
                ex = lx + (fwd[0] * math.cos(th) + left[0] * math.sin(th)) * dd
                ey = ly + (fwd[1] * math.cos(th) + left[1] * math.sin(th)) * dd
                self._ray(lx, ly, ex, ey, hit, near)
        # faces from straight segments
        def _arc(a, d):
            return d and any(lo - 1.0 <= a <= hi + 1.0 and abs(d + cfg["bias"] - rm) < 25.0
                             for lo, hi, rm in look_arcs)
        pts = gs.scan_to_robot([[(a, (0 if _arc(a, d) else d)) for a, d in sc] for sc in scans], cfg)
        new = []
        for sc in pts:
            rel = gs.to_world_rel([(p[0], p[1]) for p in sc], psi)
            rng = [p[2] for p in sc]
            for seg in gs.scan_segments(rel, rng):
                de, dn = seg[-1][0] - seg[0][0], seg[-1][1] - seg[0][1]
                ang = math.degrees(math.atan2(abs(de), abs(dn)))
                # weight: far and glancing views are less exact (19 Oct: the y21 wall
                # seen from spot 1 at ~670 mm, 28 deg off the wall, landed 25-35 mm
                # north of where nearer looks put it)
                # a "wall" that runs along the line of sight is a streak of returns
                # along one beam, not a wall (19 Oct map7: from P2 and P3 the LiDAR
                # put ~150 mm streaks straight out from the side perimeters, 20 mm
                # below its own height, and they mapped as walls at y 30 in that
                # blocked the way north from P3). Seen from the LiDAR, a real face
                # has to cross the line of sight at more than 20 degrees.
                lxr = -math.sin(math.radians(psi)) * cfg["lidar_fwd"]     # LiDAR offset (E, N)
                lyr = math.cos(math.radians(psi)) * cfg["lidar_fwd"]
                mxr = statistics.median(p[0] for p in seg) - lxr
                myr = statistics.median(p[1] for p in seg) - lyr
                L_ray = math.hypot(mxr, myr)
                L_seg = math.hypot(de, dn)
                if L_ray > 1 and L_seg > 1:
                    cross = abs(mxr * dn - myr * de) / (L_ray * L_seg)      # sin of the angle
                    # ...but a real wall seen at a glancing angle also crosses the
                    # line of sight shallowly. The difference: a streak is a few
                    # neighbouring beams (one direction), a wall spans many beam
                    # directions (20 Oct explore sim: an E-W wall 2.5 in beside
                    # the LiDAR, seen at 7-20 deg over 18 deg of beams, was
                    # dropped and never mapped)
                    if cross < math.sin(math.radians(20.0)):
                        angs = [math.degrees(math.atan2(p[1] - lyr, p[0] - lxr)) for p in seg]
                        span = max(angs) - min(angs)
                        if span > 180.0:
                            span = 360.0 - span
                        if span < self.STREAK_SPAN_DEG:
                            continue
                        # and only close, well-supported views: far shallow returns
                        # past a wall's end made a 4 in phantom (replay of 19 Oct
                        # map3 with the span rule alone)
                        r_seg = statistics.median(math.hypot(p[0] - lxr, p[1] - lyr) for p in seg)
                        if r_seg > self.near_hit or len(seg) < 8:
                            continue
                r_med = statistics.median(math.hypot(p[0], p[1]) for p in seg)
                if r_med > self.face_range:
                    continue        # far views land 50-70 mm off (19 Oct map1); map the
                                    # wall when the robot gets closer — the rays still
                                    # count as seen floor up to free_range
                if ang <= 5.0:          # runs N-S: constant x
                    off = statistics.median(p[0] for p in seg)
                    pos = x + off
                    a, b = sorted((y + seg[0][1], y + seg[-1][1]))
                    w = self._view_weight(r_med, abs(off))
                    new.append(dict(axis="x", pos=pos, a=a, b=b, n=1, w=w, side=(-1 if pos > x else 1),
                                    bins=self._bins(y + p[1] for p in seg)))
                elif ang >= 85.0:       # runs E-W: constant y
                    off = statistics.median(p[1] for p in seg)
                    pos = y + off
                    a, b = sorted((x + seg[0][0], x + seg[-1][0]))
                    w = self._view_weight(r_med, abs(off))
                    new.append(dict(axis="y", pos=pos, a=a, b=b, n=1, w=w, side=(-1 if pos > y else 1),
                                    bins=self._bins(x + p[0] for p in seg)))
        for f in new:
            self._merge_face(f)
        # ToF walls: short faces (sensor footprint ~ +-25 mm)
        if tof:
            for key, axis, sign, off in (("left", "x", -1, cfg["half_w"]), ("right", "x", 1, cfg["half_w"]),
                                         ("rear", "y", -1, cfg["rear"])):
                v = tof.get(key)
                if v is None:
                    continue
                ry = y - (v + off)
                near_wall = any(r[0] - 40 <= x <= r[2] + 40 and r[1] - 40 <= ry <= r[3] + 40
                                for r in self.wall_rects())
                if (key == "rear" and not near_wall and self.floor_clear(x, ry, r=2)
                        and self.floor_clear(x, ry - 40.0, r=2)):    # ToF reads up to ~20 mm long
                    # the rear ToF reads 25-70 mm with nothing behind now and then
                    # (circle_survey notes it too). 21 Oct explore2: 26-59 mm at
                    # X9/X10 made a wall at y 78.5 in on floor the LiDAR had crossed
                    # many times from close by — and refused a peek turn
                    self.tof_junk = getattr(self, "tof_junk", 0) + 1
                    tof = dict(tof, rear=None)
                    continue
                # a close ToF reading is a wall right beside the robot: solid at
                # once (20 Oct map14: left ToF 125 mm saw the x34 wall's top beside
                # the robot, but as one sighting it didn't count and the planner
                # strafed into it)
                nn = 4 if v <= self.TOF_SOLID_MM else 1
                bb = 2 if v <= self.TOF_SOLID_MM else 1
                if axis == "x":
                    pos = x + sign * (v + off)
                    self._merge_face(dict(axis="x", pos=pos, a=y - 25, b=y + 25, n=nn, w=self.TOF_W, side=-sign,
                                         bins=self._bins([y - 20, y, y + 20], bb)))
                else:
                    pos = y + sign * (v + off)
                    self._merge_face(dict(axis="y", pos=pos, a=x - 25, b=x + 25, n=nn, w=self.TOF_W, side=-sign,
                                         bins=self._bins([x - 20, x, x + 20], bb)))
        # how far the rear ToF says it's clear behind (the LiDAR can't see there):
        # reversing that far into "unseen" floor is allowed
        if tof is not None:
            rv = tof.get("rear")
            self.rear_clear = 250.0 if rv is None else float(rv)
        else:
            self.rear_clear = 0.0
        self.looks.append(dict(pose=pose))

    TAG_ZONE = 90.0       # mm half-size of the patch around a detected tag where LiDAR
                          # returns are ignored

    def set_tag_zones(self, centres):
        """Tags lie flat on the floor, so the LiDAR can't hit a wall there — but it
        does see their white paper: 21 Oct tags3, the robot stopped 9 in short of
        tag 2 and mapped a 6 in "wall" exactly over it (two blobs either side of
        the black centre), which shut the corridor north. The camera knows where
        the tags are; returns within TAG_ZONE of one are ignored."""
        self.tag_zones = [(round(x, 0), round(y, 0)) for x, y in centres]

    TAG_PAPER = 140.0     # mm half-size: the white sheet a tag is printed on (21 Oct tags3:
                          # returns spread over 6.2 in around tag 2)
    TAG_SPAN_MAX = 180.0  # a wall face shorter than this, inside TAG_PAPER, is the paper

    TAG_FLOOR = 200.0     # mm half-size of the box round a tag counted as seen floor

    def tag_floor_cells(self):
        out = []
        k = int(self.TAG_FLOOR // self.cell)
        for tx, ty in self.tag_zones:
            ci, cj = self.ij(tx, ty)
            for j in range(max(0, cj - k), min(self.ny - 1, cj + k) + 1):
                for i in range(max(0, ci - k), min(self.nx - 1, ci + k) + 1):
                    out.append((i, j))
        return out

    def in_tag_zone(self, x, y, z=None):
        z = self.TAG_ZONE if z is None else z
        return any(abs(x - tx) <= z and abs(y - ty) <= z for tx, ty in self.tag_zones)

    def floor_clear(self, x, y, r=1, free_min=8):
        """Floor at (x, y) known clear: the cells there were crossed by at least
        free_min near LiDAR beams and never returned anything (or stood on)."""
        i0, j0 = self.ij(x, y)
        n = good = 0
        for j in range(j0 - r, j0 + r + 1):
            for i in range(i0 - r, i0 + r + 1):
                if not self.inside(i, j):
                    continue
                n += 1
                h = self.hit[j][i] + self.fhit[j][i]
                if self.stood[j][i] or (self.free_near[j][i] >= free_min and h == 0):
                    good += 1
        return n > 0 and good == n

    ARC_SPAN_DEG = 20.0   # runs of beams at one range over at least this many degrees...
    ARC_MIN_PTS = 8

    @classmethod
    def arc_beams(cls, sc, bias=0.0):
        return set(a for a, d in sc if d for lo, hi, rm in cls.arc_runs(sc, bias)
                   if lo <= a <= hi and abs(d + bias - rm) < 25.0)

    @classmethod
    def arc_runs(cls, sc, bias=0.0):
        """Angles of beams that belong to a constant-range ARC: a run of returns
        at (nearly) the same distance across a wide angle. A straight wall can't
        do that — across a span s its range has to vary by at least
        r * (1/cos(s/2) - 1) even seen square-on. 20 Oct explore1: from HOME the
        LiDAR returned 577-587 mm for every beam from 233 to 268 deg (35 deg,
        a flat wall there would read 584 -> 713), mapped as a wall at x 30 in from
        y 4 to 14 that wasn't there (the robot later looked from 8 in away and saw
        nothing), and it shut the robot in."""
        good = sorted((a, d + bias) for a, d in sc if d)
        out = []
        i = 0
        n = len(good)
        while i < n:
            j = i
            while (j + 1 < n and good[j + 1][0] - good[j][0] <= 12.0
                   and abs(good[j + 1][1] - good[j][1]) < 15.0):
                j += 1
            run = good[i:j + 1]
            if len(run) >= cls.ARC_MIN_PTS:
                span = run[-1][0] - run[0][0]
                rs = sorted(r for _, r in run)
                r_med = rs[len(rs) // 2]
                if span >= cls.ARC_SPAN_DEG and r_med > 300.0:
                    # best straight wall r = d / cos(a - a0) against a constant range.
                    # A wall seen square-on shows a V (shortest in the middle) and
                    # fits the line (replays: 18-19 Oct walls 627-638 mm over 26 deg);
                    # the arc fits only the constant.
                    def rms(v):
                        return math.sqrt(sum(e * e for e in v) / len(v))
                    c_res = rms([r - r_med for _, r in run])
                    best = None
                    a0 = run[0][0] - 30.0
                    while a0 <= run[-1][0] + 30.0:
                        cs_ = [math.cos(math.radians(a - a0)) for a, _ in run]
                        if min(cs_) > 0.3:
                            dd = sorted(r * c for (_, r), c in zip(run, cs_))[len(run) // 2]
                            res = rms([r - dd / c for (_, r), c in zip(run, cs_)])
                            best = res if best is None else min(best, res)
                        a0 += 0.5
                    if best is not None and best > 8.0 and best > 2.5 * c_res:
                        out.append((run[0][0], run[-1][0], r_med))
            i = j + 1
        return out

    TOF_SOLID_MM = 150.0  # ToF readings this close make a wall on their own
    TOF_W = 10.0          # a ToF reading sets WHERE a wall is (~5 mm, 18 Oct) but counts as one
                          # sighting for WHETHER it exists (19 Oct: the left ToF reported a wall
                          # at x~34 in, y 22-29 in where the LiDAR saw open floor)

    @staticmethod
    def _view_weight(r, perp):
        """1.0 for a face seen square-on within 400 mm; falls with range squared
        and with how glancing the view is."""
        return (400.0 / max(400.0, r)) ** 2 * max(0.15, perp / max(r, 1.0))

    BIN = 20.0            # mm, support bins along a face
    SPAN_MIN_PTS = 6      # points a stretch of wall needs in all (a close ToF reading gives 6)
    END_PAD = 15.0        # mm added at each end of a mapped wall
    GRID = 7.0 * IN       # wall grid (from the SW inside corner)
    TIP_REACH = 177.0     # stretch a wall end out to a grid tip at most this far

    @classmethod
    def _bins(cls, coords, k=1):
        out = {}
        for c in coords:
            key = str(int(math.floor(c / cls.BIN)))
            out[key] = out.get(key, 0) + k
        return out

    @staticmethod
    def _join(g, f):
        gb = g.setdefault("bins", {})
        for key, v in f.get("bins", {}).items():
            gb[key] = gb.get(key, 0) + v
        tw = g.get("w", g["n"]) + f.get("w", f["n"])
        g["pos"] = (g["pos"] * g.get("w", g["n"]) + f["pos"] * f.get("w", f["n"])) / tw
        g["a"], g["b"] = min(g["a"], f["a"]), max(g["b"], f["b"])
        g["n"] += f["n"]
        g["w"] = tw

    STREAK_SPAN_DEG = 6.0 # a shallow "wall" covering fewer beam directions than this is a streak
    STREAK_RATIO = 12.0   # range change / arc between neighbouring beams above which it is a streak (the P2 streak ran ~20; a real wall seen 5 deg off its face ~11)
    SELF_HALF_W = 110.0   # 19 Oct map1: hits 104 mm right of centre, 55 mm ahead, at every stop
                          # = the robot's own wheel; body half-width 75 but the wheels stick out
    PERIM_BAND = 120.0    # no internal wall can be this close to the perimeter (7 in grid)
    PERIM_HIT_BAND = 65.0 # loose LiDAR returns this close to the perimeter are the perimeter.
                          # (Was PERIM_BAND, 120: that also hid a wall running INTO the
                          # perimeter — 20 Oct explore sim drove into the north stub, whose
                          # 117 mm length all lies inside 120 mm of the north wall. The
                          # glancing ghost hits of 19 Oct map1 were 25-45 mm inside.)

    def _merge_face(self, f, tol=40.0, gap=40.0):
        # tol 40: two different walls can't be this close on the same side (7 in grid),
        # so a poor far view joins the good near one and is outweighed by it
        if f["b"] - f["a"] < 40.0:
            return
        # faces parallel to and near the perimeter ARE the perimeter (known exactly);
        # far views of it landed up to 70 mm inside (19 Oct map1) and made ghost walls
        size = self.W if f["axis"] == "x" else self.L
        if f["pos"] < self.PERIM_BAND or f["pos"] > size - self.PERIM_BAND:
            return
        for g in self.faces:
            if (g["axis"] == f["axis"] and g["side"] == f["side"] and abs(g["pos"] - f["pos"]) <= tol
                    and f["a"] <= g["b"] + gap and f["b"] >= g["a"] - gap):
                self._join(g, f)
                return
        self.faces.append(dict(f))

    def merge_all(self):
        """Second pass: faces that grew into each other."""
        changed = True
        while changed:
            changed = False
            out = []
            for f in sorted(self.faces, key=lambda q: -q.get("w", q["n"])):
                for g in out:
                    if (g["axis"] == f["axis"] and g["side"] == f["side"] and abs(g["pos"] - f["pos"]) <= 40
                            and f["a"] <= g["b"] + 40 and f["b"] >= g["a"] - 40):
                        self._join(g, f)
                        changed = True
                        break
                else:
                    out.append(dict(f))
            self.faces = out

    def wall_rects(self, min_n=None):
        """Each solid face as a wall: the face plus the wall thickness on the side
        away from the robot that saw it. Cached until the faces change."""
        key = (len(self.faces), sum(f["n"] for f in self.faces), round(sum(f.get("w", 0) for f in self.faces), 3),
               round(sum(f["pos"] for f in self.faces), 1), tuple(self.tag_zones))
        if getattr(self, "_rk", None) == key:
            return self._rects
        out = []
        for f in self.solid_faces():
            p2 = f["pos"] - f["side"] * self.wall_t        # thickness goes away from the robot
            # both sides of the same wall seen (any looks, ToF included)? then the
            # wall is between the two faces — don't add thickness on top of a far
            # view's error (19 Oct map1: y14 wall seen from spot 1 at +19 mm, plus
            # thickness, put it 28 mm behind the robot at P3; rear ToF said 47)
            opp = [g["pos"] for g in self.faces
                   if g["axis"] == f["axis"] and g["side"] == -f["side"]
                   and abs(g["pos"] - f["pos"]) <= 3 * self.wall_t]
            # (no overlap needed: a wall is straight with one thickness, so its other
            # face seen anywhere along the line pins it — 19 Oct map3: the far end of
            # the y21 wall, seen only from spot 1, sat 22 mm north of the rest)
            if opp:
                q = min(opp, key=lambda v: abs(v - f["pos"]))
                p2 = q
            lo, hi = sorted((f["pos"], p2))
            for a, b in self.supported_spans(f):
                if f["axis"] == "x":
                    out.append((lo, a, hi, b))
                else:
                    out.append((a, lo, b, hi))
        self._rk, self._rects = key, out
        return out

    FAR_ONLY_N = 12       # faces with fewer segments than this get the far-only test
    FAR_ONLY_FRAC = 0.35  # returns / (returns + beams through) below this along the face

    def _far_only(self, f, lo, hi):
        """True if, along the face (best of the face cell and its neighbours), the
        returns are all far ones, there are enough to judge (>= 40), and beams
        crossed the line far more often than they stopped there."""
        best = None
        for off in (-1, 0, 1):
            p = f["pos"] + off * self.cell
            H = Hn = F = 0
            t = lo
            while t < hi:
                i, j = self.ij(p, t) if f["axis"] == "x" else self.ij(t, p)
                if self.inside(i, j):
                    H += self.hit[j][i] + self.fhit[j][i]
                    Hn += self.hit[j][i]
                    F += self.free[j][i]
                t += self.cell
            if best is None or H > best[0]:
                best = (H, Hn, F)
        H, Hn, F = best
        return Hn == 0 and H >= 40 and H < self.FAR_ONLY_FRAC * (H + F)

    def supported_spans(self, f, min_pts=2, bridge=2):
        """Where along the face the wall really is: 20 mm bins with at least
        min_pts LiDAR points (all looks together), joined across gaps of up to
        `bridge` bins. A segment's END points can be stragglers bridged in over
        a gap (19 Oct map1: one scan from P2 stretched the y35 wall 100 mm past
        its end and closed the corridor north of P3), so the extent comes from
        point support, not from the segment ends."""
        bins = f.get("bins")
        if not bins:
            return [(f["a"], f["b"])]
        ks = sorted(int(k) for k, v in bins.items() if v >= min_pts)
        spans = []
        for k in ks:
            if spans and k - spans[-1][1] <= bridge + 1:
                spans[-1][1] = k
            else:
                spans.append([k, k])
        # trim thin tails: looking along a wall at a shallow angle smears a few
        # returns past its end (19 Oct map6: the x34 wall seen to 51.0 in, Tom
        # measured its end at 49.3). Bins at an end with under a third of the
        # wall's typical support, within 100 mm of that end, are dropped.
        for sp in spans:
            vals = sorted(bins.get(str(k), 0) for k in range(sp[0], sp[1] + 1))
            if len(vals) < 6:
                continue
            typ = vals[len(vals) // 2]
            lim = max(min_pts, typ / 3.0)
            for _ in range(5):
                if sp[1] > sp[0] and bins.get(str(sp[1]), 0) < lim:
                    sp[1] -= 1
            for _ in range(5):
                if sp[1] > sp[0] and bins.get(str(sp[0]), 0) < lim:
                    sp[0] += 1
        # floor the robot has driven over can't hold a wall: cut each span where
        # the face line crosses it (20 Oct map15: close side/rear ToF readings at
        # P6 and in the P2>P3 corridor made two walls on floor the robot had just
        # crossed, and they closed the way home)
        cut = []
        for a, b in spans:
            run = None
            for k in range(a, b + 1):
                c = (k + 0.5) * self.BIN
                if f["axis"] == "x":
                    i, j = self.ij(f["pos"], c)
                else:
                    i, j = self.ij(c, f["pos"])
                # (a tag zone no longer cuts a span: 22 Oct, a tag against the
                # y21 wall at x 17.6 erased the wall's last 7 in, a route was
                # planned through it and only the WALL_CLOSE stop saved it.
                # Short spans over a tag's paper are still dropped below.)
                on_floor = self.inside(i, j) and (self.stood[j][i] or self._near_clear(f, i, j))
                if on_floor:
                    if run:
                        cut.append(run)
                        run = None
                elif run is None:
                    run = [k, k]
                else:
                    run[1] = k
            if run:
                cut.append(run)
        spans = [sp for sp in cut if sp[1] - sp[0] >= 1]
        # a detached scrap of support (two bins of two points) is not a wall:
        # replay of 19 Oct map3 with explorer v1's merging put a 4 in phantom
        # on the y35 line east of its real end, closing the x35-46.6 corridor
        spans = [sp for sp in spans
                 if sum(bins.get(str(k), 0) for k in range(sp[0], sp[1] + 1)) >= self.SPAN_MIN_PTS]
        # a short stretch lying over a detected tag's paper is the paper (white on
        # the black floor), not a wall: real walls are at least 7 in long
        if self.tag_zones:
            keep = []
            for a, b in spans:
                lo, hi = a * self.BIN, (b + 1) * self.BIN
                # a piece in line with more wall on the same face (gap <= 2 bins) is
                # part of that wall, not paper
                joined = any((a2, b2) != (a, b) and (a - 3 <= b2 < a or b < a2 <= b + 3) for a2, b2 in spans)
                if hi - lo < self.TAG_SPAN_MAX and not joined:
                    if f["axis"] == "x":
                        ends = [(f["pos"], lo), (f["pos"], hi)]
                    else:
                        ends = [(lo, f["pos"]), (hi, f["pos"])]
                    if all(self.in_tag_zone(x_, y_, self.TAG_PAPER) for x_, y_ in ends):
                        continue
                keep.append((a, b))
            spans = keep
        # a weak face made only of FAR returns that beams mostly pass straight
        # through is a floor return, not a wall (22 Oct tags8 and tags6: from HOME
        # the LiDAR puts returns at ~585 mm on the floor near x 30 in; they became
        # a wall at x 30, y 0-14 in that no near view could clear, because the robot
        # never stood beside it)
        if f.get("n", 99) < self.FAR_ONLY_N:
            spans = [(a, b) for a, b in spans if not self._far_only(f, a * self.BIN, (b + 1) * self.BIN)]
        out = []
        for a, b in spans:
            lo, hi = a * self.BIN, (b + 1) * self.BIN
            glo, ghi = self._grid_tips(lo, hi)
            # never stretch a wall over floor that is known clear — stood on, or
            # crossed by many beams with no return (19 Oct map6: a short stub at
            # y 46 in was stretched 100 mm east to the next grid tip, right into
            # the robot standing beside it)
            # ...but stretch it as far as the first clear cell: clear floor near the
            # tip says nothing about the stretch right next to the seen end
            # (sim, 22 Oct: the x14 wall seen to 78.4 in, real end 81.25; clear
            # floor at 82-84 cancelled the whole stretch and the robot strafed
            # into the unseen last 3 in)
            if glo is not None:
                c_ = self._clear_along(f, glo, lo, nearest="hi")
                if c_ is not None:
                    glo = c_ + self.cell if c_ + self.cell < lo - self.END_PAD else None
            if ghi is not None:
                c_ = self._clear_along(f, hi, ghi, nearest="lo")
                if c_ is not None:
                    ghi = c_ - self.cell if c_ - self.cell > hi + self.END_PAD else None
            # a wall end that reaches a grid tip is exact; otherwise pad it — never
            # both (19 Oct sim: pad on top of a grid tip pushed a wall past a corner)
            # an end just past a grid tip (bins round outward by up to a bin) is
            # that tip, give or take half a bin — no pad on top (19 Oct map10: the
            # y21 wall by P2 drawn 1.3 in past its real end)
            g, half = self.GRID, self.wall_t / 2.0
            t_lo = round((lo + half) / g) * g - half
            t_hi = round((hi - half) / g) * g + half
            if glo is None and 0 <= t_lo - lo <= 40.0:
                glo = min(t_lo, lo + self.BIN / 2.0)
            if ghi is None and 0 <= hi - t_hi <= 40.0:
                ghi = max(t_hi, hi - self.BIN / 2.0)
            out.append((glo if glo is not None else lo - self.END_PAD,
                        ghi if ghi is not None else hi + self.END_PAD))
        return out

    def _near_clear(self, f, i, j, free_min=8):
        """The face line here was crossed by near beams (<= 500 mm) that never
        returned: a real wall would have stopped them. Far returns alone can't
        outvote that (21 Oct tags2: a fake wall at x 30 in seen only from HOME,
        ~590 mm away, was crossed by 40-90 near beams from the South peek with
        no near return — and it shut the robot in)."""
        # check the wall's own cells: both sides of the face out to the thickness
        # (and a cell either side: a face placed 10-20 mm off its wall must not
        # let beams that hit the real wall face count as "crossing" it)
        cells = []
        for off in (-self.cell, 0.0, self.cell, -f["side"] * self.wall_t):
            if f["axis"] == "x":
                cells.append((self.ij(f["pos"] + off, 0)[0], j))
            else:
                cells.append((i, self.ij(0, f["pos"] + off)[1]))
        for ci, cj in cells:
            if not self.inside(ci, cj):
                return False
            if self.hit[cj][ci] > 0 or self.free_near[cj][ci] < free_min:
                return False
            if self.free_near[cj][ci] < self.fhit[cj][ci]:
                return False
        return True

    def _clear_along(self, f, a, b, free_min=8, nearest=None):
        """True if any cell on the face line between a and b is known clear.
        nearest="lo"/"hi": instead return the clear position nearest that end
        (or None)."""
        step = self.cell / 2.0
        s = a + self.cell          # skip the end cells: they straddle the tip and
                                   # the floor just past it (19 Oct sim)
        pts = []
        while s <= b - self.cell:
            pts.append(s)
            s += step
        strict = 1
        if not pts:
            # a stretch of 30-40 mm left no cell to test, so it was never "clear"
            # and always got stretched (20 Oct explore sim: the x14 wall end,
            # 82.7 in, stretched to 84.25 over floor crossed by 220 near beams,
            # closing the gap to the north wall). Test its middle, strictly.
            # Shorter stretches stay stretched: their middle cell straddles the
            # tip (the same sim, seed 7, strafed into the x21 wall's end when a
            # 19 mm stretch was tested this way)
            if b - a < 1.5 * self.cell:
                return None if nearest else False
            pts = [(a + b) / 2.0]
            strict = 3
        if nearest == "hi":
            pts = pts[::-1]
        for s in pts:
            if f["axis"] == "x":
                i, j = self.ij(f["pos"] - f["side"] * self.wall_t / 2.0, s)
            else:
                i, j = self.ij(s, f["pos"] - f["side"] * self.wall_t / 2.0)
            if self.inside(i, j):
                h = self.hit[j][i] + self.fhit[j][i]
                # only beams from close by count: far beams can pass just over a
                # 2 in wall (20 Oct map14: the top 5 in of the x34 wall looked
                # "clear" from P3, so its end wasn't stretched to the grid tip and
                # the robot strafed into it)
                fn = self.free_near[j][i] if hasattr(self, "free_near") else self.free[j][i]
                if self.stood[j][i] or (fn >= strict * free_min and h == 0):
                    return s if nearest else True
        return None if nearest else False

    def _grid_tips(self, lo, hi, reach=None):
        """Walls start and end on the 7 in grid (their tips half a thickness past
        the grid point). The LiDAR often misses the last bit of a wall near its
        end (19 Oct sim: a wall end mapped 30-60 mm short and the robot strafed
        into it), so each end is stretched OUT to the next grid tip if one is
        within `reach`. Returns (lo_tip or None, hi_tip or None); only lengthens."""
        g = self.GRID
        reach = self.TIP_REACH if reach is None else reach   # (a whole cell would be safe on an accurate table:
        # the next tip out from a point ON a wall is never past its real end — but the test table is off-grid, 19 Oct)
        half = self.wall_t / 2.0
        near = 40.0     # an observed end this close past a tip IS that tip (bins round
                        # outward, plus noise) — don't jump a whole cell (19 Oct sim)
        t_lo = round((lo + half) / g) * g - half
        t_hi = round((hi - half) / g) * g + half
        if 0 < t_lo - lo <= near:          # observed end just beyond the tip
            tip_lo = None
        else:
            tip_lo = math.floor((lo + half) / g) * g - half
            tip_lo = tip_lo if 0 <= lo - tip_lo <= reach else None
        if 0 < hi - t_hi <= near:
            tip_hi = None
        else:
            tip_hi = math.ceil((hi - half) / g) * g + half
            tip_hi = tip_hi if 0 <= tip_hi - hi <= reach else None
        return tip_lo, tip_hi

    def solid_faces(self, min_n=4):
        """Faces seen in at least min_n scans count as walls. Weight only sets
        WHERE a face is (near square-on views win); it must not decide WHETHER
        a wall exists — a wall seen only at a glancing angle is still a wall
        (19 Oct sim: weight-based existence dropped the x35 wall seen from P3
        and the robot drove into it)."""
        return [f for f in self.faces if f["n"] >= min_n]

    # ----------------------------------------------------------------- routing
    def blocked(self, box, margin, unknown_blocks=True, edge=15.0, cells=True):
        """box = (xa, ya, xb, yb) mm. True if it's off the table, within `margin`
        of a wall cell, or (unknown_blocks) over a cell no ray has crossed."""
        xa, ya, xb, yb = box
        if xa < edge or ya < edge or xb > self.W - edge or yb > self.L - edge:
            return True
        # somewhere the robot has already driven through: it fits, whatever the
        # margin says (20 Oct explore sim: after the robot passed the gap north of
        # the x14 wall, a later look padded that wall's end and the gap closed
        # behind it — the robot was shut in a pocket it had just driven into)
        if margin > 0 and self.stood_frac(box) >= 0.9:
            margin = 0.0
            cells = False
        for r in self.wall_rects():
            if xa < r[2] + margin and xb > r[0] - margin and ya < r[3] + margin and yb > r[1] - margin:
                return True
        if not cells:
            return False
        mc = max(0.0, margin - self.cell)       # cells are coarse: don't let them eat the margin
        fm = min(self.FAR_HIT_PAD, margin)      # learned blockers: kept clear by this much
        i0, j0 = self.ij(xa - max(mc, fm), ya - max(mc, fm))
        i1, j1 = self.ij(xb + max(mc, fm), yb + max(mc, fm))
        ni0, nj0 = self.ij(xa - mc, ya - mc)
        ni1, nj1 = self.ij(xb + mc, yb + mc)
        bi0, bj0 = self.ij(xa - fm + self.cell / 2, ya - fm + self.cell / 2)
        bi1, bj1 = self.ij(xb + fm - self.cell / 2, yb + fm - self.cell / 2)
        ui0, uj0 = self.ij(xa, ya)
        ui1, uj1 = self.ij(xb, yb)
        for j in range(max(0, j0), min(self.ny - 1, j1) + 1):
            row_h, row_f, row_s = self.hit[j], self.free[j], self.stood[j]
            yc = (j + 0.5) * self.cell
            y_band = yc < self.PERIM_HIT_BAND or yc > self.L - self.PERIM_HIT_BAND
            for i in range(max(0, i0), min(self.nx - 1, i1) + 1):
                h, f = row_h[i], row_f[i]
                if (i, j) in self.blockers and (bi0 <= i <= bi1 and bj0 <= j <= bj1):
                    return True
                if not (ni0 <= i <= ni1 and nj0 <= j <= nj1):
                    continue
                if (h >= self.HIT_MIN and h >= self.HIT_FRAC * (h + f) and not row_s[i]
                        and not self.in_tag_zone((i + 0.5) * self.cell, yc)):
                    # loose hits next to the perimeter: the perimeter is known and any
                    # wall that meets it is a mapped face; 19 Oct map1 had glancing
                    # ghost hits 25-45 mm inside the east perimeter beside P3
                    xc = (i + 0.5) * self.cell
                    if y_band or xc < self.PERIM_HIT_BAND or xc > self.W - self.PERIM_HIT_BAND:
                        continue
                    return True
                if (unknown_blocks and ui0 <= i <= ui1 and uj0 <= j <= uj1
                        and not self.seen_grid()[j][i]):
                    return True
        return False

    def stood_frac(self, box):
        """Share of a body box (shrunk like the stood footprint) the robot has stood on."""
        sh = self.STOOD_SHRINK
        i0, j0 = self.ij(box[0] + sh, box[1] + sh)
        i1, j1 = self.ij(box[2] - sh, box[3] - sh)
        tot = got = 0
        for j in range(max(0, j0), min(self.ny - 1, j1) + 1):
            row = self.stood[j]
            for i in range(max(0, i0), min(self.nx - 1, i1) + 1):
                tot += 1
                got += 1 if row[i] else 0
        return got / float(tot) if tot else 0.0

    def seen_grid(self, r=2):
        """Floor known to be clear: crossed by a ray or stood on, dilated by r cells
        so the speckle between sparse far rays doesn't count as unknown."""
        key = (len(self.looks), getattr(self, "_paths", 0), tuple(self.tag_zones))
        if getattr(self, "_sk", None) == key:
            return self._seen
        base = [[(self.free[j][i] > 0 or self.stood[j][i]) for i in range(self.nx)] for j in range(self.ny)]
        out = [[False] * self.nx for _ in range(self.ny)]
        for j in range(self.ny):
            for i in range(self.nx):
                if base[j][i]:
                    for jj in range(max(0, j - r), min(self.ny, j + r + 1)):
                        row = out[jj]
                        for ii in range(max(0, i - r), min(self.nx, i + r + 1)):
                            row[ii] = True
        # floor round a detected tag is floor: the robot has to drive onto the tag,
        # and the white circle stops the LiDAR beams, leaving a shadow behind it
        # that no look can fill (22 Oct tags8: an 8 x 11 in shadow behind ID 4 made
        # the whole NW quarter look unreachable to the explorer)
        for (i, j) in self.tag_floor_cells():
            out[j][i] = True
        # something was hit there (at any range) and it isn't floor we've stood on:
        # not certified floor, so a route stops short of it and looks again from
        # closer (19 Oct sim: a far wall end, not yet a mapped face, was driven up to)
        for j in range(self.ny):
            for i in range(self.nx):
                h = self.hit[j][i] + self.fhit[j][i]
                if (h >= self.HIT_MIN and h >= self.HIT_FRAC * (h + self.free[j][i]) and not self.stood[j][i]
                        and not self.in_tag_zone((i + 0.5) * self.cell, (j + 0.5) * self.cell)):
                    out[j][i] = False
        self._sk, self._seen = key, out
        return out

    def known_fraction(self):
        n = sum(1 for j in range(self.ny) for i in range(self.nx) if self.state(i, j) != UNKNOWN)
        return n / float(self.nx * self.ny)

    # -------------------------------------------------------------------- save
    def to_json(self):
        return dict(version=VERSION, W=self.W, L=self.L, cell=self.cell,
                    free=self.free, free_near=self.free_near, hit=self.hit, fhit=self.fhit, stood=self.stood,
                    blockers=sorted(self.blockers), faces=self.faces, looks=self.looks,
                    tag_zones=self.tag_zones)

    def plot(self, path, truth_walls=None, title="", extra=None):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
        img = np.zeros((self.ny, self.nx, 3))
        for j in range(self.ny):
            for i in range(self.nx):
                st = self.state(i, j)
                img[j, i] = (0.93, 0.93, 0.93) if st == FREE else (0.15, 0.15, 0.15) if st == WALL else (0.55, 0.6, 0.7)
        fig, ax = plt.subplots(figsize=(6, 11))
        ax.imshow(img, origin="lower", extent=(0, self.W / IN, 0, self.L / IN), interpolation="nearest")
        if truth_walls:
            for x1, y1, x2, y2 in truth_walls:
                ax.plot([x1, x2], [y1, y2], "-", color="#2a9d8f", lw=1.5, alpha=0.8)
        for f in self.solid_faces():
            for a, b in self.supported_spans(f):
                if f["axis"] == "x":
                    ax.plot([f["pos"] / IN] * 2, [a / IN, b / IN], "-", color="#e76f51", lw=2.5)
                else:
                    ax.plot([a / IN, b / IN], [f["pos"] / IN] * 2, "-", color="#e76f51", lw=2.5)
        for lk in self.looks:
            ax.plot(lk["pose"][0] / IN, lk["pose"][1] / IN, "o", color="#264653", ms=5)
        if extra:
            extra(ax)
        ax.set_xticks(range(0, int(self.W / IN) + 1, 7))
        ax.set_yticks(range(0, int(self.L / IN) + 1, 7))
        ax.grid(True, alpha=0.25)
        ax.set_title(title or "edge map: light = seen floor, dark = wall, blue-grey = unseen\n"
                     "orange = mapped wall faces, green = wall file (for comparison only)", fontsize=8)
        fig.savefig(path, dpi=90, bbox_inches="tight")
        plt.close(fig)


# ------------------------------------------------------------------ routing
BODY = dict(left=75.0, right=75.0, front=4.75 * IN, rear=95.25)
DELTA = {"W": (0, 1), "S": (0, -1), "A": (-1, 0), "D": (1, 0)}


def body_box(x0, y0, x1, y1):
    return (min(x0, x1) - BODY["left"], min(y0, y1) - BODY["rear"],
            max(x0, x1) + BODY["right"], max(y0, y1) + BODY["front"])


class MapRouter:
    """A* over a quarter-cell lattice on the EdgeMap. Walls (mapped faces, near
    LiDAR hits, perimeter) block; floor nobody has seen is allowed but costs
    `unknown_cost` times as much, so routes keep to seen floor when they can.
    Drive scripts then cut the route where it first enters unseen floor
    (`cut_at_unknown`), look again there, and re-plan."""

    def __init__(self, emap, margin=35.0, unknown_cost=4.0, step=0.25 * 7 * IN):
        self.m, self.margin, self.uc, self.step = emap, margin, unknown_cost, step

    FINAL_APPROACH = 150.0   # mm: last stretch into the goal is checked against mapped walls only

    @staticmethod
    def check_box(key, x, y, behind=30.0):
        """The part of the body that must sit on seen floor. The LiDAR is blind
        over the rear 120 deg, so when going forward or sideways only the body
        from just behind the wheel centre forward is checked (19 Oct map1: every
        strafe stopped because the rear corner swept the blind patch). Reversing
        checks the whole body."""
        if key == "S":
            return body_box(x, y, x, y)
        return (x - BODY["left"], y - behind, x + BODY["right"], y + BODY["front"])

    def route_fallback(self, start, goal, margins=(25.0, 20.0, 15.0, 8.0, 0.0), min_route_margin=15.0):
        """route(); if that fails, try smaller margins (the robot may have stopped
        a little close to a wall it has only now mapped). Returns (moves, why, margin)."""
        keep = self.margin
        mv, why = self.route(start, goal)
        used = keep
        if mv is None and (why.startswith("start") or why.startswith("goal")):
            # relax only for leaving the start point / arriving at the goal (a taped
            # spot or a stop the robot already stood on)
            for m_ in margins:
                if m_ < keep:
                    mv, why2 = self.route(start, goal, start_margin=m_, goal_margin=max(m_, 8.0))
                    if mv is not None:
                        return mv, why, m_
                    if not (why2.startswith("start") or why2.startswith("goal")):
                        # keep going: a smaller start margin can still open a way out
                        # (19 Oct map4 gave up at 15 mm with the robot 17 mm off a wall)
                        why = "%s (start relaxed to %.0f mm: %s)" % (why.split(" (")[0], m_, why2)
        if mv is None:
            for m_ in margins:
                if m_ >= keep or m_ < min_route_margin:
                    continue        # never plan a whole route this tight: arrival error
                                    # (15-25 mm) would hit a wall end (19 Oct sim)
                self.margin = m_
                mv, _ = self.route(start, goal, start_margin=0.0, goal_margin=min(m_, 15.0))
                if mv is not None:
                    used = m_
                    break
            self.margin = keep
        return mv, why, used

    def any_hit(self, box, pad=20.0, from_xy=None):
        """Any LiDAR return (near or far, not yet a mapped wall) under the body or
        within `pad` of it — something is there, so stop short and look closer."""
        m = self.m
        self.last_hits = set()
        self.last_near = set()
        # returns from walls already on the map are handled by the planner's margin;
        # only NEW things count here (19 Oct map2: the y35 wall the robot was driving
        # alongside, 26 mm off, kept stopping the strafe and was turned into
        # "blockers" that closed the corridor to P2)
        near_rects = [r for r in m.wall_rects()
                      if r[0] - 70 < box[2] + pad and r[2] + 70 > box[0] - pad
                      and r[1] - 70 < box[3] + pad and r[3] + 70 > box[1] - pad]
        i0, j0 = m.ij(box[0] - pad, box[1] - pad)
        i1, j1 = m.ij(box[2] + pad, box[3] + pad)
        for j in range(max(0, j0), min(m.ny - 1, j1) + 1):
            yc = (j + 0.5) * m.cell
            if yc < m.PERIM_HIT_BAND or yc > m.L - m.PERIM_HIT_BAND:
                continue
            for i in range(max(0, i0), min(m.nx - 1, i1) + 1):
                xc = (i + 0.5) * m.cell
                if (xc < m.PERIM_HIT_BAND or xc > m.W - m.PERIM_HIT_BAND or m.stood[j][i]
                        or m.in_tag_zone(xc, yc)):
                    continue
                hn, hf, fr = m.hit[j][i], m.fhit[j][i], m.free[j][i]
                # near returns: loose test on purpose — stopping to look costs a few
                # seconds, missing a wall end costs a crash (19 Oct sim). Far returns
                # scatter (19 Oct map4/5: a diffuse cloud, 10-29 far returns against
                # 60-150 clear passes per cell, stopped the robot and closed the
                # corridor to P3), so they need to be the majority of what reached it.
                near_ok = hn >= 2 and hn + hf >= 0.25 * (hn + hf + fr)
                # far-only returns: worth stopping to look closer — unless the robot
                # already looked from within near range of them (from_xy = where it
                # last looked) and saw nothing near (19 Oct map4/5: a diffuse cloud
                # of far returns stopped every plan at the same place)
                # ...and not where near beams have since crossed with no return
                # (21 Oct tags2: the fake x30 wall's far returns kept every look
                # point in the corridor off-limits)
                near_clear = hn == 0 and m.free_near[j][i] >= max(8, hf)
                far_ok = (not near_ok and not near_clear and hf >= 2 and hf >= 0.25 * (hf + fr)
                          and (from_xy is None or math.hypot(xc - from_xy[0], yc - from_xy[1]) > m.near_hit - 50.0))
                if near_ok or far_ok:
                    # 60 mm: grazing views of a wall's end scatter returns that far
                    # past it (19 Oct map3: 4 returns 40-60 mm off the y21 wall's end)
                    if any(r[0] - 60 <= xc <= r[2] + 60 and r[1] - 60 <= yc <= r[3] + 60 for r in near_rects):
                        continue
                    self.last_hits.add((i, j))
                    if near_ok:
                        self.last_near.add((i, j))
        return bool(self.last_hits)

    def clearance(self, box):
        """Smallest gap (mm) between a box and any mapped wall or the perimeter."""
        xa, ya, xb, yb = box
        best = min(xa, ya, self.m.W - xb, self.m.L - yb)
        for r in self.m.wall_rects():
            dx = max(r[0] - xb, xa - r[2], 0.0)
            dy = max(r[1] - yb, ya - r[3], 0.0)
            best = min(best, math.hypot(dx, dy) if (dx and dy) else max(dx, dy))
        return best

    def cut_before_tight(self, start, moves, long_mm=300.0, extra=25.0):
        """After a long move, stop and look again if the NEXT move passes close to
        a mapped wall: arrival error (10-25 mm) is about the size of the margin
        (19 Oct sim: strafed into a wall end after a 34 in drive arrived 24 mm short)."""
        x, y = start
        for k, (key, mm) in enumerate(moves):
            dx, dy = DELTA[key]
            # a long move ENDING close to a wall: stop short and look, then close in
            # (19 Oct map8: a 17 in strafe planned to end 33 mm off a wall slid 25 mm
            # further and ended 8 mm off it; strafes slip ~5 %)
            if mm >= long_mm:
                ex, ey = x + dx * mm, y + dy * mm
                if self.clearance(body_box(ex, ey, ex, ey)) < self.margin + extra:
                    short = mm - max(60.0, 0.08 * mm)
                    if short >= 60.0:
                        return moves[:k] + [(key, short)], False
            x, y = x + dx * mm, y + dy * mm
            if k == len(moves) - 1:
                break
            nk, nmm = moves[k + 1]
            ndx, ndy = DELTA[nk]
            if mm >= long_mm and self.clearance(body_box(x, y, x + ndx * nmm, y + ndy * nmm)) < self.margin + extra:
                return moves[:k + 1], False
        return moves, True

    def drop_short(self, start, moves, min_mm=15.0):
        """Moves shorter than min_mm can't be driven accurately. Drop them — unless
        the rest of the route needs them to clear a wall: then drive min_mm instead
        (20 Oct sim seed 7: "S0.3 D14.6" lost its 8 mm S, and the D strafe clipped
        the end of the x21 wall it had been planned to pass 7 mm below)."""
        out = []
        x, y = start
        for k, (key, mm) in enumerate(moves):
            dx, dy = DELTA[key]
            if mm >= min_mm:
                out.append((key, mm))
                x, y = x + dx * mm, y + dy * mm
                continue
            rest = moves[k + 1:]
            if rest:
                nk, nmm = rest[0]
                ndx, ndy = DELTA[nk]
                if self.m.blocked(body_box(x, y, x + ndx * nmm, y + ndy * nmm), 0.0,
                                  unknown_blocks=False, cells=False):
                    ex, ey = x + dx * min_mm, y + dy * min_mm
                    if not self.m.blocked(body_box(x, y, ex, ey), 0.0, unknown_blocks=False, cells=False):
                        out.append((key, min_mm))
                        x, y = ex, ey
        return out

    def unseen_frac(self, box):
        sg = self.m.seen_grid()
        i0, j0 = self.m.ij(box[0], box[1])
        i1, j1 = self.m.ij(box[2], box[3])
        tot = un = 0
        for j in range(max(0, j0), min(self.m.ny - 1, j1) + 1):
            for i in range(max(0, i0), min(self.m.nx - 1, i1) + 1):
                tot += 1
                un += 0 if sg[j][i] else 1
        return un / float(tot or 1)

    def route(self, start, goal, start_margin=None, goal_margin=None):
        """start_margin: smaller margin for moves that begin at the start (the robot
        may be standing close to a wall it has only just mapped); everywhere else
        the full margin applies."""
        import heapq
        sm = self.margin if start_margin is None else start_margin
        gm = self.margin if goal_margin is None else goal_margin
        near = 120.0     # moves within this of the start / goal may use their margins
        m = self.m
        # lattice: quarter cells, plus the lines that just clear each mapped wall
        # (19 Oct map1: the only gap past a wall end fell between lattice lines)
        ex, ey = [], []
        c = self.margin + 2.0
        for r in m.wall_rects():
            ex += [r[0] - BODY["right"] - c, r[2] + BODY["left"] + c]
            ey += [r[1] - BODY["front"] - c, r[3] + BODY["rear"] + c]
        for wall_far, body in ((m.W, BODY["right"]), ):
            ex.append(wall_far - 15.0 - body - c)
        ey.append(m.L - 15.0 - BODY["front"] - c)
        ex.append(15.0 + BODY["left"] + c)
        ey.append(15.0 + BODY["rear"] + c)
        xs = sorted(set([start[0], goal[0]] + ex + [k * self.step for k in range(1, int(m.W / self.step) + 1)]))
        ys = sorted(set([start[1], goal[1]] + ey + [k * self.step for k in range(1, int(m.L / self.step) + 1)]))
        xs = [x for x in xs if 0 < x < m.W]
        ys = [y for y in ys if 0 < y < m.L]
        ix = {x: i for i, x in enumerate(xs)}
        iy = {y: i for i, y in enumerate(ys)}
        s0, g0 = (ix[start[0]], iy[start[1]]), (ix[goal[0]], iy[goal[1]])
        # relaxed start: the robot may have stopped within the 15 mm edge band of
        # the perimeter (sim 22 Oct: arrival noise left it 10 mm from the East wall
        # band, every route failed at the start and the survey stalled)
        edge_s = 15.0 if sm >= self.margin else 0.0
        if m.blocked(body_box(*start, *start), sm, unknown_blocks=False, edge=edge_s):
            return None, "start position too close to a mapped wall"
        # the goal is a spot the robot is sent to on purpose (a taped spot, or a
        # stop it chose): only mapped WALLS can rule it out, not loose LiDAR
        # returns near it (20 Oct map12: a few stray returns beside P2, nothing
        # physically there, stopped the run at P2 three times)
        if m.blocked(body_box(*goal, *goal), gm, unknown_blocks=False, cells=False):
            return None, "goal too close to a mapped wall"
        TURN = 150.0
        pq = [(0.0, 0.0, s0, None)]
        best = {(s0, None): 0.0}
        came = {}
        while pq:
            f, g, n, d = heapq.heappop(pq)
            if n == g0:
                path = [n]
                key = (n, d)
                while key in came:
                    key = came[key]
                    path.append(key[0])
                path.reverse()
                return self._moves(path, xs, ys), None
            if g > best.get((n, d), 1e18):
                continue
            for dn in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                q = (n[0] + dn[0], n[1] + dn[1])
                if not (0 <= q[0] < len(xs) and 0 <= q[1] < len(ys)):
                    continue
                x0, y0, x1, y1 = xs[n[0]], ys[n[1]], xs[q[0]], ys[q[1]]
                bx = body_box(x0, y0, x1, y1)
                d_s = min(abs(x0 - start[0]) + abs(y0 - start[1]), abs(x1 - start[0]) + abs(y1 - start[1]))
                d_g = min(abs(x0 - goal[0]) + abs(y0 - goal[1]), abs(x1 - goal[0]) + abs(y1 - goal[1]))
                mg = self.margin
                if d_s <= near:
                    mg = min(mg, sm)
                if d_g <= near:
                    mg = min(mg, gm)
                if m.blocked(bx, mg, unknown_blocks=False, cells=(d_g > near),
                             edge=(edge_s if d_s <= near else 15.0)):
                    continue
                L = abs(x1 - x0) + abs(y1 - y0)
                c = g + L * (1.0 + (self.uc - 1.0) * self.unseen_frac(body_box(x1, y1, x1, y1))) \
                    + (TURN if (d is not None and d != dn) else 0.0)
                k2 = (q, dn)
                if c < best.get(k2, 1e18):
                    best[k2] = c
                    came[k2] = (n, d)
                    h = abs(xs[g0[0]] - x1) + abs(ys[g0[1]] - y1)
                    heapq.heappush(pq, (c + h, c, q, dn))
        return None, "no route with this margin"

    @staticmethod
    def _moves(path, xs, ys):
        moves = []
        for a, b in zip(path, path[1:]):
            dx, dy = xs[b[0]] - xs[a[0]], ys[b[1]] - ys[a[1]]
            key, mm = (("D" if dx > 0 else "A"), abs(dx)) if dx else (("W" if dy > 0 else "S"), abs(dy))
            if moves and moves[-1][0] == key:
                moves[-1] = (key, moves[-1][1] + mm)
            else:
                moves.append((key, mm))
        return moves

    def cut_at_unknown(self, start, moves, max_unseen=0.10, grace=150.0, back_off=60.0, min_move=60.0):
        """Keep the moves up to where the body first sits over > max_unseen unseen
        floor. The first `grace` mm are allowed (the patch behind the robot is
        blind). Returns (moves_to_drive, complete?)."""
        x, y = start
        out = []
        travelled = 0.0
        rear_grace = max(0.0, getattr(self.m, "rear_clear", 0.0) - self.margin)
        # the final approach into the goal: the planner has already checked it
        # against the mapped walls; loose returns and unseen patches there are
        # not a reason to stop (20 Oct map13: stray returns beside P2 stopped the
        # last 2.4 in twice, with nothing on the table)
        gx, gy = start
        for key, mm in moves:
            gx, gy = gx + DELTA[key][0] * mm, gy + DELTA[key][1] * mm
        final = self.FINAL_APPROACH
        for idx, (key, mm) in enumerate(moves):
            dx, dy = DELTA[key]
            n = max(1, int(mm / 20.0))
            cut = None
            g_here = max(grace, rear_grace) if (idx == 0 and key == "S") else grace
            for s in range(1, n + 1):
                d = mm * s / n
                px, py = x + dx * d, y + dy * d
                if abs(px - gx) + abs(py - gy) <= final:
                    continue
                # a LiDAR return in the way always stops the move (19 Oct sim: the
                # blind-patch grace also skipped this, and the robot strafed into a
                # wall end it had seen); the grace only excuses unseen floor
                hit = self.any_hit(body_box(px, py, px, py), from_xy=start)
                if not hit and travelled + d <= g_here:
                    continue
                if hit or self.unseen_frac(self.check_box(key, px, py)) > max_unseen:
                    if hit:
                        # near returns that stopped us become obstacles for the next
                        # plan, so the robot routes round them instead of stopping
                        # here again (far ones only get a closer look)
                        self.m.blockers |= self.last_near
                    cut = max(0.0, d - (back_off if not hit else back_off + 20.0))
                    break
            if cut is None:
                out.append((key, mm))
                x, y = x + dx * mm, y + dy * mm
                travelled += mm
                continue
            if cut >= min_move:
                out.append((key, cut))
            return out, False
        return out, True


# ------------------------------------------------------------------- replay
def replay(path, args):
    d = json.load(open(path))
    ca = argparse.Namespace(**d["cfg_args"])
    cfg = gs.make_cfg(ca, args.lidar_bias_mm, args.rear_mm, args.half_width_mm)
    m = EdgeMap(cfg["W"], cfg["L"], free_range=args.free_range)
    looks = []
    if "spots" in d:                                    # grid_snap spots: ruler poses
        for sp in d["spots"]:
            prior = (sp["left_in"] * IN + args.half_width_mm, sp["rear_in"] * IN + args.rear_mm)
            r = gs.localise(gs.scan_to_robot(sp["scans"], cfg), prior, cfg)
            looks.append((sp["name"], sp["scans"], (r["x"] or prior[0], r["y"] or prior[1], r["psi"]), None))
    else:                                               # drive_snap stops: localiser poses
        prev = None
        for st in d["stops"]:
            if not st.get("scans"):
                continue                                # e.g. the END record of an explore run
            loc = st.get("loc") or [None, None]
            x = loc[0] if loc[0] is not None else st["snap"][0]
            y = loc[1] if loc[1] is not None else st["snap"][1]
            if prev:
                m.mark_path(prev, (x, prev[1]))
                m.mark_path((x, prev[1]), (x, y))
            looks.append((st["name"], st["scans"], (x, y, st.get("psi") or 0.0), st.get("tof")))
            prev = (x, y)
    for name, scans, pose, tof in looks:
        m.add_look(scans, pose, cfg, tof=tof)
        print("  look %-5s at (%4.0f, %4.0f) %+4.1f deg   map known %3.0f %%"
              % (name, pose[0], pose[1], pose[2], 100 * m.known_fraction()))
    m.merge_all()
    print("\n  mapped faces (seen in >= 4 scans):")
    for f in sorted(m.solid_faces(), key=lambda q: (q["axis"], q["pos"])):
        print("    %s = %6.1f in   from %5.1f to %5.1f in   seen %3d  weight %5.1f   robot on the %s side"
              % (f["axis"], f["pos"] / IN, f["a"] / IN, f["b"] / IN, f["n"], f.get("w", 0),
                 ("west" if f["side"] < 0 else "east") if f["axis"] == "x" else
                 ("south" if f["side"] < 0 else "north")))
    return m, cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", required=True, help="gridsnap.json or drivesnap.json")
    ap.add_argument("--walls", default=os.path.expanduser("~/aruco_finder/test_table_walls.json"),
                    help="drawn for comparison only")
    ap.add_argument("--out", default=None)
    ap.add_argument("--lidar-bias-mm", type=float, default=10.0)
    ap.add_argument("--rear-mm", type=float, default=95.25)
    ap.add_argument("--half-width-mm", type=float, default=57.2)
    ap.add_argument("--free-range", type=float, default=1000.0)
    args = ap.parse_args()
    print("  edge_mapper.py [%s]  replay %s" % (VERSION, args.replay))
    m, cfg = replay(args.replay, args)
    truth = None
    if args.walls and os.path.exists(args.walls):
        truth = json.load(open(args.walls))["walls_in"]
    out = args.out or os.path.join(os.path.dirname(os.path.abspath(args.replay)), "edge_map.png")
    m.plot(out, truth)
    with open(os.path.splitext(out)[0] + ".json", "w") as fh:
        json.dump(m.to_json(), fh)
    print("\n  map picture: %s" % out)


if __name__ == "__main__":
    main()
