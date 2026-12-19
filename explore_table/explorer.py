#!/usr/bin/env python3
"""explorer.py — choose where the robot should look next to map the whole table.

Library for the explore drive scripts (explore_sim.py, map_drive_test.py --explore).

Each call to `next_target(pose)`:
  1. finds every lattice point the robot can drive to on floor it has already seen
     (Dijkstra from where it stands, same body box and margin as the planner);
  2. for a sample of those points, casts the LiDAR's view (forward +-100 deg, the
     rear is blind, robot facing North) over the current map and counts the floor
     cells nobody has seen yet. Mapped walls and LiDAR hits block the view; unseen
     floor doesn't (optimistic);
  3. scores each point as new cells per second (drive time + one look) and returns
     the best one, or None when nothing worth a look is left.

The drive script then plans and drives to the target exactly as in map driving
(cut at unseen floor, look, re-plan) and calls next_target again after each look.
"""
import heapq
import math

import edge_mapper as em

VERSION = "explorer-v1.7"   # v1.7: floor swept on the way counts (PATH_W 0.3); peeks at corner stops; camera weight scaled to the footprint; tour phase (off) (set of stops covering unseen floor, ordered, trimmed to time left); v1.6: a peek from where the robot stands is a candidate too; home_skip square not searched; turn room ignores far hits outweighed by free beams; camera floor in pockets (walls on 3 sides) counts pocket_w times; v1.5: camera floor coverage counts in the gain; v1.4   # v1.4: turn room is a circle; peeks may shift up to 60 mm to find room; v1.3   # v1.3: tag patches not opaque; v1.2   # v1.2: wall-clearing lattice lines in reachability; v1.1:   # v1.1: no peek replanned next to a refused one
IN = 25.4


class Explorer:
    def __init__(self, emap, cfg, margin=30.0, look_s=5.0, speed=85.0, move_s=0.8,
                 view_range=700.0, near_range=500.0, fov=100.0, ray_step_deg=3.0,
                 min_gain=25.0, step=0.25 * 7 * IN, sample=2, peeks=True, time_power=1.0, lookahead=6, min_rate=8.0, cam=None, cam_w=6.0, pocket_w=1.0, home_skip=0.0):
        self.m = emap
        self.cfg = cfg
        self.margin = margin
        self.look_s = look_s          # one look (settle + scans + turn to North + re-look), s
        self.speed = speed            # mean drive speed, mm/s (map17: 75-100 peak, ~85 average on long moves)
        self.move_s = move_s          # start/stop overhead per move, s
        self.view_range = view_range  # floor counted as "will be seen" only this close: walls map
                                      # as faces within 750 mm (edge_mapper face_range)
        self.near_range = near_range  # cells nearer than this count double (near hits make walls)
        self.fov = fov
        self.ray_step = ray_step_deg
        self.min_gain = min_gain      # weighted cells (20 mm) a look must add to be worth it
        self.step = step
        self.sample = sample          # gain is evaluated on every `sample`-th lattice point
        self.cam = cam                # cam_cover.CamCover: also count floor the camera hasn't seen
        self.cam_w = cam_w            # weight of one camera cell against one LiDAR cell
        self.min_rate = min_rate      # weighted cells per second below which a look isn't worth it
        self.lookahead = lookahead    # first-step candidates tried in the two-step look-ahead (0 = greedy)
        self.time_power = time_power  # score = gain / time ** time_power (>1 favours nearby looks)
        self.home_skip = home_skip    # mm: square at the start corner not worth looking at (Tom, 22 Oct)
        if cam is not None:
            cam.skip_mm = home_skip
        self.pocket_w = pocket_w      # camera floor with walls on 3 sides (likely tag spots, Tom 22 Oct)
        self._pocket = None
        self.peeks = peeks            # allow turn-in-place looks West / South / East
        self.no_peek = []             # places where a peek was refused on the robot (rear ToF):
                                      # no peek plans near them (21 Oct explore2: X9 refused,
                                      # X10 moved 61 mm and planned the same peek again)
        self.corner_peek = None       # (x, y, heading): peek planned at a corner stop
        self.peek = None              # heading of the peek chosen with the last target (None/0 = none)
        self.last = None              # details of the last decision (for printing)

    # ------------------------------------------------------------------ grids
    def _grids(self):
        m = self.m
        self._floor = self.cam.floor_grid() if self.cam is not None else None
        nx, ny = m.nx, m.ny
        base = [[(m.free[j][i] > 0 or m.stood[j][i]) for i in range(nx)] for j in range(ny)]
        for (i, j) in m.tag_floor_cells():      # shadow behind a tag's circle
            base[j][i] = True
        known = [[False] * nx for _ in range(ny)]
        for j in range(ny):
            for i in range(nx):
                if base[j][i]:
                    for jj in range(max(0, j - 1), min(ny, j + 2)):
                        for ii in range(max(0, i - 1), min(nx, i + 2)):
                            known[jj][ii] = True
        opaque = [[False] * nx for _ in range(ny)]
        for j in range(ny):
            for i in range(nx):
                h = m.hit[j][i] + m.fhit[j][i]
                if h >= m.HIT_MIN and h >= m.HIT_FRAC * (h + m.free[j][i]) and not m.stood[j][i]:
                    known[j][i] = True
                    if not m.in_tag_zone((i + 0.5) * m.cell, (j + 0.5) * m.cell):
                        opaque[j][i] = True
        for r in m.wall_rects():
            i0, j0 = m.ij(r[0], r[1])
            i1, j1 = m.ij(r[2], r[3])
            for j in range(max(0, j0), min(ny - 1, j1) + 1):
                for i in range(max(0, i0), min(nx - 1, i1) + 1):
                    opaque[j][i] = True
                    known[j][i] = True
        self._pocket = self._pockets(opaque) if self._floor is not None else None
        return known, opaque

    HERE_FRAC = 0.5     # a peek where the robot stands wins at this share of the best rate,
    HERE_POCKET = 50    # if it shows at least this many unseen pocket cells
    POCKET_R = 320.0    # mm: a side counts as closed if a mapped wall (or the table edge) is this close

    def _pockets(self, opaque):
        """Floor cells closed in on 3 or 4 sides (N/S/E/W rays) within POCKET_R:
        bays, dead ends and corners — where a course designer hides a tag
        (22 Oct: the x35-46.6 / y14-21 bay was never searched)."""
        m = self.m
        nx, ny = m.nx, m.ny
        k = int(self.POCKET_R // m.cell)
        out = [[False] * nx for _ in range(ny)]
        fl = self._floor
        for j in range(ny):
            for i in range(nx):
                if not fl[j][i]:
                    continue
                closed = 0
                for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    c = False
                    for step in range(1, k + 1):
                        ii, jj = i + di * step, j + dj * step
                        if ii < 0 or jj < 0 or ii >= nx or jj >= ny or opaque[jj][ii]:
                            c = True
                            break
                    closed += c
                out[j][i] = closed >= 3
        return out

    def unknown_cells(self):
        known, _ = self._grids()
        return sum(1 for row in known for v in row if not v)

    # ------------------------------------------------------------ reachability
    def reachable(self, start, ok_cache=None):
        """Dijkstra over the lattice: distance (mm, axis moves) to every point the
        body can stand on with the margin, over floor already seen."""
        m = self.m
        # plus the lines that just clear each mapped wall, as the planner uses
        # (21 Oct tags2: a 6.6 in gap fell between lattice lines, so the explorer
        # thought the way north was shut although the planner could drive it)
        ex_, ey_ = [], []
        c = self.margin + 2.0
        for r in m.wall_rects():
            ex_ += [r[0] - em.BODY["right"] - c, r[2] + em.BODY["left"] + c]
            ey_ += [r[1] - em.BODY["front"] - c, r[3] + em.BODY["rear"] + c]
        xs = sorted(set([start[0]] + ex_ + [k * self.step for k in range(1, int(m.W / self.step) + 1)]))
        ys = sorted(set([start[1]] + ey_ + [k * self.step for k in range(1, int(m.L / self.step) + 1)]))
        xs = [x for x in xs if 0 < x < m.W]
        ys = [y for y in ys if 0 < y < m.L]
        ok = {} if ok_cache is None else ok_cache     # keyed by (x, y) so it can be shared
        router = em.MapRouter(m, self.margin)

        def node_ok(i, j):
            k = (xs[i], ys[j])
            near_start_ = abs(k[0] - start[0]) + abs(k[1] - start[1]) <= 120.0
            if near_start_:
                k = ("s",) + k                         # relaxed margin near the start: not shared
            if k not in ok:
                x, y = xs[i], ys[j]
                near_start = abs(x - start[0]) + abs(y - start[1]) <= 120.0
                mg = 8.0 if near_start else self.margin
                bx = em.body_box(x, y, x, y)
                good = not m.blocked(bx, mg, unknown_blocks=False)
                if good and not near_start:
                    good = router.unseen_frac(router.check_box("W", x, y)) <= 0.10
                ok[k] = good
            return ok[k]

        s0 = (xs.index(start[0]), ys.index(start[1]))
        dist = {s0: 0.0}
        prev = {}
        pq = [(0.0, s0)]
        while pq:
            d, n = heapq.heappop(pq)
            if d > dist.get(n, 1e18):
                continue
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                q = (n[0] + di, n[1] + dj)
                if not (0 <= q[0] < len(xs) and 0 <= q[1] < len(ys)) or not node_ok(*q):
                    continue
                nd = d + abs(xs[q[0]] - xs[n[0]]) + abs(ys[q[1]] - ys[n[1]])
                if prev.get(n) is not None and (q[0] - n[0], q[1] - n[1]) != (n[0] - prev[n][0], n[1] - prev[n][1]):
                    nd += 60.0          # a corner costs a stop and a start
                if nd < dist.get(q, 1e18):
                    dist[q] = nd
                    prev[q] = n
                    heapq.heappush(pq, (nd, q))
        self._reach_prev = {(xs[i], ys[j]): (xs[p_[0]], ys[p_[1]]) for (i, j), p_ in prev.items()}
        return {(xs[i], ys[j]): d for (i, j), d in dist.items()}, s0, xs, ys

    PATH_W = 0.3      # weight of floor the camera sweeps on the way (moves keep the camera on)

    def _path_values(self, dist):
        """Unseen camera floor swept along the lattice path to every reached point
        (camera footprint at each node, no wall shadows; new cells per step summed)."""
        if self.cam is None or getattr(self, "_floor", None) is None or not self.PATH_W:
            return {}
        cam, fl, m = self.cam, self._floor, self.m
        c = m.cell
        if not hasattr(self, "_fp_off"):
            fo = set()
            for f_, l_ in cam.footprint:
                fo.add((int(round(-l_ / c)), int(round(f_ / c))))     # facing North: left = -x
            self._fp_off = list(fo)
        off = self._fp_off
        nx, ny = m.nx, m.ny
        seen = cam.seen

        def F(pt):
            ci, cj = int(pt[0] // c), int(pt[1] // c)
            out = set()
            for di, dj in off:
                i, j = ci + di, cj + dj
                if 0 <= i < nx and 0 <= j < ny and fl[j][i] and not seen[j][i]:
                    out.add((i, j))
            return out
        prev = self._reach_prev
        cw = self._cam_weight()
        pv, fcache = {}, {}
        for pt in sorted(dist, key=dist.get):
            q = prev.get(pt)
            fp = fcache[pt] = F(pt)
            if q is None or q not in pv:
                pv[pt] = 0.0
            else:
                pv[pt] = pv[q] + cw * len(fp - fcache[q])
        return pv

    # ------------------------------------------------------------------- gain
    def gain(self, x, y, known, opaque, counted=None, heading=0.0):
        """Weighted count of unseen floor cells a look from (x, y) would cross.
        heading: robot heading, degrees CCW from North (90 = facing West).
        counted: set of cells to skip (and fill)."""
        m = self.m
        h = math.radians(heading)
        lx = x - math.sin(h) * self.cfg["lidar_fwd"]
        ly = y + math.cos(h) * self.cfg["lidar_fwd"]
        seen = set() if counted is None else counted
        g = 0.0
        a = -self.fov
        st = m.cell
        while a <= self.fov + 1e-6:
            th = math.radians(a + heading)
            dx, dy = -math.sin(th), math.cos(th)      # 0 = North, + towards the West (left)
            d = st
            while d <= self.view_range:
                px, py = lx + dx * d, ly + dy * d
                if px <= 0 or py <= 0 or px >= m.W or py >= m.L:
                    break
                i, j = int(px // st), int(py // st)
                if opaque[j][i]:
                    break
                if not known[j][i] and (i, j) not in seen and not (px < self.home_skip and py < self.home_skip):
                    seen.add((i, j))
                    g += 2.0 if d <= self.near_range else 1.0
                d += st
            a += self.ray_step
        if self.cam is not None and getattr(self, "_floor", None) is not None:
            cw = self._cam_weight()
            # floor the camera would see for the first time (where a tag could be)
            cs = set() if counted is None else counted
            n = 0
            for ci, cj in self.cam._cells(x, y, heading):
                if self.cam.seen[cj][ci] or not self._floor[cj][ci] or ("c", ci, cj) in cs:
                    continue
                cs.add(("c", ci, cj))
                n += self.pocket_w if (self._pocket is not None and self._pocket[cj][ci]) else 1
            g += cw * n
        return g

    FP_REF = 141      # camera footprint cells at 1296x972 (the mode cam_w was tuned for)

    def _cam_weight(self):
        """cam_w scaled for the camera's footprint: a wider view shows more cells
        per look, each worth less (sim 22 Oct: 2304x1296, 578 cells, best near
        cam_w 3 = 6 x sqrt(141/578))."""
        n = len(self.cam.footprint) if self.cam is not None else self.FP_REF
        return self.cam_w * math.sqrt(self.FP_REF / float(max(n, 1)))

    # peek turns: turn in place, look, turn back to North (29 Sep angle sweep:
    # 90 deg 4.8 s, 180 deg 6.8 s each way) plus one more set of scans
    PEEK_S = {90.0: 2 * 4.8 + 2.5, 270.0: 2 * 4.8 + 2.5, 180.0: 2 * 6.8 + 2.5}
    END_UNCERT = 75.0   # mm: look points keep clear of a mapped wall's ends by this much more
    TURN_R = 150.0      # mm: the body's corners sweep this far from the wheel centre
                        # (front corner sqrt(75^2 + 120.65^2) = 142)

    def turn_ok(self, x, y, slack=0.0):
        """Room to turn in place: no mapped wall within TURN_R of the wheel centre
        (a circle — the body's corners sweep a circle, not a square: 22 Oct tags5,
        the 13.5 x 14 in bay west of the x35 wall failed the old square test
        everywhere, so its South peek was never planned and the run stopped)
        and no LiDAR return close in."""
        R = self.TURN_R - slack     # slack: the robot stops within ~15 mm of a planned spot
        m = self.m
        if x - R < 15.0 or y - R < 15.0 or x + R > m.W - 15.0 or y + R > m.L - 15.0:
            return False
        for r in m.wall_rects():
            dx = max(r[0] - x, 0.0, x - r[2])
            dy = max(r[1] - y, 0.0, y - r[3])
            if dx * dx + dy * dy < R * R:
                return False
        router = em.MapRouter(m, self.margin)
        h = 0.72 * R          # box inside the circle
        if router.any_hit((x - h, y - h, x + h, y + h), pad=0.0):
            return False
        # any LiDAR returns at all inside the circle (any_hit forgives returns
        # within 60 mm of a mapped wall's end — a wall mapped short then hides its
        # own end: sim, explorer v1.4 seed 2), unless the robot stood there
        c = m.cell
        i0, j0 = m.ij(x - R, y - R)
        i1, j1 = m.ij(x + R, y + R)
        for j in range(max(0, j0), min(m.ny - 1, j1) + 1):
            for i in range(max(0, i0), min(m.nx - 1, i1) + 1):
                cx, cy = (i + 0.5) * c, (j + 0.5) * c
                if (cx - x) ** 2 + (cy - y) ** 2 > (R - 5.0) ** 2 or m.stood[j][i]:
                    continue
                # near returns: 2 are enough. Far returns only where they outweigh
                # the beams that crossed the cell (22 Oct tags6: a few far hits east
                # of (39.8, 28.4), crossed 100-260 times, refused every turn there,
                # so the South peek into the y14-21 bay was never possible)
                h = m.hit[j][i] + m.fhit[j][i]
                if (m.hit[j][i] >= 2 or (h >= 2 and h >= m.HIT_FRAC * (h + m.free[j][i]))) and \
                        not m.in_tag_zone(cx, cy):
                    return False
        return True

    def turn_spot(self, x, y, reach=60.0, step=20.0):
        """(x, y) if the robot can turn there, else the nearest point within
        `reach` where it can (and can stand), else None."""
        if self.turn_ok(x, y):
            return (x, y)
        best = None
        k = int(reach // step)
        for i in range(-k, k + 1):
            for j in range(-k, k + 1):
                if i == 0 and j == 0:
                    continue
                px, py = x + i * step, y + j * step
                dd = abs(i) + abs(j)
                if best is not None and dd >= best[0]:
                    continue
                if self.turn_ok(px, py) and self.target_ok(px, py) and \
                        not self.m.blocked(em.body_box(px, py, px, py), self.margin + 20.0, unknown_blocks=False) and \
                        em.MapRouter(self.m, self.margin).unseen_frac(em.body_box(px, py, px, py)) <= 0.02:
                    best = (dd, (px, py))
        return None if best is None else best[1]

    # --------------------------------------------------------------- decision
    def next_target(self, pose, exclude=()):
        """Best place for the next look, or None. pose = (x, y)."""
        known, opaque = self._grids()
        dist, s0, xs, ys = self.reachable((pose[0], pose[1]))
        cands = []
        n_eval = 0
        pv = self._path_values(dist)
        # a peek from where the robot already stands (no drive, no North look).
        # Until v1.5 a peek only came bundled with a new look point, and the spot
        # just looked from is skipped — so the robot never turned round where it
        # stood (22 Oct tags6: at (39.8, 28.4) a South peek would have seen the
        # x35-46.6 / y14-21 pocket; nothing else can, and it was never searched)
        here = (pose[0], pose[1])
        if self.peeks and self.turn_ok(here[0], here[1], slack=15.0) and \
                not any(abs(here[0] - nx_) + abs(here[1] - ny_) < 200.0 for nx_, ny_ in self.no_peek):
            for hd, extra in self.PEEK_S.items():
                s2 = set()
                g2 = self.gain(here[0], here[1], known, opaque, s2, heading=hd)
                if g2 < self.min_gain or g2 / extra < self.min_rate:
                    continue
                cands.append((g2 / extra ** self.time_power, here, g2, extra, 0.0, hd, s2, True))
        for (x, y), d in dist.items():
            i, j = xs.index(x), ys.index(y)
            if (i % self.sample or j % self.sample) and (x, y) != (pose[0], pose[1]):
                continue
            if d < 40.0:
                continue            # where it stands: it has just looked from here
            if any(abs(x - ex) + abs(y - ey) < 60.0 for ex, ey in exclude):
                continue
            if not self.target_ok(x, y):
                continue
            n_eval += 1
            seen = set()
            g = self.gain(x, y, known, opaque, seen) + self.PATH_W * pv.get((x, y), 0.0)
            t = self.look_s + d / self.speed + 2 * self.move_s
            opts = [(g, t, 0.0, seen, (x, y))]
            if self.peeks and not any(abs(x - nx_) + abs(y - ny_) < 200.0 for nx_, ny_ in self.no_peek):
                ts = self.turn_spot(x, y)
                if ts is not None and ts != (x, y) and any(abs(ts[0] - ex) + abs(ts[1] - ey) < 60.0 for ex, ey in exclude):
                    ts = None           # the shifted turn spot already failed (sim: chosen again and again)
                if ts is not None:
                    tx_, ty_ = ts
                    sp = set()
                    gp = self.gain(tx_, ty_, known, opaque, sp) if ts != (x, y) else g
                    if ts == (x, y):
                        sp = seen
                    tp = t + (abs(tx_ - x) + abs(ty_ - y)) / self.speed
                    for hd, extra in self.PEEK_S.items():
                        s2 = set(sp)
                        g2 = self.gain(tx_, ty_, known, opaque, s2, heading=hd)
                        opts.append((gp + g2, tp + extra, hd, s2, ts))
            for gg, tt, hd, ss, xy in opts:
                if gg < self.min_gain or (hd and gg - g < self.min_gain):
                    continue
                if gg / tt < self.min_rate:
                    continue        # not worth the time: a few slivers behind walls
                                    # or behind the start (sim: 230 cells, 89 s away)
                sc = gg / tt ** self.time_power
                cands.append((sc, xy, gg, tt, d, hd, ss, False))
        best = None
        if cands:
            cands.sort(key=lambda c: -c[0])
            best = cands[0]
            if self.lookahead:
                # two-step look-ahead: a small gain close by can be worth taking
                # first if the big one is still there afterwards (sim: the SE pocket
                # beside HOME was skipped for the open table, and coming back for it
                # at the end cost 60 s)
                pool = cands[:40]
                best_pair = None
                for A in cands[:self.lookahead]:
                    pair = A[2] / A[3]
                    for B in pool:
                        if B[1] == A[1]:
                            continue
                        gB = 0.0 if B[7] else self.gain(B[1][0], B[1][1], known, opaque, set(A[6]))
                        if B[5]:
                            gB += self.gain(B[1][0], B[1][1], known, opaque, set(A[6]) | set(), heading=B[5])
                        tAB = (self.look_s + (abs(B[1][0] - A[1][0]) + abs(B[1][1] - A[1][1])) * 1.2 / self.speed
                               + 2 * self.move_s + (self.PEEK_S[B[5]] if B[5] else 0.0))
                        pair = max(pair, (A[2] + gB) / (A[3] + tAB))
                    if best_pair is None or pair > best_pair[0]:
                        best_pair = (pair, A)
                best = best_pair[1]
            # a peek from where it stands costs only the turn now, but a trip back
            # later (sim: 4.3 m from where the run ends). Take it if it pays at
            # least HERE_FRAC of the best rate (same idea as corner_stop)
            P = self._pocket
            hs = [c for c in cands if c[7] and P is not None and
                  sum(1 for q in c[6] if len(q) == 3 and P[q[2]][q[1]]) >= self.HERE_POCKET]
            if hs and not best[7]:
                h = max(hs, key=lambda c: c[2] / c[3])
                if h[2] / h[3] >= self.HERE_FRAC * best[2] / best[3]:
                    best = h
        unk = sum(1 for row in known for v in row if not v)
        self.last = dict(n_reach=len(dist), n_eval=n_eval, unknown=unk,
                         best=None if best is None else dict(xy=best[1], gain=best[2], t=best[3], d=best[4],
                                                             peek=best[5], here=best[7]))
        self.peek = None if best is None else best[5]
        return None if best is None else best[1]

    # ------------------------------------------------------------ tour phase
    # Greedy one-look-at-a-time leaves small bays behind and comes back for them
    # too late (sim, competition layout 22 Oct: the SE bay T1 and the west strip
    # T3 were never in camera view; with 300 s the robot set off for the SE bay at
    # 272 s, 5 m away). In the tour phase the explorer picks a SET of stops that
    # covers the unseen floor worth covering, orders them into one short route,
    # trims it to the time left, and drives to the first stop; it re-plans at
    # every stop.
    TOUR_MIN_VALUE = 40.0     # weighted cells a stop must add to join the tour
    TOUR_HOP_MM = 700.0       # a long drive stops for a look about this often

    def _travel_s(self, d):
        return d / self.speed + 2 * self.move_s + self.look_s * int(d / self.TOUR_HOP_MM)

    def tour_target(self, pose, t_left, exclude=()):
        """First stop of the planned tour, or None. Sets self.last / self.peek like
        next_target, plus self.tour (the whole planned tour, for printing)."""
        known, opaque = self._grids()
        ok = {}
        dist, s0, xs, ys = self.reachable((pose[0], pose[1]), ok)
        here = (pose[0], pose[1])

        def value(items):
            return sum(self._cam_weight() * (self.pocket_w if (self._pocket is not None and self._pocket[q[2]][q[1]]) else 1.0)
                       if len(q) == 3 else 1.0 for q in items)

        # candidate stops: (point, heading) -> items (LiDAR cells, ("c", i, j) camera cells)
        cands = []
        for (x, y), d in dist.items():
            i, j = xs.index(x), ys.index(y)
            is_here = abs(x - here[0]) + abs(y - here[1]) < 40.0
            if (i % self.sample or j % self.sample) and not is_here:
                continue
            if not is_here and any(abs(x - ex) + abs(y - ey) < 60.0 for ex, ey in exclude):
                continue
            if not is_here and not self.target_ok(x, y):
                continue
            sN = set()
            if not is_here:
                self.gain(x, y, known, opaque, sN)
            opts = [(0.0, sN, self.look_s if not is_here else 0.0)]
            if self.peeks and not any(abs(x - nx_) + abs(y - ny_) < 200.0 for nx_, ny_ in self.no_peek) \
                    and self.turn_ok(x, y, slack=15.0 if is_here else 0.0):
                for hd, extra in self.PEEK_S.items():
                    s2 = set(sN)
                    self.gain(x, y, known, opaque, s2, heading=hd)
                    opts.append((hd, s2, (self.look_s if not is_here else 0.0) + extra))
            for hd, items, cost in opts:
                if cost <= 0 or value(items) < self.TOUR_MIN_VALUE:
                    continue
                cands.append(dict(xy=(x, y), hd=hd, items=items, cost=cost, here=is_here))
        if not cands:
            self.last = dict(n_reach=len(dist), n_eval=0, unknown=0, best=None)
            self.tour, self.peek = [], None
            return None
        # weighted set cover, lazy greedy: value per (view cost + a share of travel
        # from the robot, so far-off stops must be worth more)
        heap = []
        for k, c in enumerate(cands):
            d0 = dist[c["xy"]]
            c["d0"] = d0
            heapq.heappush(heap, (-value(c["items"]) / (c["cost"] + 0.3 * self._travel_s(d0)), k))
        covered = set()
        chosen = []
        used_pts = set()
        while heap and len(chosen) < 25:
            negr, k = heapq.heappop(heap)
            c = cands[k]
            if c["xy"] in used_pts:
                continue
            v = value(c["items"] - covered)
            r = v / (c["cost"] + 0.3 * self._travel_s(c["d0"]))
            if heap and r < -heap[0][0] - 1e-9:
                heapq.heappush(heap, (-r, k))      # stale bound: re-insert
                continue
            if v < self.TOUR_MIN_VALUE:
                break
            c["v"] = v
            chosen.append(c)
            used_pts.add(c["xy"])
            covered |= c["items"]
        if not chosen:
            self.last = dict(n_reach=len(dist), n_eval=len(cands), unknown=0, best=None)
            self.tour, self.peek = [], None
            return None
        # travel between stops: Dijkstra from each chosen stop on the same lattice
        D = {}
        for c in chosen:
            dd, _, _, _ = self.reachable(c["xy"], ok)
            D[c["xy"]] = dd

        def dij(a, b):
            if a == here:
                return dist.get(b, 1e9)
            return D[a].get(b, 1e9)
        # order: nearest neighbour from the robot, then 2-opt (open path)
        left = list(chosen)
        order = []
        cur = here
        while left:
            nxt = min(left, key=lambda c: dij(cur, c["xy"]))
            order.append(nxt)
            left.remove(nxt)
            cur = nxt["xy"]

        def path_len(od):
            t, p = 0.0, here
            for c in od:
                t += self._travel_s(dij(p, c["xy"])) + c["cost"]
                p = c["xy"]
            return t
        improved = True
        while improved and len(order) > 2:
            improved = False
            base = path_len(order)
            for a in range(len(order) - 1):
                for b in range(a + 1, len(order)):
                    od = order[:a] + order[a:b + 1][::-1] + order[b + 1:]
                    t = path_len(od)
                    if t < base - 0.5:
                        order, base, improved = od, t, True
        # trim to the time left: drop the stop that saves the most time per value
        while len(order) > 1 and path_len(order) > t_left:
            best_k, best_r = None, None
            T = path_len(order)
            for k in range(len(order)):
                saved = T - path_len(order[:k] + order[k + 1:])
                r = order[k]["v"] / max(saved, 0.1)
                if best_r is None or r < best_r:
                    best_k, best_r = k, r
            order.pop(best_k)
        first = order[0]
        self.tour = [(c["xy"], c["hd"], round(c["v"])) for c in order]
        t1 = self._travel_s(dij(here, first["xy"])) + first["cost"]
        self.last = dict(n_reach=len(dist), n_eval=len(cands), unknown=0,
                         best=dict(xy=first["xy"], gain=first["v"], t=t1, d=dij(here, first["xy"]),
                                   peek=first["hd"], here=first["here"]), tour_s=path_len(order))
        self.peek = first["hd"]
        return first["xy"]

    def corner_stop(self, start, moves, rate, min_gain=150.0):
        """The robot stops at every corner of a route anyway. If a look at one of
        them would add enough (gain/look time at least half `rate`, the chosen target's
        rate), cut the drive there and look. (Sim: HOME -> (28, 21) went by way of
        (28, 7), from where the two pockets east of the x35 wall are in view; they
        were never seen.) Returns the moves to drive."""
        self.corner_peek = None
        if len(moves) < 2:
            return moves
        known, opaque = self._grids()
        x, y = start
        for k, (key, mm) in enumerate(moves[:-1]):
            dx, dy = em.DELTA[key]
            x, y = x + dx * mm, y + dy * mm
            sN = set()
            g = self.gain(x, y, known, opaque, sN)
            best = (g / self.look_s, g, 0.0)
            # ...or a look plus a peek there (v1.7, sim competition layout: HOME ->
            # (35, 26) turns at (28, 7), from where an East peek shows the SE bay
            # T1, which was otherwise never seen)
            if self.peeks and self.turn_ok(x, y) and \
                    not any(abs(x - nx_) + abs(y - ny_) < 200.0 for nx_, ny_ in self.no_peek):
                for hd, extra in self.PEEK_S.items():
                    g2 = g + self.gain(x, y, known, opaque, set(sN), heading=hd)
                    r2 = g2 / (self.look_s + extra)
                    if g2 - g >= min_gain and r2 > best[0]:
                        best = (r2, g2, hd)
            if best[1] >= min_gain and best[0] >= 0.5 * rate:
                self.corner_peek = (x, y, best[2]) if best[2] else None
                return moves[:k + 1]
        return moves

    def peek_gain(self, xy, heading):
        """Unseen cells a peek from where the robot now stands would still add."""
        if not heading:
            return 0.0
        known, opaque = self._grids()
        return self.gain(xy[0], xy[1], known, opaque, heading=heading)

    def target_ok(self, x, y):
        """A look point must be somewhere the robot can really stand: no LiDAR
        return of any kind (near or far, not yet a mapped wall) under or next to
        the body, and the body over floor already seen. (Sim, explorer v1: a
        target picked 30 mm short of a wall seen only from 800 mm away — far
        returns, no face yet — drove the robot into it.)"""
        r = em.MapRouter(self.m, self.margin)
        bx = em.body_box(x, y, x, y)
        if r.any_hit(bx, pad=self.margin):
            return False
        # a mapped wall's END is the least certain part of it (seen short by up
        # to ~75 mm: sim 22 Oct, the off-grid x14 wall end; the planner forgives
        # returns within 60 mm of an end) — don't stand just past one
        e, mg = self.END_UNCERT, self.margin
        for wr in self.m.wall_rects():
            if wr[2] - wr[0] < wr[3] - wr[1]:          # N-S wall: ends are its y ends
                ext = (wr[0], wr[1] - e, wr[2], wr[3] + e)
            else:
                ext = (wr[0] - e, wr[1], wr[2] + e, wr[3])
            if bx[0] < ext[2] + mg and bx[2] > ext[0] - mg and bx[1] < ext[3] + mg and bx[3] > ext[1] - mg:
                return False
        return r.unseen_frac(r.check_box("W", x, y)) <= 0.05

    def target_gain(self, xy, peek=None):
        """Gain still left at a chosen target (its North look plus its peek)."""
        known, opaque = self._grids()
        seen = set()
        g = self.gain(xy[0], xy[1], known, opaque, seen)
        if peek:
            g += self.gain(xy[0], xy[1], known, opaque, seen, heading=peek)
        return g
