"""Simulated surveys with the robot's own code:  python3 survey_sim.py [runs]

Everything that was measured on the robot is in it: wheel slip, the strafe skew,
gyro drift, LiDAR noise and its blind rear, the camera's view and its delay.
The localiser is the real one. Hitting a wall is counted.
"""
import math
import os
import random
import sys
import time
from collections import deque

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from aruco_nav import tracker as T                          # noqa: E402
from aruco_nav.survey import Survey                         # noqa: E402

IN = 25.4
# walls on Tom's table, read off the 20 Dec 2026 map (centre lines, inches)
TABLE = [(0, 21, 21, 21), (0, 35, 35, 35), (35, 35, 35, 49), (35, 14, 46.75, 14), (35, 14, 35, 21), (0, 56, 7, 56),
         (21, 63, 46.75, 63), (21, 49, 21, 70), (14, 70, 21, 70), (14, 70, 14, 81), (34, 63, 34, 77),
         (28, 88.6, 28, 93.12)]
TAGS = [{1: (6.1, 28.1), 2: (39.9, 7.0), 3: (10.9, 62.3), 4: (39.4, 85.2)},        # 6 Dec
        {1: (38.9, 6.9), 2: (6.2, 27.3), 3: (5.1, 42.8), 4: (39.7, 72.4)}]         # 19 Dec


class World:
    def __init__(self, walls, w=46.75, l=93.12, off=0.0, rnd=random):
        self.W, self.L = w * IN, l * IN
        self.rects = []
        for x1, y1, x2, y2 in walls:
            dx, dy = rnd.uniform(-off, off), rnd.uniform(-off, off)
            self.rects.append((min(x1, x2) * IN - 6.35 + dx, min(y1, y2) * IN - 6.35 + dy,
                               max(x1, x2) * IN + 6.35 + dx, max(y1, y2) * IN + 6.35 + dy))
        self.all = np.array(self.rects + [(-99, -99, 0, self.L + 99), (self.W, -99, self.W + 99, self.L + 99),
                                          (-99, -99, self.W + 99, 0), (-99, self.L, self.W + 99, self.L + 99)])

    def rays(self, ox, oy, dx, dy):
        dx, dy = np.where(abs(dx) < 1e-9, 1e-9, dx), np.where(abs(dy) < 1e-9, 1e-9, dy)
        best = np.full(len(dx), 9e9)
        for xa, ya, xb, yb in self.all:
            t1, t2, t3, t4 = (xa - ox) / dx, (xb - ox) / dx, (ya - oy) / dy, (yb - oy) / dy
            lo = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
            hi = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
            k = (hi >= lo) & (lo > 0) & (lo < best)
            best[k] = lo[k]
        return best

    def clearance(self, x, y, yaw):
        """Gap between the body outline and the nearest wall, below 0 when it is in one."""
        c, s = math.cos(yaw), math.sin(yaw)
        f = np.concatenate([np.linspace(-95.25, 120.65, 9)] * 2 + [np.full(7, -95.25), np.full(7, 120.65)])
        l = np.concatenate([np.full(9, 75.0), np.full(9, -75.0)] + [np.linspace(-75, 75, 7)] * 2)
        px, py = x + c * f - s * l, y + s * f + c * l
        R = self.all
        ddx = np.maximum(R[:, 0][:, None] - px, px - R[:, 2][:, None])
        ddy = np.maximum(R[:, 1][:, None] - py, py - R[:, 3][:, None])
        d = np.where((ddx < 0) & (ddy < 0), np.maximum(ddx, ddy),
                     np.hypot(np.maximum(ddx, 0), np.maximum(ddy, 0)))
        return float(d.min())


def blocks_view(world, cx, cy, tx, ty):
    """Does a 2 in wall hide any part of a tag at (tx, ty) from the camera at 105 mm?"""
    for ex, ey in ((-24, -24), (24, -24), (-24, 24), (24, 24)):
        px, py = tx + ex, ty + ey
        for u in np.linspace(1 - 50.8 / 105.0, 0.995, 30):
            x, y = cx + (px - cx) * u, cy + (py - cy) * u
            for a, b, c, d in world.rects:
                if a < x < c and b < y < d:
                    return True
    return False


def simulate(world, tags, seed=0, plan_s=0.6, fps=6.0, limit=300.0, read=0.85, log=None, plan_lag=0.0, make=None, floor=0.3,
             **kw):
    rnd, nr = random.Random(seed), np.random.default_rng(seed)
    home = (171.5, 184.15, math.pi / 2)
    cfg = T.table_cfg('test', world.W / IN, world.L / IN)
    trk, sv = T.Tracker(cfg), (make or Survey)(world.W, world.L, home, **kw)
    sv.lag = plan_lag or None
    x, y, yaw = home[0] + rnd.uniform(-8, 8), home[1] + rnd.uniform(-8, 8), home[2] + math.radians(rnd.uniform(-2, 2))
    ox = oy = oa = 0.0
    kf, kl, creep = 1 + rnd.uniform(-.04, .04), 1 + rnd.uniform(-.06, .06), rnd.uniform(-.04, .04)
    drift, skew_l, skew_r = math.radians(rnd.uniform(-.03, .03)), math.radians(17), math.radians(33)
    trk.add_odom(0, 0, 0, 0)
    trk.set_pose((home[0] / 1000, home[1] / 1000, home[2]))
    dt, t, v, wait = 0.01, 0.0, [0.0] * 3, deque([(0.0, 0.0, 0.0)] * 8)      # 80 ms command delay
    hist, pics, n, hits, gap, plan_at, path = deque(maxlen=60), [], 0, 0, 999.0, None, []
    tile = np.array([(i, x_, y_) for i, (x_, y_) in tags.items()], float) * (1, IN, IN)
    err, think_s, want = [], [], (0.0, 0.0, 0.0)
    angs = -math.pi + np.arange(504) * 2 * math.pi / 504
    blind = (np.degrees(angs) > 120) | (np.degrees(angs) < -116)
    sv_mask, touching, late = sv.view.mask, False, None
    while t < limit and sv.state != 'done':
        n, t = n + 1, t + dt
        wait.append(want)
        c_ = wait.popleft()
        for i, (acc, brake) in enumerate(((300, 600), (300, 600), (3.0, 6.0))):
            a = (brake if abs(c_[i]) < abs(v[i]) else acc) * dt
            v[i] = min(c_[i], v[i] + a) if c_[i] > v[i] else max(c_[i], v[i] - a)
        f, l = v[0] * dt, v[1] * dt
        w = v[2] * dt + (l / 1000 * skew_l if l > 0 else -l / 1000 * -skew_r)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, yaw = x + c * f - s * l, y + s * f + c * l, yaw + w
        hist.append((t, x, y, yaw))
        oa += w + drift * dt
        f2, l2 = f * kf + creep * l, l * kl
        ox, oy = ox + (math.cos(oa) * f2 - math.sin(oa) * l2) / 1000, oy + (math.sin(oa) * f2 + math.cos(oa) * l2) / 1000
        if n % 4 == 0:
            trk.add_odom(t, ox, oy, oa)
        if n % 5 == 0:
            p = trk.pose()
            sv.add_pose(t, p[0] * 1000, p[1] * 1000, p[2])
            f_, l_, w_ = sv.step()
            want = (f_, l_, w_)
            g = world.clearance(x, y, yaw)
            gap = min(gap, g)
            if g < 0 and not touching:
                hits += 1
            touching = g < 0
            path.append((t, x, y, yaw))
            err.append(math.hypot(p[0] * 1000 - x, p[1] * 1000 - y))
        if n % 10 == 0:
            H = np.array(hist)
            tt = t - .1 * (1 - np.mod(angs - math.pi / 2, 2 * math.pi) / (2 * math.pi))
            P = [np.interp(tt, H[:, 0], H[:, k]) for k in (1, 2, 3)]
            an = P[2] + angs
            d = world.rays(P[0] + 82.55 * np.cos(P[2]), P[1] + 82.55 * np.sin(P[2]), np.cos(an), np.sin(an))
            d = d + nr.normal(0, 5, 504)
            d[blind | (d < 60) | ((d > 1000) & (nr.random(504) < .4))] = np.inf
            # the black floor, seen at a shallow angle: 525-600 mm ahead (race at HOME, 30 Dec)
            fl = (np.abs(angs) < math.radians(70)) & (d > 620) & (nr.random(504) < floor)
            d[fl] = nr.uniform(525, 600, int(fl.sum()))
            for nm, (px, py, pa) in T.TOF.items():
                c, s = math.cos(yaw), math.sin(yaw)
                r = world.rays(x + (c * px - s * py) * 1000, y + (s * px + c * py) * 1000,
                               np.array([math.cos(yaw + pa)]), np.array([math.sin(yaw + pa)]))[0] + nr.normal(0, 3)
                r = r / 1000 if r < 300 else math.inf
                trk.add_tof(nm, t, r)
                sv.add_tof(nm, t, r)
            trk.add_turn(t, d / 1000, -math.pi, 2 * math.pi / 504)
            sv.add_turn(t, d / 1000, -math.pi, 2 * math.pi / 504)
        if n % int(100 / fps) == 0:                                 # a picture, 0.2 s late
            found, c, s = [], math.cos(yaw), math.sin(yaw)
            if abs(v[2]) < 0.35:
                for tid, tx, ty in tile:
                    fw, lf = c * (tx - x) + s * (ty - y), -s * (tx - x) + c * (ty - y)
                    i, j = int(fw // 10), int(lf // 10) + sv.view.n
                    if 0 <= fw < 560 and 0 <= j < sv_mask.shape[1] and sv_mask[i, j] and rnd.random() < read \
                            and not blocks_view(world, x + 131 * c, y + 131 * s, tx, ty):
                        found.append((int(tid), fw + rnd.gauss(0, 4), lf + rnd.gauss(0, 4)))
            pics.append((t + 0.2, found))
        while pics and pics[0][0] <= t:
            sv.add_picture(*pics.pop(0))
        if sv.state == 'wait' and t > 1.5:
            sv.start()
        if late and t >= late[0]:           # a plan that took plan_lag to make arrives now
            if sv.state == late[1] and (sv.state != 'race' or sv.target is not None):
                sv.adopt(late[2])
            late = None
        if (plan_at is None or t >= plan_at) and late is None:
            t0 = time.time()
            st, sv.made = sv.state, None
            sv.think()
            think_s.append(time.time() - t0)
            if plan_lag and sv.state == st and sv.made is not None:
                late = (t + plan_lag, st, sv.made)
            plan_at = t + plan_s
        if log and n % 200 == 0:
            log(t, sv, (x, y, yaw))
    est = sv.tags.estimates()
    miss = [math.hypot(e['x'] - tags[i][0] * IN, e['y'] - tags[i][1] * IN) for i, e in est.items()]
    return dict(sv=sv, found=len(est), t_all=sv.t_all if sv.t_all is not None else limit, t_end=t, hits=hits, gap=gap,
                err=max(err), tag_err=max(miss, default=0), first={i: e['t_first'] - sv.t0 for i, e in est.items()},
                stops=sv.stops, why=sv.why, legs=sv.legs, unvisited=sorted(set(sv.visit) | set(sv.skipped)) if sv.t_tour is not None else [4],
                t_tour=sv.t_tour, path=path, think=think_s, home=math.hypot(x - home[0], y - home[1]),
                searched=float(sv.searched()))


def random_table(rnd, w=46.75, l=93.12):
    """Walls on the 7 in grid that leave every 14 in lane open."""
    walls, nx, ny = [], int(w // 14), int(l // 14)
    while len(walls) < rnd.randint(6, 9):
        if rnd.random() < .5:
            y, x = 14 * rnd.randint(1, ny) + 7 * rnd.randint(0, 0), 14 * rnd.randint(0, nx)
            c = (x, y, min(w, x + 7 * rnd.randint(1, 3)), y)
        else:
            x, y = 14 * rnd.randint(1, nx), 14 * rnd.randint(0, ny)
            c = (x, y, x, min(l, y + 7 * rnd.randint(1, 2)))
        if c[0] < 20 and c[1] < 20 and c[2] < 22 and c[3] < 22 or c[0] >= w - 3 or c[1] >= l - 3:
            continue
        walls.append(c)
    return walls


def random_tags(rnd, walls, w=46.75, l=93.12):
    out = {}
    while len(out) < 4:
        x, y = rnd.uniform(3.5, w - 3.5), rnd.uniform(3.5, l - 3.5)
        if x < 14 and y < 14 or any(abs(x - a) < 10 and abs(y - b) < 10 for a, b in out.values()):
            continue
        if any(a - 2 < x < c + 2 and b - 2 < y < d + 2 for a, b, c, d in walls):
            continue
        out[len(out) + 1] = (x, y)
    return out


def show(name, r):
    print('%-16s tour %s %s | found %d in %5.1f s  (first seen %s)  searched %3.0f %%  hits %d, closest %4.1f mm, stops %d, '
          'position err %2.0f, tag err %2.0f mm, back at %.0f mm, plan %.2f s  %s'
          % (name, 'to %.0f s' % r['t_tour'] if r['t_tour'] else '-', ' '.join('%s>%s %.0f' % (g['start'], g['end'], g['seconds']) for g in r['legs']) + (' MISSED %s' % r['unvisited'] if r['unvisited'] else ''), r['found'], r['t_all'], ' '.join('%d:%.0f' % q for q in sorted(r['first'].items())),
             100 * r['searched'], r['hits'], r['gap'], r['stops'], r['err'], r['tag_err'], r['home'],
             np.mean(r['think']), '' if r['found'] == 4 else r['why']), flush=True)


if __name__ == '__main__':
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 4
    for k in range(runs):
        g = random.Random(k)
        tags = TAGS[k] if k < 2 else random_tags(g, TABLE)
        show('your table %d' % k, simulate(World(TABLE, off=6.0, rnd=g), tags, seed=k))


def race(world, tags, survey, seed=0, **kw):
    """The race from a survey.json, on the same simulated table."""
    from aruco_nav.race import Race
    holder = {}

    def make(w, l, home, **k):
        r = Race(survey, home, **k)
        r.prepare()
        holder['r'] = r
        return r
    out = simulate(world, tags, seed=seed, make=make, limit=170.0, **kw)
    r = holder['r']
    out.update(race=r.result(), banked=r.banked, touches=r.touches, forecast=r.forecast(),
               true_touches=check_touches(out['path'], tags, r.touches, r.t0))
    return out


def check_touches(path, tags, touches, t0):
    """Was each counted touch really over the tag? (true position, true pose)"""
    P = np.array(path)
    ok = []
    for t, tid in touches:
        i = min(len(P) - 1, int(np.searchsorted(P[:, 0], t + t0)))
        _, x, y, a = P[i]
        tx, ty = tags[tid][0] * IN, tags[tid][1] * IN
        c, s = math.cos(a), math.sin(a)
        f, l = c * (tx - x) + s * (ty - y), -s * (tx - x) + c * (ty - y)
        # the tag is 2 in square: part of it under the body counts
        ok.append(-95.25 - 25.0 < f < 120.65 + 25.0 and abs(l) < 75.0 + 25.0)
    return ok


def show_race(name, r):
    f = r['forecast']
    print('%-14s banked %3d (forecast %d: %s) touches %s | end %s at %.0f s, hits %d, closest %.1f mm, stops %d, '
          'real touches %d/%d, back at %.0f mm' % (
              name, r['banked'], f[0], '>'.join(map(str, f[1])), ' '.join('%d@%.0f' % (t, s) for s, t in r['touches']),
              r['race']['why'], r['race']['seconds'] or -1, r['hits'], r['gap'], r['stops'],
              sum(r['true_touches']), len(r['true_touches']), r['home']), flush=True)
