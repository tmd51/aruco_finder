"""race.py - the 150 s race from a survey: plan the most points, drive, touch, bank.
No ROS in here, so the simulator runs exactly what the robot runs.

Rules (Tom, 18 Oct and 30 Dec 2026):
- tags 1, 2, 3, 4 are worth 1, 2, 5, 10. A touch = part of the robot over the tag,
  a 1 s pause and the LED.
- a tag scores again once a different tag, or HOME, was touched in between.
- points count only when the robot gets back to HOME; +3 for touching all four on a
  trip and then HOME.
- 150 s from leaving HOME. Points still out on the table at the end are lost.

Millimetres and radians in the table frame, as in survey_map.py.
"""
import math
import statistics

import numpy as np
from scipy import ndimage

from .planner import FRONT, HALF, REAR
from .survey import IN, VALUES, Survey
from .survey_map import LIDAR_X
from .tracker import wrap

HOME = 0


def best_plan(T, start, mask, t_left, values, dt=0.25):
    """The order of visits that banks the most points within t_left seconds.

    T: seconds from place i to place j (place 0 = HOME, then the tags), touch
    included. values: points per place (0 for HOME). mask: bits of the tags touched
    on this trip so far (for the +3). Returns (points, [places]); the list ends at
    HOME, or is empty when nothing more can be banked in time.
    """
    n, steps = len(T), int(t_left / dt)
    bits = [0] + [1 << (k - 1) for k in range(1, n)]
    full = sum(bits)
    layers = [dict() for _ in range(steps + 1)]
    layers[0][(start, mask)] = (0, None)
    best = (0, None, None)                  # points, step, state
    for s in range(steps + 1):
        for (i, m), (v, _) in layers[s].items():
            if i == HOME and m == 0 and s > 0 and v > best[0]:
                best = (v, s, (i, m))
            for j in range(n):
                if j == i or not math.isfinite(T[i][j]):
                    continue
                s2 = s + int(math.ceil(T[i][j] / dt))
                if s2 > steps:
                    continue
                if j == HOME:
                    g, m2 = (3 if m == full and full else 0), 0
                else:
                    g, m2 = values[j], m | bits[j]
                old = layers[s2].get((j, m2))
                if old is None or v + g > old[0]:
                    layers[s2][(j, m2)] = (v + g, (s, i, m))
    if best[1] is None:
        return 0, []
    out, s, key = [], best[1], best[2]
    while True:
        v, back = layers[s][key]
        if back is None:
            break
        out.append(key[0])
        s, key = back[0], (back[1], back[2])
    return best[0], out[::-1]


def drop_specks(wall, cell=20.0, keep_in=3.0):
    """Wall pieces smaller than keep_in inches each way and clear of the perimeter
    are dropped: walls on the 7 in grid are longer. A speck in the 30 Dec survey
    (floor seen while standing still) closed the east corridor."""
    lab, n = ndimage.label(wall, np.ones((3, 3), bool))
    out = wall.copy()
    lim = keep_in * IN / cell
    for k, sl in enumerate(ndimage.find_objects(lab), 1):
        h, w = sl[0].stop - sl[0].start, sl[1].stop - sl[1].start
        edge = sl[0].start == 0 or sl[1].start == 0 or sl[0].stop == wall.shape[0] or sl[1].stop == wall.shape[1]
        if max(h, w) < lim and not edge:
            out[lab == k] = False
    return out


class Race(Survey):
    def __init__(self, survey, home, race_s=150.0, margin_s=6.0, touch_s=1.0, scale=None, **kw):
        W, L = survey['table_mm']
        super().__init__(W, L, home, tour=False, go_home=True, **kw)
        rows = survey.get('seen') or survey['walls']
        g = np.array([[c for c in row] for row in rows])
        m = self.m
        wall = drop_specks(g == '#')
        m.hit[wall] = 50
        m.free[~wall & (g != '?')] = 5
        self.unseen = g == '?'
        self.specks = int((g == '#').sum() - wall.sum())
        self.ids = [t['id'] for t in sorted(survey['tags'], key=lambda e: e['id'])]
        self.pos = {t['id']: (t['x'], t['y']) for t in survey['tags']}
        m.tags = list(self.pos.values())
        self.values = [0] + [VALUES[i] for i in self.ids]
        self.race_s, self.margin, self.touch_s = race_s, margin_s, touch_s
        self.survey, self.scale_in = survey, scale
        self.T = None
        self.target = None                  # HOME or a tag id
        self.last, self.mask, self.trip, self.banked = HOME, 0, 0, 0
        self.touches, self.banks, self.pause_until = [], [], None
        self.plan_pts, self.route = 0, []
        self.need_plan = True

    def add_turn(self, t_end, ranges, angle_min, step, turn_s=0.1):
        """The survey's map is the one to trust: the live LiDAR only guards the
        robot (in_the_way) and is not added to the map. Standing still at HOME it
        saw the floor at 525-600 mm and walled itself in (30 Dec)."""
        r = np.asarray(ranges, float) * 1000.0
        th = angle_min + np.arange(len(r)) * step
        good = np.isfinite(r)
        self.scan = (t_end, LIDAR_X + r[good] * np.cos(th[good]), r[good] * np.sin(th[good]))
        if len(self.poses) >= 2:
            _, x, y, a = self.poses[-1]
            self.m.stand(x, y, a)

    # ---- before the start -------------------------------------------------
    def place_state(self, plans):
        return {t: self.planner.state(p.goal) for t, p in plans.items()}

    def plan_walls(self):
        w = self.m.walls()
        return w | self.unseen, w

    def prepare(self):
        """Seconds between every pair of places, on the survey's map. Slow (a few
        seconds on the Pi): done before the start signal."""
        walls, plain = self.plan_walls()
        known = self.m.known() | self.unseen
        home = (self.home[0], self.home[1], 1)
        n = len(self.ids) + 1
        C = [[math.inf] * n for _ in range(n)]
        tags = {t: self.pos[t] for t in self.ids}
        plans, _ = self.planner.to_tags(walls, known, home, tags, self.home)
        if len(plans) < len(tags):          # never-seen floor shut a tag off: allow it
            more, _ = self.planner.to_tags(plain, known, home, {t: tags[t] for t in tags if t not in plans},
                                           self.home)
            plans.update(more)
        stand = self.place_state(plans)
        for t, p in plans.items():
            C[0][self.ids.index(t) + 1] = p.time
        for a in self.ids:
            if a not in stand:
                continue
            x, y, h = stand[a]
            out, home_s = self.planner.to_tags(walls, known, (x, y, h), {t: tags[t] for t in self.ids if t != a},
                                               self.home)
            for t, p in out.items():
                C[self.ids.index(a) + 1][self.ids.index(t) + 1] = p.time
            C[self.ids.index(a) + 1][0] = home_s
        self.C, self.stand = C, stand
        self.scale = self.scale_in or self.measured_scale()
        self.T = [[c * self.scale + (self.touch_s + 0.6 if j else 0.8) for j, c in enumerate(row)] for row in C]
        return self.T

    def measured_scale(self):
        """Planner seconds -> real seconds, from the legs the survey's tour drove."""
        same = self.survey.get('speeds_mm_s') in (None, [round(v, 1) for v in self.v[:3]])
        r = []
        for g in self.survey.get('legs', []):
            if not same or g['start'] == 'search':
                continue
            i = 0 if g['start'] == 'HOME' else self.ids.index(g['start']) + 1 if g['start'] in self.ids else None
            j = 0 if g['end'] == 'HOME' else self.ids.index(g['end']) + 1 if g['end'] in self.ids else None
            if i is None or j is None or not math.isfinite(self.C[i][j]) or self.C[i][j] < 3.0:
                continue
            r.append(g['seconds'] / self.C[i][j])
        self.scale_from = len(r)
        return min(2.0, max(0.8, statistics.median(r))) if r else 1.15

    def forecast(self):
        """The plan from HOME, before the start: (points, [tag ids and 'HOME'])."""
        pts, route = best_plan(self.T, HOME, 0, self.race_s - self.margin, self.values)
        return pts, [self.name(p) for p in route]

    def name(self, p):
        return 'HOME' if p == HOME else self.ids[p - 1]

    # ---- the race -----------------------------------------------------------
    def start(self):
        self.t0, self.state = self.poses[-1][0], 'race'
        self.event('go', None)

    def left(self):
        return self.race_s - self.elapsed()

    def choose(self):
        """Next place from where it stands now."""
        pts, route = best_plan(self.T, self.last, self.mask, max(0.0, self.left() - self.margin), self.values)
        self.plan_pts, self.route = pts, [self.name(p) for p in route]
        if not route:
            return 'HOME' if self.last != HOME else None
        return self.route[0]

    def think(self):
        if self.state != 'race':
            return self.state != 'done'
        if self.need_plan:
            self.need_plan = False
            nxt = self.choose()
            with self.lock:
                self.target, self.planner.goal = nxt, None
            if nxt is None:
                self.finish_race('nothing more can be banked in time')
                return False
            self.event('next', nxt)
        if self.watch():
            return True
        walls, plain = self.plan_walls()
        known = self.m.known() | self.unseen
        start = self.begin_from()
        if self.target == 'HOME':
            plan = self.planner.go_to(walls, known, start, self.home[0], self.home[1], 1) or \
                self.planner.go_to(plain, known, start, self.home[0], self.home[1], 1)
        else:
            p = {self.target: self.pos[self.target]}
            got, _ = self.planner.to_tags(walls, known, start, p, self.home)
            if self.target not in got:
                got, _ = self.planner.to_tags(plain, known, start, p, self.home)
            plan = got.get(self.target)
            # can it still touch this one and get HOME from it in time? If not, HOME now
            back = self.T[self.ids.index(self.target) + 1][HOME]
            if plan is not None and plan.time * self.scale + self.touch_s + back > self.left():
                # and the plan should not choose this leg again at that price
                j = self.ids.index(self.target) + 1
                self.T[self.last][j] = max(self.T[self.last][j], plan.time * self.scale + self.touch_s)
                self.event('divert', 'HOME: no time for tag %s' % self.target)
                with self.lock:
                    self.target = 'HOME'
                return True
        if plan is None:
            self.no_route()
            return True
        self.lost_t = None
        if self.state == 'race' and self.lag is None:
            self.adopt(plan)
        self.made = plan                    # (the simulator hands it over late)
        return True

    def no_route(self):
        """No route from here: its own stop marks are the usual reason (simulation,
        30 Dec: it stood still for 100 s). Forget them, then give up on that tag."""
        now = self.poses[-1][0]
        if self.lost_t is None:
            self.lost_t = now
        elif now - self.lost_t > 1.0 and (self.m.block.any() or self.m.noturn.any()):
            self.m.block[:] = False
            self.m.noturn[:] = False
        elif now - self.lost_t > 4.0 and self.target not in (None, 'HOME'):
            self.event('stop', 'no way to tag %s from here, choosing again' % self.target)
            self.T[self.last][self.ids.index(self.target) + 1] = math.inf
            self.lost_t, self.need_plan = None, True

    def watch(self):
        """Standing still with somewhere to go: clear the marks, then choose again."""
        _, x, y, _ = self.poses[-1]
        now = self.poses[-1][0]
        if self.pause_until is not None or self.still is None or math.hypot(x - self.still[1], y - self.still[2]) > 20.0:
            self.still = (now, x, y)
            return False
        if now - self.still[0] > 4.0 and (self.m.block.any() or self.m.noturn.any()):
            self.m.block[:] = False
            self.m.noturn[:] = False
        if now - self.still[0] > 8.0 and self.target not in (None, 'HOME'):
            self.event('stop', 'not getting to tag %s, choosing again' % self.target)
            self.T[self.last][self.ids.index(self.target) + 1] = math.inf
            self.still, self.need_plan = None, True
            return True
        return False

    def arrived(self):
        if self.state != 'race':
            return False
        now = self.poses[-1][0]
        if self.left() <= 0.0:
            self.finish_race('150 s are up')
            return True
        if self.pause_until is not None:
            if now < self.pause_until:
                return True
            self.pause_until = None
        _, x, y, a = self.poses[-1]
        if self.target == 'HOME':
            if math.hypot(x - self.home[0], y - self.home[1]) < 40.0 and abs(wrap(a - math.pi / 2.0)) < 0.2:
                got = self.trip + (3 if self.mask == 15 else 0)
                self.banked += got
                self.banks.append((round(self.elapsed(), 1), got))
                self.event('bank', got)
                self.last, self.mask, self.trip = HOME, 0, 0
                self.path, self.target, self.need_plan = [], None, True
                return True
            return False
        if self.target is None:
            return True                     # waiting for the next plan
        tx, ty = self.pos[self.target]
        c, s = math.cos(a), math.sin(a)
        f, l = c * (tx - x) + s * (ty - y), -s * (tx - x) + c * (ty - y)
        if -REAR + 8.0 < f < FRONT - 8.0 and abs(l) < HALF - 8.0:
            t = self.target
            self.trip += VALUES[t]
            self.mask |= 1 << (t - 1)
            self.last = self.ids.index(t) + 1
            self.touches.append((round(self.elapsed(), 1), t))
            self.event('touch', t)
            self.pause_until = now + self.touch_s
            self.path, self.target, self.need_plan = [], None, True
            return True
        return False

    def finish_race(self, why):
        self.why, self.t_all = why, self.elapsed()
        self.event('end', why)
        self.state, self.path = 'done', []

    def result(self):
        return dict(version='race-v1', why=self.why, seconds=self.t_all, banked=self.banked,
                    out_on_table=self.trip, touches=self.touches, banks=self.banks,
                    seconds_between=[[None if not math.isfinite(v) else round(v, 1) for v in row] for row in self.T],
                    places=['HOME'] + self.ids, scale=round(self.scale, 3), scale_from_legs=getattr(self, 'scale_from', 0),
                    events=[[round(t, 1), k, w] for t, k, w in self.events],
                    path=[[round(p[0] - self.t0, 2), round(p[1], 1), round(p[2], 1), round(p[3], 3)]
                          for p in self.track],
                    tags=[dict(id=t, x_in=round(self.pos[t][0] / IN, 2), y_in=round(self.pos[t][1] / IN, 2))
                          for t in self.ids])
