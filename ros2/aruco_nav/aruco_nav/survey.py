"""survey.py - the survey itself: map, search and steer. No ROS in here, so the
simulator (test/survey_sim.py) runs exactly what the robot runs.

Millimetres and radians in the table frame, as in survey_map.py.
"""
import math
import statistics
import threading
import time
from collections import deque

import numpy as np

from .planner import FRONT, HALF, REAR, Planner
from .survey_map import LIDAR_X, CamView, Cover, SurveyMap
from .tracker import SWEEP_START, wrap

IN = 25.4
VALUES = {1: 1, 2: 2, 3: 5, 4: 10}
QUARTER = math.pi / 2.0
SIDE = ('ahead', 'left', 'behind', 'right')


class Tags:
    """Sightings -> tag positions."""
    NEED = 3                                # different pictures

    def __init__(self, truth=None):
        self.seen, self.first = {}, {}

    def add(self, t, tid, x, y, rng, turning):
        if tid not in VALUES:
            return False
        self.seen.setdefault(tid, []).append((rng + (1000.0 if turning else 0.0), x, y, t))
        new = len(self.seen[tid]) == 1
        self.first.setdefault(tid, t)
        return new

    def estimates(self):
        out = {}
        for tid, s in sorted(self.seen.items()):
            if len(s) < self.NEED:
                continue
            use = sorted(s)[:max(5, len(s) // 2)]       # the nearest views are the most exact
            x, y = statistics.median(u[1] for u in use), statistics.median(u[2] for u in use)
            out[tid] = dict(id=tid, value=VALUES[tid], x=x, y=y, x_in=round(x / IN, 2), y_in=round(y / IN, 2),
                            pictures=len(s), t_first=self.first[tid],
                            spread=statistics.median(math.hypot(u[1] - x, u[2] - y) for u in use))
        return out


class Survey:
    def __init__(self, width, length, home, cam=None, budget_s=240.0, v_fwd=160.0, v_side=85.0, v_rev=95.0,
                 turn_rate=1.0, home_skip_in=14.0, cam_delay=0.2, go_home=True, say=print, tour=True):
        self.m = SurveyMap(width, length)
        self.view = CamView(self.m, cam)
        self.cover = Cover(self.m, self.view, home_skip_in * IN)
        self.planner = Planner(self.m, self.view, v_fwd, v_side, v_rev, home=home[:2])
        self.tags = Tags()
        self.v = (v_fwd, v_side, v_rev, v_side)
        self.turn_rate, self.delay, self.budget, self.go_home, self.say = turn_rate, cam_delay, budget_s, go_home, say
        self.home = home
        self.poses = deque(maxlen=600)      # (t, x, y, unwrapped yaw)
        self.track = []                     # every 0.25 s, for the record
        self.state = 'wait'                 # wait, search, tour, home, done
        self.tour, self.visit, self.legs, self.target, self.leg_t = tour, set(), [], None, None
        self.t_tour, self.still, self.skipped = None, None, []
        self.t0 = self.t_all = None
        self.plan, self.k, self.path = None, 0, []
        self.lock = threading.RLock()
        self.scan = None                    # latest turn, robot frame (x, y)
        self.tof = {}
        self.speed, self.cmd = 0.0, (0.0, 0.0, 0.0)
        self.slow_t = self.stop_t = None
        self.turn_to = None
        self.events, self.pictures, self.stops = [], 0, 0
        self.lost_t = None
        self.why = ''
        self.plan_time, self.lag, self.made = 0.4, None, None
        self.walls = self.m.walls()

    # ---- inputs -----------------------------------------------------------
    def add_pose(self, t, x, y, yaw):
        if self.poses:
            if t <= self.poses[-1][0]:
                return
            last = self.poses[-1][3]
            yaw = last + wrap(yaw - last)
        self.poses.append((t, x, y, yaw))
        if self.t0 is not None and (not self.track or t - self.track[-1][0] >= 0.25):
            self.track.append((t, x, y, yaw))

    def pose_at(self, t):
        P = np.array(self.poses)
        return tuple(np.interp(t, P[:, 0], P[:, c]) for c in (1, 2, 3))

    def turning_at(self, t):
        a, b = self.pose_at(t - 0.08), self.pose_at(t + 0.08)
        return abs(b[2] - a[2]) / 0.16

    def add_turn(self, t_end, ranges, angle_min, step, turn_s=0.1):
        """A LiDAR turn (metres) that finished at t_end."""
        r = np.asarray(ranges, float) * 1000.0
        th = angle_min + np.arange(len(r)) * step
        good = np.isfinite(r)
        self.scan = (t_end, LIDAR_X + r[good] * np.cos(th[good]), r[good] * np.sin(th[good]))
        if len(self.poses) < 2:
            return
        t = t_end - turn_s * (1.0 - np.mod(th - SWEEP_START, 2 * math.pi) / (2 * math.pi))
        x, y, a = self.pose_at(t)
        if np.ptp(a) > math.radians(4.0):
            return                          # turning fast: a late pose would smear the walls
        self.m.add_turn(x + LIDAR_X * np.cos(a), y + LIDAR_X * np.sin(a), a + th, r)
        self.m.stand(float(x[-1]), float(y[-1]), float(a[-1]))

    def add_tof(self, name, t, metres):
        self.tof[name] = (t, metres * 1000.0)

    def add_picture(self, t, tags):
        """A picture that arrived at t, with [(id, forward mm, left mm)] tags in it."""
        t -= self.delay
        if len(self.poses) < 2 or t < self.poses[0][0]:
            return
        x, y, a = (float(v) for v in self.pose_at(t))
        w = self.turning_at(t)
        self.pictures += 1
        for tid, f, l in tags:
            c, s = math.cos(a), math.sin(a)
            new = self.tags.add(t, int(tid), x + c * f - s * l, y + s * f + c * l, math.hypot(f, l), w > 0.35)
            if new:
                self.event('tag', int(tid))
        if w < 0.35 and self.state == 'search':     # a picture taken in a fast turn is a blur
            self.cover.add(x, y, a, self.walls)

    def event(self, kind, what=None):
        self.events.append((self.elapsed(), kind, what))

    def elapsed(self):
        return 0.0 if self.t0 is None or not self.poses else self.poses[-1][0] - self.t0

    # ---- planning (slow, runs beside the steering) ------------------------
    def start(self):
        self.t0, self.state = self.poses[-1][0], 'search'

    def begin_from(self):
        """Where the robot will be when a new plan is ready: plans took up to 2.4 s
        on the Pi (20 Dec), and a plan that begins behind the robot made it back up."""
        t, x, y, a = self.poses[-1]
        if self.turn_to is not None:
            return x, y, self.turn_to
        h = round(a / QUARTER) % 4
        if self.path and self.k < len(self.path):
            left = self.speed * (self.plan_time + 0.15)
            for p in self.path[self.k:]:
                if p[2] != h or math.hypot(p[0] - x, p[1] - y) > left:
                    return p
        return x, y, h

    def adopt(self, plan):
        """Take a new plan, starting from its point nearest the robot now."""
        with self.lock:
            _, x, y, a = self.poses[-1]
            n = min(len(plan.path), 80)
            d = [math.hypot(p[0] - x, p[1] - y) for p in plan.path[:n]]
            k = min(range(n), key=lambda q: (round(d[q] / 15.0), -q))
            self.plan, self.path, self.k = plan, plan.path, k

    def think(self):
        """One planning pass. Returns False when the survey is over."""
        t0, state = time.monotonic(), self.state
        if state not in ('search', 'tour', 'home'):
            return state != 'done'
        est = self.tags.estimates()
        self.m.tags = [(e['x'], e['y']) for e in est.values()]
        self.walls = walls = self.m.walls()
        self.cover.refresh(walls)
        todo, _ = self.cover.todo(walls)
        known, start = self.m.known(), self.begin_from()
        if state == 'search':
            if set(est) == set(VALUES):
                self.finish('all 4 tags found')
                return self.think()
            if self.elapsed() > self.budget:
                self.finish('time is up')
                return self.think()
            # seen once or twice only: that spot is still worth another look
            weak = [s[-1] for t, s in list(self.tags.seen.items()) if t not in est]
            again = np.zeros(todo.shape, bool)
            for _, wx, wy, _ in weak:
                again |= np.hypot(self.m.X - wx, self.m.Y - wy) < 70.0
            plan = self.planner.next_view(walls, known, todo, start, again)
            if plan is None:
                if self.lost_t is None:
                    self.lost_t = self.poses[-1][0]
                elif self.poses[-1][0] - self.lost_t > 1.5 and self.m.block.any():
                    self.lost_t = None
                    self.m.block[:] = False         # boxed in by its own marks: look again
                    self.m.noturn[:] = False
                elif self.poses[-1][0] - self.lost_t > 3.0:
                    self.finish(self.planner.why)
                return True
            self.lost_t = None
        elif state == 'tour':
            _, x, y, _ = self.poses[-1]
            if self.still is None or math.hypot(x - self.still[1], y - self.still[2]) > 20.0:
                self.still = (self.poses[-1][0], x, y)
            elif self.poses[-1][0] - self.still[0] > 6.0 and self.target is not None:
                # standing still and not on the tag: give up on it rather than wait
                self.event('stop', 'could not get onto tag %d, skipping it' % self.target)
                self.visit.discard(self.target)
                self.skipped.append(self.target)
                self.target, self.still, self.planner.goal = None, None, None
            plan = self.next_tag(walls, known, start, est)
            if plan is False:
                return True                 # out of date: plan again next pass
            if plan is None:
                return self.think()
        else:
            plan = self.planner.go_to(walls, known, start, self.home[0], self.home[1], 1)
            if plan is None:
                if self.lost_t is None:
                    self.lost_t = self.poses[-1][0]
                elif self.poses[-1][0] - self.lost_t > 2.0 and (self.m.block.any() or self.m.noturn.any()):
                    self.m.block[:] = False
                    self.m.noturn[:] = False
                elif self.poses[-1][0] - self.lost_t > 5.0:
                    self.why += ', no way home found'
                    self.state = 'done'
                return True
            self.lost_t = None
            gx, gy, _ = self.planner.state(plan.goal)
            if math.hypot(gx - self.home[0], gy - self.home[1]) > 60.0:
                # HOME can't be reached on this map: as near as it can, then stop
                _, x, y, _ = self.poses[-1]
                if math.hypot(gx - x, gy - y) < 40.0:
                    self.why += ', HOME not reachable, stopped %.0f in from it' % (
                        math.hypot(x - self.home[0], y - self.home[1]) / IN)
                    self.event('end', 'HOME not reachable')
                    self.state = 'done'
                    return False
        dt = self.lag if self.lag is not None else time.monotonic() - t0
        self.plan_time = dt if dt > self.plan_time else 0.8 * self.plan_time + 0.2 * dt
        if self.state == state and self.lag is None:
            self.adopt(plan)
        self.made = plan                    # (the simulator hands it over late)
        return True

    def finish(self, why):
        self.t_all, self.why, self.lost_t = self.elapsed(), why, None
        self.event('end', why)
        with self.lock:
            self.path, self.plan = [], None
            if self.tour and why == 'all 4 tags found' and self.elapsed() < self.budget - 5.0:
                # drive the race routes now: maps the floor on them, proves every tag
                # can be stood on, and times the legs (Tom 30 Dec: tags are mostly
                # seen over walls, with no mapped way to them)
                self.state, self.visit, self.leg_t, self.target = 'tour', set(VALUES), (self.elapsed(), 'search'), None
                self.event('tour', 'driving to each tag')
            else:
                self.state = 'home' if self.go_home else 'done'

    def next_tag(self, walls, known, start, est):
        """Plan to the nearest tag not yet stood on. None (and on to HOME) when all
        are done or time is short."""
        tags = {t: (est[t]['x'], est[t]['y']) for t in self.visit if t in est}
        plans, home_s = self.planner.to_tags(walls, known, start, tags, self.home)
        left = self.budget - self.elapsed()
        # the survey may end anywhere (Tom's rules): the tour uses the whole budget,
        # the drive HOME comes after it
        del home_s
        ok = {t: p for t, p in plans.items() if p.time < left}
        if not tags or not ok:
            why = 'stood on every tag' if not tags else 'time is short' if plans else \
                'no way found to tag ' + ', '.join(map(str, sorted(tags)))
            self.t_tour = self.elapsed()
            self.event('end', 'tour over: ' + why)
            self.state, self.target = ('home' if self.go_home else 'done'), None
            return None
        t = min(ok, key=lambda q: ok[q].time)
        with self.lock:                     # the steering may have just stood on it
            if t not in self.visit:
                return False
            if t != self.target:
                self.target, self.planner.goal = t, None
        return ok[t]

    def on_tag(self):
        """In the tour: is the target tag under the body now?"""
        if self.target is None:
            return False
        est = self.tags.estimates().get(self.target)
        if est is None:
            return False
        _, x, y, a = self.poses[-1]
        c, s = math.cos(a), math.sin(a)
        dx, dy = est['x'] - x, est['y'] - y
        f, l = c * dx + s * dy, -s * dx + c * dy
        if not (-REAR + 8.0 < f < FRONT - 8.0 and abs(l) < HALF - 8.0):
            return False
        now = self.elapsed()
        self.legs.append(dict(start=self.leg_t[1], end=self.target, seconds=round(now - self.leg_t[0], 1)))
        self.leg_t = (now, self.target)
        self.event('at', self.target)
        self.visit.discard(self.target)
        self.target, self.path, self.planner.goal = None, [], None
        return True

    def searched(self):
        todo, floor = self.cover.todo(self.walls)
        return 1.0 - todo.sum() / max(1, floor.sum())

    # ---- steering (20 times a second) -------------------------------------
    def step(self, dt=0.05):
        """Speeds for now: forward mm/s, left mm/s, turn rad/s."""
        with self.lock:                     # a new plan must not arrive half way through
            return self._step(dt)

    def arrived(self):
        """True while the robot must stand still for a reason of its own state."""
        return self.state == 'tour' and self.on_tag()

    def _step(self, dt):
        if len(self.poses) >= 2 and self.arrived():
            self.speed = 0.0
            return 0.0, 0.0, 0.0
        if self.state not in ('search', 'tour', 'home', 'race') or len(self.poses) < 2:
            self.speed = 0.0
            return 0.0, 0.0, 0.0
        t, x, y, a = self.poses[-1]
        # lead the pose by the delay in the loop
        x, y, a = x + (x - self.poses[-2][1]), y + (y - self.poses[-2][2]), a
        if self.turn_to is not None:
            e = wrap(self.turn_to * QUARTER - a)
            if abs(e) < math.radians(5.0):
                self.turn_to = None
            else:
                self.speed = 0.0
                self.slow_t = None
                return 0.0, 0.0, math.copysign(min(self.turn_rate, max(0.35, 2.6 * abs(e))), e)
        path = self.path
        if not path:
            self.speed, self.slow_t = max(0.0, self.speed - 320.0 * dt), None
            return 0.0, 0.0, 0.0
        h = round(a / QUARTER) % 4
        # a plan made while it was still turning can begin with turns on the spot
        # it has already done: skip to its current heading (20 Dec: it swung
        # West-North-West 13 times on plans that arrived 1-2 s late)
        q = self.k
        while path[q][2] != h and q + 1 < len(path) and math.hypot(
                path[q + 1][0] - path[q][0], path[q + 1][1] - path[q][1]) < 1.0:
            q += 1
            if path[q][2] == h:
                self.k = q
                break
        # progress: the nearest point of this straight-heading stretch
        end = self.k
        if path[self.k][2] == h:
            while end + 1 < len(path) and path[end + 1][2] == h:
                end += 1
            near = min(range(self.k, end + 1), key=lambda q: (math.hypot(path[q][0] - x, path[q][1] - y), -q)
                       if q < self.k + 25 else (9e9, 0))
            self.k = near
        turn_next = path[end][2] != h or end + 1 < len(path)
        ex, ey = path[end][0] - x, path[end][1] - y
        to_end = math.hypot(ex, ey)
        e = wrap(h * QUARTER - a)
        wz = max(-0.6, min(0.6, 3.5 * e))
        if to_end < (16.0 if turn_next else 10.0):
            self.slow_t = None
            if turn_next:
                nxt = path[end][2] if path[end][2] != h else path[end + 1][2]
                if self.speed < 40.0:
                    if self.room_to_turn():
                        self.turn_to, self.k = nxt, min(end + 1, len(path) - 1)
                    else:
                        self.block(t, 0, 'no room to turn')
                self.speed = max(0.0, self.speed - 400.0 * dt)
                return 0.0, 0.0, wz
            if self.state == 'home' and h == 1 and math.hypot(x - self.home[0], y - self.home[1]) < 40.0:
                if self.leg_t and self.leg_t[1] != 'search':
                    self.legs.append(dict(start=self.leg_t[1], end='HOME',
                                          seconds=round(self.elapsed() - self.leg_t[0], 1)))
                self.state = 'done'
            self.speed = 0.0
            return 0.0, 0.0, wz
        # aim a little way along the path
        q, look = self.k, 22.0 + 0.2 * self.speed
        while q < end and math.hypot(path[q][0] - x, path[q][1] - y) < look:
            q += 1
        dx, dy = path[q][0] - x, path[q][1] - y
        d = max(1.0, math.hypot(dx, dy))
        c, s = math.cos(a), math.sin(a)
        f, l = (c * dx + s * dy) / d, (-s * dx + c * dy) / d
        top = self.v[0] if f > 0.0 else self.v[2]
        vmax = 1.0 / max(1e-6, abs(f) / top + 0.8 * abs(l) / self.v[1])
        vmax = min(vmax, math.sqrt(2.0 * 200.0 * to_end) + 12.0)
        vmax = min(vmax, 1.0 if abs(e) > 0.3 else 1e9)
        side = self.in_the_way(f, l, min(vmax, self.speed + 40.0))
        if side:
            self.block(t, side, 'something ' + side)
            self.speed = 0.0
            return 0.0, 0.0, wz
        self.stuck(t, x, y, max(vmax, 0.0))
        self.speed = max(min(vmax, self.speed + 300.0 * dt), min(vmax, self.speed - 450.0 * dt))
        return self.speed * f, self.speed * l, wz

    def in_the_way(self, f, l, v):
        """'' or which side: checks the latest raw sensor readings, not the map."""
        if self.scan is None:
            return ''
        reach = v * v / (2.0 * 350.0) + 0.18 * v + 6.0
        sx, sy = self.scan[1], self.scan[2]
        dx, dy = f * reach, l * reach
        own = (sx < FRONT - 3.0) & (sx > -REAR) & (np.abs(sy) < HALF - 2.0)
        tag = np.zeros(len(sx), bool)
        if self.m.tags:                     # a tag's paper is not an obstacle
            _, x, y, a = self.poses[-1]
            c, s = math.cos(a), math.sin(a)
            wx, wy = x + c * sx - s * sy, y + s * sx + c * sy
            for tx, ty in self.m.tags:
                tag |= (np.abs(wx - tx) < 60.0) & (np.abs(wy - ty) < 60.0)
        hit = np.zeros(len(sx), bool)
        for u in (0.35, 0.7, 1.0):
            hit |= (sx < FRONT + dx * u) & (sx > -REAR + dx * u) & (np.abs(sy - dy * u) < HALF + 1.0)
        if (hit & ~own & ~tag).sum() >= 3:
            return SIDE[0] if abs(f) > abs(l) and f > 0 else SIDE[2] if abs(f) > abs(l) else SIDE[1] if l > 0 else SIDE[3]
        now = self.poses[-1][0]
        for name, part, out in (('left', l, HALF - 57.2), ('right', -l, HALF - 57.2), ('rear', -f, 0.0)):
            if part > 0.3 and name in self.tof:
                t, mm = self.tof[name]
                if now - t < 0.3 and mm - out < 8.0 + part * reach:
                    return 'behind' if name == 'rear' else name
        return ''

    def room_to_turn(self):
        """The corners swing to 143 mm: check the live readings around the robot."""
        if self.scan is None:
            return True
        r = np.hypot(self.scan[1], self.scan[2])
        own = (self.scan[1] < FRONT - 3.0) & (self.scan[1] > -REAR) & (np.abs(self.scan[2]) < HALF - 2.0)
        if ((r < 141.0) & ~own).sum() >= 3:
            return False
        t, mm = self.tof.get('rear', (-9e9, 999.0))
        return not (self.poses[-1][0] - t < 0.3 and mm + REAR < 122.0)

    def block(self, t, side, why):
        """Stopped by something. Give it a moment, then mark it and plan round it."""
        if self.stop_t is None or t - self.stop_t[1] > 1.0:
            self.stop_t = [t, t]
            return
        self.stop_t[1] = t
        if t - self.stop_t[0] > 0.6:
            self.stop_t = None
            self.stops += 1
            self.event('stop', why)
            _, x, y, a = self.poses[-1]
            if side:
                self.m.mark_block(x, y, a, SIDE.index(side))
            elif why == 'no room to turn':
                # the map said it could turn here; the live readings said no. Without
                # this it planned the same turn again and again (simulation, 30 Dec)
                self.m.noturn |= np.hypot(self.m.X - x, self.m.Y - y) < 50.0
            self.path, self.planner.goal = [], None

    def stuck(self, t, x, y, v):
        """Wheels asked to move but the position doesn't change."""
        if self.slow_t is None or v < 30.0 or math.hypot(x - self.slow_t[1], y - self.slow_t[2]) > 12.0:
            self.slow_t = (t, x, y)
        elif t - self.slow_t[0] > 1.5:
            self.slow_t = None
            side = 'ahead'
            if self.path:
                _, px, py, a = self.poses[-1]
                p = self.path[min(self.k + 4, len(self.path) - 1)]
                b = wrap(math.atan2(p[1] - py, p[0] - px) - a)
                side = SIDE[round(b / QUARTER) % 4]
            self.stops += 1
            self.event('stop', 'not moving, blocked ' + side)
            _, px, py, a = self.poses[-1]
            self.m.mark_block(px, py, a, SIDE.index(side))
            self.path, self.planner.goal = [], None

    # ---- results ----------------------------------------------------------
    def result(self):
        known = self.m.known()
        seen = [''.join('#' if w else '.' if k else '?' for w, k in zip(wr, kr)) for wr, kr in zip(self.walls, known)]
        return dict(version='survey-v2', table_mm=[self.m.W, self.m.L], why=self.why, seconds=self.t_all,
                    seen=seen, legs=self.legs, tour_end_s=self.t_tour, speeds_mm_s=[round(v, 1) for v in self.v[:3]],
                    not_stood_on=sorted(set(self.visit) | set(self.skipped)) if self.t_tour is not None else [],
                    searched=round(float(self.searched()), 3), pictures=self.pictures, stops=self.stops,
                    tags=list(self.tags.estimates().values()),
                    seen_once=sorted(set(self.tags.seen) - set(self.tags.estimates())),
                    cell_mm=20.0, walls=[''.join('#' if c else '.' for c in row) for row in self.walls],
                    events=[[round(t, 1), k, w] for t, k, w in self.events],
                    path=[[round(p[0] - self.t0, 2), round(p[1], 1), round(p[2], 1), round(p[3], 3)] for p in self.track])
