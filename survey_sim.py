"""
survey_sim.py — a simulated aruco_finder for circle_survey.py --sim
===================================================================
Lets the whole survey run at a desk: map checks, preflight, the drive out and
back, snapshots, messages, the speed report and the plan. Time is virtual, so a
four-minute survey runs in a few seconds.

What it models (from the measured numbers, 21-30 Sep):
  * speed laws: forward 372*d - 24.5, strafe 310*d - 27 mm/s; breakaway 0.066
    forward, 0.15 strafe from a standstill; a 0.12 s lag
  * the Pico's wheel budget: |vx|+|vy|+|omega| > 1 scales every wheel down
  * encoders: 8.34 counts/mm forward, 10.39 lateral; they do NOT see the chassis
    sliding along-track during a strafe (a few % of the strafe distance)
  * yaw pulls: reverse driving and strafing turn the robot unless heading hold
    corrects it; omega -> deg/s from heading_cal.json (-0.0102)
  * ToF and LiDAR by ray casting against the wall file, with noise; the LiDAR has
    the 135 deg blind arc at the rear and a configurable handedness
  * collisions: the body stops at a wall and the contact is counted

What it does not model: wheel slip on acceleration, battery droop, the real
LiDAR's angular quirks. It proves the logic, not the numbers.
"""

import math
import random

IN = 25.4


class SimClock:
    def __init__(self, robot):
        self.t = 0.0
        self.robot = robot

    def now(self):
        return self.t

    def sleep(self, s):
        if s <= 0:
            return
        end = self.t + s
        while self.t < end:
            h = min(0.005, end - self.t)
            if h < 1e-7:
                self.t = end
                break
            self.t += h
            self.robot.step(h)


class _Imu:
    def __init__(self, robot):
        self.r = robot
        self.offset = 0.0
        self.bias_deg_s = 0.004            # what is left after the saved bias

    def get_state(self):
        return {"heading": self.r.h - self.offset + self.r.gyro_err}

    def reset_heading(self):
        self.offset = self.r.h + self.r.gyro_err

    def load_bias(self):
        return {"bias_deg_s": [0.0, 0.0, 0.07], "source": "sim"}

    def calibrate_bias(self, seconds=8.0):
        self.r.clock.sleep(seconds)
        self.r.gyro_rate = 0.03            # a fresh bias leaves some walk
        return {}


class SimRobot:
    sim = True

    def __init__(self, walls, home_mm, stop_at=None, lidar_left=90.0, seed=7,
                 start_error=(4.0, -3.0), slide_frac=0.03, geom=None, true_lat_cpm=9.0):
        random.seed(seed)
        g = dict(half_w=75.0, front=154.5, rear=63.5, tof_side=55.6, tof_side_fwd=0.0,
                 tof_rear=63.5, lidar_fwd=88.9, tof_bias=15.0, lidar_bias=17.0)
        g.update(geom or {})
        self.g = g
        self.true_lat_cpm = true_lat_cpm
        self.walls = walls
        self.clock = SimClock(self)
        self.x = home_mm[0] + start_error[0]
        self.y = home_mm[1] + start_error[1]
        self.h = 0.0                       # degrees, CW from North
        self.gyro_err = 0.0
        self.gyro_rate = 0.045             # deg/s gyro walk, as on 9 Oct
        self.cmd = (0.0, 0.0, 0.0)
        self.vx = self.vy = 0.0            # robot frame, mm/s
        self.F = self.L = 0.0              # encoder counts, forward / lateral
        self.enc_pub = [0, 0, 0, 0]
        self.odom_t = 0.0
        self.n_odom = 0
        self._odom_acc = 0.0
        self._tof_acc = 0.0
        self._lidar_acc = 0.0
        self.tof = dict(left=None, right=None, rear=None, t=0.0)
        self.scan = None
        self.lidar_left = lidar_left
        self.slide_frac = slide_frac
        self.crab_frac = 0.035
        self.collisions = []
        self.stop_at = stop_at
        self.survey = None
        self.imu_dev = _Imu(self)
        self.step(0.0)
        self._sense_tof()
        self._sense_lidar()

    # ------------------------------------------------------------ interface
    def attach_survey(self, survey):
        self.survey = survey

    def set_twist(self, vx, vy=0.0, om=0.0):
        self.cmd = (float(vx), float(vy), float(om))

    def enc(self):
        return list(self.enc_pub)

    def odom_age(self):
        return self.clock.t - self.odom_t

    def odom_count(self):
        return self.n_odom

    def odom_time(self):
        return self.odom_t

    def banner(self):
        return None                         # as when the Pico was already running

    def heading(self):
        return float(self.imu_dev.get_state()["heading"])

    def tof_state(self):
        return dict(self.tof)

    def lidar_state(self):
        return self.scan

    def close(self):
        pass

    # ------------------------------------------------------------ physics
    def step(self, dt):
        vx_c, vy_c, om_c = self.cmd
        s = abs(vx_c) + abs(vy_c) + abs(om_c)
        if s > 1.0:
            vx_c, vy_c, om_c = vx_c / s, vy_c / s, om_c / s
        # breakaway only from a standstill: once the wheels turn, a small extra
        # component just shifts their speeds
        moving_now = abs(self.vx) > 3 or abs(self.vy) > 3
        tx = self._target(vx_c, self.vx, 372.0, -24.5, 0.066, moving_now)
        ty = self._target(vy_c, self.vy, 310.0, -27.0, 0.15, moving_now)
        if dt > 0:
            k = min(1.0, dt / 0.12)
            self.vx += (tx - self.vx) * k
            self.vy += (ty - self.vy) * k
            moving = abs(self.vx) > 3 or abs(self.vy) > 3
            yaw = om_c / -0.0102 if moving else 0.0
            if self.vx < -3:
                yaw += -0.009 * abs(self.vx)          # reverse-only CCW pull
            if abs(self.vy) > 3:
                yaw += 0.006 * self.vy                 # strafe pull
            self.h += yaw * dt
            self.gyro_err += self.gyro_rate * dt
            # world motion: forward = (sin h, cos h); left = (-cos h, sin h)
            hr = math.radians(self.h)
            fwd = (math.sin(hr), math.cos(hr))
            left = (-math.cos(hr), math.sin(hr))
            slide = self.slide_frac * abs(self.vy)    # chassis creeps forward
            crab = self.crab_frac * self.vx            # straight runs crab left (9 Oct)
            wx = (self.vx + slide) * fwd[0] + (self.vy + crab) * left[0]
            wy = (self.vx + slide) * fwd[1] + (self.vy + crab) * left[1]
            nx, ny = self.x + wx * dt, self.y + wy * dt
            if self._hits(nx, ny):
                if not self.collisions or self.clock.t - self.collisions[-1][0] > 0.5:
                    self.collisions.append((round(self.clock.t, 2),
                                            round(nx / IN, 2), round(ny / IN, 2)))
                self.vx = self.vy = 0.0
            else:
                self.x, self.y = nx, ny
            self.F += self.vx * dt * 8.34
            self.L += self.vy * dt * self.true_lat_cpm
        self._odom_acc += dt
        if self._odom_acc >= 0.04 or self.n_odom == 0:
            self._odom_acc = 0.0
            F, L = self.F, self.L
            self.enc_pub = [int(round(F - L)), int(round(F + L)),
                            int(round(F + L)), int(round(F - L))]
            self.odom_t = self.clock.t
            self.n_odom += 1
        self._tof_acc += dt
        if self._tof_acc >= 0.033:
            self._tof_acc = 0.0
            self._sense_tof()
        self._lidar_acc += dt
        if self._lidar_acc >= 0.1:
            self._lidar_acc = 0.0
            self._sense_lidar()
        if (self.stop_at is not None and self.survey is not None
                and self.survey.t_start is not None
                and self.clock.t - self.survey.t_start >= self.stop_at):
            self.survey.abort_flag = True

    @staticmethod
    def _target(d, v_now, a, b, breakaway, moving=False):
        if abs(d) < 1e-6:
            return 0.0
        if not moving and abs(d) < breakaway:
            return 0.0
        if moving and abs(d) < breakaway:
            return a * d                     # proportional, no dead band
        return math.copysign(max(0.0, a * abs(d) + b), d)

    def _hits(self, x, y):
        g = self.g
        body = (x - g["half_w"], y - g["rear"], x + g["half_w"], y + g["front"])
        W, L = self.walls.size
        if body[0] < 0 or body[1] < 0 or body[2] > W or body[3] > L:
            return True
        for r in self.walls.rects:
            if body[0] < r[2] and body[2] > r[0] and body[1] < r[3] and body[3] > r[1]:
                return True
        return False

    # ------------------------------------------------------------ sensors
    def _cast(self, px, py, dx, dy):
        W, L = self.walls.size
        best = 1e9
        rects = list(self.walls.rects)
        for (x0, y0, x1, y1) in rects + [(-50, -50, 0, L + 50), (W, -50, W + 50, L + 50),
                                         (-50, -50, W + 50, 0), (-50, L, W + 50, L + 50)]:
            tmin, tmax = -1e18, 1e18
            ok = True
            for p, d, lo, hi in ((px, dx, x0, x1), (py, dy, y0, y1)):
                if abs(d) < 1e-12:
                    if p < lo or p > hi:
                        ok = False
                        break
                else:
                    t1, t2 = (lo - p) / d, (hi - p) / d
                    tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
            if ok and tmax >= max(tmin, 0.0) and tmin >= 0.0:
                best = min(best, tmin)
        return best

    def _sense_tof(self):
        hr = math.radians(self.h)
        fwd = (math.sin(hr), math.cos(hr))
        left = (-math.cos(hr), math.sin(hr))

        g = self.g

        def read(px, py, d):
            v = self._cast(px, py, d[0], d[1]) + random.gauss(0, 2.0)
            if v > 200:                         # past ~200 mm the real ones see the floor
                v = random.uniform(110, 170)
            return round(v + g["tof_bias"], 0)
        sx = self.x + fwd[0] * g["tof_side_fwd"]
        sy = self.y + fwd[1] * g["tof_side_fwd"]
        lx, ly = sx + left[0] * g["tof_side"], sy + left[1] * g["tof_side"]
        rx, ry = sx - left[0] * g["tof_side"], sy - left[1] * g["tof_side"]
        bx, by = self.x - fwd[0] * g["tof_rear"], self.y - fwd[1] * g["tof_rear"]
        rear = read(bx, by, (-fwd[0], -fwd[1]))
        if rear - g["tof_bias"] > 150:          # the real rear ToF reads junk with nothing behind
            rear = round(random.uniform(30, 75), 0)
        for k, v in (("left", read(lx, ly, left)), ("right", read(rx, ry, (-left[0], -left[1]))),
                     ("rear", rear)):
            if v is not None:
                self.tof[k] = v
        self.tof["t"] = self.clock.t

    def _sense_lidar(self):
        pts = []
        hr = math.radians(self.h)
        ox = self.x + math.sin(hr) * self.g["lidar_fwd"]
        oy = self.y + math.cos(hr) * self.g["lidar_fwd"]
        a = random.uniform(0, 2.2)
        while a < 360.0:
            if 67.5 < a < 292.5:                    # 135 deg blind arc at the rear
                rel = (a - 180.0) if self.lidar_left == 270.0 else (180.0 - a)
                ang = math.radians(self.h - rel)
                d = self._cast(ox, oy, math.sin(ang), math.cos(ang))
                d += random.gauss(0, 4.0) - self.g["lidar_bias"]
                if 50 <= d <= 3000:
                    pts.append({"angle": a, "distance": int(round(d)), "intensity": 200})
            a += 2.2
        self.scan = {"scan": pts, "rpm": 600.0, "timestamp": self.clock.t}

    # ------------------------------------------------------------ after
    def report(self):
        print("\n  SIM: true pose %.1f, %.1f in, heading %+.2f deg"
              % (self.x / IN, self.y / IN, self.h))
        print("  SIM: wall contacts: %s" % (self.collisions or "none"))
        led = getattr(self.survey.led, "history", [])
        ons = [t for t, on in led if on]
        print("  SIM: LED switched on at %s s" % ons)
