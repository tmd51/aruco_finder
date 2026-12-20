"""motion.py - robot motion maths, no ROS in here so it can be tested anywhere.

Axes are the ROS ones: x forward, y LEFT, yaw counter-clockwise, metres/radians.
Wheel order is always [FL, FR, RL, RR], as in the Pico firmware.
"""
import math

COUNTS_PER_REV = 1257.0            # Pico firmware v8 (2x decode)
COUNTS_TO_RAD = 2.0 * math.pi / COUNTS_PER_REV

# measured speed laws: speed = gain * duty - drag   (mm/s, mm/s, deg/s)
# forward 21 Sep, strafe 28 Sep, turn 29 Sep. Checked 19 Dec against the 6 Dec
# guard1 log: duty 0.30 gave 87 forward (law 87) and 70 strafe (law 66).
LAWS = ((372.0, 24.5, 0.09),       # gain, drag, smallest duty that moves it
        (310.0, 27.0, 0.17),
        (184.0, 16.0, 0.15))


def twist_to_duty(vx, vy, wz, max_duty=0.6):
    """m/s, m/s, rad/s -> the Pico's (vx, vy, omega) in motor duty.

    The Pico "twist" is a duty fraction, not a speed. Friction is shared between
    the axes by how much each one asks for, so a diagonal doesn't pay it twice
    and a small heading correction stays small while driving.
    """
    want = (vx * 1000.0, vy * 1000.0, math.degrees(wz))
    lin = [abs(v) / law[0] for v, law in zip(want, LAWS)]
    total = sum(lin)
    if total < 0.004:                       # about 1.5 mm/s: treat as stop
        return 0.0, 0.0, 0.0
    out = []
    for v, u, (gain, drag, floor) in zip(want, lin, LAWS):
        share = u / total
        out.append(math.copysign(max(u + share * drag / gain, share * floor), v))
    s = sum(abs(d) for d in out)            # the largest any one wheel can get
    if s > max_duty:
        out = [d * max_duty / s for d in out]
    return tuple(out)


def ramp(now, target, step):
    """Move now toward target by at most step."""
    return min(target, now + step) if target > now else max(target, now - step)


class EncoderFilter:
    """Turns raw Pico counts into a running count that never jumps.

    Garbled serial lines can still be valid JSON, and the counts restart when the
    Pico reboots. One odd reading is dropped; two in a row that agree with each
    other mean the Pico restarted, and counting carries on from there.
    """
    MAX_CPS = 4000.0                        # ~480 mm/s, faster than it can go

    def __init__(self):
        self.total = [0, 0, 0, 0]
        self.last = self.t = self.odd = None
        self.dropped = self.restarts = 0

    def _near(self, a, b, dt):
        lim = 150 + self.MAX_CPS * max(0.0, dt)
        return all(abs(p - q) <= lim for p, q in zip(a, b))

    def update(self, enc, t):
        """Returns the running counts, or None when the reading was not usable."""
        if (not isinstance(enc, (list, tuple)) or len(enc) != 4
                or not all(isinstance(e, int) and not isinstance(e, bool) for e in enc)):
            self.dropped += 1
            return None
        if self.last is not None:
            if self._near(enc, self.last, t - self.t):
                self.total = [s + e - p for s, e, p in zip(self.total, enc, self.last)]
            elif self.odd is not None and self._near(enc, self.odd[0], t - self.odd[1]):
                self.total = [s + e - p for s, e, p in zip(self.total, enc, self.odd[0])]
                self.restarts += 1
            else:
                self.odd = (list(enc), t)
                self.dropped += 1
                return None
        self.last, self.t, self.odd = list(enc), t, None
        return list(self.total)


class Odometry:
    """Position from the wheels, heading from the gyro.

    The gyro's zero wanders as it warms up (20 Dec: 0.005 deg/s before the drive,
    0.05 after it). So whenever the wheels have been still for a second the heading
    is held, the wander is measured, and it is taken off while driving.
    """
    REST_S = 1.0                            # wheels still this long before trusting it
    REST_RATE = math.radians(0.4)           # averaged over the rest: more than this is real turning
    TURN_RATE = math.radians(3.0)           # in one step: picked up, or pushed

    def __init__(self, fwd_per_mm=8.34, lat_per_mm=9.45, strafe_creep=-0.055):
        self.kf, self.kl, self.creep = 1.0 / fwd_per_mm, 1.0 / lat_per_mm, strafe_creep
        self.x = self.y = self.yaw = 0.0    # m, m, rad
        self.vx = self.vy = self.wz = 0.0
        self._enc = self._t = self._yaw_in = None
        self.drift = 0.0                    # rad/s, gyro wander
        self._still = self._rest = None

    def update(self, enc, yaw_in, t):
        """enc: running counts; yaw_in: gyro yaw (rad, CCW, not wrapped); t: s."""
        if self._enc is None:
            self._enc, self._t, self._yaw_in = list(enc), t, yaw_in
            return
        d = [a - b for a, b in zip(enc, self._enc)]
        left = (-d[0] + d[1] + d[2] - d[3]) / 4.0 * self.kl          # mm
        fwd = sum(d) / 4.0 * self.kf + self.creep * left
        dt = t - self._t
        dyaw = self._heading_step(any(d), yaw_in, t, dt)
        mid = self.yaw + dyaw / 2.0
        self.x += (fwd * math.cos(mid) - left * math.sin(mid)) / 1000.0
        self.y += (fwd * math.sin(mid) + left * math.cos(mid)) / 1000.0
        self.yaw += dyaw
        if dt > 1e-3:
            self.vx, self.vy, self.wz = fwd / 1000.0 / dt, left / 1000.0 / dt, dyaw / dt
        self._enc, self._t, self._yaw_in = list(enc), t, yaw_in

    def _heading_step(self, moved, yaw_in, t, dt):
        raw = yaw_in - self._yaw_in
        if moved or self._still is None or abs(raw) > self.TURN_RATE * max(dt, 0.01):
            self._still, self._rest = t, None
            return raw - self.drift * dt
        if t - self._still < self.REST_S:
            return raw - self.drift * dt
        if self._rest is None:
            self._rest = (t, yaw_in)
        t0, y0 = self._rest
        if t - t0 > 0.2 and abs(yaw_in - y0) / (t - t0) > self.REST_RATE:
            self._still, self._rest = t, None
            return raw - self.drift * dt
        if t - t0 >= 3.0:                   # a fresh measurement every 3 s of rest
            self.drift += 0.5 * ((yaw_in - y0) / (t - t0) - self.drift)
            self._rest = (t, yaw_in)
        return 0.0


class HeadingHold:
    """Keeps the robot pointing the way it was when a straight move started.

    20 Dec, no correction: a strafe right turned it 33 deg per metre, a strafe left
    17 deg per metre, forward 1.5. Asking for a turn always wins over the hold.
    """
    SETTLED = 0.10                          # rad/s: the last turn has finished

    def __init__(self, kp=3.0, ki=3.0, limit=0.5):
        self.kp, self.ki, self.limit = kp, ki, limit
        self.target, self.sum, self.t = None, 0.0, None

    def update(self, vx, vy, wz, yaw, rate, t):
        """Asked-for speeds + measured yaw (rad) and turn rate -> turn rate to use."""
        dt, self.t = 0.0 if self.t is None else min(0.2, max(0.0, t - self.t)), t
        if abs(wz) > 1e-3 or math.hypot(vx, vy) < 0.005 or yaw is None:
            self.target, self.sum = None, 0.0
            return wz
        if self.target is None:
            if abs(rate) > self.SETTLED:
                return 0.0
            self.target = yaw
        e = (self.target - yaw + math.pi) % (2.0 * math.pi) - math.pi
        self.sum = max(-0.3, min(0.3, self.sum + self.ki * e * dt))
        return max(-self.limit, min(self.limit, self.kp * e + self.sum))
