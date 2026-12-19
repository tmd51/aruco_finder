"""
track_hold.py — along-track position hold for aruco_finder
-----------------------------------------------------------
Holds the robot's FORWARD/BACK position while it does something else — mainly
while strafing. The sibling of heading_hold.py: same shape, same gain units,
different axis and a different sensor.

    heading_hold : gyro heading  -> omega   (rotation)
    track_hold   : encoders      -> vx      (along-track position)

WHY THIS EXISTS (strafe runs, 28 Sep 2026)
A commanded pure strafe does not travel sideways in a straight line. Measured
creep along-track, per 100 mm of strafe:

    duty 0.20   8.9 mm toward the wall,  -0.2 mm away
    duty 0.27   5.0                      -0.4
    duty 0.35   4.6                       0.9
    duty 0.50   1.6                       1.7

On a 280 mm leg that is 25 mm of unwanted travel at duty 0.20 and about 5 mm at
0.50. In a strafe the four wheels' fore/aft components are meant to cancel; near
the dead-band the weakest wheel contributes less than its share and they do not,
which is why the creep shrinks as duty rises and why it is direction-dependent.

PICK THE RIGHT SENSOR — THIS IS THE WHOLE GAME
Measured against a taped floor line on 28 Sep: a strafe leg of ~280 mm moves the
robot 25-70 mm along-track, while the ENCODERS report 1-3 mm. The wheels are not
turning that far -- the chassis is sliding, with the rollers scrubbing. An
encoder closes the loop on wheel rotation, so it cannot see this at all.

    from_encoders()   cheap, no extra sensor, drift-free over a leg,
                      but BLIND to chassis slip. Use it only when slip is
                      known to be small (driving straight, not strafing).
    from_range()      any sensor measuring distance to something fixed along
                      the robot's axis: the rear ToF against a wall behind, or
                      the LiDAR's forward sector. Sees true chassis motion,
                      including slip. This is what a strafe needs.

The rear ToF runs at ~30 Hz and the LiDAR at 10 Hz. Both are fast enough for a
leg that lasts seconds; the range sources are lightly median-filtered here
because a single sample is noisier than an encoder count.

UNITS
    error      mm of along-track displacement since set_target()
    kp         mm/s of correction per mm of error
    ki         mm/s per mm-second
    vx         duty units, what the Pico's IK consumes

The mm/s -> duty conversion uses the measured forward speed law
(Run 1, 21 Sep): v = 372 * duty - 24.5 mm/s, i.e. 1 mm/s = 1/372 duty.

    NO DEAD-BAND TERM. The 6.6 % forward dead-band is a standing start. During a
    strafe every wheel is already rolling, so a small vx rides on top of motion
    that has already broken static friction -- the same reason heading-hold works
    with omega ~0.02 while turning in place needs 0.13. Adding a dead-band
    feed-forward here would make the correction jump instead of nudge.

USAGE
    from track_hold import TrackHold

    th = TrackHold(pico.enc)              # a callable returning [fl, fr, rl, rr]
    th.set_target()                       # hold the position we are at now
    while strafing:
        vx = th.correction()
        pico.set_twist(vx, duty * direction, hh.correction())
    th.stats()                            # mm of drift, max and rms

HEADROOM
The Pico scales every wheel down when |vx| + |vy| + |omega| > 1, which silently
slows the robot. With the defaults that is 0.12 + 0.15 = 0.27 of the budget, so
strafe duty above about 0.73 will clip. headroom_ok() says so.
"""

import math
import time

COUNTS_PER_MM   = 8.34      # forward scale, floor-measured, confirmed 21 Sep
MM_S_PER_DUTY   = 372.0     # slope of the forward speed law (Run 1)

KP_DEFAULT      = 2.0       # (mm/s) per mm  -> 10 mm off, pull back at 20 mm/s
KI_DEFAULT      = 0.5       # (mm/s) per mm-second
MAX_RATE_MM_S   = 60.0      # ceiling on the commanded correction speed
MAX_VX          = 0.12      # ceiling in duty units
DEADBAND_MM     = 1.0       # P term only; the I term keeps working inside it
I_ZONE_MM       = 60.0      # integrate only when reasonably close


class TrackHold:
    """Non-blocking along-track position controller. Call set_target() at the
    start of a leg and correction() every twist tick."""

    def __init__(self, get_position_mm, source="custom", kp=KP_DEFAULT,
                 ki=KI_DEFAULT, max_rate_mm_s=MAX_RATE_MM_S, max_vx=MAX_VX,
                 deadband_mm=DEADBAND_MM, i_zone_mm=I_ZONE_MM,
                 mm_s_per_duty=MM_S_PER_DUTY):
        """get_position_mm() returns an along-track position in mm, increasing
        FORWARD, or None when the reading is unavailable. Use the from_*
        constructors below rather than building one by hand."""
        self.get_position_mm = get_position_mm
        self.source = source
        self.kp = float(kp)
        self.ki = float(ki)
        self.max_rate = float(max_rate_mm_s)
        self.max_vx = float(max_vx)
        self.deadband = float(deadband_mm)
        self.i_zone = float(i_zone_mm)
        self.mm_s_per_duty = float(mm_s_per_duty)

        self.base = None
        self._i = 0.0
        self._last_t = None
        self._last_vx = 0.0
        self._last_err = 0.0
        self._n = 0
        self._sum_sq = 0.0
        self._max_abs = 0.0
        self._saturated_ticks = 0

    # ------------------------------------------------------------ setup

    # ---------------------------------------------------------- constructors

    @classmethod
    def from_encoders(cls, get_enc, counts_per_mm=COUNTS_PER_MM, **kw):
        """Wheel-derived position: (fl + fr + rl + rr) / 4, scaled to mm.

        BLIND TO CHASSIS SLIP — see the header. Fine for holding position while
        driving straight; not enough on its own during a strafe.
        """
        def pos():
            enc = get_enc()
            if enc is None:
                return None
            return (sum(enc) / 4.0) / counts_per_mm
        return cls(pos, source="encoders", **kw)

    @classmethod
    def from_range(cls, get_mm, facing="rear", samples=3, **kw):
        """A distance sensor pointed along the robot's axis at something fixed.

        facing="rear"  : reading grows as the robot moves forward (rear ToF)
        facing="front" : reading shrinks as it moves forward (LiDAR FWD sector)

        Takes the median of the last `samples` readings, because one range
        sample is noisier than an encoder count.
        """
        sign = 1.0 if facing == "rear" else -1.0
        hist = []

        def pos():
            v = get_mm()
            if v is None:
                return None
            hist.append(float(v))
            if len(hist) > samples:
                hist.pop(0)
            s = sorted(hist)
            return sign * s[len(s) // 2]
        return cls(pos, source="range:%s" % facing, **kw)

    # ---------------------------------------------------------- target

    def displacement_mm(self):
        """Along-track travel since set_target(), in mm. Positive = forward."""
        if self.base is None:
            return 0.0
        p = self.get_position_mm()
        if p is None:
            return self._last_err      # hold the last known error on a dropout
        return p - self.base

    def set_target(self, timeout_s=1.5, poll_s=0.05):
        """Hold the along-track position the robot is at right now.

        A range sensor drops the odd reading, so wait briefly rather than
        failing on the first miss — one None at the wrong moment used to abort
        a whole run (29 Sep).
        """
        p = self.get_position_mm()
        t_end = time.monotonic() + timeout_s
        while p is None and time.monotonic() < t_end:
            time.sleep(poll_s)
            p = self.get_position_mm()
        if p is None:
            raise RuntimeError("no along-track reading (%s) after %.1f s — "
                               "cannot set a target" % (self.source, timeout_s))
        self.base = p
        self.reset_state()
        return self.base

    def reset_state(self):
        self._i = 0.0
        self._last_t = None
        self._last_vx = 0.0
        self._last_err = 0.0
        self._n = 0
        self._sum_sq = 0.0
        self._max_abs = 0.0
        self._saturated_ticks = 0

    # ------------------------------------------------------------ control

    def error(self):
        """Signed error in mm. Positive means the robot has crept FORWARD and
        the correction should pull it back."""
        return self.displacement_mm()

    def correction(self, now=None):
        """The vx to send with this tick's twist. Call at the twist rate."""
        if self.base is None:
            return 0.0

        now = time.monotonic() if now is None else now
        dt = 0.0 if self._last_t is None else (now - self._last_t)
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.0          # first tick, or a stall too long to integrate

        err = self.error()
        self._n += 1
        self._sum_sq += err * err
        self._max_abs = max(self._max_abs, abs(err))
        self._last_err = err

        p_err = 0.0 if abs(err) < self.deadband else err

        if dt > 0.0 and abs(err) < self.i_zone and abs(self._last_vx) < self.max_vx:
            self._i += err * dt

        rate = self.kp * p_err + self.ki * self._i          # mm/s, positive = crept forward
        rate = max(-self.max_rate, min(self.max_rate, rate))

        vx = -rate / self.mm_s_per_duty                     # oppose the drift
        if vx > self.max_vx:
            vx = self.max_vx
            self._saturated_ticks += 1
        elif vx < -self.max_vx:
            vx = -self.max_vx
            self._saturated_ticks += 1

        self._last_vx = vx
        return vx

    # ------------------------------------------------------------ helpers

    def headroom_ok(self, vy, omega_max=0.15):
        return abs(vy) + self.max_vx + abs(omega_max) <= 1.0

    def max_strafe_duty(self, omega_max=0.15):
        """The largest strafe duty that still leaves room for both corrections."""
        return 1.0 - self.max_vx - abs(omega_max)

    @property
    def last_error_mm(self):
        return self._last_err

    @property
    def last_vx(self):
        return self._last_vx

    @property
    def integral_mm_s(self):
        return self._i

    def stats(self):
        rms = math.sqrt(self._sum_sq / self._n) if self._n else 0.0
        return {
            "n": self._n,
            "last_err_mm": round(self._last_err, 2),
            "max_abs_err_mm": round(self._max_abs, 2),
            "rms_err_mm": round(rms, 2),
            "integral_mm_s": round(self._i, 2),
            "saturated_ticks": self._saturated_ticks,
            "kp": self.kp,
            "ki": self.ki,
            "source": self.source,
        }

    def __repr__(self):
        return ("TrackHold(%s, kp=%.2f, ki=%.2f, max_vx=%.2f)"
                % (self.source, self.kp, self.ki, self.max_vx))
