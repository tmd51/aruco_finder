"""
heading_hold.py — IMU heading controller for aruco_finder
---------------------------------------------------------
Keeps the robot pointed at a target heading while it drives, by adding an
`omega` term to the twist that already carries `vx` / `vy`.

WHY THIS EXISTS (Run 1, 21 Sep 2026, run1_20260921_150143)
    forward legs at duty 0.20-0.27 : +12 to +28 deg per 1200 mm (FR wheel 3-6 % slow)
    reverse legs at every duty     : -8 to -22 deg per 1200 mm, with all four
                                     wheels matched to within 1 % -- so it is NOT
                                     a wheel-speed effect and a per-wheel velocity
                                     loop cannot fix it
    hard stops from duty 0.90      : +13 to +18 deg of spin
Closing the loop on the gyro corrects all three, whatever the cause.

WHERE IT RUNS
    On the Pi 5, because that is where the IMU is. It reads imu.IMU at 100 Hz
    and returns an omega for the 20 Hz twist stream. The Pico firmware (v8) is
    NOT involved and does not change.

USAGE
    from heading_hold import HeadingHold

    hh = HeadingHold(imu)           # imu = an already-started imu.IMU
    hh.set_target()                 # hold whatever heading we have right now
    while driving:
        omega = hh.correction()     # call this every twist tick (20 Hz)
        pico.set_twist(vx, 0.0, omega)
    print(hh.stats())               # max / rms heading error for the leg

UNITS, and why the gains are in these units
    heading   degrees, CW positive           (imu.py convention)
    kp        deg/s of turn per deg of error -- "10 deg off -> turn back at 20 deg/s"
    ki        deg/s per deg-second           -- cancels a steady pull
    omega     duty units, what the Pico's mecanum IK consumes:
                  fl = vx - vy - omega ...
The controller works in deg/s and converts to omega at the very end using
OMEGA_PER_DEG_S from the calibration file. That way the gains keep their meaning
if the robot, the wheels or the battery change; only the calibration moves.

OMEGA SIGN
    Established by calibration, not by assumption. omega_per_deg_s carries the
    sign, so a wiring or convention change is a re-calibration, not a code edit.
    Note the Pico's IK applies omega independently of vx, so the same omega turns
    the robot the same way forwards and backwards. No sign flip for reverse legs.
    Measured 28 Sep: omega_per_deg_s = -0.0102.

SPINNING IN PLACE IS NOT THE SAME AS CORRECTING WHILE DRIVING
    The 28 Sep calibration spun the robot in place and found a hard rotation
    dead-band: omega 0.10 produced -0.08 deg/s (nothing), 0.15 gave -7.6 deg/s,
    0.22 gave -23.8 deg/s. Static friction has to be broken before the robot
    turns at all.
    While DRIVING there is no such dead-band -- the wheels are already rolling --
    which is why corrections of omega ~0.02 work, well below the in-place figure.
    So: this calibration is fine for heading-hold, and a future turn_to() that
    turns on the spot will need its own dead-band feed-forward (roughly 0.13
    omega) rather than this linear scale.

GYRO DEAD-BAND WARNING
    imu.py's GYRO_ZERO_THRESH defaults to 0.01 rad/s = 0.57 deg/s, and rates below
    it are integrated as zero. At 100 mm/s that is up to 0.6 deg per 100 mm of
    real drift that the heading can never see -- the same size as the drift we are
    trying to remove. So this module refuses to start unless the threshold has
    been lowered (run1_speed_sweep_v5.py already sets it to 0.0 for the same
    reason). Use straight_test.py --bias to check the gyro's zero-rate drift
    before trusting a low threshold.
"""

import json
import math
import os
import time

CAL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "heading_cal.json")

# ---------------------------------------------------------------- defaults
# TUNED ON HARDWARE 28 Sep 2026, after the imu.py gyro-bias fix.
#   duty 0.35, 1200 mm legs, 12 s   straight_20260928_144641
#   duty 0.70, 1200 mm legs,  5 s   straight_20260928_145717
#
# Judge a gain pair by the STEADY error mid-leg, not by the end-of-leg heading:
# the 1 s coast after the cut adds 0.4-1.2 deg at duty 0.70 for every pair alike,
# because nothing steers the robot once the motors are off. That is the decel
# ramp's problem, not the controller's.
#
#   mean error over the last half of the leg, fwd / rev
#     gains        duty 0.35        duty 0.70
#     1.0 / 0.0    -0.47 / +0.96    -0.74 / +0.48
#     2.0 / 0.0    -0.24 / +0.46    -0.14 / +0.27    P alone always leaves a
#                                                    standing offset: it needs an
#                                                    error to make a correction
#     2.0 / 0.5    +0.02 / -0.08    -0.36 / +0.22
#     3.5 / 0.8    -0.01 / -0.03    -0.12 / +0.15    <- chosen: best or tied-best
#                                                    at both speeds
#
# No clamp was hit at any gain or speed, and speed matched the open-loop baseline
# (baseline end-of-leg heading for reference: +16.5 / -26.6 deg at duty 0.35).
# 3.5 / 0.8 changes sign more often than the softer pairs (9-20 flips per leg vs
# 0-10), but the amplitude is tiny -- peak omega 0.035, about 3 % duty between
# the sides -- and the heading never wandered past 0.9 deg.
KP_DEFAULT        = 3.5     # (deg/s) per deg
KI_DEFAULT        = 0.8     # (deg/s) per deg-second
MAX_RATE_DEG_S    = 45.0    # ceiling on the commanded correction rate
MAX_OMEGA         = 0.15    # ceiling in duty units -- headroom guard, see below
DEADBAND_DEG      = 0.2     # P term only; the I term keeps working inside it
I_ZONE_DEG        = 15.0    # integrate only when reasonably close, so a big
                            # initial error cannot wind the integrator up
GYRO_THRESH_MAX   = 0.002   # rad/s = 0.11 deg/s. imu.GYRO_ZERO_THRESH must be
                            # at or below this, or the controller is blind to
                            # exactly the drift it exists to remove.

# Placeholder until the first calibration. 1 deg/s of yaw per 0.004 omega is a
# guess, deliberately conservative; nothing should rely on it.
OMEGA_PER_DEG_S_FALLBACK = 0.004


class NotCalibrated(RuntimeError):
    pass


def load_calibration(path=CAL_PATH):
    """Returns (omega_per_deg_s, meta_dict). Raises NotCalibrated if missing."""
    if not os.path.exists(path):
        raise NotCalibrated(
            "no %s -- run: python3 straight_test.py --calibrate-omega" % path)
    with open(path) as fh:
        d = json.load(fh)
    v = d.get("omega_per_deg_s")
    if not v or not math.isfinite(v):
        raise NotCalibrated("%s has no usable omega_per_deg_s" % path)
    return float(v), d


class HeadingHold:
    """
    Non-blocking heading controller. One instance per drive script; call
    set_target() at the start of each leg and correction() every twist tick.
    """

    def __init__(self, imu, kp=KP_DEFAULT, ki=KI_DEFAULT,
                 omega_per_deg_s=None, max_rate_deg_s=MAX_RATE_DEG_S,
                 max_omega=MAX_OMEGA, deadband_deg=DEADBAND_DEG,
                 i_zone_deg=I_ZONE_DEG, cal_path=CAL_PATH,
                 require_calibration=True, check_gyro_deadband=True):
        self.imu = imu
        self.kp = float(kp)
        self.ki = float(ki)
        self.max_rate = float(max_rate_deg_s)
        self.max_omega = float(max_omega)
        self.deadband = float(deadband_deg)
        self.i_zone = float(i_zone_deg)

        if omega_per_deg_s is not None:
            self.omega_per_deg_s = float(omega_per_deg_s)
            self.cal_meta = {"source": "caller"}
        else:
            try:
                self.omega_per_deg_s, self.cal_meta = load_calibration(cal_path)
            except NotCalibrated:
                if require_calibration:
                    raise
                self.omega_per_deg_s = OMEGA_PER_DEG_S_FALLBACK
                self.cal_meta = {"source": "fallback", "trustworthy": False}

        if check_gyro_deadband:
            self._check_gyro_deadband()

        self.target = None
        self._i = 0.0            # integral, deg-seconds
        self._last_t = None
        self._last_omega = 0.0
        self._last_err = 0.0
        self._n = 0
        self._sum_sq = 0.0
        self._max_abs = 0.0
        self._saturated_ticks = 0

    # ------------------------------------------------------------ setup

    def _check_gyro_deadband(self):
        try:
            import imu as imu_mod
            thresh = getattr(imu_mod, "GYRO_ZERO_THRESH", None)
        except Exception:
            return          # can't import it: not our business to fail here
        if thresh is not None and thresh > GYRO_THRESH_MAX:
            raise RuntimeError(
                "imu.GYRO_ZERO_THRESH is %.4f rad/s (%.2f deg/s). Rates below it "
                "integrate as zero, which hides the drift this controller exists "
                "to remove. Set imu.GYRO_ZERO_THRESH <= %.4f before constructing "
                "HeadingHold (straight_test.py does this), or pass "
                "check_gyro_deadband=False if you know why you want it."
                % (thresh, math.degrees(thresh), GYRO_THRESH_MAX))

    def heading(self):
        return float(self.imu.get_state()["heading"])

    def set_target(self, degrees=None, reset_heading=False):
        """Start holding a heading. No argument = hold the current one.

        reset_heading=True zeroes imu's integrator first, so a leg's veer reads
        straight off the log without unwrapping a long integral -- the same
        thing run1_speed_sweep_v5.py does at each leg_begin.
        """
        if reset_heading:
            self.imu.reset_heading()
            time.sleep(0.01)
        self.target = self.heading() if degrees is None else float(degrees)
        self.reset_state()
        return self.target

    def reset_state(self):
        """Clear the integrator and the per-leg error statistics."""
        self._i = 0.0
        self._last_t = None
        self._last_omega = 0.0
        self._last_err = 0.0
        self._n = 0
        self._sum_sq = 0.0
        self._max_abs = 0.0
        self._saturated_ticks = 0

    # ------------------------------------------------------------ control

    def error(self):
        """Signed heading error in degrees, wrapped to [-180, 180].

        Positive means the robot needs to turn further clockwise to reach the
        target (heading is CW positive).
        """
        if self.target is None:
            return 0.0
        e = (self.target - self.heading() + 180.0) % 360.0 - 180.0
        return e

    def correction(self, now=None):
        """The omega to send with this tick's twist. Call at the twist rate."""
        if self.target is None:
            return 0.0

        now = time.monotonic() if now is None else now
        dt = 0.0 if self._last_t is None else (now - self._last_t)
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            # first tick, or a stall long enough that integrating it would be a
            # lie. Take the proportional action only.
            dt = 0.0

        err = self.error()

        # statistics are on the true error, before any dead-band
        self._n += 1
        self._sum_sq += err * err
        self._max_abs = max(self._max_abs, abs(err))
        self._last_err = err

        p_err = 0.0 if abs(err) < self.deadband else err

        # integrate only near the target and only while not saturated
        # (anti-windup: both conditions, checked against the PREVIOUS output)
        if dt > 0.0 and abs(err) < self.i_zone and abs(self._last_omega) < self.max_omega:
            self._i += err * dt

        rate = self.kp * p_err + self.ki * self._i
        rate = max(-self.max_rate, min(self.max_rate, rate))

        omega = rate * self.omega_per_deg_s
        if omega > self.max_omega:
            omega = self.max_omega
            self._saturated_ticks += 1
        elif omega < -self.max_omega:
            omega = -self.max_omega
            self._saturated_ticks += 1

        self._last_omega = omega
        return omega

    def at_target(self, tol_deg=2.0):
        return abs(self.error()) <= tol_deg

    # read-only views, so callers can log the controller's internals without
    # reaching into private attributes
    @property
    def last_error_deg(self):
        return self._last_err

    @property
    def last_omega(self):
        return self._last_omega

    @property
    def integral_deg_s(self):
        return self._i

    # ------------------------------------------------------------ helpers

    def headroom_ok(self, vx, vy=0.0):
        """The Pico's IK scales every wheel down when |vx|+|vy|+|omega| > 1,
        which silently slows the robot. True means there is room for a full
        correction at this speed."""
        return abs(vx) + abs(vy) + self.max_omega <= 1.0

    def stats(self):
        rms = math.sqrt(self._sum_sq / self._n) if self._n else 0.0
        return {
            "n": self._n,
            "target_deg": self.target,
            "last_err_deg": round(self._last_err, 2),
            "max_abs_err_deg": round(self._max_abs, 2),
            "rms_err_deg": round(rms, 2),
            "integral_deg_s": round(self._i, 2),
            "saturated_ticks": self._saturated_ticks,
            "kp": self.kp,
            "ki": self.ki,
            "omega_per_deg_s": self.omega_per_deg_s,
        }

    def __repr__(self):
        return ("HeadingHold(kp=%.2f, ki=%.2f, omega_per_deg_s=%.5f, "
                "max_omega=%.2f, target=%s)"
                % (self.kp, self.ki, self.omega_per_deg_s, self.max_omega,
                   "None" if self.target is None else "%.2f" % self.target))


def save_calibration(omega_per_deg_s, samples=None, path=CAL_PATH, note=""):
    """Write the calibration file. straight_test.py --calibrate-omega calls this."""
    d = {
        "omega_per_deg_s": float(omega_per_deg_s),
        "measured_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "samples": samples or [],
        "note": note,
    }
    with open(path, "w") as fh:
        json.dump(d, fh, indent=1)
    return path


# ==========================================================================
# TURNS
# ==========================================================================
# HeadingHold above holds a heading while the wheels are already rolling, with
# corrections around omega 0.02. A commanded turn from standstill is a different
# problem and needs its own profile:
#
#   1. BREAK AWAY. Turning on the spot has a hard dead-band -- measured 28 Sep,
#      omega 0.10 produced 0.08 deg/s (nothing), 0.15 gave 7.6 deg/s. Every
#      command therefore carries a dead-band feed-forward; without it the
#      controller creeps below the threshold and the robot simply sits there.
#   2. CRUISE at ONE rate. Deliberately not a range: one rate means one set of
#      measured constants -- one feed-forward, one coast figure, one ramp -- so
#      the turn is repeatable rather than modelled. Turn time is then simply
#      proportional to angle.
#   3. RAMP DOWN inside SLOW_ZONE_DEG, so the last few degrees are approached
#      slowly instead of being braked hard.
#   4. ANTICIPATE THE COAST. The robot keeps rotating after the motors stop;
#      hard stops from duty 0.90 spun it 13-18 deg on 21 Sep. COAST_DEG is
#      subtracted from the target, and turn_test.py measures it.
#   5. SETTLE. Done when the error has been inside TOL_DEG for SETTLE_TICKS in
#      a row, so one noisy sample doesn't end the turn early.

# MEASURED 29 Sep (turn_20260929_125138), both directions:
#     omega 0.25 -> 30.0 deg/s    coast 2.8 deg
#     omega 0.35 -> 48.0 deg/s    coast 4.6 deg
#     omega 0.45 -> 66.4 deg/s    coast 7.4 deg
#     omega 0.60 -> 94.3 deg/s    coast 11.6 deg
# Fit: 184 deg/s per unit omega, zero at omega 0.087 (rolling), against a 0.13
# breakaway dead-band -- the same split strafing showed. Clockwise and
# counter-clockwise agree within 1 %, which driving never did.
# Coast is consistently 0.106 s of rotation, so COAST_DEG scales with the rate
# rather than being a constant.
OMEGA_DEADBAND   = 0.13     # breakaway; nothing moves below it from a standstill
OMEGA_CRUISE     = 0.35     # the one turn rate: 48 deg/s, 90 deg in ~2 s
OMEGA_CREEP_MAX  = 0.22     # ceiling while inside the slow zone (~25 deg/s)
SLOW_ZONE_DEG    = 25.0     # start ramping down here
TOL_DEG          = 1.0      # "arrived"
SETTLE_TICKS     = 3        # consecutive ticks inside TOL_DEG
COAST_S          = 0.106    # seconds of rotation lost after the motors stop
DEG_S_PER_OMEGA  = 184.0    # slope of the measured rate law
OMEGA_ZERO       = 0.087    # rolling intercept of that law
TURN_TIMEOUT_S   = 20.0     # FLOOR only -- the real timeout scales with the
                            # commanded angle, see _timeout_for(). A fixed 20 s
                            # silently truncated every --seat-check 1800 on
                            # 30 Sep: 1800 deg at 48 deg/s needs 37.5 s, so the
                            # turn stopped at ~985 deg and the run looked like a
                            # 30 % gyro error instead of a timeout.
TIMEOUT_MARGIN   = 2.0      # multiple of the predicted turn time
TIMEOUT_SLACK_S  = 8.0      # plus this, for break-away, creep and settle
RUNAWAY_DEG      = 8.0      # if the error grows this much past its best, stop
RUNAWAY_S        = 1.0
NUDGE_MARGIN     = 0.02     # added to the dead-band when creeping the last
                            # degrees in, so the robot actually breaks away
STOPPED_DEG_S    = 2.0      # below this the robot counts as stopped

# ARRIVAL LEAD -- measured 29 Sep from the cumulative run (turn_20260929_140458).
# Twenty 90 deg turns the same way ended 7.37 deg short: -0.369 deg per turn,
# sd 0.37, every individual turn inside the 1.0 deg tolerance.
#
# WHERE THE BIAS COMES FROM -- and it is not the coast. By the time the ramp
# reaches the cut point the robot is only doing ~8 deg/s, so it coasts well
# under a degree; the 5.13 deg coast figure never lands the turn. What lands it
# is the arrival creep: nudge, coast, wait, nudge, in steps of about 0.58 deg
# (11.6 deg/s for one 50 ms tick). The turn ends on the FIRST step that falls
# inside the +/-1.0 deg band, and it is always approaching from the short side,
# so it settles on the near edge -- about half a band short, every time.
# Half of 1.0 is 0.5; measured 0.37, the difference being the step size.
#
# THE FIX IS TO AIM PAST THE TARGET by that bias, so the band straddles the
# target instead of resting against its near edge. Note this is NOT a coast
# adjustment: leading the power cut does nothing, because the creep loop
# re-closes from wherever the coast leaves off. Verified in simulation -- see
# the docs for 29 Sep.
LEAD_DEG         = 0.37


def turn_rate_for(omega):
    """Predicted turn rate, deg/s, from the measured law."""
    mag = max(0.0, abs(omega) - OMEGA_ZERO) * DEG_S_PER_OMEGA
    return math.copysign(mag, omega)


def coast_for(omega_cruise, coast_s=COAST_S):
    """Degrees the robot keeps turning after the motors stop, at this rate."""
    return abs(turn_rate_for(omega_cruise)) * coast_s


def _timeout_for(angle_deg, omega_cruise):
    """A timeout that scales with the job. Never shorter than TURN_TIMEOUT_S."""
    rate = abs(turn_rate_for(omega_cruise))
    if rate <= 1.0:                      # below break-away; nothing will move
        return TURN_TIMEOUT_S
    predicted = abs(float(angle_deg)) / rate
    return max(TURN_TIMEOUT_S, predicted * TIMEOUT_MARGIN + TIMEOUT_SLACK_S)


class Turn:
    """A single commanded turn. Non-blocking, like HeadingHold.

        t = Turn(imu, 90.0)            # 90 deg clockwise from where we are now
        while not t.done():
            pico.set_twist(0.0, 0.0, t.omega())
            time.sleep(0.05)
        pico.set_twist(0.0)
        t.stats()

    Heading is CW-positive (imu.py), so a positive angle turns clockwise.
    """

    def __init__(self, imu, angle_deg, omega_cruise=OMEGA_CRUISE,
                 deadband=OMEGA_DEADBAND, creep_max=OMEGA_CREEP_MAX,
                 slow_zone_deg=SLOW_ZONE_DEG, tol_deg=TOL_DEG,
                 coast_deg=None, settle_ticks=SETTLE_TICKS,
                 timeout_s=None, from_heading=None,
                 omega_sign=None, cal_path=CAL_PATH, lead_deg=LEAD_DEG):
        self.imu = imu
        self.angle = float(angle_deg)
        self.omega_cruise = abs(float(omega_cruise))
        self.deadband = abs(float(deadband))
        self.creep_max = abs(float(creep_max))
        self.slow_zone = abs(float(slow_zone_deg))
        self.tol = abs(float(tol_deg))
        self.coast = (coast_for(self.omega_cruise) if coast_deg is None
                      else abs(float(coast_deg)))
        self.lead = abs(float(lead_deg))

        # WHICH WAY DOES POSITIVE OMEGA TURN? Measured, never assumed. On this
        # robot positive omega turns COUNTER-clockwise while heading is
        # CW-positive, so commanding sign(error) directly drives the heading
        # AWAY from the target -- which is exactly what happened on 29 Sep:
        # every commanded turn ran to its 20 s timeout and the cumulative test
        # spun the robot 55 revolutions. The sign comes from the same
        # calibration HeadingHold uses.
        if omega_sign is not None:
            self.omega_sign = 1.0 if omega_sign >= 0 else -1.0
        else:
            try:
                k, _ = load_calibration(cal_path)
                self.omega_sign = 1.0 if k >= 0 else -1.0
            except NotCalibrated:
                self.omega_sign = -1.0      # measured value for this robot
        self.settle_ticks = int(settle_ticks)
        self.timeout_s = (_timeout_for(angle_deg, self.omega_cruise)
                          if timeout_s is None else float(timeout_s))

        self.start = self.heading() if from_heading is None else float(from_heading)
        self.target = self.start + self.angle       # the TRUE target: reporting
        self.dir = 1.0 if self.angle >= 0 else -1.0
        # What the controller actually drives to. Aiming LEAD_DEG past the
        # target centres the settle band on it instead of letting the turn rest
        # against the band's near edge. Reporting still uses self.target, so
        # error_deg and overshoot_deg stay honest.
        self.aim = self.target + self.dir * self.lead

        self._t0 = time.monotonic()
        self._in_tol = 0
        self._peak_rate = 0.0
        self._last_h = self.start
        self._last_t = self._t0
        self._max_overshoot = 0.0
        self._ticks = 0
        self._finished = False
        self._stopped_ticks = 0
        self._best_rem = abs(self.angle)
        self._worse_since = None
        self.runaway = False

    def heading(self):
        return float(self.imu.get_state()["heading"])

    def remaining(self):
        """Degrees still to turn, to the AIM point the controller drives to.
        Signed: same sign as the commanded angle until the aim is passed."""
        return self.aim - self.heading()

    def remaining_true(self):
        """Degrees still to turn to the true target. For reporting."""
        return self.target - self.heading()

    def omega(self):
        """The omega to send this tick."""
        rem = self.remaining()
        self._ticks += 1

        now = time.monotonic()
        h = self.heading()
        dt = now - self._last_t
        rate = 0.0
        if dt > 0:
            rate = abs(h - self._last_h) / dt
            self._peak_rate = max(self._peak_rate, rate)
        self._stopped_ticks = (self._stopped_ticks + 1) if rate < STOPPED_DEG_S else 0
        self._last_h, self._last_t = h, now

        # overshoot: gone past the TRUE target, in the commanded direction
        past = -self.remaining_true() * self.dir
        if past > self._max_overshoot:
            self._max_overshoot = past

        if abs(rem) <= self.tol:
            self._in_tol += 1
        else:
            self._in_tol = 0

        # runaway guard: the error should shrink. If it grows and keeps growing,
        # something is inverted -- stop instead of spinning until the timeout.
        if abs(rem) < self._best_rem:
            self._best_rem = abs(rem)
            self._worse_since = None
        elif abs(rem) > self._best_rem + RUNAWAY_DEG:
            if self._worse_since is None:
                self._worse_since = now
            elif now - self._worse_since > RUNAWAY_S:
                self.runaway = True
                self._finished = True
                return 0.0

        if self.done():
            return 0.0

        # Stop early by the coast angle so the robot drifts onto the target.
        # But if it has already stopped and is still outside tolerance, the
        # coast has been spent -- creep the rest of the way, or the turn sits
        # there commanding zero forever waiting for a settle that cannot come.
        rate_now = 0.0
        if dt > 0:
            rate_now = abs(h - self._last_h) / dt if dt else 0.0
        effective = abs(rem) - self.coast
        if effective <= 0.0:
            if self._peak_rate > STOPPED_DEG_S and self._stopped_ticks >= 3:
                sign = 1.0 if rem > 0 else -1.0
                return sign * (self.deadband + NUDGE_MARGIN) * self.omega_sign
            return 0.0

        if effective >= self.slow_zone:
            mag = self.omega_cruise
        else:
            # ramp down, but never below the dead-band or the robot stalls
            frac = effective / self.slow_zone
            mag = self.deadband + frac * (self.creep_max - self.deadband)
            mag = min(mag, self.omega_cruise)

        sign = 1.0 if rem > 0 else -1.0
        return sign * mag * self.omega_sign

    def done(self):
        if self._finished:
            return True
        if self._in_tol >= self.settle_ticks:
            self._finished = True
        elif time.monotonic() - self._t0 > self.timeout_s:
            self._finished = True
        return self._finished

    def timed_out(self):
        return (time.monotonic() - self._t0 > self.timeout_s
                and self._in_tol < self.settle_ticks)

    def stats(self):
        return {
            "angle_cmd_deg": round(self.angle, 2),
            "start_deg": round(self.start, 2),
            "target_deg": round(self.target, 2),
            "final_deg": round(self.heading(), 2),
            "error_deg": round(self.heading() - self.target, 2),
            "overshoot_deg": round(max(0.0, self._max_overshoot), 2),
            "peak_rate_deg_s": round(self._peak_rate, 1),
            "seconds": round(time.monotonic() - self._t0, 2),
            "ticks": self._ticks,
            "timed_out": self.timed_out(),
            "runaway": self.runaway,
            "omega_sign": self.omega_sign,
            "omega_cruise": self.omega_cruise,
            "coast_deg": round(self.coast, 2),
            "lead_deg": self.lead,
            "aim_deg": round(self.aim, 2),
            "timeout_s": round(self.timeout_s, 1),
        }

    def __repr__(self):
        return ("Turn(%+.1f deg, cruise=%.2f, deadband=%.2f, coast=%.1f)"
                % (self.angle, self.omega_cruise, self.deadband, self.coast))
