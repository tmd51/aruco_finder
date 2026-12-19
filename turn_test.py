#!/usr/bin/env python3
"""
turn_test.py — characterise turning on aruco_finder
----------------------------------------------------
Straight driving and strafing are measured (28-29 Sep). Turning is the axis
nobody has characterised, and it is the awkward one: on the spot, every wheel
is scrubbing its rollers sideways, so the dead-band is high and there is real
angular momentum to shed at the end.

WHAT WE KNEW GOING IN (the omega calibration, 28 Sep, three points, one way)
    omega 0.10 -> -0.08 deg/s   nothing: below the dead-band
    omega 0.15 -> -7.56 deg/s
    omega 0.22 -> -23.81 deg/s
So the dead-band is about 0.13 and the response is NOT linear from the origin.

THE THREE MODES

  1. python3 turn_test.py --rate-sweep
        Spins at omega 0.25 / 0.35 / 0.45 / 0.60, both directions, and measures
        the actual rate, the COAST after the motors stop, and how far the robot
        translates. This picks the single cruise rate everything else uses.

  2. python3 turn_test.py --angles
        Commanded turns through heading_hold.Turn at that one rate: 15, 30, 45,
        90, 180, 270 degrees, both directions, repeated. Small angles are the
        hard case — they are all break-away and coast with no cruise phase —
        which is why they are in the list even though navigation mostly wants
        45 / 90 / 180 / 270.

  3. python3 turn_test.py --cumulative 20
        Twenty 90 deg turns the same way. The heading should read 1800 deg;
        whatever it reads instead is the per-turn error times twenty. Position
        drift over the twenty is the number a search pattern will really feel.

WHY ONE CRUISE RATE
One rate means one set of measured constants — one dead-band feed-forward, one
coast figure, one ramp — so a turn is repeatable rather than modelled, and turn
time is simply proportional to angle. A robot that turns 90 deg to within a
degree every time beats one that turns fast and needs a model to predict it.

MEASURING TRANSLATION THROUGH A TURN
Neither ToF can do this: they point at fixed angles on the robot, so a 90 deg
turn changes what they are looking at entirely. The LiDAR can, because it sees
all round. `wall_fix()` rotates the scan into the ARENA frame using the IMU
heading and takes the median range in a cone about each of the four arena
directions. Comparing that fix before and after a turn gives the translation,
whatever the robot's heading did in between.
    Assumes: a roughly rectangular space with walls the LiDAR can see, and the
    robot staying in the same cell. Full scans are logged either way, so a
    better estimate can be made offline.

SETUP
Clear floor, at least 500 mm around the robot, walls visible to the LiDAR.
Ctrl-C stops everything.
"""

import argparse
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run1_speed_sweep_v5 as v5
import straight_test as st
import heading_hold as hh_mod
from heading_hold import Turn

SCRIPT_VERSION = "turn-test-v1"

TWIST_HZ      = v5.TWIST_HZ
RATE_OMEGAS   = [0.25, 0.35, 0.45, 0.60]
RATE_SPIN_S   = 3.0          # measured window per rate
RATE_SETTLE_S = 0.8          # excluded spin-up
COAST_WATCH_S = 2.0          # after the cut, to catch the whole coast
ANGLES        = [15, 30, 45, 90, 180, 270]
REPEATS       = 2
PAUSE_S       = 1.5
ARENA_DIRS    = [("front", 180.0), ("left", 90.0), ("right", 270.0), ("rear", 0.0)]
CONE_DEG      = 12.0

T0 = time.monotonic()
ABORT = False


def say(name, **kw):
    print("[%7.2f] %-14s %s" % (time.monotonic() - T0, name,
                                " ".join("%s=%s" % kv for kv in kw.items())),
          flush=True)


def _sigint(sig, frm):
    global ABORT
    ABORT = True
    print("\n  Ctrl-C — stopping.", flush=True)


class Aborted(RuntimeError):
    pass


class TurnRig(st.Rig):
    """The usual rig, plus the LiDAR — which is the only sensor here that can
    measure position independently of which way the robot is pointing."""

    LOG_PREFIX = "turn"
    VERSION = SCRIPT_VERSION

    def __init__(self, tag, note="", lidar=True):
        super().__init__(tag, note=note)
        self.rows = []
        self.lidar = None
        if lidar:
            self.lidar = v5.LidarPoller(self.log, full=True)
            if not self.lidar.ok:
                self.close(status="aborted: no LiDAR")
                raise SystemExit("the LiDAR did not start — it is the only way "
                                 "to measure translation through a turn")
            t0 = time.monotonic()
            while self.scan() is None and time.monotonic() - t0 < 6.0:
                time.sleep(0.1)
            if self.scan() is None:
                self.close(status="aborted: no LiDAR scan")
                raise SystemExit("no scans from the LiDAR")

    def scan(self):
        try:
            s = self.lidar.dev.get_state()
            return None if s is None else s["scan"]
        except Exception:
            return None

    fix_sign = +1.0          # set by detect_fix_sign(); see there for why

    def wall_fix(self, samples=3):
        """Median range to each arena direction, with the scan rotated into the
        arena frame by the current heading. Returns a dict, or None.

        This is what makes translation measurable through a turn: the robot can
        point anywhere, and 'front' still means the same wall.
        """
        acc = {name: [] for name, _ in ARENA_DIRS}
        for _ in range(samples):
            scan = self.scan()
            if not scan:
                time.sleep(0.05)
                continue
            hd = self.heading()
            for name, ctr in ARENA_DIRS:
                d = []
                for p in scan:
                    # robot-frame angle -> arena frame. Whether heading adds or
                    # subtracts depends on the LiDAR's angular sense against
                    # imu.py's CW-positive heading, which is not documented
                    # anywhere — so detect_fix_sign() measures it instead of
                    # assuming, and sets fix_sign.
                    a = (p["angle"] + self.fix_sign * hd) % 360.0
                    if abs(((a - ctr + 180.0) % 360.0) - 180.0) <= CONE_DEG and p["distance"]:
                        d.append(p["distance"])
                if d:
                    d.sort()
                    acc[name].append(d[len(d) // 2])
            time.sleep(0.05)
        out = {}
        for name, vals in acc.items():
            if vals:
                vals.sort()
                out[name] = float(vals[len(vals) // 2])
        return out or None

    @staticmethod
    def binned(scan, heading, sign, bin_deg=2.0):
        """The scan as {arena-frame bin -> median range}. The comparison unit
        for sign detection."""
        acc = {}
        for p in scan or []:
            if not p["distance"]:
                continue
            a = (p["angle"] + sign * heading) % 360.0
            acc.setdefault(int(a / bin_deg), []).append(p["distance"])
        out = {}
        for k, v in acc.items():
            v.sort()
            out[k] = v[len(v) // 2]
        return out

    @staticmethod
    def scan_diff(a, b):
        """Mean absolute difference over the bins both scans share."""
        common = set(a) & set(b)
        if len(common) < 20:
            return None
        return sum(abs(a[k] - b[k]) for k in common) / len(common)

    def detect_fix_sign(self, cruise, coast, tol):
        """Work out whether the scan rotates with +heading or -heading.

        Take a scan, turn 90 deg, take another, and rotate both into the arena
        frame each way. The surroundings did not move, so the CORRECT sign makes
        the two scans line up; the wrong one has them 180 deg apart and the
        ranges disagree wildly.

        This replaces comparing wall fixes, which needed opposite pairs of walls
        to be visible. On 29 Sep that returned the same score for both signs
        because no pair was visible at all: the arena walls are 50 mm tall and
        the LiDAR looks straight over them, so it sees the ROOM, not the arena.
        Correlating whole scans works with whatever the LiDAR can actually see.
        """
        scan0 = self.scan()
        h0 = self.heading()
        best = None
        fixes = {}
        for sign in (+1.0, -1.0):
            self.fix_sign = sign
            fixes[sign] = self.wall_fix()
        t = Turn(self.imu.dev, 90.0, omega_cruise=cruise, coast_deg=coast, tol_deg=tol)
        period = 1.0 / TWIST_HZ
        nxt = time.monotonic()
        try:
            while not t.done():
                if ABORT:
                    break
                self.pico.set_twist(0.0, 0.0, t.omega())
                nxt += period
                time.sleep(max(0.0, nxt - time.monotonic()))
        finally:
            self.pico.set_twist(0.0)
        time.sleep(0.8)

        scan1 = self.scan()
        h1 = self.heading()
        scores = {}
        ref = self.binned(scan0, h0, +1.0) if scan0 else None
        for sign in (+1.0, -1.0):
            a = self.binned(scan0, h0, sign) if scan0 else None
            b = self.binned(scan1, h1, sign) if scan1 else None
            d = self.scan_diff(a, b) if (a and b) else None
            scores[sign] = d
            print("   fix sign %+d -> scans differ by %s mm"
                  % (sign, "n/a" if d is None else "%.0f" % d))
            if d is not None and (best is None or d < best[1]):
                best = (sign, d)
        if best is None:
            print("   !! could not compare scans — leaving the sign at +1 and")
            print("      treating translation figures as unreliable.")
            self.log.put("event", name="fix_sign_failed", scores=scores)
            self.fix_sign = +1.0
            best = (+1.0, None)
        elif (scores[1.0] is not None and scores[-1.0] is not None
              and abs(scores[1.0] - scores[-1.0]) < 30.0):
            print("   !! both signs match equally well — the surroundings are too")
            print("      symmetric here. Move the robot near a corner and re-run,")
            print("      or treat translation figures as unreliable.")
            self.log.put("event", name="fix_sign_ambiguous", scores=scores)
        self.fix_sign = best[0]
        self.log.put("event", name="fix_sign", sign=best[0],
                     score=None if best[1] is None else round(best[1], 1))
        print("   using fix sign %+d" % best[0])
        # leave the robot where it started
        back = Turn(self.imu.dev, -90.0, omega_cruise=cruise, coast_deg=coast, tol_deg=tol)
        nxt = time.monotonic()
        try:
            while not back.done():
                if ABORT:
                    break
                self.pico.set_twist(0.0, 0.0, back.omega())
                nxt += period
                time.sleep(max(0.0, nxt - time.monotonic()))
        finally:
            self.pico.set_twist(0.0)
        time.sleep(0.5)
        return best[0]

    @staticmethod
    def fix_delta(a, b):
        """Translation between two wall fixes, in arena mm. Positive 'front'
        means the robot moved toward the front wall."""
        if not a or not b:
            return {}
        out = {}
        for k in ("front", "left", "right", "rear"):
            if k in a and k in b:
                out[k] = round(a[k] - b[k], 1)
        # a rectangular space gives two independent estimates of each axis
        if "front" in out and "rear" in out:
            out["along_mm"] = round((out["front"] - out["rear"]) / 2.0, 1)
        if "left" in out and "right" in out:
            out["lateral_mm"] = round((out["left"] - out["right"]) / 2.0, 1)
        return out

    def close(self, status="ok", extra=None):
        try:
            if getattr(self, "lidar", None):
                self.lidar.close()
        except Exception:
            pass
        extra = dict(extra or {})
        if not extra.get("rows") and getattr(self, "rows", None):
            extra["rows"] = self.rows
            extra["rows_from"] = "rig fallback"
        super().close(status=status, extra=extra)


# --------------------------------------------------------------------------
# mode 1 — rate sweep: how fast, how far it coasts, how far it wanders
# --------------------------------------------------------------------------

def spin_once(rig, omega, spin_s=RATE_SPIN_S):
    fix0 = rig.wall_fix()
    rig.imu.reset_heading()
    time.sleep(0.1)

    rig.pico.set_twist(0.0, 0.0, omega)
    time.sleep(RATE_SETTLE_S)                 # exclude spin-up
    h0, t0 = rig.heading(), time.monotonic()
    time.sleep(spin_s)
    h1, t1 = rig.heading(), time.monotonic()
    rig.pico.set_twist(0.0)                   # cut

    # watch the coast until the heading stops changing
    h_prev, still = h1, 0
    t_cut = time.monotonic()
    while time.monotonic() - t_cut < COAST_WATCH_S:
        time.sleep(0.1)
        h_now = rig.heading()
        if abs(h_now - h_prev) < 0.05:
            still += 1
            if still >= 3:
                break
        else:
            still = 0
        h_prev = h_now
    h_rest = rig.heading()
    time.sleep(0.4)
    fix1 = rig.wall_fix()

    rate = (h1 - h0) / (t1 - t0)
    coast = h_rest - h1
    row = dict(mode="rate", omega=omega,
               rate_deg_s=round(rate, 1),
               coast_deg=round(coast, 1),
               spin_deg=round(h_rest - 0.0, 1),
               translation=rig.fix_delta(fix1, fix0))
    rig.log.put("event", name="rate_point", **row)
    rig.rows.append(row)
    say("rate_point", omega=omega, deg_s=row["rate_deg_s"],
        coast=row["coast_deg"], move=row["translation"].get("along_mm"))
    return row


def mode_rate(rig, omegas):
    print("\nRATE SWEEP — the robot spins in place. Clear 500 mm all round.\n")
    rows = []
    for om in omegas:
        for sign in (+1, -1):
            if ABORT:
                return {"rows": rows}
            rows.append(spin_once(rig, sign * om))
            time.sleep(PAUSE_S)

    print("\n" + "=" * 78)
    print("  %-8s %-5s %10s %10s %12s %12s" %
          ("omega", "dir", "deg/s", "coast deg", "along mm", "lateral mm"))
    print("  " + "-" * 74)
    for r in rows:
        t = r["translation"]
        print("  %-8.2f %-5s %10.1f %10.1f %12s %12s" %
              (abs(r["omega"]), "cw" if r["omega"] > 0 else "ccw",
               abs(r["rate_deg_s"]), r["coast_deg"],
               t.get("along_mm", "-"), t.get("lateral_mm", "-")))
    print("=" * 78)
    print("  coast deg  : how far it keeps turning after the motors stop.")
    print("               This becomes COAST_DEG in heading_hold.py.")
    print("  along/lat  : how far the robot moved while spinning, from the")
    print("               LiDAR wall fix. A pivot that walks is a pose error.")

    fwd = [r for r in rows if r["omega"] > 0]
    rev = [r for r in rows if r["omega"] < 0]
    if fwd and rev:
        print("\n  direction symmetry (deg/s at each omega):")
        for a, b in zip(fwd, rev):
            d = abs(a["rate_deg_s"]) - abs(b["rate_deg_s"])
            print("    omega %.2f : cw %6.1f   ccw %6.1f   difference %+.1f (%+.0f %%)"
                  % (abs(a["omega"]), abs(a["rate_deg_s"]), abs(b["rate_deg_s"]),
                     d, 100.0 * d / max(abs(b["rate_deg_s"]), 1e-6)))
    # fit the rate law and the coast, and say what to use
    good = [r for r in rows if abs(r["rate_deg_s"]) > 1.0]
    if len(good) >= 2:
        xs = [abs(r["omega"]) for r in good]
        ys = [abs(r["rate_deg_s"]) for r in good]
        n = len(xs); sx = sum(xs); sy = sum(ys)
        sxx = sum(x * x for x in xs); sxy = sum(x * y for x, y in zip(xs, ys))
        slope = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        zero = -((sy - slope * sx) / n) / slope
        coast_s = sum(abs(r["coast_deg"] / r["rate_deg_s"]) for r in good) / len(good)
        print("\n  rate law   : %.0f deg/s per unit omega, zero at omega %.3f"
              % (slope, zero))
        print("  coast      : %.3f s of rotation, so coast_deg scales with rate"
              % coast_s)
        print("\n  Put these in heading_hold.py:")
        print("      DEG_S_PER_OMEGA  = %.0f" % slope)
        print("      OMEGA_ZERO       = %.3f" % zero)
        print("      COAST_S          = %.3f" % coast_s)
        print("  then pick OMEGA_CRUISE from the table above and run --angles.")
    return {"rows": rows}


# --------------------------------------------------------------------------
# mode 2 — commanded turns
# --------------------------------------------------------------------------

def do_turn(rig, angle_deg, cruise, coast, tol, lead=None):
    if lead is None:
        lead = hh_mod.LEAD_DEG
    fix0 = rig.wall_fix()
    rig.imu.reset_heading()
    time.sleep(0.1)
    t = Turn(rig.imu.dev, angle_deg, omega_cruise=cruise, coast_deg=coast,
             tol_deg=tol, lead_deg=lead)
    rig.log.put("event", name="turn_begin", angle=angle_deg, cruise=cruise,
                coast=coast, lead=lead)

    period = 1.0 / TWIST_HZ
    nxt = time.monotonic()
    try:
        while not t.done():
            if ABORT:
                raise Aborted("operator abort")
            om = t.omega()
            rig.pico.set_twist(0.0, 0.0, om)
            rig.log.put("turn", rem=round(t.remaining(), 2), omega=round(om, 3))
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
    finally:
        rig.pico.set_twist(0.0)

    time.sleep(0.6)                       # let the coast finish before measuring
    s = t.stats()
    s["final_deg"] = round(rig.heading(), 2)
    s["error_deg"] = round(rig.heading() - t.target, 2)
    fix1 = rig.wall_fix()
    s["translation"] = rig.fix_delta(fix1, fix0)
    s["mode"] = "angle"
    rig.log.put("event", name="turn_end", **s)
    rig.rows.append(s)
    say("turn_end", cmd=angle_deg, err=s["error_deg"], over=s["overshoot_deg"],
        s=s["seconds"], move=s["translation"].get("along_mm"))
    return s


def mode_angles(rig, angles, repeats, cruise, coast, tol, lead=None):
    if lead is None:
        lead = hh_mod.LEAD_DEG
    print("\nANGLE SWEEP at omega %.2f, coast %.1f deg, lead %.2f deg\n"
          % (cruise, coast, lead))
    rows = []
    for ang in angles:
        for sign in (+1, -1):
            for _ in range(repeats):
                if ABORT:
                    return {"rows": rows}
                rows.append(do_turn(rig, sign * ang, cruise, coast, tol, lead))
                time.sleep(PAUSE_S)

    print("\n" + "=" * 86)
    print("  %-8s %-5s %9s %10s %9s %10s %10s" %
          ("angle", "dir", "error", "overshoot", "seconds", "along mm", "lat mm"))
    print("  " + "-" * 82)
    for r in rows:
        t = r["translation"]
        print("  %-8.0f %-5s %9.2f %10.2f %9.2f %10s %10s" %
              (abs(r["angle_cmd_deg"]), "cw" if r["angle_cmd_deg"] > 0 else "ccw",
               r["error_deg"], r["overshoot_deg"], r["seconds"],
               t.get("along_mm", "-"), t.get("lateral_mm", "-")))
    print("=" * 86)

    by_angle = {}
    for r in rows:
        by_angle.setdefault(abs(r["angle_cmd_deg"]), []).append(r)
    print("\n  per angle: mean |error|, worst error, mean |translation|")
    for a in sorted(by_angle):
        rs = by_angle[a]
        errs = [abs(r["error_deg"]) for r in rs]
        mv = [abs(r["translation"].get("along_mm", 0.0)) for r in rs]
        print("    %3.0f deg : mean %.2f, worst %.2f, moved %.0f mm"
              % (a, sum(errs) / len(errs), max(errs), sum(mv) / len(mv)))
    print("\n  Small angles are the hard case: all break-away and coast, no")
    print("  cruise phase. If 15 and 30 are poor, plan one big turn rather")
    print("  than several small ones.")
    return {"rows": rows, "cruise": cruise, "coast": coast, "lead": lead}


# --------------------------------------------------------------------------
# mode 3 — cumulative
# --------------------------------------------------------------------------

def mode_cumulative(rig, n, step, cruise, coast, tol, lead=None, seat=False):
    if lead is None:
        lead = hh_mod.LEAD_DEG
    print("\nCUMULATIVE — %d turns of %.0f deg, same direction (%.0f deg total)"
          % (n, step, n * step))
    print("             lead %.2f deg\n" % lead)
    fix0 = rig.wall_fix()
    rig.imu.reset_heading()
    time.sleep(0.1)
    total_cmd = 0.0
    rows = []
    for i in range(n):
        if ABORT:
            break
        t = Turn(rig.imu.dev, step, omega_cruise=cruise, coast_deg=coast,
                 tol_deg=tol, lead_deg=lead)
        period = 1.0 / TWIST_HZ
        nxt = time.monotonic()
        try:
            while not t.done():
                if ABORT:
                    break
                rig.pico.set_twist(0.0, 0.0, t.omega())
                nxt += period
                time.sleep(max(0.0, nxt - time.monotonic()))
        finally:
            rig.pico.set_twist(0.0)
        time.sleep(0.5)
        total_cmd += step
        err = rig.heading() - total_cmd
        rows.append(dict(mode="cumulative", n=i + 1, commanded=total_cmd,
                         heading=round(rig.heading(), 2), error_deg=round(err, 2)))
        rig.log.put("event", name="cumulative_step", **rows[-1])
        print("   turn %2d of %d: commanded %6.0f, heading %7.2f, error %+6.2f"
              % (i + 1, n, total_cmd, rig.heading(), err), flush=True)
        time.sleep(PAUSE_S)

    fix1 = rig.wall_fix()
    move = rig.fix_delta(fix1, fix0)
    done_n = len(rows)
    err = rows[-1]["error_deg"] if rows else 0.0
    print("\n" + "=" * 70)
    print("  %d turns of %.0f deg = %.0f deg commanded" % (done_n, step, total_cmd))
    print("  heading reads %.2f, error %+.2f deg  (%+.3f deg per turn)"
          % (rig.heading(), err, err / max(done_n, 1)))
    print("  position moved: %s" % (move or "no LiDAR fix"))
    print("=" * 70)
    print("  The per-turn figure is what accumulates across a search pattern.")
    print("  So does the position: twelve turns at this rate would move the")
    print("  robot %s mm along-track." % round(abs(move.get("along_mm", 0.0))
                                               / max(done_n, 1) * 12, 0))

    # Per-turn increments: the bias is what a lead can remove, the spread is
    # what it cannot. Only the bias should be trimmed.
    per = []
    prev = 0.0
    for r in rows:
        per.append(r["error_deg"] - prev)
        prev = r["error_deg"]
    if len(per) > 1:
        mean = sum(per) / len(per)
        var = sum((x - mean) ** 2 for x in per) / (len(per) - 1)
        sd = math.sqrt(var)
        print("-" * 70)
        print("  per turn: mean %+.3f deg, sd %.3f" % (mean, sd))
        print("  random walk of the spread alone over %d turns: %.2f deg"
              % (done_n, sd * math.sqrt(done_n)))
        if abs(mean) > 0.05:
            print("  SUGGESTED LEAD: --lead %.2f   (was %.2f; aim further by the"
                  % (lead - mean * (1.0 if step > 0 else -1.0), lead))
            print("  bias so the settle band straddles the target). Re-run this")
            print("  test with it; the trim converges in an iteration or two.")
        else:
            print("  Bias is trimmed out. The spread is all that is left.")
    # Optional seat measurement. The per-turn figures above are the controller
    # against the GYRO; this is the gyro against the FLOOR, and it is the only
    # way to tell a per-degree error (scale) from a per-STOP one. A single
    # --seat-check 360 has one start-stop; this has n of them, so if anything
    # is lost per stop rather than per degree, only this will show it.
    seat_row = None
    if seat and not ABORT:
        before_seat = rig.heading()      # MUST be read BEFORE the prompt
        print("\n" + "-" * 70)
        print("  SEAT MEASUREMENT")
        print("  %d x %.0f = %.0f deg commanded = %.2f revolutions."
              % (done_n, step, total_cmd, total_cmd / 360.0))
        revs = total_cmd / 360.0
        if abs(revs - round(revs)) > 0.01:
            print("  WARNING: not a whole number of revolutions. The robot is not")
            print("  square to its starting edge, so 'parallel' is ambiguous by 90")
            print("  deg steps and this measurement will not mean anything.")
        print("  heading now %.2f" % before_seat)
        input("  Set it PARALLEL to the edge it started on again, then Enter: ")
        time.sleep(0.3)
        after_seat = rig.heading()
        denom = 2.0 * total_cmd - after_seat
        scale = (total_cmd / denom) if abs(denom) > 1e-6 else float("nan")
        true_turn = (total_cmd / scale) if scale == scale and scale else float("nan")
        seat_row = dict(mode="cumulative_seat", turns=done_n, step=step,
                        commanded=total_cmd,
                        after_turns=round(before_seat, 2),
                        reseat_deg=round(after_seat - before_seat, 2),
                        after_seat=round(after_seat, 2),
                        true_turn_deg=round(true_turn, 1),
                        gyro_scale=round(scale, 5),
                        err_pct=round((scale - 1.0) * 100.0, 3),
                        err_per_turn_deg=round(
                            (total_cmd - true_turn) / max(done_n, 1), 3))
        rig.log.put("event", name="cumulative_seat", **seat_row)
        print("  heading after re-seating : %.2f" % after_seat)
        print("  robot really turned      : %.1f deg (commanded %.0f)"
              % (true_turn, total_cmd))
        print("  gyro scale               : %.5f  (%+.3f %%)"
              % (scale, seat_row["err_pct"]))
        print("  physical error per turn  : %+.3f deg" % seat_row["err_per_turn_deg"])
        print("-" * 70)
        print("  Compare with a single continuous turn of the same size:")
        print("     python3 turn_test.py --seat-check %.0f --cruise %.2f"
              % (total_cmd, cruise))
        print("  Same scale both ways  -> per-DEGREE error. One constant fixes it.")
        print("  Worse here than there -> per-STOP loss, %d stops vs 1." % done_n)
        rig.rows.append(seat_row)

    rig.rows.extend(rows)
    out = {"rows": rows, "translation": move, "lead": lead,
           "per_turn_deg": err / max(done_n, 1),
           "per_turn_sd": round(sd, 3) if len(per) > 1 else None}
    if seat_row:
        out["seat"] = seat_row
    return out


# --------------------------------------------------------------------------
# mode 4 — seat check: the only test that measures the gyro against the WORLD
# --------------------------------------------------------------------------
#
# Everything else in this file measures the controller against the gyro, so a
# gyro that is wrong reads as a perfect result. This mode closes that loop with
# the floor.
#
# Method. Seat the robot against a straight edge, turn a full 360, then push it
# physically back against the same edge and read the heading. The operator's
# hand rotation IS seen by the gyro, and hand rotation is the one thing this
# gyro measures accurately (14 Sep: 0.38 % over 720 deg turned by hand, versus
# 5-15 % under power). So:
#
#     robot really turned    T = 360 / s        s = gyro scale under power
#     you re-seat it by      d = T - 360
#     heading then reads     G = 360 - d = 720 - 360/s
#     therefore              s = 360 / (720 - G)
#
# G < 360 means the gyro UNDER-reads and the robot over-turned.
# G > 360 means the gyro OVER-reads and the robot fell short.
#
# Why 360 and not the 20-turn test: 20 x 90 is five revolutions, so the final
# orientation is only readable modulo 360 and cannot distinguish "under-reads
# 6 %" from "over-reads 15 %" -- both land 120 deg round. One revolution is
# unambiguous for any error under 180 deg.

def mode_seat_check(rig, angle, repeats, cruise, coast, tol, lead):
    print("\nSEAT CHECK — %d x %.0f deg at omega %.2f" % (repeats, angle, cruise))
    print("  Measures the gyro against the floor. Needs a straight edge.")
    print("  ONLY THE ANGLE MATTERS — the robot may sit at any offset from the")
    print("  edge, so long as it is parallel at the start and parallel again at")
    print("  the end. To work at an offset, use TWO identical spacer blocks near")
    print("  each end of the chassis and push until both touch: one block sets")
    print("  distance, two set the angle. Aim for better than 0.25 deg — on a")
    print("  200 mm chassis that is about 1 mm of gap mismatch end to end.")
    if abs((angle / 360.0) - round(angle / 360.0)) > 0.01:
        print("\n  WARNING: %.0f deg is not a whole number of revolutions, so the"
              % angle)
        print("  robot will not finish square to the edge and 'parallel' will be")
        print("  ambiguous by 90 deg steps. Use a multiple of 360.")
    print()
    rows = []
    for i in range(repeats):
        if ABORT:
            break
        print("  --- run %d of %d ---" % (i + 1, repeats))
        input("  Set the robot PARALLEL to the reference edge, then Enter: ")
        rig.imu.reset_heading()
        time.sleep(0.2)

        t = Turn(rig.imu.dev, angle, omega_cruise=cruise, coast_deg=coast,
                 tol_deg=tol, lead_deg=lead)
        rig.log.put("event", name="seat_begin", run=i + 1, angle=angle,
                    cruise=cruise, lead=lead)
        period = 1.0 / TWIST_HZ
        nxt = time.monotonic()
        try:
            while not t.done():
                if ABORT:
                    break
                rig.pico.set_twist(0.0, 0.0, t.omega())
                nxt += period
                time.sleep(max(0.0, nxt - time.monotonic()))
        finally:
            rig.pico.set_twist(0.0)
        time.sleep(0.5)
        after_turn = rig.heading()
        st = t.stats()
        print("     turn ended, gyro reads %.2f  (%.1f s, timeout %.1f s)"
              % (after_turn, st["seconds"], st["timeout_s"]))

        # A truncated turn produces a plausible-looking but meaningless scale.
        # On 30 Sep every --seat-check 1800 hit the old fixed 20 s timeout at
        # ~985 deg and read as a 30 % gyro error. Refuse to pretend.
        if st["timed_out"] or st["runaway"] or abs(after_turn - angle) > 5.0:
            why = ("TIMED OUT" if st["timed_out"] else
                   "RUNAWAY" if st["runaway"] else
                   "did not reach the commanded angle")
            print("     *** %s — reached %.1f of %.1f deg. SKIPPING this run:"
                  % (why, after_turn, angle))
            print("     *** a truncated turn cannot measure scale, and the robot")
            print("     *** is not square to the edge, so 'parallel' is ambiguous.")
            rig.log.put("event", name="seat_invalid", run=i + 1, angle=angle,
                        reached=round(after_turn, 2), reason=why)
            continue

        input("  Now set it PARALLEL to the SAME edge again, then Enter: ")
        time.sleep(0.3)
        after_seat = rig.heading()

        # s = angle / (2*angle - G), the general form of the 360 case above
        denom = 2.0 * angle - after_seat
        scale = (angle / denom) if abs(denom) > 1e-6 else float("nan")
        true_turn = (angle / scale) if scale == scale and scale != 0 else float("nan")
        row = dict(mode="seat", run=i + 1, angle=angle, cruise=cruise,
                   after_turn=round(after_turn, 2),
                   after_seat=round(after_seat, 2),
                   reseat_deg=round(after_seat - after_turn, 2),
                   true_turn_deg=round(true_turn, 1),
                   gyro_scale=round(scale, 4),
                   err_pct=round((scale - 1.0) * 100.0, 2))
        rows.append(row)
        rig.log.put("event", name="seat_result", **row)
        print("     re-seated by %+.2f deg -> heading %.2f" %
              (row["reseat_deg"], after_seat))
        print("     robot really turned %.1f deg; gyro scale %.4f (%+.2f %%)\n"
              % (true_turn, scale, row["err_pct"]))

    if rows:
        print("=" * 74)
        print("  %-5s %10s %10s %12s %10s %9s" %
              ("run", "after", "re-seat", "true turn", "scale", "err %"))
        for r in rows:
            print("  %-5d %10.2f %10.2f %12.1f %10.4f %+9.2f" %
                  (r["run"], r["after_turn"], r["reseat_deg"],
                   r["true_turn_deg"], r["gyro_scale"], r["err_pct"]))
        sc = [r["gyro_scale"] for r in rows if r["gyro_scale"] == r["gyro_scale"]]
        if sc:
            m = sum(sc) / len(sc)
            sd = (math.sqrt(sum((x - m) ** 2 for x in sc) / (len(sc) - 1))
                  if len(sc) > 1 else 0.0)
            print("-" * 74)
            print("  mean scale %.4f (%+.2f %%), sd %.4f" % (m, (m - 1) * 100, sd))
            if abs(m - 1.0) < 0.005:
                print("  Gyro agrees with the floor. Nothing to correct.")
            else:
                print("  Gyro disagrees with the floor by %+.2f %%." % ((m - 1) * 100))
                print("  DO NOT fit a constant from one rate. Repeat at another")
                print("  --cruise: same error at both rates means scale (one")
                print("  constant fixes it); a bigger error at the faster rate")
                print("  means vibration, and the mount is the thing to change.")
            if sd > 0.01:
                print("  SPREAD IS LARGE (sd %.4f) — not repeatable, so no" % sd)
                print("  correction is meaningful yet. Check the seating method.")
    rig.rows.extend(rows)
    return {"rows": rows, "cruise": cruise, "angle": angle}


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="turn characterisation")
    ap.add_argument("--seat-check", nargs="?", type=float, const=360.0,
                    default=None, metavar="ANGLE",
                    help="turn ANGLE (default 360), then re-seat the robot by "
                         "hand against a straight edge and read the heading. "
                         "The only test that measures the gyro against the "
                         "world rather than against itself")
    ap.add_argument("--seat", action="store_true",
                    help="with --cumulative: after the turns, prompt to push "
                         "the robot back against its starting edge and measure "
                         "the gyro against the floor. N start-stops rather than "
                         "the single one --seat-check uses, so this is what "
                         "separates a per-degree error from a per-stop one")
    ap.add_argument("--rate-sweep", action="store_true",
                    help="spin at each omega; measures rate, coast, translation")
    ap.add_argument("--angles", action="store_true",
                    help="commanded turns through heading_hold.Turn")
    ap.add_argument("--cumulative", type=int, default=0,
                    help="N turns the same way, e.g. --cumulative 20")
    ap.add_argument("--step", type=float, default=90.0,
                    help="angle for --cumulative (default 90)")
    ap.add_argument("--angle-list", type=str, default=None,
                    help="override, e.g. 45,90,180,270")
    ap.add_argument("--repeats", type=int, default=REPEATS)
    ap.add_argument("--omegas", type=str, default=None,
                    help="override for --rate-sweep, e.g. 0.25,0.35,0.5")
    ap.add_argument("--cruise", type=float, default=hh_mod.OMEGA_CRUISE,
                    help="turn rate for --angles and --cumulative")
    ap.add_argument("--coast", type=float, default=None,
                    help="degrees of coast to anticipate. Default: computed "
                         "from the measured 0.106 s of rotation at this rate")
    ap.add_argument("--tol", type=float, default=hh_mod.TOL_DEG)
    ap.add_argument("--lead", type=float, default=hh_mod.LEAD_DEG,
                    help="degrees to aim PAST the target, so the settle band "
                         "straddles it instead of resting on its near edge. "
                         "Measured 29 Sep: %.2f. --lead 0 turns it off"
                         % hh_mod.LEAD_DEG)
    ap.add_argument("--no-lidar", action="store_true",
                    help="skip the LiDAR — then translation cannot be measured")
    ap.add_argument("--note", type=str, default="")
    args = ap.parse_args()

    signal.signal(signal.SIGINT, _sigint)

    mode = ("rate" if args.rate_sweep else
            "angles" if args.angles else
            "seat" if args.seat_check else
            "cumulative" if args.cumulative else None)
    if mode is None:
        ap.error("pick a mode: --rate-sweep, --angles, --cumulative N, "
                 "or --seat-check [ANGLE]")

    print("=" * 72)
    print("  turn_test.py   [%s]   mode: %s" % (SCRIPT_VERSION, mode))
    print("  the robot spins in place — clear 500 mm all round")
    print("=" * 72)

    rig = TurnRig(mode, note=args.note, lidar=not args.no_lidar)
    status, extra = "ok", {}
    try:
        rig.load_bias()
        for i in (3, 2, 1):
            print("   starting in %d ..." % i, flush=True)
            time.sleep(1.0)

        coast = (hh_mod.coast_for(args.cruise) if args.coast is None
                 else args.coast)
        if mode == "rate":
            omegas = (RATE_OMEGAS if args.omegas is None
                      else [float(x) for x in args.omegas.split(",")])
            extra = mode_rate(rig, omegas)
        elif mode == "angles":
            if rig.lidar:
                print("\n  checking which way the scan rotates with heading ...")
                rig.detect_fix_sign(args.cruise, coast, args.tol)
            angles = (ANGLES if args.angle_list is None
                      else [float(x) for x in args.angle_list.split(",")])
            extra = mode_angles(rig, angles, args.repeats, args.cruise,
                                coast, args.tol, args.lead)
        elif mode == "seat":
            # No LiDAR sign detection here: it spends two turns and the seat
            # check needs the robot to start exactly where the operator put it.
            extra = mode_seat_check(rig, args.seat_check, args.repeats,
                                    args.cruise, coast, args.tol, args.lead)
        else:
            if rig.lidar:
                print("\n  checking which way the scan rotates with heading ...")
                rig.detect_fix_sign(args.cruise, coast, args.tol)
            extra = mode_cumulative(rig, args.cumulative, args.step,
                                    args.cruise, coast, args.tol, args.lead,
                                    args.seat)
    except Aborted as e:
        status = "aborted: %s" % e
        print("\nABORTED: %s" % e)
    except KeyboardInterrupt:
        status = "aborted: operator"
    except SystemExit as e:
        status = "aborted: %s" % e
        print("\nABORTED: %s" % e)
    except Exception as e:
        import traceback
        status = "error: %r" % e
        traceback.print_exc()
    finally:
        rig.close(status=status, extra=extra)


if __name__ == "__main__":
    main()
