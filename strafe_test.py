#!/usr/bin/env python3
"""
strafe_test.py — characterise sideways (vy) motion on aruco_finder
-------------------------------------------------------------------
Everything measured so far (speed vs duty, counts/mm, heading-hold gains) is
FORWARD/REVERSE only: every leg of every run to date commanded vy = 0. Sideways
is a different machine. All the drive goes through the rollers at 45 degrees, so
it is slower for the same duty, the dead-band is higher, slip is worse, and the
yaw disturbance is larger.

WHAT THIS MEASURES
  1. strafe dead-band      the duty below which the robot does not move sideways
  2. strafe speed vs duty  mm/s on the plateau, for planning
  3. lateral counts/mm     the encoder scale for sideways travel, and how far it
                           sits from the forward 8.34 (the difference is slip)
  4. yaw while strafing    with heading-hold on, and with it off for comparison
  5. forward creep         how far a "pure" strafe wanders along-track

THE RULER IS THE LEFT ToF, NOT THE ENCODERS
  Lateral encoder counts are exactly what we are trying to calibrate, so they
  cannot also be the distance reference. The lane wall can: strafing changes the
  left ToF reading one-for-one, and it is an absolute measurement. Legs therefore
  end on a ToF distance, not an encoder count.
  Note the 8 Sep competition plan closes the strafe loop on this same sensor,
  which retires the lateral counts/mm figure for navigation -- item 3 above is
  then a cross-check rather than a dependency.

SETUP
  Lane with the wall on the LEFT, as for Run 1. Start the robot about 150 mm from
  the wall (left ToF ~150), with at least 400 mm of clear floor to its right and
  a clear metre fore and aft. Nothing within a leg's travel of either side.

  SAFETY: every leg aborts if the left ToF leaves [MIN_LEFT_MM, MAX_LEFT_MM], if
  the ToF stops reporting, if odom goes stale, or on Ctrl-C.

USAGE
  python3 strafe_test.py --deadband          # short pulses, finds the dead-band
  python3 strafe_test.py --sweep             # duty ladder, heading-hold on
  python3 strafe_test.py --sweep --no-hold   # same, controller off, for comparison
  python3 strafe_test.py --duty 0.35         # one duty, out and back

REUSE
  Logger, PicoLink, ImuPoller and TofPoller come from run1_speed_sweep_v5, and
  Rig/HeadingHold from straight_test.py, so the Pico open/close sequence and the
  tuned controller are the same code that Run 1 and the heading tests used.
"""

import argparse
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run1_speed_sweep_v5 as v5
import straight_test as st
import heading_hold as hh_mod
from heading_hold import HeadingHold
from track_hold import TrackHold

SCRIPT_VERSION = "strafe-test-v1"

DATA_DIR       = v5.DATA_DIR
COUNTS_PER_MM  = v5.COUNTS_PER_MM      # forward scale, for the creep figure
TWIST_HZ       = v5.TWIST_HZ

DUTIES         = [0.20, 0.27, 0.35, 0.50, 0.70, 0.90]
                            # 0.20 is barely above the measured 0.15 strafe
                            # dead-band, so it is the slowest useful duty; 0.90
                            # is included because sideways is weak (28 Sep)

# The lane band the robot works in, in left-ToF millimetres. Legs run BETWEEN
# these two, rather than for a fixed distance: that uses the whole window, and
# every leg leaves the robot correctly placed for the next one.
NEAR_MM        = 120.0      # closest approach to the wall
FAR_MM         = 380.0      # furthest from it
HARD_MIN_MM    = 60.0       # abort outright
HARD_MAX_MM    = 440.0      # ToF goes out of range around 455
EDGE_TOL_MM    = 25.0       # "close enough" when repositioning

STOP_LEAD_S    = 0.32       # seconds of travel to give back before the target,
                            # so a fast leg stops at the band edge instead of
                            # running through it
MIN_VALID_MM   = 40.0       # a leg shorter than this is not a measurement
LEG_TIMEOUT_S  = 20.0
SETTLE_S       = 1.0        # after the cut, before the end reading
PAUSE_S        = 2.0

# Which vy sign moves the robot TOWARD the wall. Measured 28 Sep
# (strafe_20260928_153703): vy = +0.20 took the left ToF 280 -> 62 mm.
# Verified at the start of every run, and flipped automatically if wrong.
VY_TOWARD_WALL = +1

# dead-band probe
DB_START       = 0.05
DB_STEP        = 0.025
DB_MAX         = 0.40
DB_PULSE_S     = 1.2
DB_MOVED_MM    = 8.0        # ToF change that counts as "it moved"

T0 = time.monotonic()
ABORT = False


def say(name, **kw):
    bits = " ".join("%s=%s" % (k, v) for k, v in kw.items())
    print("[%7.2f] %-14s %s" % (time.monotonic() - T0, name, bits), flush=True)


def _sigint(sig, frm):
    global ABORT
    ABORT = True
    print("\n  Ctrl-C — stopping.", flush=True)


class Aborted(RuntimeError):
    pass


def _recent_speed(track, window_s=0.30, cap_mm=80.0):
    """mm/s from the last `window_s` of (t, left) samples. 0 if too few."""
    if len(track) < 3:
        return 0.0
    t_end = track[-1][0]
    span = [p for p in track if t_end - p[0] <= window_s]
    if len(span) < 3 or span[-1][0] <= span[0][0]:
        return 0.0
    v = abs(span[-1][1] - span[0][1]) / (span[-1][0] - span[0][0])
    return min(v, cap_mm / max(STOP_LEAD_S, 1e-6))


class StrafeRig(st.Rig):
    """straight_test's rig plus the ToF array, which is the lateral ruler."""

    LOG_PREFIX = "strafe"
    VERSION = SCRIPT_VERSION

    def __init__(self, tag, note="", lidar=False):
        super().__init__(tag, note=note)
        self.tof = v5.TofPoller(self.log)
        # LiDAR is optional and OFF by default: it is only needed as an
        # independent along-track ruler. The encoders cannot see chassis slip
        # (they measure wheel rotation), and the rear ToF proved too jumpy at
        # 30-100 mm to trust — see the 28 Sep note. The LiDAR's FWD sector
        # measures distance to the end wall along the robot's axis, which is
        # exactly the along-track displacement, at 10 Hz.
        self.rows = []          # every measured leg, appended as it completes
        self.lidar = None
        if lidar:
            self.lidar = v5.LidarPoller(self.log, full=False)
            if not self.lidar.ok:
                print("  !! LiDAR did not start — along-track ground truth "
                      "will be missing from this run")
                self.lidar = None
        if not self.tof.ok:
            self.close(status="aborted: no ToF")
            raise SystemExit("the ToF array did not start — it is the lateral "
                             "ruler for this test, so there is no point going on")
        t0 = time.monotonic()
        while self.left() is None and time.monotonic() - t0 < 5.0:
            time.sleep(0.05)
        if self.left() is None:
            self.close(status="aborted: no left ToF")
            raise SystemExit("no reading from the LEFT ToF")

    def left(self):
        return self.tof.left_mm()

    def fwd_lidar_mm(self, half_widths=(6.0, 10.0, 15.0), min_points=2):
        """Distance straight ahead, as the MEDIAN of the returns within a narrow
        cone about 180 deg (the LiDAR's forward direction).

        NOT get_sector_max. The 28 Sep run showed why: sector-max takes the
        FARTHEST return in a +/-15 deg sector, so as the robot strafes the
        farthest point jumps to different geometry. Its "along-track" reading
        came out at ~+50 mm on every leg toward the wall and ~-40 mm on every leg
        away, near enough independent of duty -- it was tracking LATERAL
        position, not along-track motion, while the rear ToF (which agrees with
        the taped line) showed 1-18 mm at low duty and 33-92 mm at high duty.
        A median over a narrow cone measures the wall ahead instead.

        A sweep carries only ~164 points over 360 deg, about one every 2.2 deg,
        so a +/-5 deg cone holds 4 points on a good sweep and sometimes fewer.
        Demanding 3 of them returned None often enough to kill a leg outright
        (29 Sep, duty 0.50: "no along-track reading"). So widen the cone until
        there are enough points, rather than giving up.
        """
        if not self.lidar or not self.lidar.dev:
            return None
        try:
            scan = self.lidar.dev.get_state()["scan"]
        except Exception:
            return None
        for hw in half_widths:
            d = [p["distance"] for p in scan
                 if abs(((p["angle"] - 180.0 + 180.0) % 360.0) - 180.0) <= hw
                 and p["distance"]]
            if len(d) >= min_points:
                d.sort()
                return float(d[len(d) // 2])
        return None

    def rear_tof_mm(self):
        try:
            return self.tof.dev.get_state()["rear_mm"]
        except Exception:
            return None

    def left_settled(self, seconds=0.4):
        """Median of a short burst — one sample at 30 Hz is noisy enough to
        matter when it is the distance reference."""
        vals = []
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            v = self.left()
            if v:
                vals.append(v)
            time.sleep(0.03)
        if not vals:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def close(self, status="ok", extra=None):
        try:
            if getattr(self, "tof", None):
                self.tof.close()
        except Exception:
            pass
        try:
            if getattr(self, "lidar", None):
                self.lidar.close()
        except Exception:
            pass
        extra = dict(extra or {})
        if not extra.get("rows") and self.rows:
            extra["rows"] = self.rows
            extra["rows_from"] = "rig fallback"
        super().close(status=status, extra=extra)


# --------------------------------------------------------------------------
# geometry
# --------------------------------------------------------------------------

def lateral_counts(enc, base):
    """The mecanum IK's vy combination, in encoder counts.

        fl = vx - vy - omega        so   vy = (-fl + fr + rl - rr) / 4
        fr = vx + vy + omega
        rl = vx + vy - omega
        rr = vx - vy + omega
    """
    d = [a - b for a, b in zip(enc, base)]
    return (-d[0] + d[1] + d[2] - d[3]) / 4.0


def forward_counts(enc, base):
    d = [a - b for a, b in zip(enc, base)]
    return sum(d) / 4.0


# --------------------------------------------------------------------------
# one strafe leg
# --------------------------------------------------------------------------

def strafe_leg(rig, duty, toward_wall, hh, stop_at_mm=None, th=None):
    """One leg, across the lane band.

    toward_wall True  -> drive until the left ToF reaches NEAR_MM
    toward_wall False -> drive until it reaches FAR_MM

    Legs run BETWEEN the two edges of the band rather than for a fixed distance.
    The first version of this script used a fixed 250 mm delta with a hard ToF
    limit, and the run of 28 Sep showed why that fails: the first leg ran into
    the near limit, and every leg after it exited in 0.0 s because the START
    position was already outside the window. Nothing after leg 1 was measured.
    """
    direction = VY_TOWARD_WALL if toward_wall else -VY_TOWARD_WALL
    stop_at = stop_at_mm if stop_at_mm is not None else (NEAR_MM if toward_wall else FAR_MM)

    base = rig.enc()
    if base is None:
        raise Aborted("no encoder baseline")
    left0 = rig.left_settled(0.5)
    fwd0 = rig.fwd_lidar_mm()
    rear0 = rig.rear_tof_mm()
    if left0 is None:
        raise Aborted("no left ToF before the leg")
    if abs(left0 - stop_at) < MIN_VALID_MM:
        raise Aborted("start %.0f mm is already at the %.0f mm target — "
                      "reposition the robot" % (left0, stop_at))

    rig.imu.reset_heading()
    time.sleep(0.05)
    if hh is not None:
        hh.set_target(0.0)
        hh.reset_state()
    if th is not None:
        try:
            th.set_target()
        except RuntimeError as e:
            print("   !! along-track hold off for this leg: %s" % e)
            rig.log.put("event", name="track_hold_unavailable", duty=duty, msg=str(e))
            th = None
    budget = duty + (hh.max_omega if hh else 0.0) + (th.max_vx if th else 0.0)
    if budget > 1.0:
        print("   !! duty %.2f plus the corrections needs %.2f of the wheel "
              "budget — the Pico will scale every wheel down" % (duty, budget))

    rig.log.put("event", name="strafe_begin", duty=duty, dir=direction,
                toward_wall=toward_wall, stop_at_mm=stop_at, enc_base=base,
                left0=left0, mode="hold" if hh else "open")
    say("strafe_begin", duty=duty, to="wall" if toward_wall else "open",
        left0=left0, stop_at=stop_at, mode="hold" if hh else "open")

    period = 1.0 / TWIST_HZ
    nxt = time.monotonic()
    t_start = time.monotonic()
    reason = "target"
    track = []                      # (t, left) while moving, for the plateau speed
    wrong_way_since = None
    try:
        while True:
            if ABORT:
                raise Aborted("operator abort")
            if not rig.pico.odom_fresh():
                raise Aborted("odom stale")
            left = rig.left()
            if left is None:
                raise Aborted("left ToF stopped reporting")
            now = time.monotonic()
            track.append((now, left))

            # Hard rails, but only when we are heading FURTHER past them.
            # Sitting at a limit must not block a leg that moves away from it:
            # on 29 Sep a leg overshot to 60 mm and the next leg, which would
            # have driven away from the wall, exited in 0.00 s.
            if (toward_wall and left < HARD_MIN_MM) or \
               ((not toward_wall) and left > HARD_MAX_MM):
                reason = "hard_limit"
                break
            # Reached the target edge — allowing for the distance it takes to
            # stop. At duty 0.70 (190 mm/s) a leg aimed at 120 mm ran on to
            # 60 mm on 29 Sep, so the cut has to come early. The lead comes
            # from the speed MEASURED over the last fraction of a second, not
            # from the duty: a leg still accelerating would otherwise be cut
            # far too early.
            lead = STOP_LEAD_S * _recent_speed(track)
            if (toward_wall and left <= stop_at + lead) or \
               ((not toward_wall) and left >= stop_at - lead):
                break
            if now - t_start > LEG_TIMEOUT_S:
                reason = "timeout"
                break

            # moving the wrong way for a full second means the vy sign is wrong
            if now - t_start > 1.0:
                moved = left - left0
                going_wrong = (moved > 5.0) if toward_wall else (moved < -5.0)
                if going_wrong:
                    if wrong_way_since is None:
                        wrong_way_since = now
                    elif now - wrong_way_since > 1.0:
                        reason = "wrong_way"
                        break
                else:
                    wrong_way_since = None

            omega = hh.correction() if hh is not None else 0.0
            vx = th.correction() if th is not None else 0.0
            rig.pico.set_twist(vx, duty * direction, omega)
            if hh is not None or th is not None:
                rig.log.put("hold", left=left,
                            err=round(hh.last_error_deg, 3) if hh else None,
                            omega=round(omega, 4),
                            track_mm=round(th.last_error_mm, 2) if th else None,
                            vx=round(vx, 4))
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
    finally:
        rig.pico.set_twist(0.0)

    elapsed = time.monotonic() - t_start
    time.sleep(SETTLE_S)
    left1 = rig.left_settled(0.5)
    fwd1 = rig.fwd_lidar_mm()
    rear1 = rig.rear_tof_mm()
    enc1 = rig.enc()
    lat_mm = (left1 - left0) if (left1 and left0) else None
    lat_ct = lateral_counts(enc1, base)
    fwd_ct = forward_counts(enc1, base)
    hd = rig.heading()
    st_stats = hh.stats() if hh is not None else {}
    valid = lat_mm is not None and abs(lat_mm) >= MIN_VALID_MM and elapsed > 0.5

    # plateau speed: middle 60 % of the travel, so the ramp is excluded
    plateau = None
    if valid and len(track) > 6:
        lo, hi = left0 + 0.2 * (left1 - left0), left0 + 0.8 * (left1 - left0)
        span = [(t, x) for t, x in track
                if (min(lo, hi) <= x <= max(lo, hi))]
        if len(span) > 3 and span[-1][0] > span[0][0]:
            plateau = abs(span[-1][1] - span[0][1]) / (span[-1][0] - span[0][0])

    tk = th.stats() if th is not None else {}
    row = dict(
        duty=duty, dir=direction, toward_wall=toward_wall,
        mode=("hold+track" if (hh and th) else
              "track" if th else "hold" if hh else "open"),
        track_max_mm=tk.get("max_abs_err_mm"),
        track_rms_mm=tk.get("rms_err_mm"),
        track_sat=tk.get("saturated_ticks"),
        seconds=round(elapsed, 2), stop_reason=reason, valid=valid,
        left_start_mm=left0, left_end_mm=left1,
        lateral_mm=None if lat_mm is None else round(lat_mm, 1),
        mm_per_s=None if not valid else round(abs(lat_mm) / elapsed, 1),
        plateau_mm_per_s=None if plateau is None else round(plateau, 1),
        lateral_counts=round(lat_ct, 1),
        counts_per_mm_lat=None if not valid else round(abs(lat_ct / lat_mm), 3),
        forward_creep_mm=round(fwd_ct / COUNTS_PER_MM, 1),
        # independent along-track references. lidar_creep_mm is the one to
        # believe when it disagrees with the encoders: the encoders measure
        # WHEEL rotation, so a chassis that slides while the wheels turn
        # sideways is invisible to them.
        lidar_fwd_start=fwd0, lidar_fwd_end=fwd1,
        lidar_creep_mm=None if not (fwd0 and fwd1) else round(fwd0 - fwd1, 1),
        rear_tof_start=rear0, rear_tof_end=rear1,
        rear_creep_mm=None if not (rear0 and rear1) else round(rear1 - rear0, 1),
        creep_per_100mm=None if not valid else round(100.0 * fwd_ct / COUNTS_PER_MM / abs(lat_mm), 1),
        heading_deg=round(hd, 2),
        max_abs_err_deg=st_stats.get("max_abs_err_deg"),
        saturated_ticks=st_stats.get("saturated_ticks"),
    )
    rig.log.put("event", name="strafe_end", **row)
    # Keep the row on the rig as soon as it exists. On 29 Sep two runs finished
    # their legs and still wrote a meta with no rows, because something after
    # the legs raised and `extra` was never assigned. Rows recorded here survive
    # anything that happens later.
    if getattr(rig, "rows", None) is not None and stop_at_mm is None:
        rig.rows.append(row)
    say("strafe_end", lat_mm=row["lateral_mm"], mm_s=row["mm_per_s"],
        creep=row["forward_creep_mm"], hd=row["heading_deg"], why=reason)

    if reason == "wrong_way":
        raise Aborted("the robot strafed the wrong way — VY_TOWARD_WALL looks "
                      "inverted for this build. Re-run with --flip-vy.")
    return row


def reposition(rig, target_mm, duty=0.30):
    """Put the robot at a known place in the band before a measured leg.

    This is what the 28 Sep run lacked: after the first leg parked it against
    the near limit, every later leg started outside the window and exited
    immediately.
    """
    left = rig.left_settled(0.4)
    if left is None:
        raise Aborted("no left ToF while repositioning")
    if abs(left - target_mm) <= EDGE_TOL_MM:
        return left
    toward = left > target_mm
    say("reposition", from_mm=left, to_mm=target_mm)
    strafe_leg(rig, duty, toward_wall=toward, hh=None, stop_at_mm=target_mm)
    rig.pico.set_twist(0.0)
    time.sleep(0.5)
    return rig.left_settled(0.4)


def out_and_back(rig, duty, hh, th=None):
    """One leg to the wall, one away, across the whole band."""
    rows = []
    reposition(rig, FAR_MM)
    if ABORT:
        return rows
    rows.append(strafe_leg(rig, duty, toward_wall=True, hh=hh, th=th))
    rig.pico.set_twist(0.0)
    time.sleep(PAUSE_S)
    if ABORT:
        return rows
    rows.append(strafe_leg(rig, duty, toward_wall=False, hh=hh, th=th))
    rig.pico.set_twist(0.0)
    time.sleep(PAUSE_S)
    return rows


# --------------------------------------------------------------------------
# modes
# --------------------------------------------------------------------------

def mode_deadband(rig):
    """Short pulses at rising duty until the robot actually moves sideways."""
    print("\nSTRAFE DEAD-BAND — short pulses, rising duty.")
    print("  Each pulse is %.1f s. Stops at the first duty that moves the robot "
          "%.0f mm.\n" % (DB_PULSE_S, DB_MOVED_MM))
    results = []
    found = {}
    for direction, name in ((+1, "vy+"), (-1, "vy-")):
        duty = DB_START
        while duty <= DB_MAX + 1e-9 and not ABORT:
            left0 = rig.left_settled(0.4)
            base = rig.enc()
            if left0 is None or base is None:
                raise Aborted("lost ToF or odom during the dead-band probe")
            if left0 < MIN_LEFT_MM or left0 > MAX_LEFT_MM:
                raise Aborted("start position outside the ToF window (%.0f mm) — "
                              "re-centre the robot" % left0)
            rig.pico.set_twist(0.0, duty * direction, 0.0)
            time.sleep(DB_PULSE_S)
            rig.pico.set_twist(0.0)
            time.sleep(0.6)
            left1 = rig.left_settled(0.4)
            moved = abs((left1 or left0) - left0)
            ct = abs(lateral_counts(rig.enc(), base))
            rig.log.put("event", name="deadband_pulse", dir=direction, duty=round(duty, 3),
                        moved_mm=round(moved, 1), lateral_counts=round(ct, 1))
            print("   %s duty %.3f -> moved %5.1f mm  (%6.0f lateral counts)"
                  % (name, duty, moved, ct))
            results.append({"dir": direction, "duty": round(duty, 3),
                            "moved_mm": round(moved, 1), "counts": round(ct, 1)})
            if moved >= DB_MOVED_MM:
                found[name] = round(duty, 3)
                print("   -> %s moves from about duty %.3f\n" % (name, duty))
                break
            duty += DB_STEP
        else:
            print("   -> %s never moved up to duty %.2f\n" % (name, DB_MAX))
    print("  strafe dead-band: %s" % (found or "not found"))
    print("  forward dead-band, for comparison, is about 0.066 duty (Run 1, 21 Sep).")
    return {"deadband": found, "pulses": results}


def make_track_hold(rig, source, gains=None):
    """source: 'off', 'enc', 'rear' or 'lidar'.

    'enc' is the 28 Sep default and is BLIND to chassis slip: measured against a
    taped floor line, a strafe leg slides the robot 25-70 mm along-track while
    the encoders report 1-3 mm. 'rear' (rear ToF against a wall behind) and
    'lidar' (forward sector) see the chassis, not the wheels.
    """
    if source in (None, "off"):
        return None
    kw = {}
    if gains:
        kw["kp"], kw["ki"] = [float(x) for x in gains.split(",")]
    if source == "enc":
        return TrackHold.from_encoders(rig.enc, **kw)
    if source == "rear":
        if rig.rear_tof_mm() is None:
            raise Aborted("no rear ToF reading — put a wall behind the robot "
                          "within about 300 mm, or use --track-source lidar")
        return TrackHold.from_range(rig.rear_tof_mm, facing="rear", **kw)
    if source == "lidar":
        if rig.fwd_lidar_mm() is None:
            raise Aborted("no LiDAR forward range — pass --lidar as well")
        return TrackHold.from_range(rig.fwd_lidar_mm, facing="front", **kw)
    raise Aborted("unknown track source %r" % source)


def mode_sweep(rig, duties, hold, track, track_gains=None):
    rows = []
    for duty in duties:
        if ABORT:
            break
        hh = HeadingHold(rig.imu.dev) if hold else None
        th = make_track_hold(rig, track, track_gains)
        print("\nDUTY %.2f   heading-hold %s, track-hold %s"
              % (duty, "on" if hh else "off", th.source if th else "off"))
        try:
            rows += out_and_back(rig, duty, hh, th)
        except Aborted as e:
            print("   leg abandoned: %s" % e)
            rig.log.put("event", name="leg_abandoned", duty=duty, msg=str(e))
            if "wrong way" in str(e):
                raise
    print_table(rows)
    return {"rows": rows, "band_mm": [NEAR_MM, FAR_MM]}


def print_table(rows):
    if not rows:
        print("\n  no legs completed.")
        return
    print("\n" + "=" * 100)
    print("  %-5s %-5s %-11s %8s %8s %9s %9s %9s %9s %8s" %
          ("duty", "going", "mode", "lat mm", "mm/s", "cts/mm",
           "enc creep", "LiDAR", "heading", "why"))
    print("  " + "-" * 96)
    for r in rows:
        print("  %-5.2f %-5s %-11s %8s %8s %9s %9s %9s %9s %8s" %
              (r["duty"], "wall" if r["toward_wall"] else "open", r["mode"],
               r["lateral_mm"], r["plateau_mm_per_s"],
               r["counts_per_mm_lat"], r["forward_creep_mm"],
               r.get("lidar_creep_mm"), r["heading_deg"], r["stop_reason"]))
    print("=" * 100)
    print("  going    : 'wall' = toward the lane wall, 'open' = away from it.")
    print("  lat mm   : true sideways travel from the left ToF (negative = closer).")
    print("  plateau  : speed over the middle 60 % of the leg, ramp excluded.")
    print("  cts/mm   : lateral encoder counts per mm. Forward is 8.34; the excess")
    print("             is roller slip.")
    print("  enc creep: along-track wander the ENCODERS saw over the leg.")
    print("  LiDAR    : the same thing measured against whatever is ahead. The")
    print("             encoders measure wheel rotation, so chassis slip is")
    print("             invisible to them; when these two disagree, believe the")
    print("             LiDAR. Blank means --lidar was not used.")
    print("  heading  : yaw over the leg. With hold on this should be under ~1 deg.")

    good = [r for r in rows if r.get("valid")]
    if not good:
        print("\n  nothing valid to summarise.")
        return
    cpm = sum(r["counts_per_mm_lat"] for r in good) / len(good)
    creep = sum(abs(r["creep_per_100mm"]) for r in good) / len(good)
    print("\n  mean lateral counts/mm : %.2f   (%.2fx the forward %.2f)"
          % (cpm, cpm / COUNTS_PER_MM, COUNTS_PER_MM))
    print("  mean |forward creep|   : %.1f mm per 100 mm of strafe" % creep)
    print("\n  speed vs duty (plateau, both directions):")
    by_duty = {}
    for r in good:
        if r["plateau_mm_per_s"]:
            by_duty.setdefault(r["duty"], []).append(r["plateau_mm_per_s"])
    for d in sorted(by_duty):
        v = by_duty[d]
        print("    duty %.2f : %6.1f mm/s   (%s)"
              % (d, sum(v) / len(v), ", ".join("%.0f" % x for x in v)))


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="strafe characterisation")
    ap.add_argument("--deadband", action="store_true",
                    help="short pulses at rising duty to find where it starts moving")
    ap.add_argument("--sweep", action="store_true",
                    help="duty ladder, left and right at each")
    ap.add_argument("--duty", type=float, default=None,
                    help="single duty, out and back")
    ap.add_argument("--duties", type=str, default=None,
                    help="comma-separated override for --sweep")
    ap.add_argument("--band", type=str, default=None,
                    help="near,far in left-ToF mm (default 120,380)")
    ap.add_argument("--stop-lead", type=float, default=None,
                    help="seconds of travel to give back before the band edge, "
                         "so a fast leg stops on target instead of running "
                         "through it (default 0.32, from the 29 Sep overshoot)")
    ap.add_argument("--track-gains", type=str, default=None,
                    help="kp,ki for the along-track hold, e.g. 3.0,0.6. The "
                         "defaults lagged by up to 25 mm at duty 0.50 on the "
                         "rear ToF, whose median filter costs ~100 ms.")
    ap.add_argument("--flip-vy", action="store_true",
                    help="invert which vy sign moves toward the wall")
    ap.add_argument("--no-hold", action="store_true",
                    help="turn heading-hold off, for comparison")
    ap.add_argument("--lidar", action="store_true",
                    help="also run the LiDAR, and record its FWD range at the "
                         "start and end of every leg. This is the only sensor "
                         "here that can see chassis slip along-track.")
    ap.add_argument("--track-source", choices=["off", "enc", "rear", "lidar"],
                    default="rear",
                    help="what the along-track hold closes on. 'rear' = rear ToF "
                         "against a wall behind (default); 'lidar' = forward "
                         "sector, needs --lidar; 'enc' = encoders, which cannot "
                         "see chassis slip; 'off' = no correction.")
    ap.add_argument("--note", type=str, default="")
    args = ap.parse_args()

    signal.signal(signal.SIGINT, _sigint)

    global VY_TOWARD_WALL, NEAR_MM, FAR_MM, STOP_LEAD_S
    if args.flip_vy:
        VY_TOWARD_WALL = -VY_TOWARD_WALL
    if args.band:
        NEAR_MM, FAR_MM = [float(x) for x in args.band.split(",")]
    if args.stop_lead is not None:
        STOP_LEAD_S = args.stop_lead

    mode = ("deadband" if args.deadband else
            "sweep" if args.sweep else
            "single" if args.duty is not None else None)
    if mode is None:
        ap.error("pick a mode: --deadband, --sweep, or --duty D")

    print("=" * 72)
    print("  strafe_test.py   [%s]   mode: %s" % (SCRIPT_VERSION, mode))
    print("  wall on the LEFT; start ~150 mm from it, 400 mm clear to the right")
    print("=" * 72)

    # closing the along-track loop on the LiDAR obviously needs the LiDAR
    need_lidar = args.lidar or args.track_source == "lidar"
    if args.track_source == "lidar" and not args.lidar:
        print("  (--track-source lidar implies --lidar)")
    rig = StrafeRig(mode, note=args.note, lidar=need_lidar)
    status, extra = "ok", {}
    try:
        rig.load_bias()
        hold = not args.no_hold
        if hold:
            try:
                hh_mod.load_calibration()
            except hh_mod.NotCalibrated as e:
                raise SystemExit("%s" % e)

        print("  left ToF now: %.0f mm" % rig.left_settled(0.5))
        for i in (3, 2, 1):
            print("   starting in %d ..." % i, flush=True)
            time.sleep(1.0)

        if mode == "deadband":
            extra = mode_deadband(rig)
        else:
            duties = ([args.duty] if mode == "single" else
                      (DUTIES if args.duties is None
                       else [float(x) for x in args.duties.split(",")]))
            extra = mode_sweep(rig, duties, hold, track=args.track_source,
                               track_gains=args.track_gains)
    except Aborted as e:
        status = "aborted: %s" % e
        print("\nABORTED: %s" % e)
    except KeyboardInterrupt:
        status = "aborted: operator"
    except SystemExit as e:
        status = "aborted: %s" % e
        print("\nABORTED: %s" % e)
    except Exception as e:                      # never end up reporting "ok"
        import traceback
        status = "error: %r" % e
        traceback.print_exc()
    finally:
        try:
            if not extra.get("rows") and getattr(rig, "rows", None):
                print_table(rig.rows)           # the summary, even after a failure
        except Exception:
            pass
        rig.close(status=status, extra=extra)


if __name__ == "__main__":
    main()
