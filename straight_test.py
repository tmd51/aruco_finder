#!/usr/bin/env python3
"""
straight_test.py — calibrate and tune heading_hold.py on the real robot
-----------------------------------------------------------------------
Three modes, meant to be run in this order:

  1. python3 straight_test.py --bias
        Robot STILL, about 60 s, motors never move. Three phases:
          before  — how fast the heading walks with no bias correction
          measure — averages the gyro at rest, saves it to imu_bias.json
          after   — how much drift is left with it applied
        This is the noise floor: heading-hold cannot hold the robot straighter
        than the heading itself drifts, because it holds the heading the gyro
        REPORTS. Re-run it when the robot has warmed up or cooled down; the
        zero-rate offset moves with temperature.

  2. python3 straight_test.py --calibrate-omega
        Robot on the floor, CLEAR OF WALLS, at least 400 mm of space all round.
        Spins in place at several omega values, measures deg/s for each, fits
        the omega-per-deg/s scale (with its sign) and writes heading_cal.json.
        Nothing else works until this is done.

  3. python3 straight_test.py --sweep-gains
        In the lane. Drives 1200 mm out and back for each gain pair, plus a
        baseline with the controller off, and prints a table of heading error.
        The numbers pick the gains, not the feel of it.

Single runs:
  python3 straight_test.py --gains 2.0,0.5 --duty 0.35
  python3 straight_test.py --baseline --duty 0.35      # control loop off

REUSE, deliberately
  Logger, PicoLink and ImuPoller are imported from run1_speed_sweep_v5, so the
  Pico open/close sequence that took 20-21 Sep to get right is not duplicated
  here. Importing that file is safe: everything it does at import time is
  definitions, and its main() is behind __main__.

SAFETY
  Ctrl-C at any point: the twist goes to zero, the port closes with the reader
  still draining, and the Pico stops on its own 500 ms later anyway.
"""

import argparse
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import run1_speed_sweep_v5 as v5      # Logger, PicoLink, ImuPoller, constants
import heading_hold as hh_mod
from heading_hold import HeadingHold, save_calibration

SCRIPT_VERSION = "straight-test-v1"

DATA_DIR      = v5.DATA_DIR
COUNTS_PER_MM = v5.COUNTS_PER_MM
TWIST_HZ      = v5.TWIST_HZ
LEG_MM        = 1200.0
DUTY_DEFAULT  = 0.35              # 106 mm/s. Above the low-duty FR deadband
                                  # region, per Run 1 on 21 Sep.
LEG_TIMEOUT_S = v5.LEG_TIMEOUT_S
COAST_S       = v5.COAST_S
PAUSE_S       = 2.0
GYRO_DEADBAND = 0.0               # rad/s into imu.GYRO_ZERO_THRESH. Must stay
                                  # at (or very near) zero: see heading_hold.py.

# Gain pairs for --sweep-gains: (kp, ki) in deg/s per deg and per deg-second.
GAIN_GRID = [
    (1.0, 0.0),     # P only, gentle
    (2.0, 0.0),     # P only, the default P
    (2.0, 0.5),     # + integral: this is what cancels a steady pull
    (3.5, 0.8),     # stiffer; watch for oscillation in the per-leg trace
]

# Omega values for --calibrate-omega. Positive only; the sign of the response
# is what we are measuring.
CAL_OMEGAS    = [0.10, 0.15, 0.22]
CAL_SPIN_S    = 3.0               # measured window per value
CAL_SETTLE_S  = 0.7               # spin-up time excluded from the measurement

T0 = time.monotonic()
ABORT = False


class SniffLogger(v5.Logger):
    """v5's Logger, plus one flag: did anything the Pico sent back look like a
    MicroPython prompt? That is the signature of main.py having been stopped —
    usually by a Ctrl-C in an mpremote shell — and it is worth recovering from
    automatically rather than failing with a generic 'no odom'."""

    def __init__(self, path):
        self.saw_prompt = False
        super().__init__(path)

    def put(self, src, **kw):
        if src == "pico_raw":
            line = kw.get("line", "")
            if ">>>" in line or "MicroPython v" in line:
                self.saw_prompt = True
        super().put(src, **kw)


def say(name, **kw):
    bits = " ".join("%s=%s" % (k, v) for k, v in kw.items())
    print("[%7.2f] %-14s %s" % (time.monotonic() - T0, name, bits), flush=True)


def _sigint(sig, frm):
    global ABORT
    ABORT = True
    print("\n  Ctrl-C — stopping.", flush=True)


# --------------------------------------------------------------------------
# rig
# --------------------------------------------------------------------------

class Rig:
    """Pico + IMU + log, opened the same way run1 opens them.

    LOG_PREFIX is a class attribute so a subclass (strafe_test.StrafeRig) can
    keep its logs under its own name while reusing all of this.
    """

    LOG_PREFIX = "straight"
    VERSION = SCRIPT_VERSION      # subclasses set their own

    def __init__(self, tag, note=""):
        os.makedirs(DATA_DIR, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(DATA_DIR, "%s_%s.jsonl" % (self.LOG_PREFIX, stamp))
        self.meta_path = os.path.join(DATA_DIR, "%s_%s_meta.json" % (self.LOG_PREFIX, stamp))
        self.stamp = stamp
        self.log = SniffLogger(self.log_path)
        self.log.put("event", name="session_begin", version=self.VERSION,
                     mode=tag, note=note, twist_hz=TWIST_HZ,
                     gyro_deadband=GYRO_DEADBAND)
        print("  log  : %s" % self.log_path)

        self.imu = v5.ImuPoller(self.log, GYRO_DEADBAND)
        if not self.imu.ok:
            raise SystemExit("IMU did not start — see the log")
        self.pico = v5.PicoLink(self.log)

        if not self._wait_odom(9.0):
            # Most common cause by far: someone pressed Ctrl-C in an mpremote
            # shell, which stops main.py and leaves the board at its REPL. The
            # port is healthy, nothing else holds it, and a soft reboot (Ctrl-D)
            # re-runs main.py. Cheaper than telling the operator to go and do it.
            if self._looks_like_repl():
                print("  Pico is at its REPL — main.py is not running "
                      "(a Ctrl-C in mpremote does this).")
                print("  Sending a soft reboot ...", flush=True)
                self.log.put("event", name="pico_repl_detected")
                self._soft_reboot()
                if self._wait_odom(9.0):
                    print("  Recovered — main.py is running again.")
                    self.log.put("event", name="pico_repl_recovered")
                else:
                    self.close(status="aborted: pico at REPL")
                    raise SystemExit(
                        "the Pico is at its REPL and the soft reboot did not "
                        "take. Run: mpremote connect %s reset" % self.pico.port)
            else:
                self.close(status="aborted: no odom")
                raise SystemExit("no odom from the Pico — check it before running")
        time.sleep(0.5)     # let the IMU thread settle before anyone reads it

    def load_bias(self, quiet=False):
        """Apply the saved gyro bias, if there is one. Driving modes call this:
        a stale or missing bias is a heading that drifts under the controller's
        feet, so it is worth saying out loud rather than silently running at zero."""
        try:
            info = self.imu.dev.load_bias()
            self.log.put("event", name="bias_loaded",
                         bias_rad_s=list(info["bias_rad_s"]),
                         source=info.get("source"))
            if not quiet:
                print("  gyro bias: %+.4f deg/s from %s"
                      % (info["bias_deg_s"][2], info.get("source")))
            return True
        except FileNotFoundError:
            print("  !! no imu_bias.json — running with zero gyro bias.")
            print("     Measure one first:  python3 straight_test.py --bias")
            self.log.put("event", name="bias_missing")
            return False
        except Exception as e:
            print("  !! could not load the gyro bias (%s) — running with zero." % e)
            self.log.put("error", where="bias_load", msg=repr(e))
            return False

    def _wait_odom(self, seconds):
        t0 = time.monotonic()
        while self.pico.odom_count == 0 and time.monotonic() - t0 < seconds:
            time.sleep(0.05)
        return self.pico.odom_count > 0

    def _looks_like_repl(self):
        """The REPL echoes what we send and prefixes it with '>>> '."""
        return self.log.saw_prompt

    def _soft_reboot(self):
        """Ctrl-C then Ctrl-D at the REPL: interrupt, then reboot, which re-runs
        main.py. Harmless if the board turns out not to be at a prompt."""
        try:
            self.pico.ser.write(b"\x03")
            time.sleep(0.2)
            self.pico.ser.write(b"\x04")
        except Exception as e:
            self.log.put("error", where="pico_soft_reboot", msg=repr(e))

    def enc(self):
        return self.pico.enc()

    def dist_mm(self, base):
        e = self.enc()
        if e is None or base is None:
            return 0.0
        return (sum(a - b for a, b in zip(e, base)) / len(e)) / COUNTS_PER_MM

    def heading(self):
        return self.imu.dev.get_state()["heading"]

    def close(self, status="ok", extra=None):
        try:
            self.pico.stop()
        except Exception:
            pass
        try:
            self.pico.close()
        except Exception:
            pass
        try:
            self.imu.close()
        except Exception:
            pass
        self.log.put("event", name="session_end", status=status)
        self.log.close()
        import json
        meta = {"version": self.VERSION, "stamp": self.stamp, "status": status,
                "log_records": self.log.count, "dropped": self.log.dropped}
        if extra:
            meta.update(extra)
        with open(self.meta_path, "w") as fh:
            json.dump(meta, fh, indent=1)
        print("\n  status : %s" % status)
        print("  records: %d written, %d dropped" % (self.log.count, self.log.dropped))
        print("  log    : %s" % self.log_path)
        print("  meta   : %s" % self.meta_path)


# --------------------------------------------------------------------------
# mode 1 — gyro bias
# --------------------------------------------------------------------------

def _watch_drift(rig, seconds, label):
    """Zero the heading, watch it walk, return deg/s."""
    rig.imu.reset_heading()
    time.sleep(0.2)
    h0 = rig.heading()
    t0 = time.monotonic()
    marks = []
    while time.monotonic() - t0 < seconds and not ABORT:
        time.sleep(1.0)
        el = time.monotonic() - t0
        h = rig.heading()
        marks.append((round(el, 1), round(h, 3)))
        print("\r   %-8s %5.0f s   heading %+7.3f deg   drift %+6.3f deg/s   "
              % (label, el, h, (h - h0) / max(el, 1e-6)), end="", flush=True)
    el = time.monotonic() - t0
    rate = (rig.heading() - h0) / max(el, 1e-6)
    print()
    rig.log.put("event", name="drift_window", label=label, seconds=round(el, 1),
                deg_per_s=round(rate, 4), marks=marks)
    return rate


def mode_bias(rig, seconds=60.0, save=True):
    """Measure the drift, measure and save the bias, then verify the residual.

    The whole thing needs the robot STILL. Nothing here moves the motors.
    """
    base_s = max(15.0, seconds * 0.3)
    cal_s = max(10.0, seconds * 0.25)
    ver_s = max(20.0, seconds * 0.45)
    dev = rig.imu.dev

    print("\nBIAS CHECK — leave the robot completely still for about %.0f s\n"
          % (base_s + cal_s + ver_s))

    # 1. what the drift looks like with no bias correction at all
    dev.set_bias((0.0, 0.0, 0.0), {"source": "zeroed for baseline"})
    before = _watch_drift(rig, base_s, "before")

    # 2. measure the zero-rate offset
    print("\n   measuring the zero-rate offset for %.0f s ..." % cal_s)
    try:
        info = dev.calibrate_bias(seconds=cal_s)
    except Exception as e:
        print("\n  FAILED: %s" % e)
        print("  The robot has to be completely still — no hands on it, no cable "
              "tugging, nothing running on the bench beside it.")
        rig.log.put("event", name="bias_failed", msg=str(e))
        return {"bias_before_deg_per_s": before, "ok": False, "error": str(e)}

    bz_deg = info["bias_deg_s"][2]
    print("   gyro Z bias: %+.5f rad/s  =  %+.4f deg/s   (%d samples%s)"
          % (info["bias_rad_s"][2], bz_deg, info.get("samples", 0),
             ", %.1f C" % info["temperature_c"] if "temperature_c" in info else ""))
    rig.log.put("event", name="bias_measured", **{
        "bias_rad_s": list(info["bias_rad_s"]),
        "bias_deg_s": list(info["bias_deg_s"]),
        "samples": info.get("samples"),
        "temperature_c": info.get("temperature_c"),
    })

    if save:
        path = dev.save_bias()
        print("   saved: %s" % path)

    # 3. how much drift is left with it applied
    print()
    after = _watch_drift(rig, ver_s, "after")

    print("\n  drift before : %+.4f deg/s   (%+.1f deg over a 150 s run)"
          % (before, before * 150.0))
    print("  drift after  : %+.4f deg/s   (%+.1f deg over a 150 s run)"
          % (after, after * 150.0))
    if abs(before) > 1e-9:
        print("  improvement  : %.0f %%" % (100.0 * (1.0 - abs(after) / abs(before))))

    if abs(after) < 0.02:
        print("  VERDICT: good. Heading error over a full run is now well under a degree.")
    elif abs(after) < 0.05:
        print("  VERDICT: acceptable — a few degrees over a 150 s run.")
    else:
        print("  VERDICT: still high. Let the robot warm up for a few minutes and\n"
              "           repeat; if it persists the gyro needs re-anchoring from\n"
              "           LiDAR during the run, not just a fixed offset.")

    rig.log.put("event", name="bias_result",
                before_deg_per_s=round(before, 4), after_deg_per_s=round(after, 4))
    return {"bias_before_deg_per_s": before, "bias_after_deg_per_s": after,
            "bias_rad_s": list(info["bias_rad_s"]),
            "bias_deg_s": list(info["bias_deg_s"]),
            "temperature_c": info.get("temperature_c"), "ok": True}


# --------------------------------------------------------------------------
# mode 2 — omega calibration
# --------------------------------------------------------------------------

def spin_measure(rig, omega, spin_s=CAL_SPIN_S, settle_s=CAL_SETTLE_S):
    """Spin in place at `omega`, return measured deg/s (signed)."""
    rig.pico.set_twist(0.0, 0.0, omega)
    time.sleep(settle_s)                 # exclude spin-up from the measurement
    h0, t0 = rig.heading(), time.monotonic()
    time.sleep(spin_s)
    h1, t1 = rig.heading(), time.monotonic()
    rig.pico.set_twist(0.0)
    time.sleep(0.8)                      # stop and let it settle before the next
    rate = (h1 - h0) / (t1 - t0)
    rig.log.put("event", name="cal_point", omega=omega,
                deg_per_s=round(rate, 3), dt=round(t1 - t0, 3))
    say("cal_point", omega=omega, deg_per_s=round(rate, 2))
    return rate


def mode_calibrate(rig):
    print("\nOMEGA CALIBRATION")
    print("  The robot will SPIN IN PLACE %d times. Clear 400 mm all round.\n"
          % len(CAL_OMEGAS))
    for i in (3, 2, 1):
        print("   starting in %d ..." % i, flush=True)
        time.sleep(1.0)

    samples = []
    for om in CAL_OMEGAS:
        if ABORT:
            break
        rate = spin_measure(rig, om)
        samples.append({"omega": om, "deg_per_s": round(rate, 3)})

    good = [s for s in samples if abs(s["deg_per_s"]) > 2.0]
    if len(good) < 2:
        print("\n  FAILED: the robot barely turned. Check it was on the floor "
              "with room to spin, and that the motors are powered.")
        return {"samples": samples, "ok": False}

    # least-squares slope through the origin: omega = k * rate
    num = sum(s["omega"] * s["deg_per_s"] for s in good)
    den = sum(s["deg_per_s"] ** 2 for s in good)
    k = num / den

    rates = [s["deg_per_s"] for s in good]
    if min(rates) * max(rates) < 0:
        print("\n  FAILED: the spin direction was not consistent between "
              "samples. Something is wrong mechanically or in the wiring.")
        return {"samples": samples, "ok": False}

    path = save_calibration(k, samples=samples,
                            note="straight_test.py --calibrate-omega")
    print("\n  omega per deg/s : %+.5f   (%s)" % (k, "CW positive" if k > 0
                                                  else "CCW positive"))
    for s in good:
        pred = k * s["deg_per_s"]
        print("    omega %.2f -> %+7.2f deg/s   (fit %.3f, %+.1f %%)"
              % (s["omega"], s["deg_per_s"], pred,
                 100.0 * (pred - s["omega"]) / s["omega"]))
    print("\n  saved: %s" % path)
    print("  A fit within a few percent at every point means the response is "
          "linear and one constant is enough.")
    return {"samples": samples, "omega_per_deg_s": k, "ok": True}


# --------------------------------------------------------------------------
# mode 3 — driven legs
# --------------------------------------------------------------------------

def drive_leg(rig, duty, direction, hh, target_mm):
    """One leg. hh=None drives open-loop, for the baseline."""
    base = rig.enc()
    if base is None:
        raise SystemExit("no encoder baseline")

    rig.imu.reset_heading()
    time.sleep(0.05)
    if hh is not None:
        hh.set_target(0.0)          # hold the heading we just zeroed
        hh.reset_state()

    rig.log.put("event", name="leg_begin", duty=duty, dir=direction,
                target_mm=target_mm, enc_base=base,
                mode="hold" if hh else "baseline",
                kp=hh.kp if hh else None, ki=hh.ki if hh else None)
    say("leg_begin", duty=duty, dir=direction,
        gains="%s" % ("%.1f/%.1f" % (hh.kp, hh.ki) if hh else "baseline"))

    period = 1.0 / TWIST_HZ
    nxt = time.monotonic()
    t_start = time.monotonic()
    travelled = 0.0
    try:
        while True:
            if ABORT:
                raise KeyboardInterrupt
            if not rig.pico.odom_fresh():
                raise SystemExit("odom stale — aborting leg")
            travelled = abs(rig.dist_mm(base))
            if travelled >= target_mm:
                break
            if time.monotonic() - t_start > LEG_TIMEOUT_S:
                raise SystemExit("leg timeout")

            omega = hh.correction() if hh is not None else 0.0
            rig.pico.set_twist(duty * direction, 0.0, omega)
            if hh is not None:
                rig.log.put("hold", err=round(hh.last_error_deg, 3),
                            omega=round(omega, 4),
                            i=round(hh.integral_deg_s, 3),
                            mm=round(travelled, 1))

            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
    finally:
        rig.pico.set_twist(0.0)

    elapsed = time.monotonic() - t_start
    time.sleep(COAST_S)
    coast = abs(rig.dist_mm(base)) - travelled
    end_hd = rig.heading()
    st = hh.stats() if hh is not None else {}

    row = dict(duty=duty, dir=direction,
               mode="hold" if hh else "baseline",
               kp=hh.kp if hh else None, ki=hh.ki if hh else None,
               travelled_mm=round(travelled, 1),
               elapsed_s=round(elapsed, 2),
               mean_mm_s=round(travelled / elapsed if elapsed else 0, 1),
               coast_mm=round(coast, 1),
               end_heading_deg=round(end_hd, 2),
               max_abs_err_deg=st.get("max_abs_err_deg"),
               rms_err_deg=st.get("rms_err_deg"),
               saturated_ticks=st.get("saturated_ticks"))
    rig.log.put("event", name="leg_end", **row)
    say("leg_end", mm=row["travelled_mm"], end_hd=row["end_heading_deg"],
        max_err=row["max_abs_err_deg"], rms=row["rms_err_deg"])
    return row


def out_and_back(rig, duty, hh, leg_mm):
    rows = []
    rows.append(drive_leg(rig, duty, +1, hh, leg_mm))
    rig.pico.set_twist(0.0)
    time.sleep(PAUSE_S)
    rows.append(drive_leg(rig, duty, -1, hh, leg_mm))
    rig.pico.set_twist(0.0)
    time.sleep(PAUSE_S)
    return rows


def print_table(rows):
    print("\n" + "=" * 78)
    print("  %-10s %-4s %6s %8s %9s %9s %7s" %
          ("gains", "dir", "duty", "end hd", "max err", "rms err", "sat"))
    print("  " + "-" * 74)
    for r in rows:
        g = "baseline" if r["mode"] == "baseline" else "%.1f/%.1f" % (r["kp"], r["ki"])
        print("  %-10s %-4s %6.2f %8.2f %9s %9s %7s" %
              (g, "fwd" if r["dir"] > 0 else "rev", r["duty"],
               r["end_heading_deg"],
               "-" if r["max_abs_err_deg"] is None else "%.2f" % r["max_abs_err_deg"],
               "-" if r["rms_err_deg"] is None else "%.2f" % r["rms_err_deg"],
               "-" if r["saturated_ticks"] is None else r["saturated_ticks"]))
    print("=" * 78)
    print("  end hd  : heading at the end of the leg. 0 is perfect.")
    print("  max err : worst heading error during the leg.")
    print("  sat     : ticks where the correction hit its clamp. Persistent")
    print("            saturation means max_omega or the gains need a look.")


def mode_distance(rig, target_mm, repeats, duty, hh):
    """Distance scale against a TAPE MEASURE — the odometry equivalent of the
    turn seat check.

    Everything else in this file measures the controller against the ENCODERS,
    so an encoder scale error reads as a perfect result. This closes that loop
    with the floor, and it is what decides whether the robot can arrive at a
    100 mm circle 2.5 m away.

    COUNTS_PER_MM = 8.34 is in use. It was confirmed 21 Sep as "stops at
    ~1200 mm by tape" — a loose check: +/-20 mm there is 1.7 %, and 1.7 % over
    the 2478 mm home->T4 leg is 41 mm. It is also almost exactly the geometric
    value for a 48 mm wheel (1257 / (pi * 48) = 8.336), so the scale is probably
    right and what is really wanted is the REPEATABILITY.

    Per run: mark the floor at a repeatable point on the robot, drive, measure
    to the SAME point with a tape, type it in.
    """
    print("\nDISTANCE CHECK — %d x %.0f mm at duty %.2f%s"
          % (repeats, target_mm, duty, "" if hh else "   (NO heading hold)"))
    print("  COUNTS_PER_MM in use: %.3f" % COUNTS_PER_MM)
    print("  Mark the floor at a repeatable point on the robot — a wheel contact")
    print("  patch or a chassis corner — and measure to the SAME point at the")
    print("  end, along the direction of travel.\n")

    rows = []
    for i in range(repeats):
        if ABORT:
            break
        print("  --- run %d of %d ---" % (i + 1, repeats))
        input("  Position the robot and mark the floor, then press Enter: ")

        row = drive_leg(rig, duty, +1, hh, target_mm)
        enc_mm = row["travelled_mm"] + row["coast_mm"]
        print("     encoder: %.1f mm + %.1f coast = %.1f mm total"
              % (row["travelled_mm"], row["coast_mm"], enc_mm))

        # Ask for the TOTAL, and guard the easy mistake: on 30 Sep the answers
        # 20/20/23 were the overshoot past the 1000 mm mark, not the distance,
        # and the summary reported a 5000 % error. Offer to interpret a small
        # number as an overshoot rather than silently believing it.
        tape = None
        while tape is None and not ABORT:
            raw = input("  TOTAL distance travelled, mm (e.g. %.0f) "
                        "[blank to skip]: " % (target_mm + 20)).strip()
            if raw == "":
                break
            try:
                v = float(raw)
            except ValueError:
                print("     not a number — try again")
                continue
            if v <= 0:
                print("     must be positive")
                continue
            if v < 0.5 * target_mm:
                alt = target_mm + v
                ans = input("     %.1f is far short of the %.0f mm target. Did you\n"
                            "     mean %.1f mm PAST the mark, i.e. %.1f total? [Y/n]: "
                            % (v, target_mm, v, alt)).strip().lower()
                if ans in ("", "y", "yes"):
                    v = alt
                    print("     taking it as %.1f mm total" % v)
            tape = v
        if tape is None:
            print("     skipped\n")
            continue

        scale = enc_mm / tape               # >1 means the encoder OVER-reads
        cpm_true = COUNTS_PER_MM * scale
        rec = dict(mode="distance", run=i + 1, target_mm=target_mm, duty=duty,
                   hold=bool(hh), enc_mm=round(enc_mm, 1),
                   coast_mm=row["coast_mm"], tape_mm=tape,
                   err_mm=round(enc_mm - tape, 1), scale=round(scale, 5),
                   err_pct=round((scale - 1.0) * 100.0, 3),
                   counts_per_mm_true=round(cpm_true, 4),
                   end_heading_deg=row["end_heading_deg"],
                   mean_mm_s=row["mean_mm_s"])
        rows.append(rec)
        rig.log.put("event", name="distance_point", **rec)
        print("     tape %.1f -> error %+.1f mm (%+.3f %%), implied "
              "COUNTS_PER_MM %.4f" % (tape, rec["err_mm"], rec["err_pct"], cpm_true))
        print("     heading drift over the leg: %+.2f deg\n"
              % row["end_heading_deg"])
        time.sleep(PAUSE_S)

    if rows:
        print("=" * 76)
        print("  %-5s %10s %10s %10s %9s %14s"
              % ("run", "encoder", "tape", "error", "err %", "counts/mm"))
        for r in rows:
            print("  %-5d %10.1f %10.1f %+10.1f %+9.3f %14.4f"
                  % (r["run"], r["enc_mm"], r["tape_mm"], r["err_mm"],
                     r["err_pct"], r["counts_per_mm_true"]))
        sc = [r["scale"] for r in rows]
        m = sum(sc) / len(sc)
        sd = (math.sqrt(sum((x - m) ** 2 for x in sc) / (len(sc) - 1))
              if len(sc) > 1 else 0.0)
        print("-" * 76)
        print("  mean scale %.5f (%+.3f %%), sd %.5f" % (m, (m - 1) * 100, sd))
        print("  implied COUNTS_PER_MM %.4f   (currently %.3f)"
              % (COUNTS_PER_MM * m, COUNTS_PER_MM))
        LEG = 2478.0
        print("  over the %.0f mm home->T4 leg:" % LEG)
        print("     systematic  %+6.0f mm   removable, change COUNTS_PER_MM"
              % (LEG * (m - 1)))
        print("     random 1 sd %6.0f mm   NOT removable — this is the floor"
              % (LEG * sd))
        if abs(m - 1) < 0.005 and sd < 0.005:
            print("  Scale good and repeatable. Distance is not the limiting error.")
        elif sd > 0.01:
            print("  SPREAD IS LARGE — fix repeatability before trusting any scale.")
            print("  Suspect wheel slip, start/stop transients, or the tape method.")
        else:
            print("  Apply the implied COUNTS_PER_MM, then re-run to confirm.")
    rig.rows = getattr(rig, "rows", [])
    rig.rows.extend(rows)
    return {"rows": rows, "target_mm": target_mm, "duty": duty}


def mode_legs(rig, duty, gain_pairs, baseline, leg_mm):
    rows = []
    if baseline:
        print("\nBASELINE — controller off, for comparison\n")
        rows += out_and_back(rig, duty, None, leg_mm)
    for kp, ki in gain_pairs:
        if ABORT:
            break
        hh = HeadingHold(rig.imu.dev, kp=kp, ki=ki)
        if not hh.headroom_ok(duty):
            print("  !! duty %.2f + max_omega %.2f exceeds 1.0 — the Pico will "
                  "scale the wheels down. Lower the duty for this test."
                  % (duty, hh.max_omega))
        print("\nGAINS kp=%.2f ki=%.2f   %s\n" % (kp, ki, hh))
        rows += out_and_back(rig, duty, hh, leg_mm)
    print_table(rows)
    return {"rows": rows, "duty": duty}


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="heading-hold calibration and tuning")
    ap.add_argument("--bias", action="store_true",
                    help="60 s stationary gyro drift check")
    ap.add_argument("--bias-s", type=float, default=60.0,
                    help="total seconds for the bias check: split across the "
                         "before window, the measurement and the after window")
    ap.add_argument("--no-save-bias", action="store_true",
                    help="measure and report, but do not write imu_bias.json")
    ap.add_argument("--calibrate-omega", action="store_true",
                    help="spin in place to measure omega per deg/s")
    ap.add_argument("--sweep-gains", action="store_true",
                    help="drive out-and-back for each gain pair in GAIN_GRID")
    ap.add_argument("--gains", type=str, default=None,
                    help="single run, e.g. --gains 2.0,0.5")
    ap.add_argument("--baseline", action="store_true",
                    help="include (or, alone, only run) a controller-off leg pair")
    ap.add_argument("--distance", nargs="?", type=float, const=1000.0,
                    default=None, metavar="MM",
                    help="drive MM (default 1000), then type in the tape "
                         "measurement. Measures the encoder scale against the "
                         "FLOOR — the odometry equivalent of the turn seat "
                         "check. Use --repeats for more runs")
    ap.add_argument("--repeats", type=int, default=3,
                    help="runs for --distance (default 3)")
    ap.add_argument("--no-hold", action="store_true",
                    help="with --distance: drive open-loop, no heading hold")
    ap.add_argument("--duty", type=float, default=DUTY_DEFAULT)
    ap.add_argument("--leg-mm", type=float, default=LEG_MM)
    ap.add_argument("--note", type=str, default="")
    args = ap.parse_args()

    signal.signal(signal.SIGINT, _sigint)

    mode = ("bias" if args.bias else
            "calibrate" if args.calibrate_omega else
            "distance" if args.distance else
            "sweep" if args.sweep_gains else
            "single" if args.gains else
            "baseline" if args.baseline else None)
    if mode is None:
        ap.error("pick a mode: --bias, --calibrate-omega, --distance [MM], "
                 "--sweep-gains, --gains KP,KI or --baseline")

    leg_mm = args.leg_mm

    print("=" * 72)
    print("  straight_test.py   [%s]   mode: %s" % (SCRIPT_VERSION, mode))
    print("=" * 72)

    rig = Rig(mode, note=args.note)
    status, extra = "ok", {}
    try:
        if mode == "bias":
            extra = mode_bias(rig, args.bias_s, save=not args.no_save_bias)
        elif mode == "calibrate":
            rig.load_bias()
            extra = mode_calibrate(rig)
        else:
            rig.load_bias()
            try:
                hh_mod.load_calibration()
            except hh_mod.NotCalibrated as e:
                raise SystemExit("%s" % e)
            if mode == "distance":
                # The gains that won on 28 Sep. Heading hold is ON by default:
                # a leg that curves reads short on the tape even when the
                # encoder scale is perfect, so holding straight is part of
                # measuring distance honestly.
                hh = (None if args.no_hold
                      else HeadingHold(rig.imu.dev,
                                       kp=hh_mod.KP_DEFAULT,
                                       ki=hh_mod.KI_DEFAULT))
                extra = mode_distance(rig, args.distance, args.repeats,
                                      args.duty, hh)
            else:
                if mode == "sweep":
                    pairs = GAIN_GRID
                elif mode == "single":
                    kp, ki = [float(x) for x in args.gains.split(",")]
                    pairs = [(kp, ki)]
                else:
                    pairs = []
                extra = mode_legs(rig, args.duty, pairs, leg_mm=leg_mm,
                                  baseline=args.baseline or mode == "baseline")
    except KeyboardInterrupt:
        status = "aborted: operator"
    except SystemExit as e:
        status = "aborted: %s" % e
        print("\nABORTED: %s" % e)
    finally:
        rig.close(status=status, extra=extra)


if __name__ == "__main__":
    main()
