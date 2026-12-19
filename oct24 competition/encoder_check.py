#!/usr/bin/env python3
"""
encoder_check.py — quick health check of the four wheel encoders
=================================================================
Run it before a survey or race, from ~/aruco_finder with the venv active.

    python3 encoder_check.py              # wheels OFF the table (robot on a block)
    python3 encoder_check.py --floor      # on the table: short moves that return near the start
    python3 encoder_check.py --hand       # motors off: you turn each wheel by hand

What it checks, for each wheel (order FL, FR, RL, RR as the Pico reports them):
  * it counts at all, and in the right direction for each move
  * its speed matches the other three (within 10 % = OK, 10-25 % = WARN, more = FAIL)
  * it never freezes while the motors are driving (the 9 Oct fault: the rear-left
    count stopped at 3950 mid-strafe while the other three kept going)

Moves (powered modes): forward, reverse, strafe left, strafe right, spin left, spin
right — each at a low and a medium duty. Expected count signs, from the survey code
(+vy = strafe LEFT):
    forward      + + + +
    strafe left  - + + -
    spin         left pair one sign, right pair the other

Results are printed as a table and saved to ~/aruco_data/encoder_check_<stamp>.json.
Space bar or Ctrl-C stops the motors at once.
"""

import argparse
import json
import os
import select
import sys
import termios
import threading
import time
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.dirname(HERE))   # run1_speed_sweep_v5 lives one folder up

WHEELS = ["FL", "FR", "RL", "RR"]
DATA_DIR = os.path.expanduser("~/aruco_data/oct24")

# (name, vx, vy, omega, expected signs or None for the spin pair rule)
MOVES = [
    ("forward",      1, 0, 0, (+1, +1, +1, +1)),
    ("reverse",     -1, 0, 0, (-1, -1, -1, -1)),
    ("strafe left",  0, 1, 0, (-1, +1, +1, -1)),
    ("strafe right", 0, -1, 0, (+1, -1, -1, +1)),
    ("spin A",       0, 0, 1, None),
    ("spin B",       0, 0, -1, None),
]

MISMATCH_WARN = 0.10
MISMATCH_FAIL = 0.25
FREEZE_SAMPLES = 4          # 4 odom samples at 25 Hz = 160 ms with no count change
SETTLE_S = 0.6              # ignore the ramp-up when comparing speeds


class Stopper:
    """Space bar (or Ctrl-C) sets .hit."""

    def __init__(self):
        self.hit = False
        self._old = None

    def __enter__(self):
        if sys.stdin.isatty():
            self._old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            threading.Thread(target=self._watch, daemon=True).start()
        return self

    def _watch(self):
        while not self.hit:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r and sys.stdin.read(1) == " ":
                self.hit = True

    def __exit__(self, *a):
        if self._old:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old)

    def pause_for_enter(self, prompt):
        """Line input while cbreak is on."""
        if self._old:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old)
        try:
            return input(prompt)
        finally:
            if self._old:
                tty.setcbreak(sys.stdin.fileno())


def wait_odom(pico, n=5, timeout=3.0):
    c0, t0 = pico.odom_count, time.monotonic()
    while pico.odom_count < c0 + n and time.monotonic() - t0 < timeout:
        time.sleep(0.02)
    return pico.odom_count >= c0 + n


def run_move(pico, stop, vx, vy, om, duty, seconds):
    """Drive one move; return the list of (t, enc) samples, one per odom message."""
    samples = []
    last_n = pico.odom_count
    t0 = time.monotonic()
    pico.set_twist(vx * duty, vy * duty, om * duty)
    try:
        while time.monotonic() - t0 < seconds:
            if stop.hit:
                raise KeyboardInterrupt
            if pico.odom_count != last_n:
                last_n = pico.odom_count
                e = pico.enc()
                if e:
                    samples.append((time.monotonic() - t0, list(e)))
            time.sleep(0.005)
    finally:
        pico.set_twist(0.0, 0.0, 0.0)
    time.sleep(0.6)                      # let it coast to a stop
    return samples


def analyse(name, samples, expect):
    res = dict(move=name, wheels={})
    if len(samples) < 10:
        res["error"] = "only %d odometry samples" % len(samples)
        return res
    steady = [s for s in samples if s[0] >= SETTLE_S] or samples
    t_a, e_a = steady[0]
    t_b, e_b = steady[-1]
    dt = max(1e-3, t_b - t_a)
    rate = [(e_b[i] - e_a[i]) / dt for i in range(4)]
    mags = [abs(r) for r in rate]
    srt = sorted(mags)
    mean = (srt[1] + srt[2]) / 2.0 or 1e-9   # median: one bad wheel can't drag the others

    # freezes: a wheel whose count doesn't change for FREEZE_SAMPLES samples in a
    # row while the others do (steady part only)
    frozen = [0.0] * 4
    run = [0] * 4
    for k in range(1, len(steady)):
        prev, cur = steady[k - 1][1], steady[k][1]
        moved = [cur[i] != prev[i] for i in range(4)]
        for i in range(4):
            if not moved[i] and sum(moved) >= 2:
                run[i] += 1
                if run[i] >= FREEZE_SAMPLES:
                    frozen[i] = max(frozen[i], run[i] * 0.04)
            else:
                run[i] = 0

    if expect is None:                   # spin: left pair one sign, right pair the other
        left = 1 if rate[0] + rate[2] > 0 else -1
        expect = (left, -left, left, -left)
    for i, w in enumerate(WHEELS):
        sign_ok = (rate[i] > 0) == (expect[i] > 0) and abs(rate[i]) > 1.0
        dev = (mags[i] - mean) / mean
        if not sign_ok or frozen[i] > 0 or abs(dev) > MISMATCH_FAIL:
            verdict = "FAIL"
        elif abs(dev) > MISMATCH_WARN:
            verdict = "WARN"
        else:
            verdict = "ok"
        res["wheels"][w] = dict(counts_per_s=round(rate[i], 1), dev_pct=round(100 * dev, 1),
                                sign_ok=sign_ok, frozen_s=round(frozen[i], 2),
                                verdict=verdict)
    return res


def print_table(results):
    print("\n  %-14s %4s  %-26s %-26s %-26s %-26s" % ("move", "duty", *WHEELS))
    for r in results:
        if "error" in r:
            print("  %-14s %4.2f  %s" % (r["move"], r["duty"], r["error"]))
            continue
        cells = []
        for w in WHEELS:
            c = r["wheels"][w]
            note = c["verdict"]
            if not c["sign_ok"]:
                note += " wrong-way"
            if c["frozen_s"]:
                note += " froze %.2fs" % c["frozen_s"]
            cells.append("%7.0f c/s %+5.1f%% %s" % (c["counts_per_s"], c["dev_pct"], note))
        print("  %-14s %4.2f  %-26s %-26s %-26s %-26s" % (r["move"], r["duty"], *cells))


def summary(results):
    worst = {w: "ok" for w in WHEELS}
    rank = {"ok": 0, "WARN": 1, "FAIL": 2}
    notes = {w: [] for w in WHEELS}
    for r in results:
        if "error" in r:
            continue
        for w in WHEELS:
            c = r["wheels"][w]
            if rank[c["verdict"]] > rank[worst[w]]:
                worst[w] = c["verdict"]
            if c["verdict"] != "ok":
                why = []
                if not c["sign_ok"]:
                    why.append("wrong way")
                if c["frozen_s"]:
                    why.append("froze %.2f s" % c["frozen_s"])
                if abs(c["dev_pct"]) > 100 * MISMATCH_WARN:
                    why.append("%+.0f %%" % c["dev_pct"])
                notes[w].append("%s @%.2f: %s" % (r["move"], r["duty"], ", ".join(why)))
    print("\n  SUMMARY")
    for w in WHEELS:
        print("  %-3s %-4s %s" % (w, worst[w], "; ".join(notes[w][:4])))
    overall = "FAIL" if "FAIL" in worst.values() else ("WARN" if "WARN" in worst.values() else "PASS")
    print("\n  OVERALL: %s" % overall)
    if overall != "PASS":
        print("  Check the flagged wheel: spin it by hand (binding roller, rubbing),\n"
              "  the hub / set screw, and the encoder plug. Then run this again.")
    return overall, worst


def hand_mode(pico, stop):
    print("\n  HAND TEST — motors stay off.")
    print("  Turn each wheel by hand about one full turn in its FORWARD direction\n"
          "  (the way it turns when the robot drives forward).")
    out = {}
    for i, w in enumerate(WHEELS):
        pico.set_twist(0.0, 0.0, 0.0)
        wait_odom(pico)
        e0 = pico.enc()
        stop.pause_for_enter("\n  %s: turn it now, then press Enter " % w)
        wait_odom(pico)
        e1 = pico.enc()
        d = [e1[k] - e0[k] for k in range(4)]
        others = max(abs(d[k]) for k in range(4) if k != i)
        ok = d[i] > 50 and others < 0.2 * abs(d[i])
        out[w] = dict(delta=d, ok=ok)
        print("    counts  FL %+6d  FR %+6d  RL %+6d  RR %+6d   -> %s"
              % (*d, "ok" if ok else
                 ("NO COUNTS" if abs(d[i]) <= 50 else
                  ("COUNTS BACKWARDS" if d[i] < 0 else "OTHER WHEEL MOVED TOO"))))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--floor", action="store_true",
                    help="robot on the table: lower duties, shorter moves")
    ap.add_argument("--hand", action="store_true", help="motors off; turn wheels by hand")
    ap.add_argument("--duties", default=None, help="comma list, default 0.3,0.6 (floor 0.3,0.5)")
    ap.add_argument("--seconds", type=float, default=None,
                    help="seconds per move, default 2.0 (floor 1.2)")
    args = ap.parse_args()

    import run1_speed_sweep_v5 as v5
    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log = v5.Logger(os.path.join(DATA_DIR, "encoder_check_%s.jsonl" % stamp))

    print("=" * 70)
    print("  encoder_check.py   (space bar or Ctrl-C stops the motors)")
    print("=" * 70)
    pico = v5.PicoLink(log)
    try:
        if not wait_odom(pico, 10, 5.0):
            print("  No odometry from the Pico — is main.py running? Stopping.")
            return 2
        print("  odometry OK, banner: %s" % (pico.banner or "(Pico was already running)"))

        result = dict(stamp=stamp, mode="hand" if args.hand else ("floor" if args.floor else "lifted"))
        with Stopper() as stop:
            if args.hand:
                result["hand"] = hand_mode(pico, stop)
                bad = [w for w, v in result["hand"].items() if not v["ok"]]
                print("\n  OVERALL: %s" % ("PASS" if not bad else "FAIL — " + ", ".join(bad)))
                result["overall"] = "PASS" if not bad else "FAIL"
            else:
                duties = [float(x) for x in (args.duties or ("0.3,0.5" if args.floor else "0.3,0.6")).split(",")]
                secs = args.seconds or (1.2 if args.floor else 2.0)
                if args.floor:
                    stop.pause_for_enter("\n  Robot ON THE TABLE with at least 8 in clear all round.\n"
                                         "  Each move is followed by its opposite, so it ends near\n"
                                         "  where it started. Press Enter to start ")
                else:
                    stop.pause_for_enter("\n  Lift the robot so ALL FOUR WHEELS are off the table\n"
                                         "  (box or block under the chassis). Press Enter to start ")
                results = []
                for duty in duties:
                    for name, vx, vy, om, expect in MOVES:
                        print("  %-13s duty %.2f ..." % (name, duty), end="", flush=True)
                        s = run_move(pico, stop, vx, vy, om, duty, secs)
                        r = analyse(name, s, expect)
                        r["duty"] = duty
                        results.append(r)
                        log.put("event", name="encoder_check_move", **r)
                        flags = [w for w in WHEELS if r.get("wheels", {}).get(w, {}).get("verdict") != "ok"]
                        print(" %s" % ("ok" if not flags and "error" not in r
                                       else (r.get("error") or "check " + ", ".join(flags))))
                print_table(results)
                overall, worst = summary(results)
                result.update(moves=results, overall=overall, wheels=worst, duties=duties, seconds=secs)
        path = os.path.join(DATA_DIR, "encoder_check_%s.json" % stamp)
        with open(path, "w") as fh:
            json.dump(result, fh, indent=1)
        print("\n  saved %s" % path)
        return 0 if result.get("overall") == "PASS" else 1
    except KeyboardInterrupt:
        print("\n  STOPPED by operator.")
        return 3
    finally:
        try:
            pico.set_twist(0.0, 0.0, 0.0)
            pico.stop()
        except Exception:
            pass
        pico.close()
        log.close()


if __name__ == "__main__":
    sys.exit(main())
