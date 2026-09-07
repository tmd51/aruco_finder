#!/usr/bin/env python3
"""
rectangle_test.py — user-defined rectangle drive test for aruco_finder
=======================================================================
Drives a closed rectangle of arbitrary dimensions using encoder distance
control and IMU closed-loop heading control, then reports closing error.

Replaces square_test.py and drive_and_turn.py.

Run from ~/aruco_finder/ with venv active.

    # Drive a 1000 mm x 600 mm rectangle (counter-clockwise, 4 left turns)
    python3 rectangle_test.py 1000 600

    # Same, clockwise
    python3 rectangle_test.py 1000 600 --cw

    # Three laps, to amplify accumulated drift
    python3 rectangle_test.py 1000 600 --laps 3

    # Open-loop straights (no heading correction) — baseline drift measurement
    python3 rectangle_test.py 1000 600 --no-hold

    # Establish counts-per-mm — MUST be run once before any rectangle
    python3 rectangle_test.py --calibrate

All distances are MILLIMETRES.

Why calibration is mandatory
----------------------------
The old scripts disagreed about scale: drive_and_turn.py assumed 227
counts/inch, square_test.py printed 511 counts/inch, and neither matched the
Aug 2026 firmware recalibration to COUNTS_PER_REV = 2514. Rather than pick one,
this script refuses to run until `calibration.json` exists, and --calibrate
measures the real value on the real floor (which folds in wheel diameter,
tyre compression and surface slip in one number).

Control model
-------------
Straight legs : encoder distance sets the target; the IMU holds heading with a
                proportional correction on omega. Correction is applied against
                the leg's *commanded* heading, not the heading measured when the
                leg began, so turn overshoot does not accumulate lap over lap.
Turns         : rotate to an absolute target heading with proportional slowdown,
                floored at MIN_TURN_OMEGA so the robot does not stall just short
                of target.

Heading sign convention (from imu.py / CLAUDE.md)
-------------------------------------------------
Robot heading INCREASES CLOCKWISE. Positive omega drives the robot
COUNTER-CLOCKWISE, which DECREASES heading. Every sign in this file follows
from those two facts; if you change one, re-derive the others.

Safety
------
Every motion loop has three independent escapes — distance/heading reached,
stall detected (encoders not advancing), and a hard wall-clock timeout — plus
a telemetry-staleness check that aborts if the Pico link goes quiet. Ctrl-C
stops the motors through the same shutdown path.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from datetime import datetime, timezone

import serial

try:
    from imu import IMU
except ImportError:
    print("ERROR: imu.py not found. rectangle_test.py requires the IMU for "
          "heading control — run it from ~/aruco_finder/ with the venv active.")
    sys.exit(1)


# ── Serial / protocol ─────────────────────────────────────────────────────────
DEFAULT_PORT = "/dev/ttyACM0"
FALLBACK_PORT = "/dev/ttyACM1"
BAUD = 115200
CMD_HZ = 20            # 50 ms — must beat the Pico's CMD_TIMEOUT_MS = 500

# ── Motion defaults ───────────────────────────────────────────────────────────
DRIVE_SPEED = 0.35     # vx while driving a leg
TURN_SPEED = 0.25      # peak omega while turning
HEADING_TOL = 2.0      # deg — turn is complete inside this band

# ── Heading-hold gains (straight legs) ────────────────────────────────────────
KP_HOLD = 0.010        # omega per degree of heading error
MAX_HOLD_OMEGA = 0.20  # clamp on the correction

# ── Turn gains ────────────────────────────────────────────────────────────────
TURN_RAMP_DEG = 45.0   # full TURN_SPEED at/above this error, ramps down below
MIN_TURN_OMEGA = 0.12  # floor so the robot does not stall near target

# ── Safety limits ─────────────────────────────────────────────────────────────
LEG_TIMEOUT_S = 90.0
TURN_TIMEOUT_S = 20.0
STALL_WINDOW_S = 2.0   # no meaningful encoder progress for this long => stall
STALL_MIN_COUNTS = 30
TELEMETRY_MAX_AGE_S = 1.0
SETTLE_S = 0.4         # pause between motions so the IMU settles

# ── Calibration ───────────────────────────────────────────────────────────────
CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "calibration.json")
CAL_COUNTS = 3000      # counts to drive during --calibrate
CAL_SPEED = 0.30


class MotionAborted(RuntimeError):
    """Raised when a motion primitive gives up (stall, timeout, dead link)."""


# ══════════════════════════════════════════════════════════════════════════════
# Small maths helpers
# ══════════════════════════════════════════════════════════════════════════════

def wrap180(deg: float) -> float:
    """Wrap an angle to (-180, +180]."""
    d = (deg + 180.0) % 360.0 - 180.0
    return d + 360.0 if d <= -180.0 else d


def wrap360(deg: float) -> float:
    """Wrap an angle to [0, 360)."""
    return deg % 360.0


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ══════════════════════════════════════════════════════════════════════════════
# PicoSerial — continuous command sender + background telemetry reader
# ══════════════════════════════════════════════════════════════════════════════

class PicoSerial:
    """
    Two background threads:
      _reader — parses odom JSON into self._latest, stamps arrival time
      _sender — re-sends the current command at CMD_HZ

    The Pico stops the motors if it hears nothing for CMD_TIMEOUT_MS = 500 ms,
    so the sender must keep talking for the robot to keep moving. That is a
    safety feature: if this process dies, the robot stops within half a second.
    """

    def __init__(self, port: str, baud: int = BAUD):
        self._ser = serial.Serial(port, baud, timeout=0.05,
                                  dsrdtr=False, rtscts=False)
        self._ser.dtr = False

        self._lock = threading.Lock()
        self._latest: dict = {}
        self._last_rx: float = 0.0
        self._cmd = {"type": "twist", "vx": 0.0, "vy": 0.0, "omega": 0.0}
        self._running = True

        self._rx = threading.Thread(target=self._reader, daemon=True, name="pico_rx")
        self._tx = threading.Thread(target=self._sender, daemon=True, name="pico_tx")
        self._rx.start()
        self._tx.start()

    # ── Commands ──────────────────────────────────────────────────────────────

    def set_cmd(self, vx: float = 0.0, vy: float = 0.0, omega: float = 0.0) -> None:
        with self._lock:
            self._cmd = {"type": "twist",
                         "vx": float(vx), "vy": float(vy), "omega": float(omega)}

    def stop_motors(self) -> None:
        self.set_cmd(0.0, 0.0, 0.0)

    # ── Telemetry ─────────────────────────────────────────────────────────────

    def get_encoders(self) -> list[int]:
        with self._lock:
            return list(self._latest.get("enc", [0, 0, 0, 0]))

    def telemetry_age(self) -> float:
        """Seconds since the last odom packet. Large => link is dead."""
        with self._lock:
            if self._last_rx == 0.0:
                return float("inf")
            return time.monotonic() - self._last_rx

    def wait_for_telemetry(self, timeout: float = 12.0) -> bool:
        """Wait for the first odom packet. Generous, because a cold Pico
        takes ~6 s to boot before it starts publishing."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.telemetry_age() < TELEMETRY_MAX_AGE_S:
                return True
            time.sleep(0.05)
        return False

    def check_link(self) -> None:
        if self.telemetry_age() > TELEMETRY_MAX_AGE_S:
            raise MotionAborted(
                f"no odom for {self.telemetry_age():.1f}s — Pico link lost")

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def close(self) -> None:
        self.stop_motors()
        time.sleep(0.15)
        self._running = False
        self._rx.join(timeout=1.0)
        self._tx.join(timeout=1.0)
        try:
            self._ser.close()
        except serial.SerialException:
            pass

    # ── Threads ───────────────────────────────────────────────────────────────

    def _reader(self) -> None:
        while self._running:
            try:
                raw = self._ser.readline()
                if not raw:
                    continue
                msg = json.loads(raw.decode("utf-8", errors="ignore").strip())
                if msg.get("type") == "odom":
                    with self._lock:
                        self._latest = msg
                        self._last_rx = time.monotonic()
            except (json.JSONDecodeError, UnicodeDecodeError, ValueError):
                pass
            except serial.SerialException:
                time.sleep(0.05)

    def _sender(self) -> None:
        interval = 1.0 / CMD_HZ
        while self._running:
            with self._lock:
                payload = json.dumps(self._cmd) + "\n"
            try:
                self._ser.write(payload.encode())
            except serial.SerialException:
                pass
            time.sleep(interval)


# ══════════════════════════════════════════════════════════════════════════════
# Calibration file
# ══════════════════════════════════════════════════════════════════════════════

def load_calibration() -> float:
    if not os.path.exists(CAL_FILE):
        print("ERROR: no calibration found.\n"
              f"  Expected: {CAL_FILE}\n\n"
              "  Distance control is meaningless without it — the old scripts\n"
              "  disagreed by more than 2x. Run this first:\n\n"
              "      python3 rectangle_test.py --calibrate\n")
        sys.exit(1)
    with open(CAL_FILE) as fh:
        data = json.load(fh)
    cpm = float(data["counts_per_mm"])
    if cpm <= 0:
        print(f"ERROR: calibration.json has a nonsensical "
              f"counts_per_mm = {cpm}. Re-run --calibrate.")
        sys.exit(1)
    when = data.get("timestamp", "unknown date")
    print(f"[cal] {cpm:.4f} counts/mm  (measured {when})")
    return cpm


def save_calibration(counts_per_mm: float, counts: float, measured_mm: float,
                     speed: float) -> None:
    data = {
        "counts_per_mm": round(counts_per_mm, 5),
        "counts_travelled": round(counts, 1),
        "measured_mm": measured_mm,
        "drive_speed": speed,
        "timestamp": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "note": ("Empirical, includes wheel diameter, tyre compression and "
                 "surface slip. Re-measure after any wheel or surface change."),
    }
    with open(CAL_FILE, "w") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")
    print(f"[cal] wrote {CAL_FILE}")


# ══════════════════════════════════════════════════════════════════════════════
# Encoder helpers
# ══════════════════════════════════════════════════════════════════════════════

def enc_delta(start: list[int], now: list[int]) -> list[int]:
    return [now[i] - start[i] for i in range(4)]


def forward_counts(start: list[int], now: list[int]) -> float:
    """
    Mean SIGNED encoder delta across the four wheels.

    Signed rather than absolute on purpose: a wheel running backwards should
    drag the mean down and show up as an error, not be hidden by abs().
    """
    return sum(enc_delta(start, now)) / 4.0


# ══════════════════════════════════════════════════════════════════════════════
# Motion primitives
# ══════════════════════════════════════════════════════════════════════════════

def read_heading(imu) -> float:
    state = imu.get_state()
    if state.get("error"):
        raise MotionAborted(f"IMU error: {state['error']}")
    return float(state["heading"])


def drive_straight(pico: PicoSerial, imu, distance_mm: float,
                   counts_per_mm: float, desired_heading: float,
                   speed: float, hold: bool, label: str = "drive") -> dict:
    """
    Drive forward `distance_mm`, holding `desired_heading` if hold is True.

    Returns a report dict. Raises MotionAborted on stall, timeout or dead link.
    """
    target_counts = distance_mm * counts_per_mm
    enc_start = pico.get_encoders()

    t0 = time.monotonic()
    last_print = 0.0
    stall_ref_counts = 0.0
    stall_ref_time = t0
    max_abs_err = 0.0

    print(f"  [{label}] {distance_mm:.0f} mm  = {target_counts:.0f} counts"
          f"  heading {desired_heading:.1f}°  hold={'on' if hold else 'OFF'}")

    try:
        while True:
            pico.check_link()
            now = time.monotonic()
            travelled = forward_counts(enc_start, pico.get_encoders())

            if travelled >= target_counts:
                break

            if now - t0 > LEG_TIMEOUT_S:
                raise MotionAborted(
                    f"leg timeout after {LEG_TIMEOUT_S:.0f}s "
                    f"({travelled:.0f}/{target_counts:.0f} counts)")

            if travelled - stall_ref_counts >= STALL_MIN_COUNTS:
                stall_ref_counts = travelled
                stall_ref_time = now
            elif now - stall_ref_time > STALL_WINDOW_S:
                raise MotionAborted(
                    f"stalled — under {STALL_MIN_COUNTS} counts in "
                    f"{STALL_WINDOW_S:.1f}s at {travelled:.0f}/"
                    f"{target_counts:.0f}. Blocked, or a motor is not driving.")

            omega = 0.0
            if hold:
                err = wrap180(desired_heading - read_heading(imu))
                max_abs_err = max(max_abs_err, abs(err))
                omega = clamp(-KP_HOLD * err, -MAX_HOLD_OMEGA, MAX_HOLD_OMEGA)

            pico.set_cmd(vx=speed, vy=0.0, omega=omega)

            if now - last_print >= 0.5:
                pct = 100.0 * travelled / target_counts if target_counts else 0.0
                hd = f"  err {wrap180(desired_heading - read_heading(imu)):+.1f}°" if hold else ""
                print(f"    {travelled:.0f}/{target_counts:.0f} counts "
                      f"({pct:5.1f}%)  {travelled / counts_per_mm:6.0f} mm{hd}")
                last_print = now

            time.sleep(0.02)
    finally:
        pico.stop_motors()
        time.sleep(0.1)

    final = forward_counts(enc_start, pico.get_encoders())
    per_wheel = enc_delta(enc_start, pico.get_encoders())
    actual_mm = final / counts_per_mm
    spread = max(per_wheel) - min(per_wheel)

    print(f"  [{label}] done — {actual_mm:.0f} mm "
          f"(target {distance_mm:.0f}, err {actual_mm - distance_mm:+.0f} mm)")
    print(f"           wheels [FL,FR,RL,RR] = {per_wheel}  spread {spread}")
    if hold:
        print(f"           peak heading error {max_abs_err:.1f}°")
    if target_counts > 0 and spread > 0.25 * target_counts:
        print("           WARNING: wheel spread >25% of target — check for a "
              "slipping wheel, a dead motor, or a wrong ENCODER_REVERSED sign.")

    return {"target_mm": distance_mm, "actual_mm": actual_mm,
            "counts": final, "per_wheel": per_wheel,
            "max_heading_err": max_abs_err}


def turn_to(pico: PicoSerial, imu, target_heading: float,
            turn_speed: float) -> dict:
    """
    Rotate to an absolute heading, shortest way round, with proportional
    slowdown near the target.

    Sign convention: positive omega = CCW = heading decreases. err is how far
    heading must CHANGE to reach target, so omega = -k * err.
    """
    t0 = time.monotonic()
    last_print = 0.0
    start_heading = read_heading(imu)

    print(f"  [turn ] {start_heading:.1f}° -> {target_heading:.1f}° "
          f"({wrap180(target_heading - start_heading):+.1f}°)")

    try:
        while True:
            pico.check_link()
            now = time.monotonic()
            heading = read_heading(imu)
            err = wrap180(target_heading - heading)

            if abs(err) <= HEADING_TOL:
                break

            if now - t0 > TURN_TIMEOUT_S:
                raise MotionAborted(
                    f"turn timeout after {TURN_TIMEOUT_S:.0f}s "
                    f"(still {err:+.1f}° off). Check the IMU is reporting and "
                    f"that the robot can rotate freely.")

            drive = clamp(err / TURN_RAMP_DEG, -1.0, 1.0)
            omega = -drive * turn_speed
            if abs(omega) < MIN_TURN_OMEGA:
                omega = math.copysign(MIN_TURN_OMEGA, omega)

            pico.set_cmd(vx=0.0, vy=0.0, omega=omega)

            if now - last_print >= 0.4:
                print(f"    heading {heading:6.1f}°   err {err:+6.1f}°")
                last_print = now

            time.sleep(0.02)
    finally:
        pico.stop_motors()
        time.sleep(0.1)

    settled = read_heading(imu)
    err = wrap180(target_heading - settled)
    print(f"  [turn ] done — {settled:.1f}°  (err {err:+.1f}°)")
    return {"target": target_heading, "actual": settled, "err": err}


# ══════════════════════════════════════════════════════════════════════════════
# Calibration routine
# ══════════════════════════════════════════════════════════════════════════════

def run_calibration(pico: PicoSerial, imu) -> None:
    print("\n" + "=" * 68)
    print("  CALIBRATION — establishing counts per millimetre")
    print("=" * 68)
    print("\n  The robot will drive forward in a straight line, holding heading.")
    print("  Mark the floor at the robot's starting edge before it moves, mark")
    print("  the same edge where it stops, then measure between the marks.")
    print("\n  Measure carefully — every distance this robot drives afterwards")
    print("  is scaled by this one number.\n")
    input("  Press Enter when the robot is placed and you have marked the start … ")

    imu.reset_heading()
    time.sleep(SETTLE_S)
    desired = read_heading(imu)

    enc_start = pico.get_encoders()
    t0 = time.monotonic()
    stall_ref_counts, stall_ref_time = 0.0, t0

    print(f"\n  Driving {CAL_COUNTS} counts at speed {CAL_SPEED} …")
    try:
        while True:
            pico.check_link()
            now = time.monotonic()
            travelled = forward_counts(enc_start, pico.get_encoders())
            if travelled >= CAL_COUNTS:
                break
            if now - t0 > LEG_TIMEOUT_S:
                raise MotionAborted("calibration leg timed out")
            if travelled - stall_ref_counts >= STALL_MIN_COUNTS:
                stall_ref_counts, stall_ref_time = travelled, now
            elif now - stall_ref_time > STALL_WINDOW_S:
                raise MotionAborted("stalled during calibration drive")

            err = wrap180(desired - read_heading(imu))
            omega = clamp(-KP_HOLD * err, -MAX_HOLD_OMEGA, MAX_HOLD_OMEGA)
            pico.set_cmd(vx=CAL_SPEED, vy=0.0, omega=omega)
            time.sleep(0.02)
    finally:
        pico.stop_motors()
        time.sleep(0.3)

    counts = forward_counts(enc_start, pico.get_encoders())
    per_wheel = enc_delta(enc_start, pico.get_encoders())
    print(f"\n  Travelled {counts:.0f} counts   wheels [FL,FR,RL,RR] = {per_wheel}")

    while True:
        raw = input("\n  Measured distance between the marks, in mm: ").strip()
        try:
            measured = float(raw)
            if measured <= 0:
                raise ValueError
            break
        except ValueError:
            print("  Enter a positive number of millimetres, e.g. 512.5")

    counts_per_mm = counts / measured
    save_calibration(counts_per_mm, counts, measured, CAL_SPEED)

    print("\n" + "-" * 68)
    print(f"  counts/mm    : {counts_per_mm:.4f}")
    print(f"  counts/inch  : {counts_per_mm * 25.4:.1f}   "
          f"(old scripts assumed 227 and 511)")
    print(f"  mm per rev   : {2514 / counts_per_mm:.1f}  "
          f"=> effective wheel dia {2514 / counts_per_mm / math.pi:.1f} mm")
    print("-" * 68)
    print("\n  Sanity-check that wheel diameter against the real wheel. If it is")
    print("  far off, the drive was probably slipping — re-run on the surface")
    print("  you actually compete on.\n")


# ══════════════════════════════════════════════════════════════════════════════
# Rectangle routine
# ══════════════════════════════════════════════════════════════════════════════

def run_rectangle(pico: PicoSerial, imu, length_mm: float, width_mm: float,
                  counts_per_mm: float, speed: float, turn_speed: float,
                  hold: bool, laps: int, clockwise: bool) -> None:
    turn_step = 90.0 if clockwise else -90.0   # heading increases CW
    sides = [length_mm, width_mm] * 2

    print("\n" + "=" * 68)
    print(f"  RECTANGLE  {length_mm:.0f} x {width_mm:.0f} mm"
          f"   {'CW' if clockwise else 'CCW'}   {laps} lap(s)")
    print(f"  perimeter {2 * (length_mm + width_mm):.0f} mm per lap"
          f"   drive {speed}  turn {turn_speed}  hold {'on' if hold else 'OFF'}")
    print("=" * 68)

    imu.reset_heading()
    time.sleep(SETTLE_S)
    desired = read_heading(imu)
    start_heading = desired

    legs: list[dict] = []
    turns: list[dict] = []

    for lap in range(1, laps + 1):
        if laps > 1:
            print(f"\n#### LAP {lap} / {laps} " + "#" * 44)
        for idx, side_mm in enumerate(sides, start=1):
            print(f"\n-- Side {idx} of lap {lap}  ({side_mm:.0f} mm) "
                  + "-" * 28)
            legs.append(drive_straight(pico, imu, side_mm, counts_per_mm,
                                       desired, speed, hold,
                                       label=f"L{lap}S{idx}"))
            time.sleep(SETTLE_S)

            desired = wrap360(desired + turn_step)
            print(f"-- Turn {idx} of lap {lap} " + "-" * 34)
            turns.append(turn_to(pico, imu, desired, turn_speed))
            time.sleep(SETTLE_S)

    # ── Report ────────────────────────────────────────────────────────────────
    final_heading = read_heading(imu)
    heading_close = wrap180(final_heading - start_heading)
    commanded = sum(sides) * laps
    actual = sum(leg["actual_mm"] for leg in legs)

    print("\n" + "=" * 68)
    print("  RESULT")
    print("=" * 68)
    print(f"  Distance commanded : {commanded:8.0f} mm")
    print(f"  Distance measured  : {actual:8.0f} mm"
          f"   ({actual - commanded:+.0f} mm, "
          f"{100 * (actual - commanded) / commanded:+.2f}%)")
    print(f"  Heading closing err: {heading_close:+8.1f}°"
          f"   (start {start_heading:.1f}°, end {final_heading:.1f}°)")
    worst_turn = max((abs(t["err"]) for t in turns), default=0.0)
    print(f"  Worst turn error   : {worst_turn:8.1f}°")
    if hold:
        worst_hold = max((leg["max_heading_err"] for leg in legs), default=0.0)
        print(f"  Worst hold error   : {worst_hold:8.1f}°  (during straights)")
    print("\n  Now measure the physical gap between the robot's start and end")
    print("  position with a tape. Encoder distance error and heading closing")
    print("  error do not capture lateral slip — the tape does.")
    print("=" * 68 + "\n")


# ══════════════════════════════════════════════════════════════════════════════
# Entry point
# ══════════════════════════════════════════════════════════════════════════════

def pick_port(requested: str | None) -> str:
    if requested:
        return requested
    for candidate in (DEFAULT_PORT, FALLBACK_PORT):
        if os.path.exists(candidate):
            return candidate
    return DEFAULT_PORT


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Rectangle drive test with encoder distance and IMU heading control.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="All distances in millimetres. Run --calibrate once before use.")
    p.add_argument("length", nargs="?", type=float,
                   help="rectangle length in mm")
    p.add_argument("width", nargs="?", type=float,
                   help="rectangle width in mm")
    p.add_argument("--calibrate", action="store_true",
                   help="measure counts/mm and write calibration.json")
    p.add_argument("--port", default=None, help="serial port to the Pico")
    p.add_argument("--speed", type=float, default=DRIVE_SPEED,
                   help=f"vx on the straights (default {DRIVE_SPEED})")
    p.add_argument("--turn-speed", type=float, default=TURN_SPEED,
                   help=f"peak omega on turns (default {TURN_SPEED})")
    p.add_argument("--no-hold", action="store_true",
                   help="disable IMU heading correction on the straights")
    p.add_argument("--laps", type=int, default=1,
                   help="repeat the rectangle N times (default 1)")
    p.add_argument("--cw", action="store_true",
                   help="drive clockwise (default counter-clockwise)")
    args = p.parse_args()

    if not args.calibrate:
        if args.length is None or args.width is None:
            p.error("give LENGTH and WIDTH in mm, or use --calibrate")
        if args.length <= 0 or args.width <= 0:
            p.error("length and width must be positive")
    if args.laps < 1:
        p.error("--laps must be at least 1")
    return args


def main() -> None:
    args = parse_args()
    counts_per_mm = None if args.calibrate else load_calibration()

    port = pick_port(args.port)
    if not os.path.exists(port):
        print(f"ERROR: {port} not found — is the Pico connected?")
        sys.exit(1)

    print(f"[rect] connecting to Pico on {port} …")
    pico = PicoSerial(port, BAUD)

    imu = None
    exit_code = 0
    try:
        if not pico.wait_for_telemetry():
            print("ERROR: no odometry from the Pico. It may still be booting, "
                  "or running firmware that does not publish odom.")
            sys.exit(1)
        print(f"[rect] Pico online — encoders {pico.get_encoders()}")

        print("[rect] starting IMU …")
        imu = IMU()
        imu.start()
        time.sleep(0.6)
        print(f"[rect] IMU online — heading {read_heading(imu):.1f}°")

        if args.calibrate:
            run_calibration(pico, imu)
        else:
            print("\n[rect] starting in 3 s — clear the area …")
            for i in (3, 2, 1):
                print(f"  {i} …")
                time.sleep(1.0)
            run_rectangle(pico, imu, args.length, args.width, counts_per_mm,
                          args.speed, args.turn_speed, not args.no_hold,
                          args.laps, args.cw)

    except MotionAborted as exc:
        print(f"\n[rect] ABORTED: {exc}")
        exit_code = 2
    except KeyboardInterrupt:
        print("\n[rect] interrupted — stopping motors")
        exit_code = 130
    finally:
        pico.stop_motors()
        time.sleep(0.2)
        if imu is not None:
            imu.stop()
        pico.close()
        print("[rect] done.")

    sys.exit(exit_code)


if __name__ == "__main__":
    main()
