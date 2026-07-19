#!/usr/bin/env python3
"""
motion_sensor_validate.py — Cross-validate encoders, IMU, LiDAR, and ToF
across a mixed motion sequence: forward, strafe, reverse, rotate.

Sequence (as specified):
  1. Forward   30 in   (encoder-calibrated: 227 counts/in)
  2. Strafe    20 in LEFT  (encoder count is an ESTIMATE — this leg is how
                            we empirically derive the real strafe cal factor)
  3. Reverse   30 in   (same 227 counts/in, opposite direction)
  4. Rotate    90 deg  (IMU net-heading method, validated in square_test.py)

NOTE: this sequence restores HEADING but not POSITION — the robot ends
~20 in left of the true start point (rotating in place doesn't undo the
strafe). If you want a true closed-loop home-return check, add a final
"strafe right 20 in" leg — flag it and I'll add it.

For each leg, records a BEFORE and AFTER snapshot of:
  - Encoder counts (all 4 wheels)
  - IMU heading
  - LiDAR: all 8 named sectors (mm)
  - ToF: left / right / rear (raw mm, plus lateral-corrected L/R)

Then computes, per leg:
  - Encoder-implied distance/rotation
  - LiDAR-implied distance change in the relevant sector(s)
  - ToF-implied distance change (for strafe legs, left/right)
  - IMU heading delta (for the rotate leg; drift check on translation legs)

All snapshots + computed deltas are written to a timestamped CSV in the
working directory for later analysis, and a summary table is printed at
the end.

Run from ~/aruco_finder/ with venv active:
    python3 motion_sensor_validate.py
"""

from __future__ import annotations

import csv
import json
import os
import sys
import threading
import time
from datetime import datetime

import serial

from imu import IMU
from lidar import LidarDriver, SECTORS
from tof import ToFArray, correct_lateral

# ══════════════════════════════════════════════════════════════════════════════
# Tuning — adjust to match your validated calibration
# ══════════════════════════════════════════════════════════════════════════════

PORT = "/dev/ttyACM0"
BAUD = 115200

DRIVE_SPEED = 0.35
STRAFE_SPEED = 0.35
TURN_SPEED = 0.25

COUNTS_PER_IN_FWD = 227.0          # confirmed/validated forward calibration
STRAFE_CAL_FACTOR_EST = 1.4        # estimated multiplier vs. forward — TBD by this test
COUNTS_PER_IN_STRAFE_EST = COUNTS_PER_IN_FWD * STRAFE_CAL_FACTOR_EST

FORWARD_IN = 30.0
STRAFE_IN = 20.0                   # magnitude; direction is LEFT
REVERSE_IN = 30.0
ROTATE_DEG = -90.0                 # negative = CCW, matches square_test.py convention

HEADING_TOL = 2.0
CMD_HZ = 20

# Sectors relevant to each leg (see lidar.py's SECTORS list)
FWD_SECTORS = ["FORWARD"]
REAR_SECTORS = ["REAR"]
LEFT_SECTORS = ["LEFT"]
RIGHT_SECTORS = ["RIGHT"]


# ══════════════════════════════════════════════════════════════════════════════
# PicoSerial — same validated pattern as square_test.py / drive_and_turn.py
# ══════════════════════════════════════════════════════════════════════════════

class PicoSerial:
    def __init__(self, port: str, baud: int):
        self._ser = serial.Serial(port, baud, timeout=0.05, dsrdtr=False, rtscts=False)
        self._ser.dtr = False
        self._lock = threading.Lock()
        self._latest: dict = {}
        self._cmd = {"type": "twist", "vx": 0.0, "vy": 0.0, "omega": 0.0}
        self._running = True
        threading.Thread(target=self._reader, daemon=True, name="pico_rx").start()
        threading.Thread(target=self._sender, daemon=True, name="pico_tx").start()

    def set_cmd(self, vx: float = 0.0, vy: float = 0.0, omega: float = 0.0) -> None:
        with self._lock:
            self._cmd = {"type": "twist", "vx": vx, "vy": vy, "omega": omega}

    def stop_motors(self) -> None:
        self.set_cmd(0.0, 0.0, 0.0)

    def get_encoders(self) -> list:
        with self._lock:
            return list(self._latest.get("enc", [0, 0, 0, 0]))

    def close(self) -> None:
        self.stop_motors()
        time.sleep(0.15)
        self._running = False

    def _reader(self) -> None:
        while self._running:
            try:
                raw = self._ser.readline()
                if raw:
                    msg = json.loads(raw.decode("utf-8", errors="ignore").strip())
                    with self._lock:
                        self._latest = msg
            except Exception:
                time.sleep(0.05)

    def _sender(self) -> None:
        interval = 1.0 / CMD_HZ
        while self._running:
            with self._lock:
                cmd = json.dumps(self._cmd) + "\n"
            try:
                self._ser.write(cmd.encode())
            except Exception:
                pass
            time.sleep(interval)


# ══════════════════════════════════════════════════════════════════════════════
# Sensor snapshot
# ══════════════════════════════════════════════════════════════════════════════

def snapshot(pico: PicoSerial, imu: IMU, lidar: LidarDriver, tof: ToFArray) -> dict:
    """Grab a synchronized-as-possible reading from every sensor."""
    enc = pico.get_encoders()
    imu_state = imu.get_state()
    lidar_sectors = lidar.get_all_sectors(half_width=10.0)
    tof_state = tof.get_state()

    return {
        "t": time.monotonic(),
        "enc": enc,
        "heading": imu_state.get("heading"),
        "lidar": {
            label: (hit["distance"] if hit else None)
            for label, hit in lidar_sectors.items()
        },
        "tof_left_raw": tof_state.get("left_mm"),
        "tof_right_raw": tof_state.get("right_mm"),
        "tof_rear_raw": tof_state.get("rear_mm"),
        "tof_left_corr": correct_lateral(tof_state.get("left_mm"), "left"),
        "tof_right_corr": correct_lateral(tof_state.get("right_mm"), "right"),
    }


def _avg_travel(enc_start: list, enc_now: list) -> float:
    return sum(abs(enc_now[i] - enc_start[i]) for i in range(4)) / 4.0


# ══════════════════════════════════════════════════════════════════════════════
# Leg primitives
# ══════════════════════════════════════════════════════════════════════════════

def drive_leg(pico: PicoSerial, vx: float, vy: float, counts: int, label: str) -> None:
    enc_start = pico.get_encoders()
    pico.set_cmd(vx=vx, vy=vy, omega=0.0)
    print(f"  [{label}] target {counts} counts")
    last_print = time.monotonic()
    while True:
        dist = _avg_travel(enc_start, pico.get_encoders())
        if time.monotonic() - last_print >= 0.5:
            print(f"    {dist:.0f} / {counts}  ({100*dist/counts:.1f}%)")
            last_print = time.monotonic()
        if dist >= counts:
            break
        time.sleep(0.02)
    pico.stop_motors()
    time.sleep(0.15)


def rotate_leg(pico: PicoSerial, imu: IMU, degrees: float, speed: float, label: str) -> None:
    h_start = imu.get_state()["heading"]
    omega = speed if degrees < 0 else -speed
    print(f"  [{label}] target {degrees:+.1f} deg  start heading={h_start:.1f}")
    pico.set_cmd(vx=0.0, vy=0.0, omega=omega)
    while True:
        state = imu.get_state()
        if state.get("error"):
            print(f"    IMU ERROR: {state['error']} — aborting")
            break
        h = state["heading"]
        net = (h - h_start + 360.0) % 360.0
        if net > 180.0:
            net -= 360.0
        if degrees < 0 and net <= degrees + HEADING_TOL:
            break
        if degrees > 0 and net >= degrees - HEADING_TOL:
            break
        time.sleep(0.02)
    pico.stop_motors()
    time.sleep(0.15)


# ══════════════════════════════════════════════════════════════════════════════
# Main sequence
# ══════════════════════════════════════════════════════════════════════════════

def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else PORT
    if not os.path.exists(port):
        print(f"ERROR: {port} not found")
        sys.exit(1)

    print("Connecting to Pico...")
    pico = PicoSerial(port, BAUD)
    time.sleep(0.4)

    print("Starting IMU...")
    imu = IMU()
    imu.start()
    time.sleep(0.5)

    print("Starting LiDAR...")
    lidar = LidarDriver()
    lidar.start()
    print("  waiting for first sweep...", end="", flush=True)
    while lidar.get_state() is None:
        time.sleep(0.1)
    print(" OK")

    print("Starting ToF array...")
    tof = ToFArray()
    tof.start()
    time.sleep(0.3)

    imu.reset_heading()
    time.sleep(0.2)

    print("\nStarting in 3s — place robot at home position, facing forward...")
    for i in (3, 2, 1):
        print(f"  {i}...")
        time.sleep(1.0)

    log_path = f"motion_validate_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    rows = []

    legs = [
        ("forward_30in", lambda: drive_leg(pico, DRIVE_SPEED, 0.0,
                                            int(FORWARD_IN * COUNTS_PER_IN_FWD), "forward")),
        ("strafe_left_20in", lambda: drive_leg(pico, 0.0, STRAFE_SPEED,
                                                int(STRAFE_IN * COUNTS_PER_IN_STRAFE_EST), "strafe_left")),
        ("reverse_30in", lambda: drive_leg(pico, -DRIVE_SPEED, 0.0,
                                            int(REVERSE_IN * COUNTS_PER_IN_FWD), "reverse")),
        ("rotate_90deg", lambda: rotate_leg(pico, imu, ROTATE_DEG, TURN_SPEED, "rotate")),
    ]

    try:
        for leg_name, leg_fn in legs:
            print(f"\n{'='*60}\n  LEG: {leg_name}\n{'='*60}")
            before = snapshot(pico, imu, lidar, tof)
            leg_fn()
            time.sleep(0.3)  # let sensors settle
            after = snapshot(pico, imu, lidar, tof)

            enc_delta = _avg_travel(before["enc"], after["enc"])
            heading_delta = after["heading"] - before["heading"]

            row = {
                "leg": leg_name,
                "enc_delta_counts": round(enc_delta, 1),
                "enc_delta_in_fwd_cal": round(enc_delta / COUNTS_PER_IN_FWD, 2),
                "heading_before": round(before["heading"], 1),
                "heading_after": round(after["heading"], 1),
                "heading_delta": round(heading_delta, 1),
            }
            for sector in ["FORWARD", "REAR", "LEFT", "RIGHT"]:
                b = before["lidar"].get(sector)
                a = after["lidar"].get(sector)
                row[f"lidar_{sector.lower()}_before_mm"] = b
                row[f"lidar_{sector.lower()}_after_mm"] = a
                row[f"lidar_{sector.lower()}_delta_mm"] = (a - b) if (a is not None and b is not None) else None

            row["tof_left_before_mm"] = before["tof_left_corr"]
            row["tof_left_after_mm"] = after["tof_left_corr"]
            row["tof_left_delta_mm"] = (
                after["tof_left_corr"] - before["tof_left_corr"]
                if before["tof_left_corr"] is not None and after["tof_left_corr"] is not None
                else None
            )
            row["tof_right_before_mm"] = before["tof_right_corr"]
            row["tof_right_after_mm"] = after["tof_right_corr"]
            row["tof_right_delta_mm"] = (
                after["tof_right_corr"] - before["tof_right_corr"]
                if before["tof_right_corr"] is not None and after["tof_right_corr"] is not None
                else None
            )
            row["tof_rear_before_mm"] = before["tof_rear_raw"]
            row["tof_rear_after_mm"] = after["tof_rear_raw"]

            rows.append(row)
            print(f"  enc_delta={enc_delta:.0f} counts ({row['enc_delta_in_fwd_cal']:.2f} in @ fwd cal)")
            print(f"  heading: {before['heading']:.1f} -> {after['heading']:.1f}  (delta {heading_delta:+.1f})")
            print(f"  LiDAR FWD: {row['lidar_forward_before_mm']} -> {row['lidar_forward_after_mm']} mm")
            print(f"  LiDAR REAR: {row['lidar_rear_before_mm']} -> {row['lidar_rear_after_mm']} mm")
            print(f"  LiDAR LEFT: {row['lidar_left_before_mm']} -> {row['lidar_left_after_mm']} mm")
            print(f"  LiDAR RIGHT: {row['lidar_right_before_mm']} -> {row['lidar_right_after_mm']} mm")
            print(f"  ToF LEFT (corr): {row['tof_left_before_mm']} -> {row['tof_left_after_mm']} mm")
            print(f"  ToF RIGHT (corr): {row['tof_right_before_mm']} -> {row['tof_right_after_mm']} mm")

        # ── Write CSV ──────────────────────────────────────────────────────────
        if rows:
            with open(log_path, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                writer.writeheader()
                writer.writerows(rows)
            print(f"\nLog written: {log_path}")

        # ── Special note: derive real strafe calibration ────────────────────────
        strafe_row = next((r for r in rows if r["leg"] == "strafe_left_20in"), None)
        if strafe_row:
            left_delta = strafe_row["tof_left_delta_mm"]
            right_delta = strafe_row["tof_right_delta_mm"]
            print(f"\n{'='*60}\n  STRAFE CALIBRATION CHECK\n{'='*60}")
            print(f"  Commanded: {STRAFE_IN} in using ESTIMATED factor {STRAFE_CAL_FACTOR_EST}x")
            print(f"  Encoder counts commanded: {int(STRAFE_IN * COUNTS_PER_IN_STRAFE_EST)}")
            print(f"  ToF-measured left delta:  {left_delta} mm")
            print(f"  ToF-measured right delta: {right_delta} mm")
            print(
                "  If a wall was present on the left/right within ToF range, the mm delta\n"
                "  above should equal ~20in (508mm) if the estimated 1.4x factor is correct.\n"
                "  actual_factor = STRAFE_CAL_FACTOR_EST * (508 / measured_mm_delta)"
            )

        print(f"\n{'='*60}\n  Sequence complete.\n{'='*60}")
        print("  NOTE: robot heading is restored, but position is NOT —")
        print(f"  robot is ~{STRAFE_IN}in left of true home (rotation doesn't undo strafe).")

    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        pico.stop_motors()
        time.sleep(0.2)
        imu.stop()
        lidar.stop()
        tof.stop()
        pico.close()
        print("Done.")


if __name__ == "__main__":
    main()
