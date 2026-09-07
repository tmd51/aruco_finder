#!/usr/bin/env python3
"""
square_test.py — 0.5-metre square drive pattern for aruco_finder
===============================================================
Validates encoder-based distance control and IMU-assisted 90° turns.

Run from ~/aruco_finder/ with venv active:
    python3 square_test.py

Tuning
------
    DRIVE_SPEED   — vx [0.0–1.0] while driving a side
    TURN_SPEED    — omega [0.0–1.0] while turning
    SIDE_COUNTS   — encoder counts for 500 mm  (511 counts/in × 39.37 in)
    TURN_TIME_90  — seconds for a 90° turn at TURN_SPEED (timed fallback only)
    HEADING_TOL   — IMU turn: stop within this many degrees of target
    CMD_HZ        — how often the keep-alive command is sent (must be < 500 ms
                    to beat the Pico's 2000 ms CMD_TIMEOUT watchdog)
"""

import json
import os
import sys
import time
import threading
import serial

# ── Tuning ────────────────────────────────────────────────────────────────────
DRIVE_SPEED  = 0.35
TURN_SPEED   = 0.25
SIDE_COUNTS  = 2086    # empirical: 227 counts/inch × 24 in
TURN_TIME_90 = 0.5     # seconds for 90° timed turn — used only if IMU unavailable
HEADING_TOL  = 2.0     # degrees — stop when cumulative rotation within this of target
CMD_HZ       = 20      # command repeat rate — 20 Hz = every 50 ms

# ── Serial ────────────────────────────────────────────────────────────────────
PORT = "/dev/ttyACM0"
BAUD = 115200

# ── Optional IMU ──────────────────────────────────────────────────────────────
try:
    from imu import IMU
    _IMU_AVAILABLE = True
except ImportError:
    _IMU_AVAILABLE = False


# ══════════════════════════════════════════════════════════════════════════════
# PicoSerial — continuous command sender + background telemetry reader
# ══════════════════════════════════════════════════════════════════════════════

class PicoSerial:
    """
    Two background threads:
      _reader  — receives telemetry JSON and updates self._latest
      _sender  — re-sends the current command at CMD_HZ to beat the Pico watchdog

    The watchdog on the Pico fires after CMD_TIMEOUT_MS=2000 ms of silence.
    Sending at 20 Hz (every 50 ms) keeps it alive indefinitely.
    """

    def __init__(self, port: str, baud: int):
        self._ser = serial.Serial(
            port, baud,
            timeout=0.05,
            dsrdtr=False,
            rtscts=False,
        )
        self._ser.dtr = False

        self._lock     = threading.Lock()
        self._latest: dict = {}
        self._cmd      = {"type": "twist", "vx": 0.0, "vy": 0.0, "omega": 0.0}
        self._running  = True

        self._rx = threading.Thread(target=self._reader, daemon=True, name="pico_rx")
        self._tx = threading.Thread(target=self._sender, daemon=True, name="pico_tx")
        self._rx.start()
        self._tx.start()

    # ── Command interface ──────────────────────────────────────────────────────

    def set_cmd(self, vx: float = 0.0, vy: float = 0.0, omega: float = 0.0) -> None:
        """Update the command that the sender thread repeats continuously."""
        with self._lock:
            self._cmd = {"type": "twist", "vx": vx, "vy": vy, "omega": omega}

    def stop_motors(self) -> None:
        self.set_cmd(0.0, 0.0, 0.0)

    # ── Telemetry interface ────────────────────────────────────────────────────

    def get_encoders(self) -> list[int]:
        with self._lock:
            return list(self._latest.get("enc", [0, 0, 0, 0]))

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def close(self) -> None:
        self.stop_motors()
        time.sleep(0.15)
        self._running = False
        self._rx.join(timeout=1.0)
        self._tx.join(timeout=1.0)
        self._ser.close()

    # ── Background threads ────────────────────────────────────────────────────

    def _reader(self) -> None:
        while self._running:
            try:
                raw = self._ser.readline()
                if raw:
                    msg = json.loads(raw.decode("utf-8", errors="ignore").strip())
                    with self._lock:
                        self._latest = msg
            except (json.JSONDecodeError, UnicodeDecodeError, ValueError):
                pass
            except serial.SerialException:
                time.sleep(0.05)

    def _sender(self) -> None:
        interval = 1.0 / CMD_HZ
        while self._running:
            with self._lock:
                cmd = json.dumps(self._cmd) + "\n"
            try:
                self._ser.write(cmd.encode())
            except serial.SerialException:
                pass
            time.sleep(interval)


# ══════════════════════════════════════════════════════════════════════════════
# Encoder distance helper
# ══════════════════════════════════════════════════════════════════════════════

def _travelled(enc_start: list[int], enc_now: list[int]) -> float:
    """Average absolute encoder delta across all four wheels."""
    return sum(abs(enc_now[i] - enc_start[i]) for i in range(4)) / 4.0


# ══════════════════════════════════════════════════════════════════════════════
# Motion primitives
# ══════════════════════════════════════════════════════════════════════════════

def drive_straight(pico: PicoSerial, counts: int, speed: float) -> None:
    enc_start = pico.get_encoders()
    pico.set_cmd(vx=speed, vy=0.0, omega=0.0)

    print(f"  [drive] target {counts} counts  ({counts/511:.1f} in)")
    last_print = time.monotonic()

    while True:
        dist = _travelled(enc_start, pico.get_encoders())
        if time.monotonic() - last_print >= 0.5:
            print(f"    {dist:.0f} / {counts}  ({100*dist/counts:.1f}%)")
            last_print = time.monotonic()
        if dist >= counts:
            break
        time.sleep(0.02)

    pico.stop_motors()
    final = _travelled(enc_start, pico.get_encoders())
    print(f"  [drive] done — {final:.0f} counts  ({final/511:.2f} in)")


def turn_imu(pico: PicoSerial, imu, degrees: float, speed: float) -> None:
    """
    Turn by tracking NET heading displacement from start heading.
    Uses signed net displacement rather than cumulative absolute sum,
    which avoids accumulating IMU vibration noise as fake rotation.
    """
    h_start = imu.get_state()["heading"]
    target  = abs(degrees)
    omega   = TURN_SPEED if degrees < 0 else -TURN_SPEED

    print(f"  [turn ] net target {degrees:+.1f}°  ({'CW' if degrees > 0 else 'CCW'})  start={h_start:.1f}°")
    pico.set_cmd(vx=0.0, vy=0.0, omega=omega)

    while True:
        state = imu.get_state()
        if state.get("error"):
            print(f"  [turn ] IMU ERROR: {state['error']} — aborting turn")
            break
        h   = state["heading"]
        # Net signed displacement from start — handles 0°/360° wrap
        net = (h - h_start + 360.0) % 360.0
        if net > 180.0:
            net -= 360.0           # now in range (-180, +180]
        print(f"    h={h:.1f}°  net={net:+.1f}°  target={degrees:+.1f}°")
        # Check signed progress toward signed target
        if degrees < 0 and net <= degrees + HEADING_TOL:
            break
        if degrees > 0 and net >= degrees - HEADING_TOL:
            break
        time.sleep(0.02)

    pico.stop_motors()
    h_final = imu.get_state()["heading"]
    net_final = (h_final - h_start + 360.0) % 360.0
    if net_final > 180.0:
        net_final -= 360.0
    print(f"  [turn ] done — net {net_final:+.1f}°  (target {degrees:+.1f}°)")


def turn_timed(pico: PicoSerial, degrees: float, speed: float) -> None:
    duration = abs(degrees) / 90.0 * TURN_TIME_90
    omega    = TURN_SPEED if degrees > 0 else -TURN_SPEED
    print(f"  [turn ] timed {degrees:+.0f}°  duration {duration:.2f} s")
    pico.set_cmd(vx=0.0, vy=0.0, omega=omega)
    time.sleep(duration)
    pico.stop_motors()
    print(f"  [turn ] done")


# ══════════════════════════════════════════════════════════════════════════════
# Square sequence
# ══════════════════════════════════════════════════════════════════════════════

def run_square(pico: PicoSerial, imu) -> None:
    print("\n═══════════════════════════════════════════════")
    print("  1-METRE SQUARE TEST")
    print(f"  sides : {SIDE_COUNTS} counts  ({SIDE_COUNTS/511:.1f} in ≈ {SIDE_COUNTS/511/39.37:.3f} m)")
    print(f"  speed : vx={DRIVE_SPEED}  omega={TURN_SPEED}")
    print(f"  turns : {'IMU cumulative' if imu else f'timed ({TURN_TIME_90} s per 90°)'}")
    print("═══════════════════════════════════════════════\n")

    if imu:
        imu.reset_heading()
        time.sleep(0.2)

    for side in range(1, 5):
        print(f"── Side {side} ──────────────────────────────────────")
        drive_straight(pico, SIDE_COUNTS, DRIVE_SPEED)
        time.sleep(0.3)

        if side < 4:
            print(f"── Turn {side} ──────────────────────────────────────")
            if imu:
                turn_imu(pico, imu, -90.0, TURN_SPEED)
            else:
                turn_timed(pico, 90.0, TURN_SPEED)
            time.sleep(0.3)
        print()

    print("═══════════════════════════════════════════════")
    print("  Square complete!")
    print("═══════════════════════════════════════════════\n")


# ══════════════════════════════════════════════════════════════════════════════
# Entry point
# ══════════════════════════════════════════════════════════════════════════════

def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else PORT

    if not os.path.exists(port):
        print(f"ERROR: {port} not found — is the Pico connected?")
        sys.exit(1)

    print(f"[square_test] Connecting to Pico on {port} …")
    pico = PicoSerial(port, BAUD)
    time.sleep(0.4)

    enc = pico.get_encoders()
    print(f"[square_test] Pico online — encoders: {enc}")

    imu = None
    if _IMU_AVAILABLE:
        print("[square_test] Starting IMU …")
        imu = IMU()
        imu.start()
        time.sleep(0.5)
        state = imu.get_state()
        if state:
            print(f"[square_test] IMU online — heading: {state['heading']:.1f}°")
        else:
            print("[square_test] IMU no data — falling back to timed turns")
            imu = None
    else:
        print("[square_test] imu.py not found — using timed turns")

    print("\n[square_test] Starting in 3 s — place robot on floor …")
    for i in (3, 2, 1):
        print(f"  {i} …")
        time.sleep(1.0)

    try:
        run_square(pico, imu)
    except KeyboardInterrupt:
        print("\n[square_test] Interrupted — stopping motors")
    finally:
        pico.stop_motors()
        time.sleep(0.2)
        if imu:
            imu.stop()
        pico.close()
        print("[square_test] Done.")


if __name__ == "__main__":
    main()