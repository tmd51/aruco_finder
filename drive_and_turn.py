#!/usr/bin/env python3
"""
drive_and_turn.py — Diagnostic drive + turn test
==================================================
Phase 1: Drive forward 20 inches
  - Reports LEFT (FL+RL) and RIGHT (FR+RR) encoder sums separately
  - Reveals drift by showing imbalance between sides

Phase 2: 90° CCW turn
  - Reports each wheel's encoder delta every loop
  - CCW turn: left wheels should go BACKWARD (negative), right wheels FORWARD (positive)
  - Reveals if motors reverse mid-turn

Run from ~/aruco_finder/ with venv active:
    python3 drive_and_turn.py
"""

import json
import os
import sys
import time
import threading
import serial

# ── Tuning ────────────────────────────────────────────────────────────────────
DRIVE_SPEED   = 0.35
TURN_SPEED    = 0.25
COUNTS_PER_IN = 227
TARGET_IN     = 20.0
HEADING_TOL   = 2.0
CMD_HZ        = 20

PORT = "/dev/ttyACM0"
BAUD = 115200

try:
    from imu import IMU
    _IMU_AVAILABLE = True
except ImportError:
    _IMU_AVAILABLE = False


# ══════════════════════════════════════════════════════════════════════════════
# PicoSerial
# ══════════════════════════════════════════════════════════════════════════════

class PicoSerial:
    def __init__(self, port, baud):
        self._ser = serial.Serial(port, baud, timeout=0.05, dsrdtr=False, rtscts=False)
        self._ser.dtr = False
        self._lock    = threading.Lock()
        self._latest  = {}
        self._cmd     = {"type": "twist", "vx": 0.0, "vy": 0.0, "omega": 0.0}
        self._running = True
        threading.Thread(target=self._reader, daemon=True, name="pico_rx").start()
        threading.Thread(target=self._sender, daemon=True, name="pico_tx").start()

    def set_cmd(self, vx=0.0, vy=0.0, omega=0.0):
        with self._lock:
            self._cmd = {"type": "twist", "vx": vx, "vy": vy, "omega": omega}

    def stop_motors(self):
        self.set_cmd(0.0, 0.0, 0.0)

    def get_encoders(self):
        with self._lock:
            return list(self._latest.get("enc", [0, 0, 0, 0]))

    def close(self):
        self.stop_motors()
        time.sleep(0.15)
        self._running = False

    def _reader(self):
        while self._running:
            try:
                raw = self._ser.readline()
                if raw:
                    msg = json.loads(raw.decode("utf-8", errors="ignore").strip())
                    with self._lock:
                        self._latest = msg
            except Exception:
                time.sleep(0.05)

    def _sender(self):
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
# Phase 1 — Drive forward, track left vs right sides separately
# ══════════════════════════════════════════════════════════════════════════════

def drive_forward(pico, inches):
    counts_target = int(inches * COUNTS_PER_IN)
    enc_start = pico.get_encoders()
    pico.set_cmd(vx=DRIVE_SPEED, vy=0.0, omega=0.0)

    print(f"\n{'='*55}")
    print(f"  PHASE 1 — FORWARD {inches:.0f} inches  ({counts_target} counts)")
    print(f"{'='*55}")
    print(f"  {'AVG':>6}  {'LEFT(FL+RL)':>12}  {'RIGHT(FR+RR)':>12}  {'DIFF':>6}")
    print(f"  {'-'*50}")

    last_print = time.monotonic()

    while True:
        enc = pico.get_encoders()
        # Encoder order from Pico: [FL, FR, RL, RR]
        fl = abs(enc[0] - enc_start[0])
        fr = abs(enc[1] - enc_start[1])
        rl = abs(enc[2] - enc_start[2])
        rr = abs(enc[3] - enc_start[3])

        left  = fl + rl          # left side total
        right = fr + rr          # right side total
        avg   = (left + right) / 4.0
        diff  = left - right     # positive = left running faster

        if time.monotonic() - last_print >= 0.4:
            print(f"  {avg:6.0f}  {left:12.0f}  {right:12.0f}  {diff:+6.0f}")
            last_print = time.monotonic()

        if avg >= counts_target:
            break
        time.sleep(0.02)

    pico.stop_motors()
    time.sleep(0.1)
    enc = pico.get_encoders()
    fl = abs(enc[0] - enc_start[0])
    fr = abs(enc[1] - enc_start[1])
    rl = abs(enc[2] - enc_start[2])
    rr = abs(enc[3] - enc_start[3])
    left  = fl + rl
    right = fr + rr
    avg   = (left + right) / 4.0

    print(f"  {'-'*50}")
    print(f"  FINAL: avg={avg:.0f}  left={left}  right={right}  diff={left-right:+}")
    print(f"  FL={fl}  FR={fr}  RL={rl}  RR={rr}")
    print(f"  Distance: {avg/COUNTS_PER_IN:.2f} in  drift: {'RIGHT' if left > right else 'LEFT'} ({abs(left-right)} counts)")


# ══════════════════════════════════════════════════════════════════════════════
# Phase 2 — CCW turn, monitor individual wheel deltas each loop
# ══════════════════════════════════════════════════════════════════════════════

def turn_90_ccw(pico, imu):
    h_start   = imu.get_state()["heading"]
    enc_start = pico.get_encoders()

    print(f"\n{'='*55}")
    print(f"  PHASE 2 — 90° CCW TURN")
    print(f"  start heading={h_start:.1f}°")
    print(f"  Expected: LEFT wheels BACKWARD(-), RIGHT wheels FORWARD(+)")
    print(f"{'='*55}")
    print(f"  {'net':>7}  {'FL':>6}  {'FR':>6}  {'RL':>6}  {'RR':>6}  note")
    print(f"  {'-'*55}")

    # CCW: omega=+TURN_SPEED
    pico.set_cmd(vx=0.0, vy=0.0, omega=TURN_SPEED)

    last_print = time.monotonic()

    while True:
        state = imu.get_state()
        if state.get("error"):
            print(f"  IMU ERROR: {state['error']} — aborting")
            break

        h   = state["heading"]
        net = (h - h_start + 360.0) % 360.0
        if net > 180.0:
            net -= 360.0

        enc = pico.get_encoders()
        fl = enc[0] - enc_start[0]   # signed — shows direction
        fr = enc[1] - enc_start[1]
        rl = enc[2] - enc_start[2]
        rr = enc[3] - enc_start[3]

        # Flag unexpected direction reversals
        note = ""
        if fl > 0 or rl > 0:
            note += "LEFT-FWD! "
        if fr < 0 or rr < 0:
            note += "RIGHT-BWD!"

        if time.monotonic() - last_print >= 0.1:
            print(f"  {net:+7.1f}°  {fl:+6}  {fr:+6}  {rl:+6}  {rr:+6}  {note}")
            last_print = time.monotonic()

        if net <= -90.0 + HEADING_TOL:
            break
        time.sleep(0.02)

    pico.stop_motors()
    time.sleep(0.1)

    h_final   = imu.get_state()["heading"]
    net_final = (h_final - h_start + 360.0) % 360.0
    if net_final > 180.0:
        net_final -= 360.0

    enc = pico.get_encoders()
    fl = enc[0] - enc_start[0]
    fr = enc[1] - enc_start[1]
    rl = enc[2] - enc_start[2]
    rr = enc[3] - enc_start[3]

    print(f"  {'-'*55}")
    print(f"  FINAL net={net_final:+.1f}°  FL={fl:+}  FR={fr:+}  RL={rl:+}  RR={rr:+}")


# ══════════════════════════════════════════════════════════════════════════════
# Main
# ══════════════════════════════════════════════════════════════════════════════

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else PORT

    if not os.path.exists(port):
        print(f"ERROR: {port} not found")
        sys.exit(1)

    print(f"Connecting to Pico on {port} …")
    pico = PicoSerial(port, BAUD)
    time.sleep(0.4)
    print(f"Pico online — encoders: {pico.get_encoders()}")

    if not _IMU_AVAILABLE:
        print("ERROR: imu.py not found")
        pico.close()
        sys.exit(1)

    print("Starting IMU …")
    imu = IMU()
    imu.start()
    time.sleep(0.5)
    state = imu.get_state()
    if state.get("error"):
        print(f"ERROR: IMU — {state['error']}")
        pico.close()
        sys.exit(1)

    print(f"IMU online — heading: {state['heading']:.1f}°")
    imu.reset_heading()
    time.sleep(0.2)

    print("\nStarting in 3 s — place robot on floor …")
    for i in (3, 2, 1):
        print(f"  {i} …")
        time.sleep(1.0)

    try:
        drive_forward(pico, TARGET_IN)
        time.sleep(0.5)
        turn_90_ccw(pico, imu)
        print("\nTest complete!")

    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        pico.stop_motors()
        time.sleep(0.2)
        imu.stop()
        pico.close()
        print("Done.")


if __name__ == "__main__":
    main()
