#!/usr/bin/env python3
"""
max_speed_test.py — measure REAL achieved wheel speed under load
====================================================================
Purpose: MAX_RPM in main.py (currently 150) is a rated/no-load spec
number. Real-world load (friction, Mecanum roller drag, battery sag)
almost always caps actual achievable speed lower than that — which
means MAX_CPS in main.py may be set higher than wheels can ever really
reach, so the PID setpoint is never satisfied and output stays pinned
near its max clamp regardless of the commanded speed percentage
(cmd 50%, 70%, 90% all look about the same). This script measures the
REAL counts/sec ceiling so MAX_RPM can be recalibrated to match reality.

Method: command vx=1.0 (100%, all four wheels forward) for exactly
2.000 seconds, record encoder deltas, compute counts/sec and implied
RPM per wheel using your confirmed ENCODER_CPR=1440.

Run from ~/aruco_finder/ with venv active, wheels OFF the ground:
    python3 max_speed_test.py
"""

import json
import os
import sys
import time
import threading
import serial

PORT          = "/dev/ttyACM0"
BAUD          = 115200
TEST_DURATION = 5.000   # seconds at full commanded speed — extended from
                        # 2.0s so we can see whether wheel speed is still
                        # ramping up (PID convergence) or has genuinely
                        # settled by the time we measure it
CHECKPOINT_S  = 0.5     # print an intermediate reading every this many seconds
ENCODER_CPR   = 1500  #747     # CORRECTED AGAIN 2026-07-09 — must match main.py's
                        # ENCODER_CPR exactly. 2988 assumed 4x decoding;
                        # firmware actually uses 1x decoding (only channel
                        # A triggers). Correct value: 12/4 × 248.98 ≈ 747.

WHEEL_NAMES = ["FL", "FR", "RL", "RR"]


class PicoSerial:
    def __init__(self, port, baud):
        self._ser = serial.Serial(port, baud, timeout=0.05, dsrdtr=False, rtscts=False)
        self._ser.dtr = False
        self._lock = threading.Lock()
        self._latest = {}
        self._cmd = {"type": "twist", "vx": 0.0, "vy": 0.0, "omega": 0.0}
        self._running = True
        self._rx = threading.Thread(target=self._reader, daemon=True)
        self._tx = threading.Thread(target=self._sender, daemon=True)
        self._rx.start()
        self._tx.start()

    def set_cmd(self, vx=0.0, vy=0.0, omega=0.0):
        with self._lock:
            self._cmd = {"type": "twist", "vx": vx, "vy": vy, "omega": omega}

    def get_encoders(self):
        with self._lock:
            return list(self._latest.get("enc", [0, 0, 0, 0]))

    def close(self):
        self.set_cmd(0.0, 0.0, 0.0)
        time.sleep(0.15)
        self._running = False
        self._rx.join(timeout=1.0)
        self._tx.join(timeout=1.0)
        self._ser.close()

    def _reader(self):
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

    def _sender(self):
        while self._running:
            with self._lock:
                cmd = json.dumps(self._cmd) + "\n"
            try:
                self._ser.write(cmd.encode())
            except serial.SerialException:
                pass
            time.sleep(0.05)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else PORT
    if not os.path.exists(port):
        print(f"ERROR: {port} not found — is the Pico connected?")
        sys.exit(1)

    print(f"Connecting to {port}...")
    pico = PicoSerial(port, BAUD)
    time.sleep(0.4)

    print("Wheels should be OFF THE GROUND for this test.")
    print(f"Driving all four wheels forward at 100% for {TEST_DURATION:.1f}s in 3s...")
    for i in (3, 2, 1):
        print(f"  {i}...")
        time.sleep(1.0)

    enc_start = pico.get_encoders()
    t_start = time.monotonic()
    pico.set_cmd(vx=1.0, vy=0.0, omega=0.0)

    print(f"\n{'t (s)':>8}{'FL cps':>10}{'FR cps':>10}{'RL cps':>10}{'RR cps':>10}")
    print("-" * 48)
    next_checkpoint = CHECKPOINT_S
    while time.monotonic() - t_start < TEST_DURATION:
        elapsed = time.monotonic() - t_start
        if elapsed >= next_checkpoint:
            enc_now = pico.get_encoders()
            cps = [(enc_now[i] - enc_start[i]) / elapsed for i in range(4)]
            print(f"{elapsed:>8.1f}{cps[0]:>10.1f}{cps[1]:>10.1f}{cps[2]:>10.1f}{cps[3]:>10.1f}")
            next_checkpoint += CHECKPOINT_S
        time.sleep(0.05)

    enc_end = pico.get_encoders()
    t_end = time.monotonic()
    pico.set_cmd(0.0, 0.0, 0.0)
    actual_duration = t_end - t_start

    print(f"\nActual elapsed time: {actual_duration:.3f}s")
    print("(Compare the checkpoint rows above — if cps is still rising at\n"
          " the last row, the loop had not settled; if it plateaus early\n"
          " and holds flat, that plateau is the real steady-state speed.)\n")
    print(f"{'Wheel':<6}{'Delta counts':>14}{'Counts/sec':>14}{'Implied RPM':>14}")
    print("-" * 48)

    implied_rpms = []
    for i, name in enumerate(WHEEL_NAMES):
        delta = enc_end[i] - enc_start[i]
        cps = delta / actual_duration
        rpm = abs(cps) * 60.0 / ENCODER_CPR
        implied_rpms.append(rpm)
        print(f"{name:<6}{delta:>14d}{cps:>14.1f}{rpm:>14.1f}")

    avg_rpm = sum(implied_rpms) / len(implied_rpms)
    min_rpm = min(implied_rpms)

    print("-" * 48)
    print(f"Average implied RPM: {avg_rpm:.1f}")
    print(f"Slowest wheel RPM  : {min_rpm:.1f}")
    print(f"\nCompare this measured ceiling against MAX_RPM in main.py directly")
    print(f"(this script no longer guesses that value — check main.py itself).")
    print(f"Consider setting MAX_RPM to ~{min_rpm:.0f}-{avg_rpm:.0f} "
          f"(slowest wheel to average) so the PID setpoint reflects "
          f"what the wheels can actually achieve under load.")

    pico.close()
    print("\nDone.")


if __name__ == "__main__":
    main()
