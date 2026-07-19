#!/usr/bin/env python3
"""
sensor_validate.py — Cross-sensor distance validation for aruco_finder
=======================================================================
Drives the robot via keyboard commands, then on stop (x) captures
averaged readings from encoders, LiDAR, and all four ToF sensors and
prints a comparison table.

Run from ~/aruco_finder/ with venv active:
    python3 sensor_validate.py

Commands
--------
    w  — forward          s  — reverse
    a  — strafe left      d  — strafe right
    q  — rotate CCW       e  — rotate CW
    x  — STOP + measure
    r  — reset baselines (encoders + sensor snapshots)
    1-9 — set speed (default 0.5)
    quit — exit
"""

import json
import os
import sys
import time
import threading
import serial
import board
import busio
import digitalio
import adafruit_vl53l4cd

# ── Ports ─────────────────────────────────────────────────────────────────────
PICO_PORT  = "/dev/ttyACM0"
LIDAR_PORT = "/dev/ttyUSB0"
BAUD_PICO  = 115200

# ── Motion ────────────────────────────────────────────────────────────────────
SPEED    = 0.5
CMD_HZ   = 20

# ── Calibration ───────────────────────────────────────────────────────────────
COUNTS_PER_INCH = 227.0

# ── Averaging ─────────────────────────────────────────────────────────────────
SAMPLE_N  = 10
SAMPLE_HZ = 10


# ══════════════════════════════════════════════════════════════════════════════
# Pico serial
# ══════════════════════════════════════════════════════════════════════════════

class PicoSerial:
    def __init__(self, port: str, baud: int):
        self._ser = serial.Serial(
            port, baud,
            timeout=0.05,
            dsrdtr=False,
            rtscts=False,
        )
        self._ser.dtr = False
        time.sleep(4.0)  # allow Pico to fully boot after DTR reset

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
# LiDAR
# ══════════════════════════════════════════════════════════════════════════════

try:
    from lidar import LidarDriver
    _LIDAR_AVAILABLE = True
except ImportError:
    _LIDAR_AVAILABLE = False
    print("[warn] lidar.py not found — LiDAR readings disabled")


def lidar_sample(lidar, n=SAMPLE_N, hz=SAMPLE_HZ) -> dict:
    directions = ["FORWARD", "REAR", "LEFT", "RIGHT"]
    buckets    = {d: [] for d in directions}
    last_ts = None
    collected = 0
    deadline  = time.monotonic() + (n / hz) * 3

    while collected < n and time.monotonic() < deadline:
        state = lidar.get_state()
        if state is None or state["timestamp"] == last_ts:
            time.sleep(1.0 / hz)
            continue
        last_ts = state["timestamp"]
        sectors = lidar.get_all_sectors(half_width=15.0)
        for d in directions:
            hit = sectors.get(d)
            if hit:
                buckets[d].append(hit["distance"])
        collected += 1
        time.sleep(1.0 / hz)

    return {
        d: (sum(v) / len(v) if v else None)
        for d, v in buckets.items()
    }


# ══════════════════════════════════════════════════════════════════════════════
# ToF sensors
# ══════════════════════════════════════════════════════════════════════════════

TOF_SENSORS_CFG = [
    ("Left",  board.D17, 0x30),
    ("Right", board.D27, 0x31),
    ("Rear",  board.D22, 0x32),
]
DEFAULT_I2C_ADDR = 0x29
BOOT_DELAY       = 0.10


def init_tof():
    """Returns (sensors, xshuts, i2c) so caller can pull XSHUT LOW on exit."""
    print("Initialising ToF sensors...")
    i2c = busio.I2C(board.SCL, board.SDA)

    xshuts = []
    for name, xshut_pin, _ in TOF_SENSORS_CFG:
        xshut = digitalio.DigitalInOut(xshut_pin)
        xshut.direction = digitalio.Direction.OUTPUT
        xshut.value = False
        xshuts.append(xshut)
    time.sleep(0.05)

    sensors = {}
    for idx, (name, _, address) in enumerate(TOF_SENSORS_CFG):
        print(f"  [{idx+1}/3]  {name:6s}  0x29 → 0x{address:02X} ... ", end="", flush=True)
        xshuts[idx].value = True
        time.sleep(BOOT_DELAY)
        try:
            vl53 = adafruit_vl53l4cd.VL53L4CD(i2c, address=DEFAULT_I2C_ADDR)
        except Exception as e:
            print(f"\n  ERROR: {e}")
            print("  [warn] Continuing without ToF sensors")
            return {}, xshuts, i2c
        vl53.set_address(address)
        time.sleep(0.05)
        vl53.start_ranging()
        sensors[name] = vl53
        time.sleep(0.05)
        print("OK")

    print("ToF sensors ready.\n")
    return sensors, xshuts, i2c


def _read_tof_mm(sensor):
    try:
        time.sleep(0.01)  # small delay to avoid hammering I2C at 10kHz
        if sensor.data_ready:
            d = sensor.distance
            sensor.clear_interrupt()
            if d is not None:
                return d * 10.0
    except Exception:
        pass
    return None


def tof_sample(sensors, n=SAMPLE_N, hz=SAMPLE_HZ) -> dict:
    if not sensors:
        return {}
    buckets = {name: [] for name in sensors}
    deadline = time.monotonic() + (n / hz) * 5

    while any(len(v) < n for v in buckets.values()) and time.monotonic() < deadline:
        for name, sensor in sensors.items():
            if len(buckets[name]) < n:
                d = _read_tof_mm(sensor)
                if d is not None:
                    buckets[name].append(d)
        time.sleep(1.0 / hz)

    return {
        name: (sum(v) / len(v) if v else None)
        for name, v in buckets.items()
    }


# ══════════════════════════════════════════════════════════════════════════════
# Helpers
# ══════════════════════════════════════════════════════════════════════════════

def enc_delta(start, now):
    return sum(abs(now[i] - start[i]) for i in range(4)) / 4.0


def mm_to_in(mm):
    return mm / 25.4 if mm is not None else None


def delta_str(before, after, label):
    if before is None or after is None:
        return f"    {label:<16s}: no data"
    delta_mm = after - before
    delta_in = mm_to_in(abs(delta_mm))
    sign = "+" if delta_mm >= 0 else "-"
    return f"    {label:<16s}: {sign}{abs(delta_mm):6.1f} mm  ({sign}{delta_in:5.2f} in)"


def print_report(label, enc_start, enc_now, lidar_before, lidar_after, tof_before, tof_after):
    fl = enc_now[0] - enc_start[0]
    fr = enc_now[1] - enc_start[1]
    rl = enc_now[2] - enc_start[2]
    rr = enc_now[3] - enc_start[3]
    avg   = sum(abs(x) for x in [fl, fr, rl, rr]) / 4.0
    inches = avg / COUNTS_PER_INCH

    print()
    print(f"  ── Measurement report: {label} ──────────────────────────────")
    print(f"  Encoders  : FL={fl:+6.0f}  FR={fr:+6.0f}  RL={rl:+6.0f}  RR={rr:+6.0f}  counts")
    print(f"  Avg dist  : {avg:6.0f} counts  →  {inches:5.2f} in")
    print()
    if lidar_before or lidar_after:
        print("  LiDAR deltas (+ = distance increased, - = decreased):")
        for d in ["FORWARD", "REAR", "LEFT", "RIGHT"]:
            b = lidar_before.get(d) if lidar_before else None
            a = lidar_after.get(d)  if lidar_after  else None
            print(delta_str(b, a, d))
        print()
    if tof_before or tof_after:
        print("  ToF deltas (+ = distance increased, - = decreased):")
        for name in ["Left", "Right", "Rear"]:
            b = tof_before.get(name) if tof_before else None
            a = tof_after.get(name)  if tof_after  else None
            print(delta_str(b, a, name))
        print()


# ══════════════════════════════════════════════════════════════════════════════
# Main
# ══════════════════════════════════════════════════════════════════════════════

def main():
    if not os.path.exists(PICO_PORT):
        print(f"ERROR: {PICO_PORT} not found — is the Pico connected?")
        sys.exit(1)

    print(f"Connecting to Pico on {PICO_PORT} ...")
    pico = PicoSerial(PICO_PORT, BAUD_PICO)

    print("Waiting for Pico telemetry", end="", flush=True)
    for _ in range(40):
        if pico.get_encoders() != [0, 0, 0, 0]:
            break
        print(".", end="", flush=True)
        time.sleep(0.25)
    print(f"  encoders: {pico.get_encoders()}")

    lidar = None
    if _LIDAR_AVAILABLE:
        print(f"Starting LiDAR on {LIDAR_PORT} ...")
        lidar = LidarDriver(port=LIDAR_PORT, inverted=True, angle_offset_deg=90.0)
        lidar.start()
        print("Waiting for first LiDAR sweep", end="", flush=True)
        for _ in range(30):
            if lidar.get_state() is not None:
                break
            print(".", end="", flush=True)
            time.sleep(0.2)
        if lidar.get_state() is None:
            print("  [warn] LiDAR not responding — continuing without it")
            lidar = None
        else:
            print("  OK")

    tof, tof_xshuts, tof_i2c = init_tof()

    print("Capturing initial baselines ...")
    enc_baseline   = pico.get_encoders()
    lidar_baseline = lidar_sample(lidar) if lidar else None
    tof_baseline   = tof_sample(tof)
    print("Baselines set.\n")

    SPEED_ref  = [SPEED]
    cmd        = [0.0, 0.0, 0.0]
    move_label = ["(none)"]

    print("Commands: w=fwd  s=rev  a=strafe-L  d=strafe-R  q=CCW  e=CW")
    print("          x=STOP+measure  r=reset baselines  1-9=speed  quit=exit\n")

    while True:
        try:
            key = input("> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if key == "w":
            cmd[:] = [SPEED_ref[0], 0, 0];   move_label[0] = "FORWARD"
        elif key == "s":
            cmd[:] = [-SPEED_ref[0], 0, 0];  move_label[0] = "REVERSE"
        elif key == "a":
            cmd[:] = [0,  SPEED_ref[0], 0];  move_label[0] = "STRAFE-LEFT"
        elif key == "d":
            cmd[:] = [0, -SPEED_ref[0], 0];  move_label[0] = "STRAFE-RIGHT"
        elif key == "q":
            cmd[:] = [0, 0,  SPEED_ref[0]];  move_label[0] = "ROTATE-CCW"
        elif key == "e":
            cmd[:] = [0, 0, -SPEED_ref[0]];  move_label[0] = "ROTATE-CW"

        elif key in ("x", "", " "):
            pico.stop_motors()
            cmd[:] = [0, 0, 0]
            time.sleep(0.15)

            print(f"  Sampling sensors ({SAMPLE_N} readings each) ...")
            enc_now     = pico.get_encoders()
            lidar_after = lidar_sample(lidar) if lidar else None
            tof_after   = tof_sample(tof)

            print_report(
                move_label[0],
                enc_baseline, enc_now,
                lidar_baseline, lidar_after,
                tof_baseline, tof_after,
            )

            enc_baseline   = enc_now
            lidar_baseline = lidar_after
            tof_baseline   = tof_after
            move_label[0]  = "(none)"
            continue

        elif key == "r":
            print("  Re-capturing baselines ...")
            pico.stop_motors()
            cmd[:] = [0, 0, 0]
            time.sleep(0.15)
            enc_baseline   = pico.get_encoders()
            lidar_baseline = lidar_sample(lidar) if lidar else None
            tof_baseline   = tof_sample(tof)
            move_label[0]  = "(none)"
            print("  Baselines reset.\n")
            continue

        elif key in "123456789":
            SPEED_ref[0] = int(key) / 10.0
            print(f"  Speed: {SPEED_ref[0]:.0%}")
            continue

        elif key == "quit":
            break

        else:
            print(f"  Unknown command: '{key}'")
            continue

        pico.set_cmd(vx=cmd[0], vy=cmd[1], omega=cmd[2])
        print(f"  Moving: {move_label[0]}  (speed {SPEED_ref[0]:.0%})")

    print("\nShutting down ...")
    pico.stop_motors()
    time.sleep(0.2)
    pico.close()
    if lidar:
        lidar.stop()
    for sensor in tof.values():
        try:
            sensor.stop_ranging()
        except Exception:
            pass
    # Pull XSHUT LOW — resets all sensors back to 0x29 for next run
    for xshut in tof_xshuts:
        try:
            xshut.value = False
            xshut.deinit()
        except Exception:
            pass
    try:
        tof_i2c.deinit()
    except Exception:
        pass
    print("Done.")


if __name__ == "__main__":
    main()
