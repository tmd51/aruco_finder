#!/usr/bin/env python3
"""tof_diag_v1.py - isolate which VL53L4CD (or XSHUT line) is hanging the I2C bus.

Step 1: drive all three XSHUT lines LOW and confirm 0x29 disappears.
        If 0x29 is still there, XSHUT control is not working (wiring, wrong pin,
        or a stale process still owns the GPIO lines) - nothing else is trusted.
Step 2: wake ONE sensor at a time at 0x29, init it, take 5 readings, put it
        back to sleep. The sensor that times out is the bad one (or its wiring).

Nothing is re-addressed, so a power-off is never needed to undo this script.
"""
import subprocess
import time

import board
import busio
import digitalio
import adafruit_vl53l4cd

print("[tof_diag_v1]")

XSHUT = {"left": board.D17, "right": board.D27, "rear": board.D22}


def scan(label):
    out = subprocess.run(["i2cdetect", "-y", "1"], capture_output=True, text=True).stdout
    found = [tok for line in out.splitlines()[1:] for tok in line.split()[1:] if tok != "--"]
    print(f"  scan [{label}]: {found or 'nothing'}")
    return found


pins = {}
i2c = None
try:
    # --- Step 1: everything asleep ---------------------------------------
    for name, pin in XSHUT.items():
        d = digitalio.DigitalInOut(pin)
        d.switch_to_output(value=False)
        pins[name] = d
    time.sleep(0.05)
    print("Step 1: all XSHUT low - expect 6a only, NO 29")
    if "29" in scan("all asleep"):
        print("  FAIL: a sensor still answers at 0x29 with XSHUT low.")
        print("  -> XSHUT not reaching a sensor, or GPIO owned by another process.")
        print("     Check: gpioinfo | grep -E 'GPIO(17|22|27)\\b'")
        raise SystemExit(1)
    print("  OK: XSHUT control works")

    i2c = busio.I2C(board.SCL, board.SDA)

    # --- Step 2: one sensor at a time ------------------------------------
    for name, d in pins.items():
        print(f"\nStep 2 [{name}]: waking alone")
        d.value = True
        time.sleep(0.05)
        if "29" not in scan(f"{name} awake"):
            print(f"  FAIL: {name} does not appear at 0x29 - power/SDA/SCL/XSHUT wiring")
            d.value = False
            continue
        try:
            s = adafruit_vl53l4cd.VL53L4CD(i2c)
            s.inter_measurement = 0
            s.timing_budget = 50
            s.start_ranging()
            mm = []
            for _ in range(5):
                while not s.data_ready:
                    time.sleep(0.005)
                mm.append(round(s.distance * 10))  # cm -> mm
                s.clear_interrupt()
            s.stop_ranging()
            print(f"  OK: {name} readings mm = {mm}")
        except OSError as e:
            print(f"  FAIL: {name} hung during init/ranging: {e}")
            scan(f"after {name} failure")
        finally:
            d.value = False
            time.sleep(0.02)
finally:
    if i2c is not None:
        i2c.deinit()
    for d in pins.values():
        d.deinit()
    print("\nXSHUT lines released.")
