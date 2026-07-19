#!/usr/bin/env python3
"""
bus_reset.py — Pull all ToF XSHUT pins LOW to release a hung I2C bus.
Run this first if i2cdetect is slow or sensors are unresponsive.

Usage:
    python3 bus_reset.py
"""
import board
import digitalio
import time

XSHUT_PINS = [
    ("Left",  board.D17),
    ("Right", board.D27),
    ("Rear",  board.D22),
]

print("Pulling all XSHUT pins LOW (powering off ToF sensors)...")
xshuts = []
for name, pin in XSHUT_PINS:
    x = digitalio.DigitalInOut(pin)
    x.direction = digitalio.Direction.OUTPUT
    x.value = False
    xshuts.append(x)
    print(f"  {name} XSHUT → LOW")

time.sleep(2.0)
print("I2C bus released. Run i2cdetect -y 1 to confirm, then start your script.")
