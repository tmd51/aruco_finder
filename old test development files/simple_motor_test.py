#!/usr/bin/env python3
"""
simple_motor_test.py - Type command + Enter to drive motors.
Commands: w=fwd s=back a=left d=right q=ccw e=cw SPACE=stop x=quit 1-9=speed
"""
import serial, json, time, os, sys, threading

PORT  = "/dev/ttyACM0"
BAUD  = 115200
SPEED = 0.5

for p in ["/dev/ttyACM0", "/dev/ttyACM1"]:
    if os.path.exists(p):
        PORT = p
        break

ser = serial.Serial(PORT, BAUD, timeout=0.05)
time.sleep(0.5)
print(f"Connected to {PORT}")
print("Commands: w=fwd s=back a=left d=right q=ccw e=cw space=stop x=quit 1-9=speed")

vx, vy, omega = 0.0, 0.0, 0.0
running = True

def send(vx, vy, omega):
    cmd = json.dumps({"type":"twist","vx":round(vx,2),"vy":round(vy,2),"omega":round(omega,2)}) + "\n"
    ser.write(cmd.encode())

def sender():
    """Send current command at 20Hz."""
    while running:
        send(vx, vy, omega)
        time.sleep(0.05)

def reader():
    """Print telemetry."""
    while running:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if line:
            try:
                msg = json.loads(line)
                if msg.get("type") == "odom":
                    enc = msg["enc"]
                    print(f"enc={enc}  vx={vx:+.1f} vy={vy:+.1f} w={omega:+.1f}")
            except:
                pass

threading.Thread(target=sender, daemon=True).start()
threading.Thread(target=reader, daemon=True).start()

while True:
    try:
        key = input("> ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        break

    if   key == "x": break
    elif key == "w": vx, vy, omega =  SPEED, 0, 0
    elif key == "s": vx, vy, omega = -SPEED, 0, 0
    elif key == "a": vx, vy, omega = 0,  SPEED, 0
    elif key == "d": vx, vy, omega = 0, -SPEED, 0
    elif key == "q": vx, vy, omega = 0, 0,  SPEED
    elif key == "e": vx, vy, omega = 0, 0, -SPEED
    elif key in ("", " "): vx, vy, omega = 0, 0, 0
    elif key in "123456789": SPEED = int(key) / 10.0; print(f"Speed: {SPEED:.0%}")
    else: print(f"Unknown: '{key}'")

running = False
send(0, 0, 0)
time.sleep(0.3)
ser.close()
print("Bye.")
