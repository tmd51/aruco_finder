#!/usr/bin/env python3
"""
pico_motor_control.py - Motor control for aruco_finder
Type command + Enter. Motors run continuously until stopped.
Commands: w=fwd s=rev a=left d=right q=ccw e=cw x=stop 1-9=speed(10-90%)
          or type any number for an exact percent (e.g. 15, 12.5) t=test quit=exit
"""
import serial, json, time, threading, os, sys

PORT = "/dev/ttyACM0"
for p in ["/dev/ttyACM0", "/dev/ttyACM1"]:
    if os.path.exists(p): PORT = p; break
if len(sys.argv) > 1: PORT = sys.argv[1]

print(f"Connecting to {PORT}...")
ser = serial.Serial(PORT, BAUD := 115200, timeout=0.05, dsrdtr=False, rtscts=False)
ser.dtr = False

# Check if Pico already running
ser.timeout = 0.5
line = ser.readline().decode('utf-8', errors='ignore')
if 'odom' not in line:
    print("Waiting 6s for Pico to boot...")
    time.sleep(6)
else:
    print("Pico already running.")
ser.timeout = 0.05
ser.reset_input_buffer()

SPEED = 0.5
cmd = [0.0, 0.0, 0.0]  # [vx, vy, omega]
running = True
enc = [0,0,0,0]
pwm_pct = [0.0,0.0,0.0,0.0]
rpm = [0.0,0.0,0.0,0.0]
loop_ms = [0,0,0.0]
baseline = [0,0,0,0]

def send_cmd():
    msg = json.dumps({"type":"twist","vx":round(cmd[0],2),"vy":round(cmd[1],2),"omega":round(cmd[2],2)}) + "\n"
    try: ser.write(msg.encode())
    except: pass

def sender():
    while running:
        send_cmd()
        time.sleep(0.05)

def reader():
    while running:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                msg = json.loads(line)
                if msg.get('type') == 'odom':
                    enc[:] = msg['enc']
                    if 'pwm_pct' in msg: pwm_pct[:] = msg['pwm_pct']
                    if 'rpm' in msg: rpm[:] = msg['rpm']
                    if 'loop_ms' in msg: loop_ms[:] = msg['loop_ms']
        except: pass

threading.Thread(target=sender, daemon=True).start()
threading.Thread(target=reader, daemon=True).start()

print("Ready. Commands: w s a d q e x 1-9 (or exact %, e.g. 15) t r quit")

while True:
    try: key = input("> ").strip().lower()
    except (EOFError, KeyboardInterrupt): break

    if   key == "w": cmd[:] = [ SPEED, 0, 0]
    elif key == "s": cmd[:] = [-SPEED, 0, 0]
    elif key == "a": cmd[:] = [0,  SPEED, 0]
    elif key == "d": cmd[:] = [0, -SPEED, 0]
    elif key == "q": cmd[:] = [0, 0,  SPEED]
    elif key == "e": cmd[:] = [0, 0, -SPEED]
    elif key in ("x", "", " "): cmd[:] = [0, 0, 0]
    elif key in "123456789" and len(key) == 1:
        # legacy shorthand: single digit 1-9 -> 10-90%
        SPEED = int(key)/10.0; print(f"Speed: {SPEED:.1%}"); continue
    elif key.replace(".", "", 1).isdigit():
        # exact percent, e.g. "15" -> 15%, "12.5" -> 12.5%, "0" -> 0%
        pct = float(key)
        SPEED = max(0.0, min(pct/100.0, 1.0))
        print(f"Speed: {SPEED:.1%}"); continue
    elif key == "r": baseline[:] = enc[:]; print("Encoders reset."); continue
    elif key == "t":
        for vx,vy,om,lbl,dur in [
            (0.4,0,0,"FORWARD",2),(0,0,0,"STOP",0.5),
            (-0.4,0,0,"REVERSE",2),(0,0,0,"STOP",0.5),
            (0,0.4,0,"STRAFE L",2),(0,0,0,"STOP",0.5),
            (0,-0.4,0,"STRAFE R",2),(0,0,0,"STOP",0.5),
            (0,0,0.4,"ROT CCW",2),(0,0,0,"STOP",0.5),
            (0,0,-0.4,"ROT CW",2),(0,0,0,"STOP",0.5)]:
            print(f"  {lbl}"); cmd[:] = [vx,vy,om]; time.sleep(dur)
        print("Test done."); continue
    elif key == "quit": break
    else: print(f"Unknown: '{key}'"); continue

    rel = [enc[i]-baseline[i] for i in range(4)]
    print(f"  cmd=vx{cmd[0]:+.1f} vy{cmd[1]:+.1f} w{cmd[2]:+.1f}  enc={rel}")
    print(f"  pwm%=[{pwm_pct[0]:+6.1f},{pwm_pct[1]:+6.1f},{pwm_pct[2]:+6.1f},{pwm_pct[3]:+6.1f}]"
          f"  rpm=[{rpm[0]:+6.2f},{rpm[1]:+6.2f},{rpm[2]:+6.2f},{rpm[3]:+6.2f}]"
          f"  loop_ms(min/max/avg)=[{loop_ms[0]},{loop_ms[1]},{loop_ms[2]}]")

running = False
cmd[:] = [0,0,0]
print("Stopping motors...")
for _ in range(50): send_cmd(); time.sleep(0.05)
ser.close()
print("Bye.")
