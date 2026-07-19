#!/usr/bin/env python3
"""
wheel_test.py - Spin one wheel at a time and report encoder counts.
Commands: 1=FL  2=FR  3=RL  4=RR  s=stop  q=quit
Speed is fixed at 50%.
"""
import serial, json, time, threading

PORT = "/dev/ttyACM0"
SPEED = 0.5

ser = serial.Serial(PORT, 115200, timeout=0.05, dsrdtr=False, rtscts=False)
ser.dtr = False
time.sleep(3)
ser.reset_input_buffer()

enc = [0, 0, 0, 0]
running = True

def reader():
    while running:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                m = json.loads(line)
                if m.get('type') == 'odom':
                    enc[:] = m['enc']
        except: pass

threading.Thread(target=reader, daemon=True).start()

def send(vx, vy, om):
    ser.write((json.dumps({'type':'twist','vx':vx,'vy':vy,'omega':om})+'\n').encode())

print("Wheel test ready.")
print("1=FL  2=FR  3=RL  4=RR  s=stop  r=reset  q=quit")

baseline = [0,0,0,0]

while True:
    key = input("> ").strip()
    if key == '1':
        # FL only: use rotation — FL spins, others minimal
        send(0.5, -0.5, -0.5)
        print("FL spinning...")
    elif key == '2':
        send(0.5, 0.5, 0.5)
        print("FR spinning...")
    elif key == '3':
        send(0.5, 0.5, -0.5)
        print("RL spinning...")
    elif key == '4':
        send(0.5, -0.5, 0.5)
        print("RR spinning...")
    elif key == 's':
        send(0,0,0)
        rel = [enc[i]-baseline[i] for i in range(4)]
        print(f"STOP  FL={rel[0]:+6d}  FR={rel[1]:+6d}  RL={rel[2]:+6d}  RR={rel[3]:+6d}")
    elif key == 'r':
        baseline[:] = enc[:]
        print("Reset.")
    elif key == 'q':
        break

send(0,0,0)
running = False
ser.close()
print("Done.")
