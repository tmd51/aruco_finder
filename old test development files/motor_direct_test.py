#!/usr/bin/env python3
"""
motor_direct_test.py  —  RPi5 SIDE
=====================================
Bench test harness for direct per-motor PWM testing.
Requires pico_direct_test.py flashed to the Pico as main.py.

Tests one motor at a time at a fixed PWM — NO PID, NO Mecanum IK.
Use this to verify:
    - Each motor spins in the correct direction
    - Each encoder counts in the correct direction
    - No wiring faults (missing connections, swapped A/B encoder wires)

Usage:
    python3 motor_direct_test.py
    python3 motor_direct_test.py /dev/ttyACM1   # specify port

Keyboard controls:
    0-3     Select motor  (0=FL  1=FR  2=RL  3=RR)
    f       Run selected motor FORWARD
    r       Run selected motor REVERSE
    s       STOP selected motor
    a       Stop ALL motors
    +/-     Increase / decrease PWM (10% steps)
    c       Clear (reset) encoder display counts
    x       Quit
"""

import sys
import os
import json
import time
import threading
import termios
import tty
import serial
import serial.tools.list_ports

# ── Configuration ─────────────────────────────────────────────
BAUD_RATE    = 115200
DEFAULT_PWM  = 0.4      # 40% duty cycle to start — safe for bench testing
PWM_STEP     = 0.1

MOTOR_NAMES  = {0: "FL (Front-Left)", 1: "FR (Front-Right)",
                2: "RL (Rear-Left)",  3: "RR (Rear-Right)"}

# ── Port detection ────────────────────────────────────────────
def find_pico_port():
    for port in serial.tools.list_ports.comports():
        if port.vid == 0x2E8A:
            return port.device
    for candidate in ["/dev/ttyACM0", "/dev/ttyACM1"]:
        if os.path.exists(candidate):
            return candidate
    return None

# ── Shared state ──────────────────────────────────────────────
class State:
    def __init__(self):
        self.lock         = threading.Lock()
        self.enc          = [0, 0, 0, 0]
        self.enc_baseline = [0, 0, 0, 0]
        self.pico_ms      = 0
        self.last_telem_t = 0.0
        self.selected     = 0           # currently selected motor index
        self.pwm_level    = DEFAULT_PWM
        self.motor_state  = ["STOP", "STOP", "STOP", "STOP"]
        self.running      = True
        self.status_msg   = "Select a motor (0-3) then press f/r/s"
        self.ready        = False       # True once Pico sends ready message

state = State()

# ── Serial reader ─────────────────────────────────────────────
def serial_reader(ser):
    buf = ""
    while state.running:
        try:
            ch = ser.read(1).decode("utf-8", errors="ignore")
            if not ch:
                continue
            if ch == "\n":
                line = buf.strip()
                buf = ""
                if line:
                    try:
                        msg = json.loads(line)
                        with state.lock:
                            if "enc" in msg:
                                state.enc        = msg["enc"]
                                state.pico_ms    = msg.get("ms", 0)
                                state.last_telem_t = time.time()
                            if msg.get("msg") == "direct_test_ready":
                                state.ready      = True
                                state.status_msg = "Pico ready. Select motor (0-3)."
                    except json.JSONDecodeError:
                        pass
            else:
                buf += ch
        except Exception:
            if state.running:
                time.sleep(0.01)

# ── Send command ──────────────────────────────────────────────
def send(ser, motor, pwm):
    if motor == "all":
        cmd = json.dumps({"motor": "all", "pwm": 0.0})
    else:
        cmd = json.dumps({"motor": motor, "pwm": round(pwm, 3)})
    try:
        ser.write((cmd + "\n").encode("utf-8"))
    except Exception:
        pass

# ── Display ───────────────────────────────────────────────────
def clear():
    print("\033[H\033[J", end="")

def dir_arrow(state_str):
    return {"FWD": "▶ FWD", "REV": "◀ REV", "STOP": "■ STP"}.get(state_str, "---")

def render():
    clear()
    with state.lock:
        enc      = [state.enc[i] - state.enc_baseline[i] for i in range(4)]
        pms      = state.pico_ms
        lt       = state.last_telem_t
        sel      = state.selected
        pwm      = state.pwm_level
        mstates  = state.motor_state[:]
        smsg     = state.status_msg
        ready    = state.ready

    telem_age = time.time() - lt if lt > 0 else 9999
    telem_ok  = telem_age < 3.0
    telem_str = "\033[92m✓ LIVE\033[0m" if telem_ok else f"\033[91m✗ NO DATA ({telem_age:.1f}s)\033[0m"

    print("╔══════════════════════════════════════════════════════╗")
    print("║        DIRECT MOTOR TEST  —  One Wheel at a Time    ║")
    print("╚══════════════════════════════════════════════════════╝")
    print()
    print(f"  Pico telemetry : {telem_str}   uptime: {pms/1000:.1f}s")
    print(f"  Pico firmware  : {'✓ direct_test_ready' if ready else '✗ waiting...'}")
    print()
    print(f"  Selected motor : [{sel}] {MOTOR_NAMES[sel]}")
    print(f"  PWM level      : {pwm:.0%}   (+ / - to adjust)")
    print()

    # Motor state grid
    print("  ┌───┬──────────────────┬───────────────┬──────────────┐")
    print("  │ # │ Motor            │ State         │ Enc (counts) │")
    print("  ├───┼──────────────────┼───────────────┼──────────────┤")
    for i in range(4):
        sel_marker = "►" if i == sel else " "
        enc_val    = enc[i]
        mst        = dir_arrow(mstates[i])
        name       = MOTOR_NAMES[i].split(" ")[0] + " " + MOTOR_NAMES[i].split(" ")[1]
        print(f"  │{sel_marker}{i}│ {name:16} │ {mst:13} │ {enc_val:>12,} │")
    print("  └───┴──────────────────┴───────────────┴──────────────┘")
    print()

    # Encoder count bar graph — helps visualise direction quickly
    print("  Encoder counts (relative):")
    for i in range(4):
        val      = enc[i]
        bar_len  = min(abs(val) // 50, 30)
        bar      = ("▶" if val >= 0 else "◀") * bar_len
        print(f"    [{i}] {MOTOR_NAMES[i].split()[0]:2}  {val:>8,}  {bar}")
    print()

    print(f"  ► {smsg}")
    print()
    print("  ─── Controls ────────────────────────────────────────")
    print("  0-3   Select motor    f  Forward    r  Reverse")
    print("  s     Stop motor      a  Stop ALL   c  Clear counts")
    print("  +/-   PWM level       x  Quit")
    print("  ─────────────────────────────────────────────────────")

# ── Keyboard ──────────────────────────────────────────────────
def get_key():
    fd  = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        key = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    return key

# ── Main ──────────────────────────────────────────────────────
def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_pico_port()
    if not port:
        print("ERROR: Pico not found. Plug it in or specify port:")
        print("  python3 motor_direct_test.py /dev/ttyACM0")
        sys.exit(1)

    print(f"Connecting to Pico on {port}...")
    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=0.05)
    except serial.SerialException as e:
        print(f"ERROR: {e}")
        sys.exit(1)

    time.sleep(2)

    t = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
    t.start()

    render()

    try:
        while True:
            key = get_key()

            with state.lock:
                sel = state.selected
                pwm = state.pwm_level

            if key == "x":
                send(ser, "all", 0)
                with state.lock:
                    state.running    = False
                    state.status_msg = "Quitting — all motors stopped."
                render()
                print("\nGoodbye.")
                break

            elif key in ("0", "1", "2", "3"):
                with state.lock:
                    state.selected   = int(key)
                    state.status_msg = f"Selected motor {key} — {MOTOR_NAMES[int(key)]}"

            elif key == "f":
                send(ser, sel, pwm)
                with state.lock:
                    state.motor_state[sel] = "FWD"
                    state.status_msg = f"Motor {sel} FORWARD at {pwm:.0%}"

            elif key == "r":
                send(ser, sel, -pwm)
                with state.lock:
                    state.motor_state[sel] = "REV"
                    state.status_msg = f"Motor {sel} REVERSE at {pwm:.0%}"

            elif key == "s":
                send(ser, sel, 0.0)
                with state.lock:
                    state.motor_state[sel] = "STOP"
                    state.status_msg = f"Motor {sel} STOPPED"

            elif key == "a":
                send(ser, "all", 0)
                with state.lock:
                    state.motor_state = ["STOP", "STOP", "STOP", "STOP"]
                    state.status_msg  = "ALL motors stopped."

            elif key == "+":
                with state.lock:
                    state.pwm_level = min(1.0, state.pwm_level + PWM_STEP)
                    state.status_msg = f"PWM → {state.pwm_level:.0%}"

            elif key == "-":
                with state.lock:
                    state.pwm_level = max(0.1, state.pwm_level - PWM_STEP)
                    state.status_msg = f"PWM → {state.pwm_level:.0%}"

            elif key == "c":
                with state.lock:
                    state.enc_baseline = state.enc[:]
                    state.status_msg   = "Encoder counts reset to zero."

            else:
                with state.lock:
                    state.status_msg = f"Unknown key '{key}'"

            render()

    except KeyboardInterrupt:
        send(ser, "all", 0)
        with state.lock:
            state.running = False
        print("\nInterrupted — motors stopped.")
    finally:
        try:
            ser.write(b'{"motor":"all","pwm":0.0}\n')
            time.sleep(0.1)
            ser.close()
        except Exception:
            pass

if __name__ == "__main__":
    main()
