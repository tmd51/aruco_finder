#!/usr/bin/env python3
"""
pico_motor_test.py
==================
Standalone RPi5 test harness for the Pico Mecanum motor controller.
FOR BENCH TESTING ONLY — not part of the final robot stack.

Connects to the Pico over USB serial, sends Twist commands, and displays
live telemetry (encoder counts, wheel velocities) returned by the Pico.

Protocol matches mecanum_controller.py exactly:
    RPi5  → Pico:  {"type":"twist","vx":0.5,"vy":0.0,"omega":0.1}
    Pico  → RPi5:  {"type":"odom","enc":[FL,FR,RL,RR],"vel":[FL,FR,RL,RR],"ms":12345}
    Pico  → RPi5:  {"type":"info","msg":"..."}

Usage:
    python3 pico_motor_test.py              # auto-detect Pico port
    python3 pico_motor_test.py /dev/ttyACM1 # specify port manually

Dependencies:
    pip3 install pyserial

Keyboard Controls:
    w / s       Forward / Backward
    a / d       Strafe Left / Strafe Right
    q / e       Rotate CCW / CW
    u / o       Diagonal Forward-Left / Forward-Right
    SPACE       Stop (all wheels)
    + / -       Increase / decrease speed (10% steps)
    t           Run automated test sequence
    r           Reset encoder counts display
    x           Quit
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

# ──────────────────────────────────────────────────────────────────────────────
# CONFIGURATION
# ──────────────────────────────────────────────────────────────────────────────
BAUD_RATE       = 115200
COMMAND_HZ      = 10          # how often to re-send the current command (Hz)
TELEM_TIMEOUT   = 3.0         # seconds before flagging "no telemetry"
DEFAULT_SPEED   = 0.4         # starting speed (0.0 – 1.0 scale)
SPEED_STEP      = 0.1         # increment per +/- keypress

# ── RPM calculation constants ─────────────────────────────────────────────────
# Set ENCODER_CPR to your motor's encoder counts per revolution (full quadrature).
# Common values: 48 CPR (Pololu micro motors), 64 CPR, 1440 CPR (with gearbox).
# If unknown, leave at 1 — rpm column will show raw counts/s instead.
ENCODER_CPR     = 48          # encoder counts per revolution — TUNE THIS
TELEM_INTERVAL  = 0.1         # seconds between telemetry samples for RPM calc

# ──────────────────────────────────────────────────────────────────────────────
# PORT AUTO-DETECTION
# ──────────────────────────────────────────────────────────────────────────────
def find_pico_port():
    """
    Scans connected serial ports for a Raspberry Pi Pico (USB VID 0x2E8A).
    Returns the port name string, or None if not found.
    """
    for port in serial.tools.list_ports.comports():
        if port.vid == 0x2E8A:          # Raspberry Pi USB vendor ID
            return port.device
    # fallback: try the most common default
    for candidate in ["/dev/ttyACM0", "/dev/ttyACM1"]:
        if os.path.exists(candidate):
            return candidate
    return None

# ──────────────────────────────────────────────────────────────────────────────
# SHARED STATE
# ──────────────────────────────────────────────────────────────────────────────
class RobotState:
    def __init__(self):
        self.lock           = threading.Lock()
        # current command being sent
        self.vx             = 0.0
        self.vy             = 0.0
        self.omega          = 0.0
        self.speed          = DEFAULT_SPEED
        # latest telemetry from Pico
        self.enc            = [0, 0, 0, 0]
        self.enc_baseline   = [0, 0, 0, 0]   # for reset display
        self.enc_prev       = [0, 0, 0, 0]   # for RPM calculation
        self.enc_prev_t     = 0.0             # timestamp of last RPM sample
        self.vel            = [0.0, 0.0, 0.0, 0.0]
        self.rpm            = [0.0, 0.0, 0.0, 0.0]   # calculated RPM per wheel
        self.direction      = ["---", "---", "---", "---"]  # FWD/REV/STP
        self.pico_ms        = 0
        self.last_telem_t   = 0.0
        self.info_msg       = "Waiting for Pico..."
        # control
        self.running        = True
        self.status_msg     = ""

state = RobotState()

# ──────────────────────────────────────────────────────────────────────────────
# SERIAL READER THREAD  — runs in background, parses Pico telemetry
# ──────────────────────────────────────────────────────────────────────────────
def serial_reader(ser):
    """
    Reads newline-terminated JSON from the Pico and updates shared state.
    Runs as a daemon thread — exits when main thread exits.
    """
    buf = ""
    while state.running:
        try:
            # Use a short timeout so reads don't block the thread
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
                            if msg.get("type") == "odom":
                                new_enc = msg.get("enc",  [0,0,0,0])
                                now     = time.time()

                                # ── RPM calculation ──────────────────────────
                                dt = now - state.enc_prev_t
                                if dt >= TELEM_INTERVAL and state.enc_prev_t > 0:
                                    for i in range(4):
                                        delta = new_enc[i] - state.enc_prev[i]
                                        # counts/sec → revolutions/min
                                        if ENCODER_CPR > 1:
                                            state.rpm[i] = (delta / ENCODER_CPR) * 60.0 / dt
                                        else:
                                            state.rpm[i] = delta / dt  # raw ct/s
                                        # direction from RPM sign
                                        if abs(state.rpm[i]) < 0.5:
                                            state.direction[i] = " STP"
                                        elif state.rpm[i] > 0:
                                            state.direction[i] = " FWD"
                                        else:
                                            state.direction[i] = " REV"
                                    state.enc_prev   = new_enc[:]
                                    state.enc_prev_t = now
                                elif state.enc_prev_t == 0:
                                    state.enc_prev   = new_enc[:]
                                    state.enc_prev_t = now

                                state.enc        = new_enc
                                state.vel        = msg.get("vel",  [0.0]*4)
                                state.pico_ms    = msg.get("ms",   0)
                                state.last_telem_t = now
                            elif msg.get("type") == "info":
                                state.info_msg   = msg.get("msg", "")
                    except json.JSONDecodeError:
                        pass    # malformed line — ignore
            else:
                buf += ch
        except Exception:
            if state.running:
                time.sleep(0.01)

# ──────────────────────────────────────────────────────────────────────────────
# COMMAND SENDER THREAD  — resends current command at COMMAND_HZ
# ──────────────────────────────────────────────────────────────────────────────
def command_sender(ser):
    """
    Periodically re-sends the current Twist command to the Pico.
    The Pico has a watchdog that stops motors if commands stop arriving.
    """
    interval = 1.0 / COMMAND_HZ
    while state.running:
        with state.lock:
            vx    = state.vx
            vy    = state.vy
            omega = state.omega
        cmd = json.dumps({"type": "twist", "vx": vx, "vy": vy, "omega": omega})
        try:
            ser.write((cmd + "\n").encode("utf-8"))
        except Exception:
            pass
        time.sleep(interval)

# ──────────────────────────────────────────────────────────────────────────────
# DISPLAY
# ──────────────────────────────────────────────────────────────────────────────
WHEEL_NAMES = ["FL", "FR", "RL", "RR"]
MOVE_LABELS = {
    "forward"  : "▲  Forward",
    "backward" : "▼  Backward",
    "left"     : "◄  Strafe Left",
    "right"    : "►  Strafe Right",
    "ccw"      : "↺  Rotate CCW",
    "cw"       : "↻  Rotate CW",
    "diag_fl"  : "↖  Diagonal Fwd-Left",
    "diag_fr"  : "↗  Diagonal Fwd-Right",
    "stop"     : "■  STOP",
}

def clear():
    print("\033[H\033[J", end="")

def render(current_move="stop"):
    clear()
    with state.lock:
        vx    = state.vx
        vy    = state.vy
        omega = state.omega
        speed = state.speed
        enc   = [state.enc[i] - state.enc_baseline[i] for i in range(4)]
        vel   = state.vel[:]
        rpm   = state.rpm[:]
        dirn  = state.direction[:]
        pm    = state.pico_ms
        lt    = state.last_telem_t
        info  = state.info_msg
        smsg  = state.status_msg

    telem_age = time.time() - lt if lt > 0 else 9999
    telem_ok  = telem_age < TELEM_TIMEOUT

    # ── Header ──────────────────────────────────────────────────────────────
    print("╔══════════════════════════════════════════════════════╗")
    print("║       PICO MECANUM MOTOR TEST  —  RPi5 Harness      ║")
    print("╚══════════════════════════════════════════════════════╝")
    print()

    # ── Telemetry status ────────────────────────────────────────────────────
    telem_indicator = "✓ LIVE" if telem_ok else f"✗ NO DATA ({telem_age:.1f}s)"
    telem_color     = "\033[92m" if telem_ok else "\033[91m"
    reset_color     = "\033[0m"
    print(f"  Pico telemetry : {telem_color}{telem_indicator}{reset_color}   "
          f"Pico uptime: {pm/1000:.1f}s")
    print(f"  Pico info msg  : {info}")
    print()

    # ── Current command ──────────────────────────────────────────────────────
    print(f"  Movement  : {MOVE_LABELS.get(current_move, current_move)}")
    print(f"  Command   : vx={vx:+.2f}  vy={vy:+.2f}  ω={omega:+.2f}")
    print(f"  Speed     : {speed:.0%}   (+ / - to adjust)")
    print()

    # ── Wheel telemetry table ────────────────────────────────────────────────
    print("  ┌────────┬──────────────┬──────┬──────────┬───────────────┐")
    print("  │ Wheel  │ Enc (counts) │  Dir │  RPM     │  Vel (ct/s)   │")
    print("  ├────────┼──────────────┼──────┼──────────┼───────────────┤")
    for i, name in enumerate(WHEEL_NAMES):
        dir_str = dirn[i]
        rpm_val = rpm[i]
        print(f"  │  {name:4}  │  {enc[i]:>10,}  │ {dir_str} │ {rpm_val:>+7.1f}  │  {vel[i]:>+11.1f}  │")
    print("  └────────┴──────────────┴──────┴──────────┴───────────────┘")
    print()

    # ── Mecanum IK preview ──────────────────────────────────────────────────
    #   Shows what the Pico's inverse kinematics produces for this command
    print("  Mecanum IK (scaled wheel targets):")
    ik = _ik_preview(vx, vy, omega)
    for i, name in enumerate(WHEEL_NAMES):
        bar_len = int(abs(ik[i]) * 20)
        bar_dir = ">" if ik[i] >= 0 else "<"
        bar     = bar_dir * bar_len
        print(f"    {name}: {ik[i]:+.2f}  {'▶' * bar_len if ik[i] >= 0 else '◀' * bar_len}")
    print()

    # ── Status / hint ───────────────────────────────────────────────────────
    if smsg:
        print(f"  ► {smsg}")
        print()

    # ── Key legend ───────────────────────────────────────────────────────────
    print("  ─── Controls ────────────────────────────────────────")
    print("  w/s  Fwd/Back     a/d  Strafe L/R     q/e  Rotate")
    print("  u/o  Diagonal     SPACE Stop           +/-  Speed")
    print("  t    Auto test    r    Reset counters  x    Quit")
    print("  ─────────────────────────────────────────────────────")

def _ik_preview(vx, vy, omega):
    """Mirrors the Pico's mecanum_ik() for display purposes only."""
    fl = vx - vy - omega
    fr = vx + vy + omega
    rl = vx + vy - omega
    rr = vx - vy + omega
    # clamp to [-1, 1]
    vals = [fl, fr, rl, rr]
    mx = max(abs(v) for v in vals) or 1.0
    if mx > 1.0:
        vals = [v / mx for v in vals]
    return vals

# ──────────────────────────────────────────────────────────────────────────────
# COMMAND HELPERS
# ──────────────────────────────────────────────────────────────────────────────
def set_move(move_name):
    """Map a named movement to vx/vy/omega scaled by current speed."""
    with state.lock:
        s = state.speed
    moves = {
        "forward"  : ( s,  0,  0),
        "backward" : (-s,  0,  0),
        "left"     : ( 0,  s,  0),
        "right"    : ( 0, -s,  0),
        "ccw"      : ( 0,  0,  s),
        "cw"       : ( 0,  0, -s),
        "diag_fl"  : ( s,  s,  0),
        "diag_fr"  : ( s, -s,  0),
        "stop"     : ( 0,  0,  0),
    }
    vx, vy, omega = moves.get(move_name, (0, 0, 0))
    with state.lock:
        state.vx    = vx
        state.vy    = vy
        state.omega = omega
    return move_name

def stop():
    with state.lock:
        state.vx = state.vy = state.omega = 0.0
    return "stop"

def adjust_speed(delta):
    with state.lock:
        state.speed = max(0.1, min(1.0, state.speed + delta))
    set_move("stop")    # reapply stop so speed change doesn't cause sudden jerk

def reset_encoders():
    with state.lock:
        state.enc_baseline = state.enc[:]
    with state.lock:
        state.status_msg = "Encoder display reset to zero."

# ──────────────────────────────────────────────────────────────────────────────
# AUTOMATED TEST SEQUENCE
# ──────────────────────────────────────────────────────────────────────────────
def run_test_sequence(ser):
    """
    Runs each Mecanum movement in turn with a pause between them.
    Allows visual and audible confirmation that each direction is correct.
    Lift the robot off the ground before running if you're not ready for
    it to drive away.
    """
    sequence = [
        ("forward",   2.0, "TEST 1/8 — Forward (all wheels fwd)"),
        ("stop",      1.0, "Stopping..."),
        ("backward",  2.0, "TEST 2/8 — Backward (all wheels back)"),
        ("stop",      1.0, "Stopping..."),
        ("left",      2.0, "TEST 3/8 — Strafe Left (FL/RR back, FR/RL fwd)"),
        ("stop",      1.0, "Stopping..."),
        ("right",     2.0, "TEST 4/8 — Strafe Right (FL/RR fwd, FR/RL back)"),
        ("stop",      1.0, "Stopping..."),
        ("ccw",       2.0, "TEST 5/8 — Rotate CCW (left back, right fwd)"),
        ("stop",      1.0, "Stopping..."),
        ("cw",        2.0, "TEST 6/8 — Rotate CW (left fwd, right back)"),
        ("stop",      1.0, "Stopping..."),
        ("diag_fl",   2.0, "TEST 7/8 — Diagonal Forward-Left"),
        ("stop",      1.0, "Stopping..."),
        ("diag_fr",   2.0, "TEST 8/8 — Diagonal Forward-Right"),
        ("stop",      1.5, "Sequence complete — all motors tested."),
    ]

    current = "stop"
    for move, duration, label in sequence:
        with state.lock:
            state.status_msg = label
        current = set_move(move)
        render(current)
        time.sleep(duration)

    with state.lock:
        state.status_msg = "Auto-test complete. Check directions were all correct."
    render("stop")

# ──────────────────────────────────────────────────────────────────────────────
# KEYBOARD INPUT (single keypress, no Enter required)
# ──────────────────────────────────────────────────────────────────────────────
def get_key():
    """Read a single keypress without requiring Enter."""
    fd   = sys.stdin.fileno()
    old  = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        key = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    return key

# ──────────────────────────────────────────────────────────────────────────────
# MAIN
# ──────────────────────────────────────────────────────────────────────────────
def main():
    # ── Find Pico port ──────────────────────────────────────────────────────
    port = sys.argv[1] if len(sys.argv) > 1 else find_pico_port()
    if port is None:
        print("ERROR: Pico not found. Is it plugged in via USB?")
        print("  Try:  python3 pico_motor_test.py /dev/ttyACM0")
        sys.exit(1)

    print(f"Connecting to Pico on {port} at {BAUD_RATE} baud...")
    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=0.05)
    except serial.SerialException as e:
        print(f"ERROR opening {port}: {e}")
        sys.exit(1)

    time.sleep(2)       # allow Pico to boot/reset after serial open
    print("Connected. Starting test interface...")

    # ── Start background threads ─────────────────────────────────────────────
    t_reader = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
    t_sender = threading.Thread(target=command_sender, args=(ser,), daemon=True)
    t_reader.start()
    t_sender.start()

    current_move = "stop"
    render(current_move)

    # ── Main keyboard loop ───────────────────────────────────────────────────
    try:
        while True:
            key = get_key()

            if key == "x":
                stop()
                with state.lock:
                    state.running = False
                    state.status_msg = "Quitting — motors stopped."
                render("stop")
                print("\nGoodbye.")
                break

            elif key == "w":
                current_move = set_move("forward")
            elif key == "s":
                current_move = set_move("backward")
            elif key == "a":
                current_move = set_move("left")
            elif key == "d":
                current_move = set_move("right")
            elif key == "q":
                current_move = set_move("ccw")
            elif key == "e":
                current_move = set_move("cw")
            elif key == "u":
                current_move = set_move("diag_fl")
            elif key == "o":
                current_move = set_move("diag_fr")
            elif key == " ":
                current_move = stop()
            elif key == "+":
                adjust_speed(+SPEED_STEP)
                with state.lock:
                    state.status_msg = f"Speed → {state.speed:.0%}"
            elif key == "-":
                adjust_speed(-SPEED_STEP)
                with state.lock:
                    state.status_msg = f"Speed → {state.speed:.0%}"
            elif key == "r":
                reset_encoders()
            elif key == "t":
                with state.lock:
                    state.status_msg = "Auto-test starting in 3 seconds — lift robot if needed!"
                render(current_move)
                time.sleep(3)
                run_test_sequence(ser)
                current_move = "stop"
            else:
                with state.lock:
                    state.status_msg = f"Unknown key '{key}' — see controls below."

            render(current_move)

    except KeyboardInterrupt:
        stop()
        with state.lock:
            state.running = False
        print("\nInterrupted — motors stopped.")
    finally:
        try:
            # send one final stop command before closing
            ser.write(b'{"type":"twist","vx":0,"vy":0,"omega":0}\n')
            time.sleep(0.1)
            ser.close()
        except Exception:
            pass

if __name__ == "__main__":
    main()
