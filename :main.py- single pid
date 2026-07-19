"""
Pico Mecanum Wheel Controller
==============================
Hardware:   Raspberry Pi Pico
Motors:     4x Mecanum wheels via 2x Pololu DRV8835 dual motor drivers
            DRV8835 wired in Phase/Enable mode (MODE pin tied HIGH to 3.3V)
Encoders:   4x quadrature encoders, both A and B channels
Comms:      USB Serial (CDC) to Raspberry Pi 5 running ROS2

IMU NOTE:   Connect the 9-DOF IMU directly to RPi5 I2C — NOT to the Pico.
            Routing IMU data through this serial bridge adds latency that
            degrades SLAM quality. The Pico owns motor control only.

TUNING REQUIRED before first run:
    ENCODER_CPR  — counts per revolution for your specific encoder
    MAX_RPM      — maximum RPM of your motors under load
    PID_KP/KI/KD — start with defaults, tune on bench with wheels off ground

Serial Protocol (JSON lines, newline terminated):
    RPi5  → Pico:  {"type":"twist","vx":0.5,"vy":0.0,"omega":0.1}
    Pico  → RPi5:  {"type":"odom","enc":[FL,FR,RL,RR],"vel":[FL,FR,RL,RR],"ms":12345}
    Pico  → RPi5:  {"type":"info","msg":"..."}   (startup / errors)

==============================================================================
PIN ASSIGNMENT TABLE
==============================================================================

  Function         GP#    Pico Pin    Connects To
  ─────────────────────────────────────────────────────────────────────────
  FL_PHASE         GP0    Pin  2      DRV8835 #1  AIN1  (Front-Left dir)
  FL_ENABLE (PWM)  GP1    Pin  1      DRV8835 #1  AIN2  (Front-Left speed)
  FR_PHASE         GP2    Pin  5      DRV8835 #1  BIN1  (Front-Right dir)
  FR_ENABLE (PWM)  GP3    Pin  4      DRV8835 #1  BIN2  (Front-Right speed)
  RL_PHASE         GP4    Pin  7      DRV8835 #2  AIN1  (Rear-Left dir)
  RL_ENABLE (PWM)  GP5    Pin  6      DRV8835 #2  AIN2  (Rear-Left speed)
  RR_PHASE         GP6    Pin 10      DRV8835 #2  BIN1  (Rear-Right dir)
  RR_ENABLE (PWM)  GP7    Pin  9      DRV8835 #2  BIN2  (Rear-Right speed)

  NOTE (corrected 2026-07-09): Physical Pololu header pin numbers above
  reflect the side-mount harness orientation actually used, which differs
  from the top-mount pin diagram originally referenced. GPIO-to-function
  mapping (GP0=AIN1/phase, GP1=AIN2/enable, etc.) is unchanged — only the
  physical pin numbers on the DRV8835 breakout differ. No firmware change
  results from this correction; it is documentation-only.

  SEPARATE ISSUE (motor lead polarity): all four motors were wired with
  M+/M- reversed at the DRV8835 output side (independent of the pin
  numbering above). This DOES require a firmware fix — see MOTOR_INVERTED
  below and its use in set_motor(). Fixed at the phase-logic level, not
  in the IK formula and not by reassigning pins.
  ─────────────────────────────────────────────────────────────────────────
  FL_ENC_A         GP8    Pin 11      Front-Left  encoder channel A
  FL_ENC_B         GP9    Pin 12      Front-Left  encoder channel B
  FR_ENC_A         GP10   Pin 14      Front-Right encoder channel A
  FR_ENC_B         GP11   Pin 15      Front-Right encoder channel B
  RL_ENC_A         GP12   Pin 16      Rear-Left   encoder channel A
  RL_ENC_B         GP13   Pin 17      Rear-Left   encoder channel B
  RR_ENC_A         GP14   Pin 19      Rear-Right  encoder channel A
  RR_ENC_B         GP15   Pin 20      Rear-Right  encoder channel B
  ─────────────────────────────────────────────────────────────────────────
  STATUS LED       GP25   Pin 25      Onboard LED (heartbeat)
  USB              —      Micro-USB   RPi5 USB port (serial CDC)
  ─────────────────────────────────────────────────────────────────────────
  DRV8835 #1 MODE  —      Pin 36      Tie to 3.3V  → enables Phase/Enable mode
  DRV8835 #2 MODE  —      Pin 36      Tie to 3.3V  → enables Phase/Enable mode
  ─────────────────────────────────────────────────────────────────────────

DRV8835 Phase/Enable mode truth table (per motor channel):
    PHASE=1, ENABLE PWM → forward at PWM duty cycle
    PHASE=0, ENABLE PWM → reverse at PWM duty cycle
    PHASE=x, ENABLE=0   → motor coasts (no braking)

==============================================================================
ENCODER DIRECTION LOGIC  (standard quadrature, rising-edge 2x decode)
==============================================================================
    Forward rotation sequence:   A __|‾|__|‾   B ___|‾|__|‾
    A rises → B is LOW  = forward (+1 count)
    A rises → B is HIGH = reverse (-1 count)
    B rises → A is HIGH = forward (+1 count)
    B rises → A is LOW  = reverse (-1 count)

Both A and B interrupts are used (2x resolution) giving cleaner
velocity estimates and reliable direction detection at low speed.
==============================================================================
"""

from machine import Pin, PWM
import utime
import ujson
import sys
import select

# ============================================================
# TUNING CONSTANTS  ← adjust these for your specific hardware
# ============================================================
ENCODER_CPR   = 1440    # Encoder counts per wheel revolution
                        # Common values: 48, 64, 360, 1440 — check datasheet
MAX_RPM       = 150     # Motor max RPM under load — check motor spec
MAX_CPS       = ENCODER_CPR * MAX_RPM / 60.0   # Max counts per second

PWM_FREQ      = 20_000  # 20 kHz — above audible range, smooth operation
PWM_MAX       = 65535   # Pico 16-bit PWM resolution

CMD_TIMEOUT_MS = 500    # Stop motors if no Twist command within this period
LOOP_MS        = 20     # Control loop period = 50 Hz
TELEM_MS       = 50     # Telemetry transmit period = 20 Hz

# PID gains — tune with wheels off ground, then on surface
# Increase KP until wheels track target speed, add KI to remove steady error,
# add small KD to reduce overshoot. Typical starting point below.
PID_KP = 0.40
PID_KI = 0.08
PID_KD = 0.005

# ============================================================
# PIN SETUP — Motors
# ============================================================
FL_PHASE  = Pin(0, Pin.OUT)   # GP0
FL_ENABLE = PWM(Pin(1))       # GP1
FR_PHASE  = Pin(2, Pin.OUT)   # GP2
FR_ENABLE = PWM(Pin(3))       # GP3
RL_PHASE  = Pin(4, Pin.OUT)   # GP4
RL_ENABLE = PWM(Pin(5))       # GP5
RR_PHASE  = Pin(6, Pin.OUT)   # GP6
RR_ENABLE = PWM(Pin(7))       # GP7

# MOTORS list — indexed [FL=0, FR=1, RL=2, RR=3]
MOTORS = [
    (FL_PHASE, FL_ENABLE),
    (FR_PHASE, FR_ENABLE),
    (RL_PHASE, RL_ENABLE),
    (RR_PHASE, RR_ENABLE),
]

# MOTOR_INVERTED — per-motor phase inversion.
# All four motors currently have M+/M- reversed at the DRV8835 output
# side (harness wiring mistake, confirmed uniform across all four).
# This is corrected here, at the phase-logic level in set_motor(),
# NOT by touching GPIO pin assignments and NOT in mecanum_ik(). If
# future bench testing shows only some wheels are affected, flip only
# the relevant entries below — same pattern as the encoder _rev variants.
MOTOR_INVERTED = [True, True, True, True]   # [FL, FR, RL, RR]

# Initialize all PWM channels
for _, pwm in MOTORS:
    pwm.freq(PWM_FREQ)
    pwm.duty_u16(0)

# ============================================================
# PIN SETUP — Encoders
# ============================================================
ENC_FL_A = Pin(8,  Pin.IN, Pin.PULL_UP)
ENC_FL_B = Pin(9,  Pin.IN, Pin.PULL_UP)
ENC_FR_A = Pin(10, Pin.IN, Pin.PULL_UP)
ENC_FR_B = Pin(11, Pin.IN, Pin.PULL_UP)
ENC_RL_A = Pin(12, Pin.IN, Pin.PULL_UP)
ENC_RL_B = Pin(13, Pin.IN, Pin.PULL_UP)
ENC_RR_A = Pin(14, Pin.IN, Pin.PULL_UP)
ENC_RR_B = Pin(15, Pin.IN, Pin.PULL_UP)

# ============================================================
# ENCODER INTERRUPT HANDLERS
# ============================================================
# enc_counts is a plain list — IRQ handlers read/write it directly.
# MicroPython IRQs preempt the main loop, so a snapshot copy (counts[:])
# is used in the main loop to avoid a torn read mid-update.
enc_counts = [0, 0, 0, 0]   # [FL, FR, RL, RR]  signed, unbounded

def make_irq_a(idx, pin_b):
    """Rising edge on channel A.  B low → forward, B high → reverse."""
    def _irq(pin):
        if pin_b.value():
            enc_counts[idx] -= 1
        else:
            enc_counts[idx] += 1
    return _irq

def make_irq_b(idx, pin_a):
    """Rising edge on channel B.  A high → forward, A low → reverse."""
    def _irq(pin):
        if pin_a.value():
            enc_counts[idx] += 1
        else:
            enc_counts[idx] -= 1
    return _irq

# Attach interrupts — both A and B channels for 2x decode
ENC_FL_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(0, ENC_FL_B))
ENC_FL_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(0, ENC_FL_A))
ENC_FR_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(1, ENC_FR_B))
ENC_FR_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(1, ENC_FR_A))
ENC_RL_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(2, ENC_RL_B))
ENC_RL_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(2, ENC_RL_A))
ENC_RR_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(3, ENC_RR_B))
ENC_RR_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(3, ENC_RR_A))

# ============================================================
# MOTOR DRIVE
# ============================================================
def set_motor(phase_pin, pwm_pin, speed, inverted=False):
    """
    Drive one motor.
    speed:    float -1.0 (full reverse) to +1.0 (full forward), 0 = coast
    inverted: True if this motor's leads are physically reversed at the
              DRV8835 output (see MOTOR_INVERTED). Flips forward/reverse
              sense only for this channel — magnitude/PWM is untouched.
    """
    speed = max(-1.0, min(1.0, speed))
    forward = speed >= 0
    if inverted:
        forward = not forward
    phase_pin.value(1 if forward else 0)
    pwm_pin.duty_u16(int(abs(speed) * PWM_MAX))

def stop_all():
    for phase, pwm in MOTORS:
        phase.value(0)
        pwm.duty_u16(0)

# ============================================================
# MECANUM INVERSE KINEMATICS
# ============================================================
def mecanum_ik(vx, vy, omega):
    """
    Convert desired robot body velocity to individual wheel speeds.

    Args:
        vx:    forward / backward  (-1.0 to +1.0)
        vy:    strafe right / left (-1.0 to +1.0, positive = right)
        omega: yaw clockwise / CCW (-1.0 to +1.0, positive = CW)

    Returns:
        Tuple (fl, fr, rl, rr) of normalized wheel speeds in [-1.0, +1.0].

    Wheel speed derivation (standard Mecanum, 45° roller angle):
        FL =  Vx - Vy - omega
        FR =  Vx + Vy + omega
        RL =  Vx + Vy - omega
        RR =  Vx - Vy + omega

    The normalisation step ensures no wheel is commanded above ±1.0
    while preserving the ratio between wheels (direction is maintained).
    """
    fl =  vx - vy - omega
    fr =  vx + vy + omega
    rl =  vx + vy - omega
    rr =  vx - vy + omega

    peak = max(abs(fl), abs(fr), abs(rl), abs(rr), 1.0)
    return fl / peak, fr / peak, rl / peak, rr / peak

# ============================================================
# PID CONTROLLER
# ============================================================
class PID:
    """Velocity PID with anti-windup integral clamp."""

    def __init__(self, kp, ki, kd, max_out=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out  = max_out
        self.integral = 0.0
        self.prev_err = 0.0
        self.prev_us  = utime.ticks_us()

    def compute(self, setpoint, measured):
        now = utime.ticks_us()
        dt  = utime.ticks_diff(now, self.prev_us) / 1_000_000.0
        if dt < 0.001:          # guard against zero / negative dt
            return 0.0

        error = setpoint - measured

        self.integral += error * dt
        # Anti-windup: clamp integral contribution
        self.integral = max(-self.max_out, min(self.max_out, self.integral))

        derivative = (error - self.prev_err) / dt

        output = (self.kp * error +
                  self.ki * self.integral +
                  self.kd * derivative)

        self.prev_err = error
        self.prev_us  = now
        return max(-self.max_out, min(self.max_out, output))

    def reset(self):
        self.integral = 0.0
        self.prev_err = 0.0
        self.prev_us  = utime.ticks_us()

# One PID instance per wheel
pids = [PID(PID_KP, PID_KI, PID_KD) for _ in range(4)]

# ============================================================
# WHEEL VELOCITY MEASUREMENT
# ============================================================
_last_counts = [0, 0, 0, 0]
_last_vel_us = utime.ticks_us()
wheel_vel    = [0.0, 0.0, 0.0, 0.0]   # counts per second, signed

def update_velocities():
    """Called every loop tick. Computes counts/sec for each wheel."""
    global _last_counts, _last_vel_us, wheel_vel
    now = utime.ticks_us()
    dt  = utime.ticks_diff(now, _last_vel_us) / 1_000_000.0
    if dt < 0.005:
        return                  # too soon — wait for meaningful dt
    snap = enc_counts[:]        # snapshot to avoid torn read
    for i in range(4):
        wheel_vel[i] = (snap[i] - _last_counts[i]) / dt
        _last_counts[i] = snap[i]
    _last_vel_us = now

# ============================================================
# SERIAL COMMUNICATION  (JSON lines over USB CDC)
# ============================================================
_serial_buf  = ""
target       = [0.0, 0.0, 0.0]   # [vx, vy, omega] — written by serial reader
last_cmd_ms  = 0                  # ticks_ms of most recent valid Twist

def read_serial():
    """Non-blocking read — assembles one JSON line per call cycle."""
    global _serial_buf, target, last_cmd_ms
    # select with timeout=0 returns immediately if no data
    if not select.select([sys.stdin], [], [], 0)[0]:
        return
    ch = sys.stdin.read(1)
    if ch == '\n':
        line = _serial_buf.strip()
        _serial_buf = ""
        if line:
            try:
                msg = ujson.loads(line)
                if msg.get('type') == 'twist':
                    target[0] = float(msg.get('vx',    0.0))
                    target[1] = float(msg.get('vy',    0.0))
                    target[2] = float(msg.get('omega', 0.0))
                    last_cmd_ms = utime.ticks_ms()
            except Exception:
                pass    # malformed JSON — silently discard
    else:
        _serial_buf += ch

def send_telemetry():
    """
    Transmit odometry snapshot to RPi5.
    ROS2 bridge node on RPi5 parses this and publishes /odom.
    Fields:
        enc  — raw cumulative encoder counts [FL, FR, RL, RR]
        vel  — wheel velocity in counts/sec   [FL, FR, RL, RR]
        ms   — Pico timestamp (ticks_ms) for latency tracking
    """
    payload = ujson.dumps({
        'type': 'odom',
        'enc' : enc_counts[:],
        'vel' : [round(v, 2) for v in wheel_vel],
        'ms'  : utime.ticks_ms(),
    })
    sys.stdout.write(payload + '\n')

# ============================================================
# STATUS LED
# ============================================================
LED = Pin(25, Pin.OUT)

# ============================================================
# MAIN CONTROL LOOP
# ============================================================
sys.stdout.write('{"type":"info","msg":"Mecanum controller ready"}\n')

last_telem_ms = utime.ticks_ms()

while True:
    now_ms = utime.ticks_ms()

    # --- 1. Receive commands from RPi5 ----------------------
    read_serial()

    # --- 2. Safety: stop if RPi5 has gone silent ------------
    if utime.ticks_diff(now_ms, last_cmd_ms) > CMD_TIMEOUT_MS:
        target[0] = target[1] = target[2] = 0.0
        for pid in pids:
            pid.reset()

    # --- 3. Measure current wheel velocities ----------------
    update_velocities()

    # --- 4. Inverse kinematics → target wheel speeds --------
    ik = mecanum_ik(target[0], target[1], target[2])
    targets_cps = [v * MAX_CPS for v in ik]

    # --- 5. PID: velocity error → motor output --------------
    outputs = [
        pids[i].compute(targets_cps[i], wheel_vel[i])
        for i in range(4)
    ]

    # --- 6. Drive motors ------------------------------------
    for i, (phase, pwm) in enumerate(MOTORS):
        set_motor(phase, pwm, outputs[i], inverted=MOTOR_INVERTED[i])

    # --- 7. Send telemetry at 20 Hz -------------------------
    if utime.ticks_diff(now_ms, last_telem_ms) >= TELEM_MS:
        send_telemetry()
        last_telem_ms = now_ms
        LED.toggle()   # heartbeat — blinks at 10 Hz during normal operation

    utime.sleep_ms(LOOP_MS)
