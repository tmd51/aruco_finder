"""
main.py - Production motor control firmware for aruco_finder Pico
Auto-runs on boot. Rebuilt fresh (Aug 2026) for: new Pico + new TB6612FNG
driver boards. Replaces all prior pico_motor_control.py Pico-side versions.

Serial protocol (matches RPi5-side pico_motor_control.py):
  IN  : {"type":"twist","vx":<float>,"vy":<float>,"omega":<float>}\\n
        sent continuously (~20Hz from RPi5) -- zero command IS the stop signal
  OUT : {"type":"odom","ms":..,"enc":[..],"rpm":[..],"vel":[..],
         "pwm_pct":[..],"loop_ms":[min,max,avg]}\\n

CRITICAL RULES (do not violate without explicit instruction):
  - Serial reader uses read(1) char-by-char, NEVER readline()
    (readline() blocks the MicroPython loop)
  - Mecanum IK is the standard formula, NO sign patches on outputs:
        fl = vx - vy - omega
        fr = vx + vy + omega
        rl = vx + vy - omega
        rr = vx - vy + omega
    Any wheel spinning the wrong way gets fixed in ENCODER_REVERSED / motor
    wiring / pin assignment below -- never by altering these four lines.
  - CMD_TIMEOUT_MS = 500 (safety stop if no command received in time)
"""

from machine import Pin, PWM
import utime
import sys
import select
import ujson as json

# ============================================================
# CONFIG -- open items to confirm/calibrate on this hardware
# ============================================================
CMD_TIMEOUT_MS = 500
LOOP_HZ = 50                  # main control loop rate
ODOM_HZ = 15                  # odometry publish rate (~matches prior ~66ms cadence)
COUNTS_PER_REV = 1200          # TODO: confirm actual encoder CPR on new hardware
MAX_DUTY = 65535
PWM_FREQ = 20000

# Per-wheel encoder direction correction. Confirmed via hand-spin bench test
# (Aug 2026, new motors/Pico): turning each wheel CW (viewed from outside the
# chassis, looking in) gave a NEGATIVE count on all four wheels. But CW means
# FORWARD on the right side (FR/RR) and REVERSE on the left side (FL/RL), due
# to mirrored motor mounting -- so as-wired, "forward" reads negative on the
# right and positive on the left. Reversing FR/RR normalizes all four wheels
# to "positive count = this wheel moved the robot forward."
# Fix direction issues HERE, never in mecanum_ik().
ENCODER_REVERSED = [False, True, False, True]   # [FL, FR, RL, RR]

# ============================================================
# PIN SETUP -- Shared STBY (both TB6612FNG boards)
# ============================================================
STBY = Pin(6, Pin.OUT)
STBY.value(0)

# ============================================================
# PIN SETUP -- Motors (TB6612FNG: PWM + AIN1/AIN2 per channel)
# ============================================================
FL_PWM = PWM(Pin(0));  FL_IN1 = Pin(1, Pin.OUT);  FL_IN2 = Pin(2, Pin.OUT)
FR_PWM = PWM(Pin(3));  FR_IN1 = Pin(4, Pin.OUT);  FR_IN2 = Pin(5, Pin.OUT)
RL_PWM = PWM(Pin(7));  RL_IN1 = Pin(16, Pin.OUT); RL_IN2 = Pin(17, Pin.OUT)
RR_PWM = PWM(Pin(18)); RR_IN1 = Pin(19, Pin.OUT); RR_IN2 = Pin(20, Pin.OUT)

MOTORS = [
    (FL_PWM, FL_IN1, FL_IN2),   # idx 0 = FL
    (FR_PWM, FR_IN1, FR_IN2),   # idx 1 = FR
    (RL_PWM, RL_IN1, RL_IN2),   # idx 2 = RL
    (RR_PWM, RR_IN1, RR_IN2),   # idx 3 = RR
]
for pwm, _, _ in MOTORS:
    pwm.freq(PWM_FREQ)
    pwm.duty_u16(0)

def set_motor(idx, signed_duty):
    """signed_duty in [-1.0, 1.0]"""
    pwm, in1, in2 = MOTORS[idx]
    if signed_duty > 0:
        in1.value(1); in2.value(0)
    elif signed_duty < 0:
        in1.value(0); in2.value(1)
    else:
        in1.value(0); in2.value(0)
    pwm.duty_u16(int(min(abs(signed_duty), 1.0) * MAX_DUTY))

def stop_all_motors():
    for i in range(4):
        set_motor(i, 0.0)
    STBY.value(0)

# ============================================================
# PIN SETUP -- Encoders (IRQ-based, unchanged from confirmed hardware)
# ============================================================
ENC_PINS = [(8, 9), (10, 11), (12, 13), (14, 15)]   # [FL, FR, RL, RR] (A, B)

enc_a = [Pin(a, Pin.IN, Pin.PULL_UP) for a, b in ENC_PINS]
enc_b = [Pin(b, Pin.IN, Pin.PULL_UP) for a, b in ENC_PINS]
enc_counts = [0, 0, 0, 0]

def make_irq_a(idx, pin_b):
    rev = ENCODER_REVERSED[idx]
    def _irq(pin):
        fwd = not pin_b.value()
        if rev:
            fwd = not fwd
        enc_counts[idx] += 1 if fwd else -1
    return _irq

def make_irq_b(idx, pin_a):
    rev = ENCODER_REVERSED[idx]
    def _irq(pin):
        fwd = pin_a.value()
        if rev:
            fwd = not fwd
        enc_counts[idx] += 1 if fwd else -1
    return _irq

for idx in range(4):
    enc_a[idx].irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(idx, enc_b[idx]))
    enc_b[idx].irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(idx, enc_a[idx]))

# ============================================================
# LED
# ============================================================
LED = Pin(25, Pin.OUT)

# ============================================================
# SERIAL READER -- char-by-char, NEVER readline()
# ============================================================
_rx_buf = ""

def poll_serial_lines():
    global _rx_buf
    while select.select([sys.stdin], [], [], 0)[0]:
        ch = sys.stdin.read(1)
        if ch == "\n":
            line, _rx_buf = _rx_buf, ""
            yield line
        else:
            _rx_buf += ch

# ============================================================
# MECANUM IK -- standard formula, NO sign patches on outputs
# ============================================================
def mecanum_ik(vx, vy, omega):
    fl = vx - vy - omega
    fr = vx + vy + omega
    rl = vx + vy - omega
    rr = vx - vy + omega
    # scale down only if combined command exceeds full duty -- not a sign
    # patch, just headroom protection so no wheel silently clips
    m = max(1.0, abs(fl), abs(fr), abs(rl), abs(rr))
    return [fl / m, fr / m, rl / m, rr / m]

# ============================================================
# MAIN LOOP
# ============================================================
loop_period_ms = int(1000 / LOOP_HZ)
odom_period_ms = int(1000 / ODOM_HZ)

last_cmd_ms = utime.ticks_ms()
last_odom_ms = utime.ticks_ms()
last_enc = [0, 0, 0, 0]
loop_ms_samples = []

vx = vy = omega = 0.0
last_wheel_cmd = [0.0, 0.0, 0.0, 0.0]

FIRMWARE_ID = "TB6612FNG-rewrite-2026-08-A"
print("main.py ready. FIRMWARE_ID=" + FIRMWARE_ID)

while True:
    loop_start = utime.ticks_ms()

    # --- serial in ---
    for line in poll_serial_lines():
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
            if msg.get("type") == "twist":
                vx = float(msg.get("vx", 0.0))
                vy = float(msg.get("vy", 0.0))
                omega = float(msg.get("omega", 0.0))
                last_cmd_ms = utime.ticks_ms()
        except Exception:
            pass   # malformed line -- ignore, keep the loop alive

    # --- safety timeout ---
    if utime.ticks_diff(utime.ticks_ms(), last_cmd_ms) > CMD_TIMEOUT_MS:
        vx = vy = omega = 0.0

    # --- drive ---
    wheel_cmd = mecanum_ik(vx, vy, omega)
    STBY.value(1 if any(wheel_cmd) else 0)
    for i in range(4):
        set_motor(i, wheel_cmd[i])
    last_wheel_cmd = wheel_cmd

    # --- odometry publish ---
    now = utime.ticks_ms()
    if utime.ticks_diff(now, last_odom_ms) >= odom_period_ms:
        dt_s = utime.ticks_diff(now, last_odom_ms) / 1000.0
        if dt_s <= 0:
            dt_s = odom_period_ms / 1000.0

        enc_snapshot = enc_counts[:]
        deltas = [enc_snapshot[i] - last_enc[i] for i in range(4)]
        last_enc = enc_snapshot

        rpm = [(d / COUNTS_PER_REV) / (dt_s / 60.0) for d in deltas]
        vel = [d / dt_s for d in deltas]   # counts/sec -- placeholder until wheel geometry calibrated
        pwm_pct = [wc * 100.0 for wc in last_wheel_cmd]

        loop_ms_now = utime.ticks_diff(utime.ticks_ms(), loop_start)
        loop_ms_samples.append(loop_ms_now)
        if len(loop_ms_samples) > 20:
            loop_ms_samples.pop(0)

        odom = {
            "type": "odom",
            "ms": now,
            "enc": enc_snapshot,
            "rpm": [round(r, 2) for r in rpm],
            "vel": [round(v, 2) for v in vel],
            "pwm_pct": [round(p, 1) for p in pwm_pct],
            "loop_ms": [min(loop_ms_samples), max(loop_ms_samples),
                        round(sum(loop_ms_samples) / len(loop_ms_samples), 1)],
        }
        print(json.dumps(odom))
        last_odom_ms = now
        LED.toggle()

    # --- loop pacing ---
    elapsed = utime.ticks_diff(utime.ticks_ms(), loop_start)
    sleep_ms = loop_period_ms - elapsed
    if sleep_ms > 0:
        utime.sleep_ms(sleep_ms)
