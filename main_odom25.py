"""
main.py - Production motor control firmware for aruco_finder Pico
Auto-runs on boot. PHASE 5 REWRITE (Aug 2026): replaces the IRQ-based
encoder system with the validated full-4x PIO quadrature decoder from
Phases 2-4 (pio_quad_test.py, pio_quad4x_test.py, four_wheel_drive_pio_test.py).
Everything else (motor drive, IK, serial protocol, safety timeout) is
UNCHANGED from the prior IRQ-based version.

Serial protocol (matches RPi5-side pico_motor_control.py):
  IN  : {"type":"twist","vx":<float>,"vy":<float>,"omega":<float>}\n
        sent continuously (~20Hz from RPi5) -- zero command IS the stop signal
  OUT : {"type":"odom","ms":..,"enc":[..],"rpm":[..],"vel":[..],
         "pwm_pct":[..],"loop_ms":[min,max,avg]}\n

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

PIO ENCODER NOTES (Phase 5):
  - Full 4x quadrature decode: PIO continuously polls both A,B pins and
    pushes the 2-bit state ONLY when it changes (catches every real
    transition -- both edges of both channels). BLOCKING push applies
    backpressure instead of silently dropping data if Python falls behind
    (this was a real bug found and fixed during Phase 3 bench testing --
    blocking only stalls the PIO hardware waiting for room, it does NOT
    block the Python main loop).
  - ENCODER_REVERSED here uses PIO-SPECIFIC validated values, which are
    NOT the same as the old IRQ system's values -- the two decode
    mechanisms have opposite raw sign conventions for identical physical
    rotation. Confirmed via four_wheel_drive_pio_test.py real driven tests.
  - COUNTS_PER_REV is ~2x the old IRQ-era value, since full 4x counts
    roughly double the transitions per revolution compared to the old
    "informally 1x" system (which was actually already 2x, since it
    counted both A-rising and B-rising edges).
  - Invalid/noisy transitions (electrical noise, confirmed to scale with
    motor current) are safely no-op'd (contribute 0 to the count) rather
    than corrupting position -- small filter capacitors on all 8 encoder
    GPIO pins reduced this from a few percent to well under 0.1% at full
    duty under real simultaneous 4-wheel load (Aug 2026 validation).
"""

from machine import Pin, PWM
import rp2
import utime
import sys
import select
import ujson as json

# ============================================================
# CONFIG
# ============================================================
CMD_TIMEOUT_MS = 500
LOOP_HZ = 50                  # main control loop rate
ODOM_HZ = 25                  # odometry publish rate. Was 15, which the 50 Hz loop
                              # quantised to ~13 Hz (70/90 ms gaps) -- too few samples
                              # to fit acceleration on Run 1's ramp. 25 Hz = exactly
                              # every 2nd loop at LOOP_HZ 50, on a fixed schedule below.
COUNTS_PER_REV = 2514          # Measured (Aug 2026): full-4x PIO decoder, avg of
                                # FL 2542.8, FR 2491.2, RL 2496.2, RR 2527.5 counts/rev
                                # (~2x the old IRQ-era value of 1259, as expected --
                                # full 4x counts roughly double the old "1x" system,
                                # which was actually already 2x under the hood)
MAX_DUTY = 65535
PWM_FREQ = 20000

# Per-wheel MOTOR drive polarity correction (mirrored motor mounting).
# Unaffected by the encoder rewrite -- same physical motors/wiring.
MOTOR_REVERSED = [True, False, True, False]   # [FL, FR, RL, RR]

# Per-wheel encoder direction correction -- PIO-SPECIFIC values, confirmed
# via four_wheel_drive_pio_test.py real driven tests (Aug 2026). NOTE: this
# is DIFFERENT from the old IRQ system's ENCODER_REVERSED -- the full-4x
# PIO decode and the old IRQ decode have opposite raw sign conventions for
# the same physical rotation. Do not copy IRQ-era values here.
# Fix direction issues HERE, never in mecanum_ik().
ENCODER_REVERSED = [True, False, True, False]   # [FL, FR, RL, RR]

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
    if MOTOR_REVERSED[idx]:
        signed_duty = -signed_duty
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
# PIO -- FULL 4x quadrature decoder (Phase-3/4-validated).
# Continuously polls both A,B pins and pushes the 2-bit state ONLY when
# it changes. BLOCKING push -- see module docstring for why.
# ============================================================
ENC_PINS = [(8, 9), (10, 11), (12, 13), (14, 15)]   # [FL, FR, RL, RR] (A, B)

@rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_LEFT)
def quad_4x():
    wrap_target()
    label("poll")
    in_(pins, 2)             # sample A,B -> ISR (bit0=A, bit1=B)
    mov(x, isr)               # x = current 2-bit sample
    mov(isr, null)            # clear ISR for next use
    jmp(x_not_y, "changed")   # if sample changed since last push, handle it
    jmp("poll")
    label("changed")
    mov(y, x)                  # remember this as the new "last pushed" value
    in_(x, 2)                   # shift x's low 2 bits into the (clear) ISR
    push()                     # BLOCKING -- see module docstring
    wrap()

# Standard quadrature direction table, indexed by (prev_state<<2)|new_state.
# State = (B<<1)|A. +1/-1 = valid step. 0 = no change or invalid/missed step
# (electrical noise) -- safely contributes 0, never corrupts the count.
QTABLE = [0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0]

sms = []
prev_state = [0, 0, 0, 0]
first_seen = [True, True, True, True]

for idx, (a_num, b_num) in enumerate(ENC_PINS):
    pin_a = Pin(a_num, Pin.IN, Pin.PULL_UP)
    pin_b = Pin(b_num, Pin.IN, Pin.PULL_UP)   # PULL_UP config only -- PIO reads raw GPIO
    sm = rp2.StateMachine(
        idx,               # SM 0-3, one per wheel
        quad_4x,
        freq=2_000_000,
        in_base=pin_a,     # pins sampled by in_(pins, 2): must be A then B consecutively
    )
    sm.active(1)
    sms.append(sm)

enc_counts = [0, 0, 0, 0]   # [FL, FR, RL, RR] -- signed, unbounded, POSITIVE = forward

def drain_pio():
    """Pull all pending transitions off every wheel's PIO FIFO, decode
    direction via the quadrature lookup table, apply sign correction.
    Called every main-loop iteration regardless of commanded motion."""
    for idx, sm in enumerate(sms):
        while sm.rx_fifo():
            raw = sm.get() & 0b11
            if first_seen[idx]:
                prev_state[idx] = raw
                first_seen[idx] = False
                continue
            table_idx = (prev_state[idx] << 2) | raw
            step = QTABLE[table_idx]   # 0 for invalid/noisy transitions -- safe no-op
            if ENCODER_REVERSED[idx]:
                step = -step
            enc_counts[idx] += step
            prev_state[idx] = raw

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
last_odom_ms = utime.ticks_ms()   # schedule slot (advances by a fixed period)
last_snap_ms = last_odom_ms       # time of the last snapshot actually SENT (for dt)
last_enc = [0, 0, 0, 0]
odom_drops = 0                    # lines skipped because the USB TX buffer was full

# Non-blocking odom write. If the host stops reading, the CDC TX buffer fills
# and a plain print() blocks the whole loop (the 20 Sep wedge). Instead: only
# write when stdout reports writable, otherwise DROP the line and carry on --
# same principle as push(noblock) on the PIO FIFO.
# If this MicroPython build does not report POLLOUT on stdout, poll(0) always
# returns [] and NO odom arrives at all -- obvious on the first test.
_out_poll = select.poll()
_out_poll.register(sys.stdout, select.POLLOUT)

def try_write(s):
    if _out_poll.poll(0):
        sys.stdout.write(s)
        return True
    return False
loop_ms_samples = []

vx = vy = omega = 0.0
last_wheel_cmd = [0.0, 0.0, 0.0, 0.0]

FIRMWARE_ID = "TB6612FNG-PIO4x-2026-09-odom25-nb"
print("main.py ready. FIRMWARE_ID=" + FIRMWARE_ID)

while True:
    loop_start = utime.ticks_ms()

    drain_pio()   # decode all four wheels' encoders every iteration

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
        # fixed schedule: advance by one period so loop jitter doesn't stretch
        # the cadence; resync if we fell more than a period behind
        last_odom_ms = utime.ticks_add(last_odom_ms, odom_period_ms)
        if utime.ticks_diff(now, last_odom_ms) >= odom_period_ms:
            last_odom_ms = now

        dt_s = utime.ticks_diff(now, last_snap_ms) / 1000.0
        if dt_s <= 0:
            dt_s = odom_period_ms / 1000.0

        enc_snapshot = enc_counts[:]
        deltas = [enc_snapshot[i] - last_enc[i] for i in range(4)]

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
            "drops": odom_drops,
        }
        if try_write(json.dumps(odom) + "\n"):
            # only advance the delta baseline when the line actually went out,
            # so the next line's deltas/dt cover any dropped interval
            last_enc = enc_snapshot
            last_snap_ms = now
        else:
            odom_drops += 1
        LED.toggle()   # toggles even when dropping: blinking LED = loop alive

    # --- loop pacing ---
    elapsed = utime.ticks_diff(utime.ticks_ms(), loop_start)
    sleep_ms = loop_period_ms - elapsed
    if sleep_ms > 0:
        utime.sleep_ms(sleep_ms)
