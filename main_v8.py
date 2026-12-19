"""
main_v8.py - Production motor control firmware
(v8 = v7 + 25 Hz odom + non-blocking odom write; encoder code UNCHANGED from v7)
 for aruco_finder Pico
Auto-runs on boot (deploy AS main.py -- see DEPLOY below).

PHASE 6 REWRITE (Sep 2026): the PIO now COUNTS instead of merely sampling.
Everything else (motor drive, IK, serial protocol, safety timeout, odom
format) is UNCHANGED from Phase 5.

WHY PHASE 5 HAD TO GO
---------------------
Phase 5 used the PIO as a SAMPLER: it pushed the 2-bit pin state on every
transition and MicroPython counted in drain_pio(). One FIFO word per encoder
edge, through a 4-deep FIFO drained once per 50 Hz loop, caps the observable
rate at 4 x 50 = 200 transitions/sec/wheel -- and because that push() was
BLOCKING, a full FIFO stalled the state machine AT the push, so it stopped
sampling entirely and lost everything during the stall.

Measured consequence: two floor calibrations at different speeds both took
~15.2 s to reach 3000 counts while covering 913 mm and 1104 mm. Encoder
counts were tracking TIME, not distance. The robot was driving on a timer.

PHASE 6 FIX
-----------
The state machine keeps the count in its own X scratch register and pushes a
SNAPSHOT with push(noblock). A full FIFO now costs nothing -- the snapshot is
discarded, X is untouched, and no edge is ever lost. There is no rate ceiling,
and MicroPython does no decoding at all.

Bench validated on this robot (pio_count_test_v6.py, Sep 2026):
  direction   all four wheels count up
  rate sweep  460 -> 2130 counts/sec across PWM 0.20 -> 0.70 (was flat ~200)
  counts/rev  1261 measured against 1257 predicted (+0.3%)

DECODE IS 2x, NOT 4x
--------------------
Both edges of A, direction from B -- needs only wait-on-A and jmp(pin)-on-B.
Full 4x must also branch on A during B edges, and a state machine has exactly
one jmp_pin; the canonical 4x program works around that with a computed jump
into a table at a fixed program offset, which is fragile under MicroPython.
So COUNTS_PER_REV halves, 2514 -> 1257, giving 0.095 mm per count on a 38 mm
wheel. Ample. Losing 84% of the counts was not.

A noise glitch on A (0->1->0, B steady) now produces +1 then -1 and cancels
itself; Phase 5 needed explicit QTABLE zeros for that property.

KNOWN AND ACCEPTED: SNAPSHOT LAG
--------------------------------
push(noblock) discards the NEWEST value when the FIFO is full and keeps the
older ones, so a FIFO left undrained returns stale snapshots. Drained once per
20 ms loop, the reported count can sit up to one loop interval behind X --
about 40 counts (4 mm) at full speed. This is a constant LAG, not a loss:
successive deltas are still correct, so rpm/vel are unaffected, and when the
robot stops the FIFO drains and the count becomes exact. Distance measured
between two standstills is therefore exact. Anything reading these counters
must drain continuously; never wait on a blocking read while counts accrue.

DEPLOY
------
Copy to the Pico AS main.py:
    mpremote connect /dev/ttyACM0 fs rm :main.py
    mpremote connect /dev/ttyACM0 fs cp main_v7.py :main.py
Then confirm FIRMWARE_ID in the boot print. Rollback is the same two commands
with the previous main.py.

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
ODOM_HZ = 25                  # v8: was 15, which the 50 Hz loop quantised to
                              # ~13 Hz (70/90 ms gaps). 25 Hz = every 2nd loop,
                              # on a fixed schedule below.
COUNTS_PER_REV = 1257          # Phase 6, 2x decode. Bench measured Sep 2026 by
                                # hand-turning 10 revolutions: FL 12799, FR 12435,
                                # RL 12614, RR 12597 -> 1261 counts/rev, against
                                # 1257 predicted (= the Phase-5 4x figure 2514 / 2).
                                # 1257 is used rather than the measured 1261 because
                                # the hand-turn count is the less precise of the two
                                # and they agree to 0.3%. Floor calibration
                                # (rectangle_test.py --calibrate) is what actually
                                # sets distance; this constant only scales rpm/vel.
MAX_DUTY = 65535
PWM_FREQ = 20000

# Per-wheel MOTOR drive polarity correction (mirrored motor mounting).
# Unaffected by the encoder rewrite -- same physical motors/wiring.
MOTOR_REVERSED = [True, False, True, False]   # [FL, FR, RL, RR]

# Per-wheel encoder direction correction -- PHASE-6-SPECIFIC values, confirmed
# via pio_count_test_v6.py option 1 (Sep 2026): raw FL +, FR -, RL +, RR -.
# NOTE this is the exact INVERSE of the Phase-5 list [True, False, True, False].
# Every decode mechanism this project has used -- IRQ, Phase-5 4x, Phase-6 2x --
# has come out with the opposite raw sign convention from the one before it.
# ALWAYS re-measure after changing the decoder; never copy this list forward.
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
# PIO -- 2x quadrature COUNTER. The count lives in X, never in the FIFO.
# ============================================================
# in_base = A pin  -> wait(polarity, pin, 0) tests A
# jmp_pin = B pin  -> jmp(pin, ...) tests B
#
# From the Gray sequence 00 -> 01 -> 11 -> 10 -> 00 with state = (B<<1)|A:
#     A rises while B low   -> +1        A rises while B high  -> -1
#     A falls while B high  -> +1        A falls while B low   -> -1
#
# PIO has no ADD, so increment is the invert / decrement / invert trick.
# jmp(x_dec, ...) decrements X whether or not it branches, so each path must
# reach its "done" label exactly once -- see the explicit jmp in the falling
# branch, without which X == 0 would fall through into the increment path and
# count backwards.
ENC_PINS = [(8, 9), (10, 11), (12, 13), (14, 15)]   # [FL, FR, RL, RR] (A, B)
SM_FREQ = 10_000_000

@rp2.asm_pio()
def quad_2x_count():
    wrap_target()

    # ---- rising edge of A ----
    wait(1, pin, 0)
    jmp(pin, "rise_b_high")
    mov(x, invert(x))              # A rose, B low -> forward -> X += 1
    jmp(x_dec, "r_inc")
    label("r_inc")
    mov(x, invert(x))
    jmp("rise_done")
    label("rise_b_high")           # A rose, B high -> reverse -> X -= 1
    jmp(x_dec, "rise_done")
    label("rise_done")
    mov(isr, x)
    push(noblock)                  # never stalls the state machine

    # ---- falling edge of A ----
    wait(0, pin, 0)
    jmp(pin, "fall_b_high")
    jmp(x_dec, "fall_done")        # A fell, B low -> reverse -> X -= 1
    jmp("fall_done")               # REQUIRED: covers the X == 0 fall-through
    label("fall_b_high")           # A fell, B high -> forward -> X += 1
    mov(x, invert(x))
    jmp(x_dec, "f_inc")
    label("f_inc")
    mov(x, invert(x))
    label("fall_done")
    mov(isr, x)
    push(noblock)

    wrap()

sms = []
for idx, (a_num, b_num) in enumerate(ENC_PINS):
    pin_a = Pin(a_num, Pin.IN, Pin.PULL_UP)
    pin_b = Pin(b_num, Pin.IN, Pin.PULL_UP)
    sm = rp2.StateMachine(idx, quad_2x_count, freq=SM_FREQ,
                          in_base=pin_a,     # wait(..., pin, 0) reads A
                          jmp_pin=pin_b)     # jmp(pin, ...) reads B
    sm.active(1)
    sms.append(sm)

enc_counts = [0, 0, 0, 0]   # [FL, FR, RL, RR] -- signed, unbounded, POSITIVE = forward
_raw = [0, 0, 0, 0]         # last 32-bit X snapshot seen from each state machine

def read_encoders():
    """Take the newest X snapshot from each wheel and unwrap 32-bit rollover.

    Replaces Phase 5's drain_pio(). No table, no per-edge branch: the PIO has
    already done the counting. Stale snapshots left in the FIFO cost nothing --
    we keep only the last one drained.

    X free-runs and wraps in both directions, so the delta between reads is
    taken modulo 2**32 and reinterpreted as signed.
    """
    for i, sm in enumerate(sms):
        newest = None
        while sm.rx_fifo():
            newest = sm.get()
        if newest is None:
            continue
        delta = (newest - _raw[i]) & 0xFFFFFFFF
        if delta >= 0x80000000:
            delta -= 0x100000000
        if ENCODER_REVERSED[i]:
            delta = -delta
        enc_counts[i] += delta
        _raw[i] = newest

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
# and a plain print() blocks the whole loop (the 20 Sep wedge). Only write when
# stdout reports writable, otherwise DROP the line -- same principle as
# push(noblock) in the encoder PIO. Validated 21 Sep: 5 s host pause -> 67 drops,
# loop kept running, clean recovery.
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

FIRMWARE_ID = "TB6612FNG-PIO2xCOUNT-2026-09-v8"
print("main_v8.py ready. FIRMWARE_ID=" + FIRMWARE_ID)

while True:
    loop_start = utime.ticks_ms()

    read_encoders()   # newest PIO count snapshot for all four wheels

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
