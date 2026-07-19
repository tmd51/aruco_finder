"""
Single-Wheel Debug Firmware
============================
Purpose: isolate ONE Mecanum wheel at a time to ground-truth verify:
  - which GPIO channel maps to which physical wheel corner
  - whether commanding FORWARD actually produces forward wheel rotation
  - whether the encoder counts positive for the commanded direction

This firmware does NOT run Mecanum IK, PID, or accept Twist/JSON commands.
It drives exactly one motor channel at a time via direct serial keypress
and reports ONLY that channel's isolated encoder delta. All other motors
are held at zero the entire time.

Pin assignments are IDENTICAL to production main.py (GP0-7 motors,
GP8-15 encoders, GP25 LED). This firmware changes NO pin assignments —
only what gets driven and when. If you already manually corrected the
pin numbers on your end, edit the Pin(...) calls below to match before
flashing.

Serial protocol: single ASCII characters, no newline needed.
  '1'  select Front-Left  (FL)
  '2'  select Front-Right (FR)
  '3'  select Rear-Left   (RL)
  '4'  select Rear-Right  (RR)
  'f'  drive selected wheel FORWARD
  'b'  drive selected wheel REVERSE
  'x'  stop selected wheel, report encoder delta + sign
  'r'  reset all encoder counts to 0
  'q'  stop everything and quit

CRITICAL: serial reader uses read(1) char-by-char, NEVER readline()
(readline() blocks the MicroPython loop).
==============================================================================
"""

from machine import Pin, PWM
import utime
import sys
import select

# ============================================================
# PIN SETUP — Motors  (identical to production main.py)
# ============================================================
FL_PHASE  = Pin(0, Pin.OUT)
FL_ENABLE = PWM(Pin(1))
FR_PHASE  = Pin(2, Pin.OUT)
FR_ENABLE = PWM(Pin(3))
RL_PHASE  = Pin(6, Pin.OUT)
RL_ENABLE = PWM(Pin(7))
RR_PHASE  = Pin(4, Pin.OUT)
RR_ENABLE = PWM(Pin(5))

# NOTE (bench-confirmed 2026-07-09): RL/RR motor outputs were found
# physically cross-wired — commanding "RL" spun the real RR wheel and
# vice versa. Encoders were confirmed correctly matched to their own
# physical wheels (both read ZERO under the swap, consistent with the
# real wheel for that label not moving). Fix applied here at the pin-
# assignment level only: GP6/7 and GP4/5 swapped between the RL/RR
# labels. No change to encoder pins, IK formula, or FL/FR (confirmed
# correct via bench test — forward/reverse sign flips properly).

PWM_FREQ  = 20_000
PWM_MAX   = 65535
TEST_DUTY = 30000   # ~46% duty — enough to move reliably, gentle enough to hand-verify safely

for pwm in (FL_ENABLE, FR_ENABLE, RL_ENABLE, RR_ENABLE):
    pwm.freq(PWM_FREQ)
    pwm.duty_u16(0)

# WHEELS[idx] = (label, phase_pin, enable_pin, enc_a_gpio, enc_b_gpio)
WHEELS = [
    ("FL (Front-Left)",  FL_PHASE, FL_ENABLE, 8,  9),
    ("FR (Front-Right)", FR_PHASE, FR_ENABLE, 10, 11),
    ("RL (Rear-Left)",   RL_PHASE, RL_ENABLE, 12, 13),
    ("RR (Rear-Right)",  RR_PHASE, RR_ENABLE, 14, 15),
]

# ============================================================
# PIN SETUP — Encoders (all four wired up; only selected one is reported)
# ============================================================
enc_pins = {}
for _, _, _, a_num, b_num in WHEELS:
    enc_pins[a_num] = Pin(a_num, Pin.IN, Pin.PULL_UP)
    enc_pins[b_num] = Pin(b_num, Pin.IN, Pin.PULL_UP)

wheel_counts = [0, 0, 0, 0]   # [FL, FR, RL, RR] — signed, unbounded

def make_irq_a(idx, pin_b):
    def _irq(pin):
        if pin_b.value():
            wheel_counts[idx] -= 1
        else:
            wheel_counts[idx] += 1
    return _irq

def make_irq_b(idx, pin_a):
    def _irq(pin):
        if pin_a.value():
            wheel_counts[idx] += 1
        else:
            wheel_counts[idx] -= 1
    return _irq

# Reversed-polarity variants — use ONLY where bench testing has confirmed
# the motor spins the physically correct direction but the encoder count
# runs backward (A/B leads reversed at that specific encoder). Currently
# confirmed needed for RR only (2026-07-09 bench test): RR forward
# produced NEGATIVE encoder delta while the wheel visually spun forward,
# matching FL/FR/RL's forward rotation. FL, FR, RL all confirmed correct
# with the normal (non-reversed) handlers above — do not apply the
# reversed variant to them without a matching bench-confirmed reason.
def make_irq_a_rev(idx, pin_b):
    def _irq(pin):
        if pin_b.value():
            wheel_counts[idx] += 1
        else:
            wheel_counts[idx] -= 1
    return _irq

def make_irq_b_rev(idx, pin_a):
    def _irq(pin):
        if pin_a.value():
            wheel_counts[idx] -= 1
        else:
            wheel_counts[idx] += 1
    return _irq

# idx 3 = RR — use the reversed variant. idx 0,1,2 (FL, FR, RL) use normal.
IRQ_REVERSED = [False, False, False, True]   # [FL, FR, RL, RR]

for idx, (_, _, _, a_num, b_num) in enumerate(WHEELS):
    pin_a = enc_pins[a_num]
    pin_b = enc_pins[b_num]
    if IRQ_REVERSED[idx]:
        pin_a.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a_rev(idx, pin_b))
        pin_b.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b_rev(idx, pin_a))
    else:
        pin_a.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(idx, pin_b))
        pin_b.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(idx, pin_a))

# ============================================================
# STATUS LED
# ============================================================
LED = Pin(25, Pin.OUT)

# ============================================================
# MOTOR DRIVE (single channel at a time — all others always held at zero)
# ============================================================
def stop_all():
    for _, phase, enable, _, _ in WHEELS:
        phase.value(0)
        enable.duty_u16(0)

def drive(idx, forward):
    _, phase, enable, _, _ = WHEELS[idx]
    phase.value(1 if forward else 0)
    enable.duty_u16(TEST_DUTY)

# ============================================================
# SERIAL READER — char-by-char, NEVER readline()
# ============================================================
def read_char():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1)
    return None

# ============================================================
# MAIN LOOP
# ============================================================
selected        = 0      # default FL
active           = False
active_forward   = True
start_count      = 0

print("Single-Wheel Debug Firmware ready.")
print("1-4 select wheel | f=forward b=reverse x=stop | r=reset counts | q=quit")
print("Selected wheel: %s" % WHEELS[selected][0])

while True:
    ch = read_char()
    if ch:
        if ch in ('1', '2', '3', '4'):
            if active:
                stop_all()
                active = False
            selected = int(ch) - 1
            print("Selected wheel: %s" % WHEELS[selected][0])

        elif ch == 'f':
            start_count    = wheel_counts[selected]
            active_forward = True
            drive(selected, forward=True)
            active = True
            print("Testing wheel: %s | Desired rotation: FORWARD" % WHEELS[selected][0])

        elif ch == 'b':
            start_count    = wheel_counts[selected]
            active_forward = False
            drive(selected, forward=False)
            active = True
            print("Testing wheel: %s | Desired rotation: REVERSE" % WHEELS[selected][0])

        elif ch == 'x':
            stop_all()
            active = False
            delta = wheel_counts[selected] - start_count
            sign  = "POSITIVE" if delta > 0 else ("NEGATIVE" if delta < 0 else "ZERO")
            print("Stopped wheel: %s | Desired rotation: %s | Encoder delta: %+d | Encoder sign: %s"
                  % (WHEELS[selected][0],
                     "FORWARD" if active_forward else "REVERSE",
                     delta, sign))

        elif ch == 'r':
            wheel_counts[0] = wheel_counts[1] = wheel_counts[2] = wheel_counts[3] = 0
            start_count = 0
            print("All encoder counts reset to 0.")

        elif ch == 'q':
            stop_all()
            print("Stopping motor. Bye.")
            break

    LED.toggle()
    utime.sleep_ms(100)
