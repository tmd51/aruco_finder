"""
Pico Mecanum Wheel Controller - DIRECT DRIVE (no PID)
======================================================
Use this version for initial motor testing.
Motors are driven directly from Mecanum IK output — no PID loop.

Serial Protocol:
    RPi5 → Pico:  {"type":"twist","vx":0.5,"vy":0.0,"omega":0.1}
    Pico → RPi5:  {"type":"odom","enc":[FL,FR,RL,RR],"vel":[FL,FR,RL,RR],"ms":12345}
"""

from machine import Pin, PWM
import utime
import ujson
import sys
import select

# ── Constants ─────────────────────────────────────────────────
PWM_FREQ       = 20_000
PWM_MAX        = 65535
CMD_TIMEOUT_MS = 2000
LOOP_MS        = 20
TELEM_MS       = 50

# ── Motor pins ────────────────────────────────────────────────
FL_PHASE  = Pin(0, Pin.OUT)
FL_ENABLE = PWM(Pin(1))
FR_PHASE  = Pin(2, Pin.OUT)
FR_ENABLE = PWM(Pin(3))
RL_PHASE  = Pin(4, Pin.OUT)
RL_ENABLE = PWM(Pin(5))
RR_PHASE  = Pin(6, Pin.OUT)
RR_ENABLE = PWM(Pin(7))

MOTORS = [
    (FL_PHASE, FL_ENABLE),
    (FR_PHASE, FR_ENABLE),
    (RL_PHASE, RL_ENABLE),
    (RR_PHASE, RR_ENABLE),
]

for _, pwm in MOTORS:
    pwm.freq(PWM_FREQ)
    pwm.duty_u16(0)

# ── Encoder pins ──────────────────────────────────────────────
enc_counts = [0, 0, 0, 0]

ENC_FL_A = Pin(8,  Pin.IN, Pin.PULL_UP)
ENC_FL_B = Pin(9,  Pin.IN, Pin.PULL_UP)
ENC_FR_A = Pin(10, Pin.IN, Pin.PULL_UP)
ENC_FR_B = Pin(11, Pin.IN, Pin.PULL_UP)
ENC_RL_A = Pin(12, Pin.IN, Pin.PULL_UP)
ENC_RL_B = Pin(13, Pin.IN, Pin.PULL_UP)
ENC_RR_A = Pin(14, Pin.IN, Pin.PULL_UP)
ENC_RR_B = Pin(15, Pin.IN, Pin.PULL_UP)

def make_irq_a(idx, pin_b):
    def _irq(pin):
        if pin_b.value():
            enc_counts[idx] -= 1
        else:
            enc_counts[idx] += 1
    return _irq

def make_irq_b(idx, pin_a):
    def _irq(pin):
        if pin_a.value():
            enc_counts[idx] += 1
        else:
            enc_counts[idx] -= 1
    return _irq

ENC_FL_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(0, ENC_FL_B))
ENC_FL_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(0, ENC_FL_A))
ENC_FR_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(1, ENC_FR_B))
ENC_FR_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(1, ENC_FR_A))
ENC_RL_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(2, ENC_RL_B))
ENC_RL_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(2, ENC_RL_A))
ENC_RR_A.irq(trigger=Pin.IRQ_RISING, handler=make_irq_a(3, ENC_RR_B))
ENC_RR_B.irq(trigger=Pin.IRQ_RISING, handler=make_irq_b(3, ENC_RR_A))

# ── Motor drive ───────────────────────────────────────────────
def set_motor(phase_pin, pwm_pin, speed):
    speed = max(-1.0, min(1.0, speed))
    phase_pin.value(1 if speed >= 0 else 0)
    pwm_pin.duty_u16(int(abs(speed) * PWM_MAX))

def stop_all():
    for phase, pwm in MOTORS:
        phase.value(0)
        pwm.duty_u16(0)

# ── Mecanum IK ────────────────────────────────────────────────
def mecanum_ik(vx, vy, omega):
    fl =  vx - vy - omega
    fr =  vx + vy + omega
    rl =  vx + vy - omega
    rr =  vx - vy + omega
    peak = max(abs(fl), abs(fr), abs(rl), abs(rr), 1.0)
    # FR and RL motors physically wired reversed — negate after normalisation
    return fl/peak, -fr/peak, -rl/peak, rr/peak

# ── Velocity measurement ──────────────────────────────────────
_last_counts = [0, 0, 0, 0]
_last_vel_us = utime.ticks_us()
wheel_vel    = [0.0, 0.0, 0.0, 0.0]

def update_velocities():
    global _last_counts, _last_vel_us, wheel_vel
    now = utime.ticks_us()
    dt  = utime.ticks_diff(now, _last_vel_us) / 1_000_000.0
    if dt < 0.005:
        return
    snap = enc_counts[:]
    for i in range(4):
        wheel_vel[i] = (snap[i] - _last_counts[i]) / dt
        _last_counts[i] = snap[i]
    _last_vel_us = now

# ── Serial comms ──────────────────────────────────────────────

target      = [0.0, 0.0, 0.0]
last_cmd_ms = utime.ticks_ms()



def read_serial():
    global target, last_cmd_ms
    if not select.select([sys.stdin], [], [], 0)[0]:
        return
    line = sys.stdin.readline().strip()
    if line:
        try:
            msg = ujson.loads(line)
            if msg.get('type') == 'twist':
                target[0] = float(msg.get('vx',    0.0))
                target[1] = float(msg.get('vy',    0.0))
                target[2] = float(msg.get('omega', 0.0))
                last_cmd_ms = utime.ticks_ms()
        except Exception:
            pass


def send_telemetry():
    payload = ujson.dumps({
        'type': 'odom',
        'enc' : enc_counts[:],
        'vel' : [round(v, 2) for v in wheel_vel],
        'ms'  : utime.ticks_ms(),
    })
    sys.stdout.write(payload + '\n')

# ── LED ───────────────────────────────────────────────────────
LED = Pin(25, Pin.OUT)

# ── Startup ───────────────────────────────────────────────────
stop_all()
sys.stdout.write('{"type":"info","msg":"direct_drive_ready"}\n')

last_telem_ms = utime.ticks_ms()

# ── Main loop ─────────────────────────────────────────────────
while True:
    now_ms = utime.ticks_ms()

    read_serial()

    # Safety watchdog
    if utime.ticks_diff(now_ms, last_cmd_ms) > CMD_TIMEOUT_MS:
        target[0] = target[1] = target[2] = 0.0

    update_velocities()

    # Mecanum IK → direct motor drive (no PID)
    ik = mecanum_ik(target[0], target[1], target[2])
    for i, (phase, pwm) in enumerate(MOTORS):
        set_motor(phase, pwm, ik[i])

    # Telemetry
    if utime.ticks_diff(now_ms, last_telem_ms) >= TELEM_MS:
        send_telemetry()
        last_telem_ms = now_ms
        LED.toggle()

    utime.sleep_ms(LOOP_MS)
