"""
Pico Mecanum Wheel Controller — Production
============================================
Hardware:   Raspberry Pi Pico
Motors:     4x Mecanum wheels via 2x Pololu DRV8835 dual motor drivers
            DRV8835 wired in Phase/Enable mode (MODE pin tied HIGH to 3.3V)
Encoders:   4x quadrature encoders, both A and B channels
Comms:      USB Serial (CDC) to Raspberry Pi 5

IMU NOTE:   IMU (LSM6DSOX) is connected directly to RPi5 I2C — NOT to the
            Pico. Routing IMU data through this serial bridge adds latency
            that degrades SLAM quality. The Pico owns motor control only.

TUNING REQUIRED before first run:
    ENCODER_CPR  — counts per revolution for your specific encoder.
                   RECALIBRATED 2026-07-19 for PIO decode (3418, see
                   that constant's own comment for method/data).
    MAX_RPM      — maximum RPM of your motors under load. RECALIBRATED
                   2026-07-19 for PIO decode (92, see that constant's
                   own comment). The per-wheel PID gains below are
                   still tuned against the OLD CPR/MAX_RPM's derived
                   figures — don't set BYPASS_PID back to False until
                   those are re-validated too (see BYPASS_PID's comment).
    PID_KP/KI/KD — start with defaults, tune on bench with wheels off ground

Serial Protocol (JSON lines, newline terminated):
    RPi5  → Pico:  {"type":"twist","vx":0.5,"vy":0.0,"omega":0.1}
    Pico  → RPi5:  {"type":"odom","enc":[FL,FR,RL,RR],"vel":[FL,FR,RL,RR],
                    "pwm_pct":[FL,FR,RL,RR],"rpm":[FL,FR,RL,RR],"ms":12345}
    Pico  → RPi5:  {"type":"info","msg":"..."}   (startup / errors)

==============================================================================
PIN ASSIGNMENT TABLE  (bench-verified 2026-07-09 via single-wheel debug test)
==============================================================================

  Function         GP#    Pico Pin    Connects To
  ─────────────────────────────────────────────────────────────────────────
  FL_PHASE         GP0    Pin  2      DRV8835 #1  AIN1  (Front-Left dir)
  FL_ENABLE (PWM)  GP1    Pin  1      DRV8835 #1  AIN2  (Front-Left speed)
  FR_PHASE         GP2    Pin  5      DRV8835 #1  BIN1  (Front-Right dir)
  FR_ENABLE (PWM)  GP3    Pin  4      DRV8835 #1  BIN2  (Front-Right speed)
  RL_PHASE         GP6    Pin 10      DRV8835 #2  BIN1  (Rear-Left dir)
  RL_ENABLE (PWM)  GP7    Pin  9      DRV8835 #2  BIN2  (Rear-Left speed)
  RR_PHASE         GP4    Pin  7      DRV8835 #2  AIN1  (Rear-Right dir)
  RR_ENABLE (PWM)  GP5    Pin  6      DRV8835 #2  AIN2  (Rear-Right speed)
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

BENCH-CONFIRMED CORRECTIONS APPLIED (single-wheel debug session, 2026-07-09):

  1. RL/RR MOTOR GPIO SWAP — the physical DRV8835 #2 motor outputs for
     RL and RR were found cross-wired: commanding "RL" spun the real RR
     wheel and vice versa. FIX: RL_PHASE/RL_ENABLE now assigned to GP6/
     GP7, RR_PHASE/RR_ENABLE to GP4/GP5 (swapped from the original pin
     numbers). This is a pin-assignment-level fix only — no change to
     mecanum_ik(), no physical rewiring required, no per-motor invert
     flags. FL and FR were bench-confirmed correct as originally wired —
     no change made to those two.

  2. RR ENCODER REVERSED — bench test confirmed RR's motor direction was
     correct (wheel visually spins forward on FORWARD command, matching
     FL/FR/RL), but its raw A/B encoder count ran negative on forward.
     FIX: RR uses the reversed IRQ handler variant (make_irq_a_rev /
     make_irq_b_rev) — see IRQ_REVERSED below. FL, FR, RL all confirmed
     correct with the normal (non-reversed) handlers; do not apply the
     reversed variant to them without a matching bench-confirmed reason.

  Both fixes were reached by isolating one wheel at a time (single-wheel
  debug firmware) rather than patching signs into the IK formula or the
  serial-command layer — per project convention, direction/identity
  corrections belong at the hardware/pin-assignment and IRQ-handler
  level only.

DRV8835 Phase/Enable mode truth table (per motor channel):
    PHASE=1, ENABLE PWM → forward at PWM duty cycle
    PHASE=0, ENABLE PWM → reverse at PWM duty cycle
    PHASE=x, ENABLE=0   → motor coasts (no braking)

==============================================================================
ENCODER DIRECTION LOGIC  (1x decode — channel A rising edge only) [SUPERSEDED]
==============================================================================
SUPERSEDED 2026-07-19 — see "PIO QUADRATURE ENCODERS" in the code below
(just above the `encoders = [...]` list) for the scheme actually in use
now: hardware PIO decode, not a GPIO interrupt at all. Kept here for
history — this section documents what 1x decoding replaced 2x with, and
why, as one step in the same debugging chain that PIO decode continues.

CHANGED 2026-07-09: firmware uses 1x decoding, NOT 2x. Only channel A's
rising edge triggers an interrupt; channel B is read as a static level
purely to determine direction, and has NO interrupt of its own attached.
Changed to cut interrupt volume roughly in half under full 4-wheel
operation, after bench testing directly measured real loop-timing
jitter (main loop averaging 31-44ms against a 20ms target).

    Normal handlers (FL, FR, RL):
        A rises → B is LOW  = forward (+1 count)
        A rises → B is HIGH = reverse (-1 count)
    Reversed handler (RR — may now be a no-op post-rewire, see note above):
        A rises → B is LOW  = reverse (-1 count)
        A rises → B is HIGH = forward (+1 count)

ENCODER_CPR (below) reflects EMPIRICALLY VALIDATED counts/rev for this
1x-decode scheme — see that constant's own comment for validation
history, including a correction of an earlier, wrong theoretical value.
==============================================================================
"""

from machine import Pin, PWM
from array import array
import rp2
import utime
import ujson
import sys
import select

# ============================================================
# TUNING CONSTANTS  ← adjust these for your specific hardware
# ============================================================
ENCODER_CPR   = 3418     # RECALIBRATED 2026-07-19 (v18) for PIO decode — the
                        # 1500 value below this comment (kept for history)
                        # was calibrated against 1x IRQ decode, which this
                        # file no longer uses. Method: FL wheel spun alone
                        # at a fixed moderate duty (pio_continuous_run.py,
                        # TEST_DUTY=25000/65535) for 30s; steady-state tick
                        # rate measured automatically via linear fit over
                        # t>=2.0s (excludes spin-up ramp) = 2291.5 counts/
                        # sec. Independently, 20 full wheel revolutions
                        # timed by stopwatch = 29.83s (0.67047 rev/s).
                        # CPR = tick_rate / rev_rate = 2291.5 / 0.67047 =
                        # 3417.8, rounded to 3418. This is ~2.28x the old
                        # 1x-decode CPR=1500 — a real, PIO-measured ratio,
                        # not a theoretical 2x/4x assumption (see the old
                        # CPR's own history below for why theory alone is
                        # not trusted here).
                        #
                        # NOT YET DONE: MAX_RPM below and the PID gains
                        # further down were tuned/measured using the OLD
                        # CPR — their underlying raw counts/sec are still
                        # valid, but any RPM figures quoted in their
                        # comments do not carry over (rpm = vel*60/CPR,
                        # and CPR just changed). Re-validate MAX_RPM (a
                        # full-duty open-loop ceiling test) and PID gains
                        # before setting BYPASS_PID back to False.
                        #
                        # ---- historical value, superseded above ----
                        # EMPIRICALLY VALIDATED 2026-07-09 (v15) — this
                        # replaces an earlier theoretical derivation (747)
                        # that turned out to be WRONG. That derivation
                        # assumed Pololu's "12 CPR" spec already included
                        # 4x quadrature decoding, and calculated backward
                        # from there — reasonable-looking on paper, but
                        # contradicted by direct evidence: with CPR=1500,
                        # measured RPM matches (a) direct visual/stopwatch
                        # observation of real wheel rotation, and (b) a
                        # sensible ~75% of this motor's rated 130 RPM
                        # no-load spec (250:1 HPCB 12V, 12 CPR encoder) —
                        # instead of the ~10%-of-spec mystery that made no
                        # physical sense and was never fully explained.
                        # Lesson: trust bench validation over re-deriving
                        # constants from encoder spec-sheet wording alone.
MAX_RPM       = 92       # RECALIBRATED 2026-07-19 (v19) for PIO decode +
                        # the FIFO-overflow fix (see ENCODER_CPR and the
                        # encoders list comments). Method: all 4 wheels
                        # driven together open-loop at 90% duty (matches
                        # OUTPUT_CAP — this is the real achievable ceiling,
                        # not a theoretical 100%-duty number) for 22s.
                        # Steady-state window t>=10s: FL 93.9, FR 90.6,
                        # RL 92.9, RR 89.0 rpm (mean 91.6, all std <2) —
                        # clean plateau reached within ~1s, zero stalls
                        # anywhere in the run (this same test is what
                        # surfaced and then validated the fix for the
                        # PIO FIFO-overflow bug). Used the rounded average;
                        # per-wheel PID gains are what compensate for the
                        # ~5 rpm wheel-to-wheel spread, not this constant.
                        #
                        # ---- historical value, superseded above ----
                        # SET 2026-07-09 (v15) to match this motor's rated
                        # no-load spec (250:1 HPCB 12V — 130 RPM, 80mA no
                        # load, per Pololu). With the corrected CPR=1500
                        # above, measured RPM now approaches this sensibly
                        # (~93-100 RPM at 5-10s into a sustained run, still
                        # climbing) rather than the ~50 RPM ceiling implied
                        # by the earlier (wrong) CPR value.
                        # NOT YET FULLY SETTLED: a 5s bench test was still
                        # climbing at its last checkpoint; a 10s test
                        # looked closer to settled (~96-100 RPM, somewhat
                        # below this 130 target). Consider a longer
                        # (15-20s) test to find the true plateau, or
                        # accept 130 as a working value knowing the PID
                        # may not fully saturate to it.
MAX_CPS       = ENCODER_CPR * MAX_RPM / 60.0   # Max counts per second

PWM_FREQ      = 20_000  # 20 kHz — above audible range, smooth operation
PWM_MAX       = 65535   # Pico 16-bit PWM resolution

CMD_TIMEOUT_MS = 500    # Stop motors if no Twist command within this period
LOOP_MS        = 20     # Control loop period = 50 Hz
TELEM_MS       = 50     # Telemetry transmit period = 20 Hz

# BENCH DIAGNOSTIC ONLY — set True to bypass the PID/velocity-feedback
# loop entirely and drive motors open-loop straight from mecanum_ik().
# Bench-confirmed 2026-07-09: bypassing PID eliminated the chatter,
# confirming it was PID saturation/oscillation, not comms or wiring.
# Root cause: PID gains (Kp=0.40 etc.) were tuned assuming a -1..1
# error range, but were being fed raw counts-per-second error (up to
# MAX_CPS=3600) — any nonzero error instantly saturated the ±1.0 output
# clamp, producing bang-bang (full-forward/full-reverse) oscillation
# instead of smooth convergence. Fixed below by normalizing setpoint
# and measured velocity to the -1..1 range before the PID sees them,
# rather than by changing the gain values themselves.
# BENCH DIAGNOSTIC ONLY — bypass measurement complete (2026-07-09).
# True open-loop ceiling confirmed at 23-26 RPM (avg 24.6) — MAX_RPM
# updated above to match. Closed-loop PID re-enabled below.
# Hardware voltage check complete (2026-07-09): 8.0-8.2V confirmed at
# AOUT1/AOUT2 under guaranteed full-duty open-loop — hardware is fine,
# no fault. Closed-loop PID re-enabled below for continued tuning.
# BENCH DIAGNOSTIC — front-only closed-loop retest (2026-07-09)
# True FL/FR ceiling confirmed via front-only OPEN-LOOP test: ~58-59
# RPM at 90% duty (uncontaminated by RR's bad encoder data, unlike the
# earlier all-four test that produced MAX_RPM=12 — ~4.8x too low).
#
# FORCED BACK TO True (2026-07-19) — switching encoder decode from 1x
# IRQ to PIO (see PIO QUADRATURE ENCODERS below) changes how many raw
# ticks correspond to one wheel revolution, so ENCODER_CPR/MAX_CPS
# below were stale until re-measured against the new decode. Feeding a
# wrong MAX_CPS into the PID normalization is exactly the saturation
# bug already diagnosed once this session (see note above) — staying
# open-loop avoids repeating it.
#
# UPDATE (still 2026-07-19): ENCODER_CPR has now been recalibrated for
# PIO decode (see its own comment — 3418, bench-measured).
#
# UPDATE (still 2026-07-19, later): that first MAX_RPM ceiling test
# surfaced a real bug (see FIFO-OVERFLOW FIX note above `encoders =
# [...]`) — RL/RR silently froze at 0 rpm under sustained high-duty
# 4-wheel load while still physically spinning. Fixed the PIO push/irq
# blocking behavior and split encoders across PIO0/PIO1, re-ran the
# ceiling test clean (zero stalls, all 4 wheels plateaued normally),
# and MAX_RPM above is now recalibrated too (92, from that clean run).
#
# UPDATE (still 2026-07-19, later still): flipping to False for a
# cautious closed-loop test. Reasoning: the PID error fed to compute()
# is ALREADY normalized by MAX_CPS on both sides (targets_cps[i]/MAX_CPS,
# wheel_vel[i]/MAX_CPS — see step 5 in the main loop below), so the
# gains operate on a dimensionless -1..1 error regardless of what
# MAX_CPS numerically is; that's exactly what makes them plausibly
# portable across the CPR/MAX_RPM change rather than automatically
# invalid. Testing empirically (wheels off ground) rather than assuming
# either way — watching pwm_pct/rpm telemetry for the known bang-bang
# saturation signature from the original incident. Revert to True
# immediately if that shows up.
BYPASS_PID = False

# ============================================================
# BENCH DIAGNOSTIC ONLY — force a fixed Twist command at boot
# ============================================================
# Set to a float (e.g. 1.0) to auto-drive forward at that vx the
# instant the firmware boots — no serial command needed from the
# RPi5 at all. Lets you watch pwm_pct/rpm/enc telemetry directly via
# `screen /dev/ttyACM0 115200` without pico_motor_control.py (or
# anything else) needing to hold the same serial port to send
# commands. Set to None for normal operation.
#
# !! SAFETY !! — this BYPASSES the CMD_TIMEOUT_MS watchdog while
# active (the forced command keeps refreshing last_cmd_ms every loop
# tick, so the "stop if RPi5 goes silent" safety check never fires).
# WHEELS MUST BE OFF THE GROUND for this. Set back to None before
# any real/tethered operation — do not leave this enabled.
BENCH_FORCE_VX = None   # None = normal operation (wait for real Twist cmds)

# ============================================================
# FILE VERSION / BUILD LABEL (2026-07-09)
# ============================================================
# Bumped whenever a meaningful change is made, and echoed in the
# startup info message — check `screen` or pico_motor_control.py's
# first printed line to confirm exactly what's running on the Pico,
# instead of relying on filenames/download timestamps.
FIRMWARE_VERSION = "v20_closed-loop-PID-retest_CPR-3418_MAXRPM-92"

# ---- WHEEL TEST MODE ----------------------------------------
# Isolates one axle's DRV8835 + PID loop from the other entirely, to
# test/tune each independently without cross-contamination.
#   'front' — FL/FR active, RL/RR forced off
#   'rear'  — RL/RR active, FL/FR forced off
#   'all'   — normal 4-wheel operation
# Strafe (vy) / rotate (omega) commands will NOT behave like real
# strafe/rotate with only 2 wheels active in 'front' or 'rear' —
# stick to forward/reverse (w/s) for meaningful test data.
TEST_MODE = 'all'

# ============================================================
# PID gains — INDEPENDENT PER WHEEL (2026-07-09)
# ============================================================
# Each wheel gets its OWN Kp/Ki/Kd, tuned separately. Rationale: Mecanum
# wheels load differently by direction (forward/reverse vs strafe vs
# rotate) and bench testing showed real wheel-to-wheel speed variance
# under identical commands — a single shared gain set can't correct
# for that; four independent PID loops can.
#
# NOTE: gains below were tuned against MAX_RPM=55 (a value since
# replaced by the 130 rated-spec target above, after the ENCODER_CPR
# fix). Given the earlier finding that Ki convergence behavior depends
# on how close the target sits to true achievable speed, these Ki
# values are WORTH RE-VALIDATING against the new, larger MAX_RPM=130 —
# don't assume they still converge cleanly without re-testing.
#
# Edit ONLY the block for the wheel you're currently tuning — the
# clear FL/FR/RL/RR labels below are meant to prevent cross-editing
# the wrong wheel by mistake during a nano session.

# ---- FRONT-LEFT (FL) ---------------------------------------
PID_KP_FL = 0.36
PID_KI_FL = 1.0    # Tuned against MAX_RPM=55 — re-validate against 130.
PID_KD_FL = 0.0

# ---- FRONT-RIGHT (FR) ---------------------------------------
PID_KP_FR = 0.40
PID_KI_FR = 1.0    # Tuned against MAX_RPM=55 — re-validate against 130.
PID_KD_FR = 0.0

# ---- REAR-LEFT (RL) ------------------------------------------
PID_KP_RL = 0.37
PID_KI_RL = 1.0    # Tuned against MAX_RPM=55 — re-validate against 130.
PID_KD_RL = 0.0

# ---- REAR-RIGHT (RR) ------------------------------------------
PID_KP_RR = 0.40
PID_KI_RR = 1.0    # Tuned against MAX_RPM=55 — re-validate against 130.
PID_KD_RR = 0.0

# ============================================================
# PIN SETUP — Motors  (RL/RR swapped per bench-confirmed correction #1)
# ============================================================
FL_PHASE  = Pin(0, Pin.OUT)   # GP0
FL_ENABLE = PWM(Pin(1))       # GP1
FR_PHASE  = Pin(2, Pin.OUT)   # GP2
FR_ENABLE = PWM(Pin(3))       # GP3
RL_PHASE  = Pin(6, Pin.OUT)   # GP6  (was GP4 — swapped, see correction #1)
RL_ENABLE = PWM(Pin(7))       # GP7  (was GP5 — swapped, see correction #1)
RR_PHASE  = Pin(4, Pin.OUT)   # GP4  (was GP6 — swapped, see correction #1)
RR_ENABLE = PWM(Pin(5))       # GP5  (was GP7 — swapped, see correction #1)

# MOTORS list — indexed [FL=0, FR=1, RL=2, RR=3]
MOTORS = [
    (FL_PHASE, FL_ENABLE),
    (FR_PHASE, FR_ENABLE),
    (RL_PHASE, RL_ENABLE),
    (RR_PHASE, RR_ENABLE),
]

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
# PIO QUADRATURE ENCODERS  (added 2026-07-19)
# ============================================================
# Replaces the GPIO-interrupt decode above (both the original 2x and
# the 2026-07-09 1x mitigation) with hardware PIO state machines — one
# per wheel, four total (PIO0 has 4 independent state machines; PIO1's
# 4 more are unused/free). The PIO block continuously samples the A/B
# pin pair in silicon and only pushes to its own hardware RX FIFO on a
# real transition; that FIFO exists independent of CPU load, so nothing
# is lost even if the main loop is busy — unlike GPIO IRQs, whose
# dispatch overhead was the measured cause of the 31-44ms loop jitter
# noted above. Python's ISR (below) just drains the FIFO; it can run
# late without losing data.
#
# Bench-validated 2026-07-19: single wheel, continuous PIO-decoded
# spin, automated (non-stopwatch) capture — rock-steady ~2,264
# counts/sec over 20s with ~1% jitter, zero missed/duplicate counts.
# See pio_continuous_run.py in ~/Downloads for the standalone test this
# is adapted from.
#
# Decoder algorithm is VERBATIM from peterhinch/micropython-samples
# (MIT License):
# https://github.com/peterhinch/micropython-samples/blob/master/encoders/encoder_rp2.py
def make_isr(pos):
    old_x = array("i", (0,))

    @micropython.viper
    def isr(sm):
        i = ptr32(pos)
        p = ptr32(old_x)
        while sm.rx_fifo():
            v: int = int(sm.get()) & 3
            x: int = v & 1
            y: int = v >> 1
            s: int = 1 if (x ^ y) else -1
            i[0] = i[0] + (s if (x ^ p[0]) else (0 - s))
            p[0] = x
    return isr


class Encoder:
    def __init__(self, sm_no, base_pin):
        self._pos = array("i", (0,))
        self.sm = rp2.StateMachine(sm_no, self.pio_quadrature, in_base=base_pin)
        self.sm.irq(make_isr(self._pos))
        self.sm.exec("set(y, 99)")
        self.sm.active(1)

    # push()/irq() are NON-BLOCKING (noblock / no `block` modifier) —
    # see FIFO-OVERFLOW FIX note below `encoders = [...]` for why the
    # original (verbatim Hinch) blocking forms are not safe here.
    @rp2.asm_pio()
    def pio_quadrature(in_init=rp2.PIO.IN_LOW):
        wrap_target()
        label("again")
        in_(pins, 2)
        mov(x, isr)
        jmp(x_not_y, "push_data")
        mov(isr, null)
        jmp("again")
        label("push_data")
        push(noblock)
        irq(rel(0))
        mov(y, x)
        wrap()

    def value(self):
        return self._pos[0]


# One state machine per wheel. base_pin is each wheel's A channel; B is
# implicitly base_pin+1 (`in_(pins, 2)` samples 2 consecutive physical
# GPIOs starting at base_pin) — matches this project's existing A/B
# wiring (e.g. FL: GP8=A, GP9=B). Both A and B pins were already
# configured with PULL_UP above, BEFORE this section, and must never be
# touched again: bench-confirmed 2026-07-19 (see pio_quad_test(2).py in
# ~/Downloads) that re-instantiating a machine.Pin for the B pin AFTER
# the state machine exists silently unclaims it from PIO's automatic
# 2-pin claim, breaking B-channel decode.
#
# FIFO-OVERFLOW FIX (2026-07-19, same day, later): the MAX_RPM ceiling
# test (all 4 wheels, sustained 90% duty) found RL/RR's reported
# velocity freeze at exactly 0.0 a fraction of a second in and never
# recover, while the wheels kept physically spinning (confirmed by
# eye) and FL/FR kept updating normally. Root cause: at high transition
# rate with all 4 SMs pushing simultaneously, MicroPython's IRQ
# dispatch couldn't service every SM promptly enough; the original
# (verbatim Hinch) `push()` and `irq(block, rel(0))` are both BLOCKING
# forms, so a state machine that falls behind fills its 4-word RX FIFO
# and then stalls permanently waiting for a clear that never comes —
# the same class of bug (interrupt volume overwhelming the CPU) this
# whole PIO rewrite was meant to fix, just relocated a layer down. Two
# changes address it: push()/irq() above are now non-blocking (worst
# case under overload is an occasional dropped tick, not a permanent
# freeze), and FL/FR vs RL/RR are split across PIO0 and PIO1 (sm_no
# 0-3 = PIO0, 4-7 = PIO1) so they don't all compete for the same
# hardware IRQ vector. NOT YET RE-VALIDATED against a fresh high-duty
# 4-wheel run — see chat for that follow-up.
encoders = [
    Encoder(0, ENC_FL_A),   # PIO0
    Encoder(1, ENC_FR_A),   # PIO0
    Encoder(4, ENC_RL_A),   # PIO1
    Encoder(5, ENC_RR_A),   # PIO1
]

# Carried over from the old IRQ_REVERSED flag — same bench finding (RR's
# raw count ran backward relative to its confirmed-correct motor
# direction). PIO samples the same physical A/B signals the IRQ
# handlers did, so the same per-wheel sign correction should still
# apply, but — same caveat noted on the old flag — RR's root cause was
# later traced to crossed DRV8835 wiring rather than encoder polarity,
# so this may now be a no-op. WORTH RE-VERIFYING on the bench now that
# the decode method has changed, not assumed to carry over automatically.
ENCODER_INVERTED = [False, False, False, True]   # [FL, FR, RL, RR]

def read_enc_counts():
    """Fresh signed count snapshot [FL, FR, RL, RR], sign-corrected."""
    return [
        -encoders[i].value() if ENCODER_INVERTED[i] else encoders[i].value()
        for i in range(4)
    ]

# ============================================================
# MOTOR DRIVE
# ============================================================
def set_motor(phase_pin, pwm_pin, speed):
    """
    Drive one motor.
    speed: float -1.0 (full reverse) to +1.0 (full forward), 0 = coast
    """
    speed = max(-1.0, min(1.0, speed))
    phase_pin.value(1 if speed >= 0 else 0)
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

    NOTE: this formula is untouched by the bench-confirmed pin/encoder
    corrections above — those were fixed at the hardware/IRQ level
    specifically so this formula never needs sign patches.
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
# One PID instance per wheel — each using its OWN gains (see above).
# Order matches MOTORS/encoders indexing: [FL, FR, RL, RR].
pids = [
    PID(PID_KP_FL, PID_KI_FL, PID_KD_FL),
    PID(PID_KP_FR, PID_KI_FR, PID_KD_FR),
    PID(PID_KP_RL, PID_KI_RL, PID_KD_RL),
    PID(PID_KP_RR, PID_KI_RR, PID_KD_RR),
]

# ============================================================
# WHEEL VELOCITY MEASUREMENT
# ============================================================
_last_counts = [0, 0, 0, 0]
_last_vel_us = utime.ticks_us()
wheel_vel    = [0.0, 0.0, 0.0, 0.0]   # counts per second, signed

VEL_WINDOW_S = 0.30   # WIDENED 2026-07-09 (second pass) — 0.15 was tuned
                      # and validated against 2-wheel (front-only) operation.
                      # Bench observation: under full 4-WHEEL operation, all
                      # four motors visibly spin at different real speeds
                      # while telemetry showed all four RPM values pinned/
                      # similar — reported numbers don't match reality.
                      # Testing whether wider averaging (more IRQ load with
                      # 4 encoders active simultaneously vs. 2) resolves it.

def update_velocities():
    """Called every loop tick. Computes counts/sec for each wheel,
    averaged over VEL_WINDOW_S to filter loop-timing jitter noise."""
    global _last_counts, _last_vel_us, wheel_vel
    now = utime.ticks_us()
    dt  = utime.ticks_diff(now, _last_vel_us) / 1_000_000.0
    if dt < VEL_WINDOW_S:
        return                  # too soon — wait for a full averaging window
    snap = read_enc_counts()    # fresh snapshot, sign-corrected
    for i in range(4):
        wheel_vel[i] = (snap[i] - _last_counts[i]) / dt
        _last_counts[i] = snap[i]
    _last_vel_us = now

# ============================================================
# SERIAL COMMUNICATION  (JSON lines over USB CDC)
# ============================================================
# CRITICAL: read(1) char-by-char — NEVER readline(), which blocks the
# MicroPython main loop and stalls motor control / telemetry.
_serial_buf  = ""
target       = [0.0, 0.0, 0.0]   # [vx, vy, omega] — written by serial reader
last_cmd_ms  = 0                  # ticks_ms of most recent valid Twist

def read_serial():
    """
    Non-blocking read — assembles as many complete JSON lines as are
    currently buffered. Still reads one char at a time via read(1)
    (never readline(), which blocks the MicroPython loop) — but drains
    everything currently available each call instead of stopping after
    a single character. At 50Hz (LOOP_MS=20) a single-char-per-call
    reader can only process ~50 chars/sec, which is slower than a
    Twist JSON line arriving every 50ms (~900+ chars/sec) — full lines
    never assembled in time, last_cmd_ms never updated, and the
    CMD_TIMEOUT_MS safety check zeroed the target on every loop.
    Bench-confirmed 2026-07-09: this was why nothing moved under
    pico_motor_control.py despite correct pins/encoders.
    """
    global _serial_buf, target, last_cmd_ms
    while select.select([sys.stdin], [], [], 0)[0]:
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

def send_telemetry(pwm_outputs):
    """
    Transmit odometry + drive-level snapshot to RPi5.
    Fields:
        enc      — raw cumulative encoder counts [FL, FR, RL, RR]
        vel      — wheel velocity in counts/sec   [FL, FR, RL, RR]
        pwm_pct  — ACTUAL signed PWM duty being sent to each motor driver
                   right now, as a percentage (-100..100). This is
                   pwm_outputs[i] * 100 — the exact value passed to
                   set_motor() this loop tick, i.e. what the DRV8835
                   is really receiving (not the commanded vx/vy/omega
                   or the PID setpoint — the actual output after PID/
                   bypass logic has been applied).
        rpm      — wheel RPM computed from vel using ENCODER_CPR,
                   signed to match direction. rpm = vel * 60 / ENCODER_CPR.
        loop_ms  — [min, max, avg] main-loop tick period (ms) since the
                   last telemetry send. LOOP_MS target is 20ms — large
                   max values or avg well above 20 indicate real loop
                   jitter (e.g. more IRQ load with more wheels active).
                   Added 2026-07-09 to directly measure whether 4-wheel
                   operation disrupts loop timing more than 2-wheel did,
                   instead of inferring it indirectly from RPM behavior.
        ms       — Pico timestamp (ticks_ms) for latency tracking

    Added 2026-07-09 specifically to let open-loop vs closed-loop PWM
    behavior be compared directly and empirically (rather than only
    reasoned about) — e.g. probing whether closed-loop PWM converges
    to the same duty as BYPASS_PID=True for the same vx/vy/omega input,
    and how long that convergence actually takes on real hardware.
    """
    global _loop_max_ms, _loop_min_ms, _loop_sum_ms, _loop_n

    pwm_pct = [round(v * 100.0, 1) for v in pwm_outputs]
    rpm     = [round(v * 60.0 / ENCODER_CPR, 2) for v in wheel_vel]
    loop_avg = (_loop_sum_ms / _loop_n) if _loop_n > 0 else 0
    loop_ms  = [_loop_min_ms if _loop_min_ms < 9999 else 0,
                _loop_max_ms,
                round(loop_avg, 1)]

    payload = ujson.dumps({
        'type'    : 'odom',
        'enc'     : read_enc_counts(),
        'vel'     : [round(v, 2) for v in wheel_vel],
        'pwm_pct' : pwm_pct,
        'rpm'     : rpm,
        'loop_ms' : loop_ms,
        'ms'      : utime.ticks_ms(),
    })
    sys.stdout.write(payload + '\n')

    # Reset loop-timing accumulators for the next telemetry window
    _loop_max_ms = 0
    _loop_min_ms = 9999
    _loop_sum_ms = 0
    _loop_n = 0

# ============================================================
# STATUS LED — DISABLED
# ============================================================
# GP25 is a plain LED pin on the original Pico, but on Pico W / Pico 2 W
# it is repurposed as the wireless chip's (CYW43439) SPI chip-select
# line. Driving it directly with Pin(25, Pin.OUT) can conflict with the
# wireless module and cause unpredictable behavior. Since this board is
# a Pico 2 W (confirmed via boot banner), LED heartbeat is disabled here
# rather than risk that conflict. No functional loss — LED was cosmetic.

# ============================================================
# MAIN CONTROL LOOP
# ============================================================
sys.stdout.write(ujson.dumps({
    "type": "info",
    "msg" : "Mecanum controller ready",
    "version": FIRMWARE_VERSION,
    "test_mode": TEST_MODE,
}) + '\n')
sys.stdout.write(ujson.dumps({
    "type": "info",
    "msg": "gains",
    "FL": [PID_KP_FL, PID_KI_FL, PID_KD_FL],
    "FR": [PID_KP_FR, PID_KI_FR, PID_KD_FR],
    "RL": [PID_KP_RL, PID_KI_RL, PID_KD_RL],
    "RR": [PID_KP_RR, PID_KI_RR, PID_KD_RR],
}) + '\n')

last_telem_ms = utime.ticks_ms()

# Loop timing diagnostics (2026-07-09) — direct measurement of actual
# loop tick period, to confirm/deny whether 4-wheel IRQ load causes
# more jitter than 2-wheel operation, instead of inferring it indirectly.
_loop_last_ms  = utime.ticks_ms()
_loop_max_ms   = 0
_loop_min_ms   = 9999
_loop_sum_ms   = 0
_loop_n        = 0

while True:
    now_ms = utime.ticks_ms()

    # ---- loop timing bookkeeping ----
    _tick = utime.ticks_diff(now_ms, _loop_last_ms)
    _loop_last_ms = now_ms
    if _tick > _loop_max_ms: _loop_max_ms = _tick
    if _tick < _loop_min_ms: _loop_min_ms = _tick
    _loop_sum_ms += _tick
    _loop_n += 1

    # --- 1. Receive commands from RPi5 ----------------------
    read_serial()

    # --- 1.5 BENCH DIAGNOSTIC: force fixed command if enabled ----
    if BENCH_FORCE_VX is not None:
        target[0] = BENCH_FORCE_VX
        target[1] = 0.0
        target[2] = 0.0
        last_cmd_ms = now_ms   # keep the CMD_TIMEOUT watchdog from firing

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
    # NOTE: setpoint/measured normalized to -1..1 (divide by MAX_CPS)
    # before reaching the PID — gains were tuned for this range. Feeding
    # raw counts/sec (up to MAX_CPS=3600) caused instant output
    # saturation and bang-bang oscillation (bench-confirmed 2026-07-09).
    if BYPASS_PID:
        outputs = list(ik)   # feed-forward only, no velocity feedback
    else:
        outputs = [
            pids[i].compute(targets_cps[i] / MAX_CPS, wheel_vel[i] / MAX_CPS)
            for i in range(4)
        ]

    # ---- WHEEL TEST MODE ----------------------------------
    # (TEST_MODE set once, at top of file — see FILE VERSION section)
    if TEST_MODE == 'front':
        outputs[2] = 0.0   # RL disabled
        outputs[3] = 0.0   # RR disabled
    elif TEST_MODE == 'rear':
        outputs[0] = 0.0   # FL disabled
        outputs[1] = 0.0   # FR disabled

    # ---- OUTPUT CAP (2026-07-09) ----------------------------
    # RE-TESTING AT 0.90 with the velocity-measurement fix now in place
    # (VEL_WINDOW_S widened — see update_velocities()). With that noise
    # source removed, remaining RPM variation at pinned 100% duty
    # (~40-51 RPM, pwm_pct flat) is real, not measurement artifact —
    # duty isn't changing so the PID isn't causing it; points to power
    # delivery sensitivity specifically at peak current draw. Testing
    # whether backing off to 90% duty tightens this further.
    OUTPUT_CAP = 0.90
    outputs = [max(-OUTPUT_CAP, min(OUTPUT_CAP, o)) for o in outputs]

    # --- 6. Drive motors ------------------------------------
    for i, (phase, pwm) in enumerate(MOTORS):
        set_motor(phase, pwm, outputs[i])

    # --- 7. Send telemetry at 20 Hz -------------------------
    if utime.ticks_diff(now_ms, last_telem_ms) >= TELEM_MS:
        send_telemetry(outputs)
        last_telem_ms = now_ms

    utime.sleep_ms(LOOP_MS)
