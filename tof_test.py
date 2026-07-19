"""
tof_test.py  —  Standalone test for 3x VL53L4CD Time-of-Flight sensors
========================================================================
FOR BENCH TESTING ONLY — not part of the final robot stack.

Sensors:  Left, Right, Rear
Forward direction is covered by the LiDAR — no ToF sensor needed there.

==============================================================================
WIRING SUMMARY
==============================================================================

  SHARED I2C BUS  (daisy-chain all 3 sensors)
  ─────────────────────────────────────────────────────
  Modulino GND  →  RPi5 Pin 6   (GND)           shared
  Modulino VCC  →  RPi5 Pin 1   (3.3V)           shared
  Modulino SDA  →  RPi5 Pin 3   (GPIO 2 / SDA)   shared
  Modulino SCL  →  RPi5 Pin 5   (GPIO 3 / SCL)   shared

  INDIVIDUAL XSHUT WIRES  (one per sensor — do NOT chain these)
  ──────────────────────────────────────────────────────────────
  Left  sensor XSHUT  →  RPi5 Pin 11  (GPIO 17)
  Right sensor XSHUT  →  RPi5 Pin 13  (GPIO 27)
  Rear  sensor XSHUT  →  RPi5 Pin 15  (GPIO 22)

  NOTE: The BNO055 IMU shares this same I2C bus at address 0x28.
        No conflict — ToF sensors are assigned 0x30, 0x31, 0x32.

==============================================================================
I2C ADDRESSES ASSIGNED AT STARTUP
==============================================================================

  Left   →  0x30
  Right  →  0x31
  Rear   →  0x32

==============================================================================
INSTALL DEPENDENCY  (run once on RPi5)
==============================================================================

  pip3 install adafruit-circuitpython-vl53l4cd --break-system-packages

Verify sensors appear on the bus before running:
  i2cdetect -y 1
  (all three will show as 0x29 until this script initialises them)

==============================================================================
USAGE
==============================================================================

  python3 tof_test.py

  Refreshes at ~10 Hz. Move your hand toward each sensor individually to
  confirm the correct one responds — verifies XSHUT wires are on the
  right GPIOs. Press Ctrl-C to exit.
"""

import time
import sys
import board
import busio
import digitalio
import adafruit_vl53l4cd

# ──────────────────────────────────────────────────────────────────────────────
# CONFIGURATION
# ──────────────────────────────────────────────────────────────────────────────

# Sensor definitions: (name, XSHUT board pin, assigned I2C address)
# Initialised in this order — do not reorder without re-checking the
# XSHUT sequence logic below.
SENSORS = [
    ('Left',  board.D17, 0x30),
    ('Right', board.D27, 0x31),
    ('Rear',  board.D22, 0x32),
]

DEFAULT_I2C_ADDR = 0x29     # VL53L4CD factory default — same on every unit
BOOT_DELAY       = 0.10     # seconds after XSHUT HIGH before sensor responds
DISPLAY_HZ       = 10       # screen refresh rate

# Distance thresholds for colour indicator (mm)
WARN_MM  = 150              # yellow — getting close to wall
ALERT_MM = 75               # red    — very close, action needed

# ──────────────────────────────────────────────────────────────────────────────
# SENSOR INITIALISATION
# ──────────────────────────────────────────────────────────────────────────────

def init_sensors():
    """
    Wake each VL53L4CD one at a time via XSHUT and assign a unique address.

    Sequence:
      1. All XSHUT pins LOW  → all sensors held in reset.
      2. For each sensor in turn:
           Drive its XSHUT HIGH  → wakes on default 0x29.
           Immediately reassign to its unique address.
           Start ranging.
      3. All three sensors are live simultaneously on 0x30, 0x31, 0x32.
    """
    print('Initialising I2C bus...')
    i2c = busio.I2C(board.SCL, board.SDA)

    # Step 1 — pull all XSHUT LOW, every sensor off
    print('Powering down all sensors via XSHUT...')
    xshuts = []
    for name, xshut_pin, _ in SENSORS:
        xshut = digitalio.DigitalInOut(xshut_pin)
        xshut.direction = digitalio.Direction.OUTPUT
        xshut.value = False
        xshuts.append(xshut)
    time.sleep(0.05)

    # Step 2 — wake and address each sensor in turn
    sensors = {}
    for idx, (name, _, address) in enumerate(SENSORS):
        print(
            f'  [{idx+1}/3]  {name:6s}  waking on 0x29  →  assigning 0x{address:02X}...',
            end='', flush=True
        )

        xshuts[idx].value = True       # XSHUT HIGH — sensor boots on 0x29
        time.sleep(BOOT_DELAY)

        try:
            vl53 = adafruit_vl53l4cd.VL53L4CD(i2c, address=DEFAULT_I2C_ADDR)
        except Exception as e:
            print(f'\n    ERROR: sensor not reachable on 0x29: {e}')
            print( '    Check XSHUT wiring and I2C daisy-chain connections.')
            sys.exit(1)

        # Move off 0x29 so the next sensor can use it
        vl53.set_address(address)
        vl53.start_ranging()

        sensors[name] = vl53

        # Take one reading to confirm it's working
        time.sleep(0.05)
        d = _read_mm(vl53)
        reading_str = f'{d:.0f} mm' if d is not None else 'no reading yet'
        print(f'  OK  ({reading_str})')

    print(f'\nAll 3 sensors active — 0x30 (Left), 0x31 (Right), 0x32 (Rear)\n')
    return sensors, xshuts, i2c


def _read_mm(sensor):
    """Read one distance in mm. Returns None if sensor not ready."""
    if sensor.data_ready:
        distance_cm = sensor.distance
        sensor.clear_interrupt()
        if distance_cm is not None:
            return distance_cm * 10.0       # cm → mm
    return None


# ──────────────────────────────────────────────────────────────────────────────
# DISPLAY
# ──────────────────────────────────────────────────────────────────────────────

BAR_WIDTH = 30
BAR_MAX   = 500     # mm — full bar at this distance

def distance_bar(distance_mm):
    """Render a coloured ASCII bar proportional to distance."""
    if distance_mm is None:
        spacer = ' ' * BAR_WIDTH
        return f'[{spacer}]   ---'

    clamped = min(distance_mm, BAR_MAX)
    filled  = int(clamped / BAR_MAX * BAR_WIDTH)
    bar_str = '█' * filled + '░' * (BAR_WIDTH - filled)

    if distance_mm <= ALERT_MM:
        colour = '\033[91m'     # red
    elif distance_mm <= WARN_MM:
        colour = '\033[93m'     # yellow
    else:
        colour = '\033[92m'     # green

    reset = '\033[0m'
    return f'{colour}[{bar_str}]{reset}  {distance_mm:5.0f} mm'


def render(readings):
    print('\033[H\033[J', end='')   # clear screen, cursor home

    print('╔══════════════════════════════════════════════════════╗')
    print('║     VL53L4CD ToF Sensor Test  —  Left / Right / Rear║')
    print('╚══════════════════════════════════════════════════════╝')
    print()
    print('  (Forward direction handled by LiDAR — no ToF needed)')
    print()

    rows = [
        ('Left',  '  ◄  '),
        ('Right', '  ►  '),
        ('Rear',  '  ▼  '),
    ]
    for name, arrow in rows:
        d = readings.get(name)
        print(f'  {arrow}  {name:6s}   {distance_bar(d)}')

    print()
    print('  ── Colour key ───────────────────────────────────────')
    print('  \033[92m■\033[0m Green  > 150 mm   '
          '\033[93m■\033[0m Yellow  75–150 mm   '
          '\033[91m■\033[0m Red  < 75 mm')
    print()
    print('  Wave hand at each sensor to confirm correct mapping.')
    print('  Ctrl-C to exit.')


# ──────────────────────────────────────────────────────────────────────────────
# MAIN
# ──────────────────────────────────────────────────────────────────────────────

def main():
    sensors, xshuts, i2c = init_sensors()
    interval = 1.0 / DISPLAY_HZ

    try:
        while True:
            t0 = time.monotonic()

            readings = {name: _read_mm(sensor) for name, sensor in sensors.items()}
            render(readings)

            elapsed = time.monotonic() - t0
            sleep_t = interval - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    except KeyboardInterrupt:
        print('\n\nStopping sensors...')
    finally:
        for sensor in sensors.values():
            try:
                sensor.stop_ranging()
            except Exception:
                pass
        # Pull XSHUT LOW — resets all sensors back to 0x29
        for xshut in xshuts:
            try:
                xshut.value = False
                xshut.deinit()
            except Exception:
                pass
        try:
            i2c.deinit()
        except Exception:
            pass
        print('Done.')


if __name__ == '__main__':
    main()
