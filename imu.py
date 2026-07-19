"""
imu.py — LSM6DSOX IMU module for aruco_finder
----------------------------------------------
Hardware : Adafruit LSM6DSOX (6-DoF accel + gyro) at I2C address 0x6A
Bus      : I2C1 — SDA GPIO 2 (Pin 3), SCL GPIO 3 (Pin 5)

Interface
---------
  imu = IMU()
  imu.start()                 # begin background thread
  state = imu.get_state()     # non-blocking, always returns latest data
  imu.stop()                  # clean shutdown

get_state() returns a dict:
  {
    "heading"     : float,   # degrees, 0–360, integrated from gyro-Z
    "pitch"       : float,   # degrees, integrated from gyro-X
    "roll"        : float,   # degrees, integrated from gyro-Y
    "gyro"        : (x, y, z),   # rad/s  — raw gyro
    "accel"       : (x, y, z),   # m/s²   — raw acceleration
    "temperature" : float,   # °C
    "running"     : bool,
    "error"       : str | None,
  }

Heading convention
------------------
  Positive gyro-Z (right-hand rule, Z up) → counter-clockwise → heading decreases.
  The robot's heading increases clockwise (standard compass / arena convention),
  so heading += -gz * dt.
  Call imu.reset_heading() to zero the heading at any time (e.g. at match start).

Drift note
----------
  The LSM6DSOX has no magnetometer, so heading is integrated from the gyro and
  will drift slowly over time. LiDAR scan-matching corrections in the main SLAM
  loop should be used to periodically re-anchor the heading.
"""

import threading
import time
import logging
import math

import board
import busio
from adafruit_lsm6ds.lsm6dsox import LSM6DSOX

log = logging.getLogger(__name__)


# ── tuneable constants ────────────────────────────────────────────────────────

POLL_HZ          = 100          # sensor read rate (LSM6DSOX supports up to 6664 Hz)
GYRO_ZERO_THRESH = 0.01        # rad/s  — readings below this are treated as zero
                                #          (suppresses integration of noise at rest)
CONNECT_RETRY_S  = 2.0          # seconds between reconnect attempts on error
I2C_ADDRESS      = 0x6A        # default LSM6DSOX address (ADO low)
                                # use 0x6B if ADO pulled high


# ── IMU class ─────────────────────────────────────────────────────────────────

class IMU:
    """
    Background-threaded LSM6DSOX driver.
    All public methods are thread-safe.
    """

    def __init__(self, address: int = I2C_ADDRESS, poll_hz: int = POLL_HZ):
        self._address   = address
        self._poll_hz   = poll_hz
        self._dt        = 1.0 / poll_hz

        # integrated angles (degrees)
        self._heading   = 0.0   # yaw   — around Z axis
        self._pitch     = 0.0   # pitch — around X axis
        self._roll      = 0.0   # roll  — around Y axis

        # raw sensor values
        self._gyro      = (0.0, 0.0, 0.0)
        self._accel     = (0.0, 0.0, 0.0)
        self._temp      = 0.0

        self._running   = False
        self._error     = None
        self._sensor    = None
        self._i2c       = None   # reused across reconnects
        self._thread    = None
        self._lock      = threading.Lock()

    # ── public API ────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Connect to the sensor and start the background polling thread."""
        log.info("IMU starting (LSM6DSOX @ 0x%02X, %d Hz)", self._address, self._poll_hz)
        self._connect()                         # raises on hard failure
        self._running = True
        self._thread  = threading.Thread(target=self._loop, daemon=True, name="imu-poll")
        self._thread.start()
        log.info("IMU background thread started")

    def stop(self) -> None:
        """Signal the background thread to stop and wait for it."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        log.info("IMU stopped")

    def get_state(self) -> dict:
        """Non-blocking. Returns a snapshot of the latest IMU state."""
        with self._lock:
            return {
                "heading"     : self._heading,
                "pitch"       : self._pitch,
                "roll"        : self._roll,
                "gyro"        : self._gyro,
                "accel"       : self._accel,
                "temperature" : self._temp,
                "running"     : self._running,
                "error"       : self._error,
            }

    def reset_heading(self) -> None:
        """Zero the integrated heading (call at match start or after SLAM correction)."""
        with self._lock:
            self._heading = 0.0
        log.info("IMU heading reset to 0°")

    def set_heading(self, degrees: float) -> None:
        """Force heading to a known value (e.g. after LiDAR scan-match correction)."""
        with self._lock:
            self._heading = degrees % 360.0
        log.debug("IMU heading set to %.2f°", degrees)

    # ── internal ──────────────────────────────────────────────────────────────

    def _connect(self) -> None:
        """Initialise the I2C bus and sensor object. Reuses bus across reconnects."""
        try:
            if self._i2c is None:
                self._i2c = busio.I2C(board.SCL, board.SDA)
            self._sensor = LSM6DSOX(self._i2c, address=self._address)
            # trigger a read to confirm comms before the thread starts
            _ = self._sensor.acceleration
            _ = self._sensor.gyro
            with self._lock:
                self._error = None
            log.info("LSM6DSOX connected at 0x%02X", self._address)
        except Exception as exc:
            log.error("LSM6DSOX connection failed: %s", exc)
            raise

    def _loop(self) -> None:
        """Background polling loop — runs at POLL_HZ until stop() is called."""
        next_tick = time.monotonic()
        last_tick = time.monotonic()

        while self._running:
            now = time.monotonic()
            if now < next_tick:
                time.sleep(next_tick - now)
            actual_dt = time.monotonic() - last_tick
            last_tick = time.monotonic()
            next_tick += self._dt

            try:
                ax, ay, az = self._sensor.acceleration   # m/s²
                gx, gy, gz = self._sensor.gyro            # rad/s
                temp       = self._sensor.temperature     # °C

                # dead-band: suppress noise when stationary
                gx = 0.0 if abs(gx) < GYRO_ZERO_THRESH else gx
                gy = 0.0 if abs(gy) < GYRO_ZERO_THRESH else gy
                gz = 0.0 if abs(gz) < GYRO_ZERO_THRESH else gz

                # integrate using actual elapsed time — not assumed fixed interval
                d_pitch   =  math.degrees(gx) * actual_dt
                d_roll    =  math.degrees(gy) * actual_dt
                d_heading = -math.degrees(gz) * actual_dt   # negate: CW = positive heading

                with self._lock:
                    self._pitch   += d_pitch
                    self._roll    += d_roll
                    self._heading  = (self._heading + d_heading) #% 360.0
                    self._gyro     = (gx, gy, gz)
                    self._accel    = (ax, ay, az)
                    self._temp     = temp
                    self._error    = None

            except Exception as exc:
                log.warning("IMU read error: %s — retrying in %.1fs", exc, CONNECT_RETRY_S)
                print(f"  [IMU] read error: {exc} — retrying in {CONNECT_RETRY_S}s")
                with self._lock:
                    self._error = str(exc)
                time.sleep(CONNECT_RETRY_S)
                try:
                    self._connect()
                except Exception:
                    pass   # will retry on next loop iteration


# ── standalone test ───────────────────────────────────────────────────────────

if __name__ == "__main__":
    import sys

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s  %(levelname)-8s %(message)s",
        datefmt="%H:%M:%S",
    )

    print("LSM6DSOX IMU standalone test")
    print("Press Ctrl-C to exit\n")

    imu = IMU()
    try:
        imu.start()
    except Exception as e:
        print(f"FATAL: could not start IMU — {e}")
        sys.exit(1)

    try:
        while True:
            s = imu.get_state()
            if s["error"]:
                print(f"  ERROR: {s['error']}")
            else:
                ax, ay, az = s["accel"]
                gx, gy, gz = s["gyro"]
                print(
                    f"  Heading: {s['heading']:6.1f}°  "
                    f"Pitch: {s['pitch']:6.1f}°  "
                    f"Roll: {s['roll']:6.1f}°  | "
                    f"Accel: ({ax:6.3f}, {ay:6.3f}, {az:6.3f}) m/s²  "
                    f"Gyro: ({gx:6.3f}, {gy:6.3f}, {gz:6.3f}) rad/s  "
                    f"Temp: {s['temperature']:.1f}°C"
                )
            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        imu.stop()
        print("Done.")
