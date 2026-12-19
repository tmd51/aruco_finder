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

Zero-rate bias (added 28 Sep 2026)
----------------------------------
  A gyro at rest does not read exactly zero. Measured on this robot:
  -0.081 deg/s, which integrates to about -1 deg over a 12 s leg and about
  -12 deg over a 150 s scored run -- landing straight on the pose estimate the
  robot needs to get home. Heading-hold cannot help: it holds the heading the
  gyro REPORTS, so a biased gyro means a confidently wrong heading.

  So the loop now subtracts a per-axis bias BEFORE the dead-band and before
  integration:
        corrected = raw - bias   ->   dead-band   ->   integrate

  Getting a bias:
    imu.calibrate_bias(seconds=10)   # robot must be STILL; returns a dict
    imu.save_bias()                  # -> imu_bias.json, next to this file
    IMU(auto_bias_s=8.0)             # measure at start(), the usual path
    IMU(load_bias=True)              # reuse the saved one instead of measuring

  Measuring beats loading: bias moves with temperature, so a value from last
  week is a guess. calibrate_bias() REFUSES a sample taken while the robot is
  moving (it watches the spread of the readings), because baking motion into
  the bias is worse than having no bias at all.

  Dead-band interaction: GYRO_ZERO_THRESH used to be 0.01 rad/s (0.57 deg/s),
  large enough to swallow real slow rotation. With the bias removed the
  dead-band only has to cover sensor noise, so the default is now 0.002 rad/s
  (0.11 deg/s). heading_hold.py requires it to be at or below that.
"""

import json
import os
import threading
import time
import logging
import math

import board
import busio
from adafruit_lsm6ds.lsm6dsox import LSM6DSOX

log = logging.getLogger(__name__)


class MovingDuringCalibration(RuntimeError):
    """Raised when a bias sample was taken while the robot was not still."""


# ── tuneable constants ────────────────────────────────────────────────────────

POLL_HZ          = 100          # sensor read rate (LSM6DSOX supports up to 6664 Hz)
GYRO_ZERO_THRESH = 0.002       # rad/s  — readings below this are treated as zero
                                #          (suppresses integration of noise at rest).
                                #          Was 0.01 (= 0.57 deg/s) before the bias
                                #          fix, which was large enough to hide real
                                #          slow rotation. See the header.
CONNECT_RETRY_S  = 2.0          # seconds between reconnect attempts on error
I2C_ADDRESS      = 0x6A        # default LSM6DSOX address (ADO low)
                                # use 0x6B if ADO pulled high

BIAS_PATH        = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "imu_bias.json")
BIAS_SAMPLE_HZ   = 50.0         # rate at which calibrate_bias() takes samples
BIAS_MAX_STD     = 0.010       # rad/s — per-axis spread above this means the
                                #         robot was moving; the sample is refused
BIAS_MAX_ABS     = 0.200       # rad/s — a "bias" larger than 11 deg/s is not a
                                #         bias, it is a rotating robot
BIAS_MAX_AGE_H   = 12.0         # hours — load_bias() warns beyond this, because
                                #         zero-rate offset moves with temperature


# ── IMU class ─────────────────────────────────────────────────────────────────

class IMU:
    """
    Background-threaded LSM6DSOX driver.
    All public methods are thread-safe.
    """

    def __init__(self, address: int = I2C_ADDRESS, poll_hz: int = POLL_HZ,
                 bias=None, auto_bias_s: float = 0.0, load_bias: bool = False,
                 bias_path: str = BIAS_PATH):
        """
        bias        : (gx, gy, gz) rad/s to subtract, if you already have one
        auto_bias_s : if > 0, start() measures the bias for this long before the
                      polling thread begins. The robot MUST be still.
        load_bias   : if True and no explicit bias was given, read bias_path.
                      Ignored when auto_bias_s > 0 -- a fresh measurement wins.
        """
        self._address   = address
        self._poll_hz   = poll_hz
        self._dt        = 1.0 / poll_hz
        self._bias_path = bias_path
        self._auto_bias_s = float(auto_bias_s)
        self._bias      = (0.0, 0.0, 0.0)
        self._bias_meta = {"source": "none"}
        if bias is not None:
            self._bias = tuple(float(v) for v in bias)
            self._bias_meta = {"source": "caller"}
        elif load_bias and auto_bias_s <= 0.0:
            try:
                self.load_bias()
            except Exception as exc:
                log.warning("could not load gyro bias: %s — continuing with zero", exc)

        # integrated angles (degrees)
        self._heading   = 0.0   # yaw   — around Z axis
        self._pitch     = 0.0   # pitch — around X axis
        self._roll      = 0.0   # roll  — around Y axis

        # raw sensor values
        self._gyro      = (0.0, 0.0, 0.0)
        self._accel     = (0.0, 0.0, 0.0)
        self._temp      = 0.0

        self._running   = False
        self._pause     = threading.Event()   # held while calibrate_bias() reads
        self._error     = None
        self._sensor    = None
        self._i2c       = None   # reused across reconnects
        self._thread    = None
        self._lock      = threading.Lock()

    # ── public API ────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Connect to the sensor and start the background polling thread.

        With auto_bias_s > 0 the zero-rate bias is measured first, which means
        start() blocks for that long and the robot must be still for it.
        """
        log.info("IMU starting (LSM6DSOX @ 0x%02X, %d Hz)", self._address, self._poll_hz)
        self._connect()                         # raises on hard failure
        if self._auto_bias_s > 0.0:
            try:
                self.calibrate_bias(self._auto_bias_s)
            except MovingDuringCalibration as exc:
                log.warning("gyro bias NOT measured: %s", exc)
                print("  [IMU] bias not measured — %s" % exc)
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
                "gyro_bias"   : self._bias,   # rad/s, already subtracted above
            }

    # ── zero-rate bias ────────────────────────────────────────────────────────

    def get_bias(self) -> tuple:
        with self._lock:
            return self._bias

    def set_bias(self, bias, meta=None) -> None:
        with self._lock:
            self._bias = tuple(float(v) for v in bias)
            self._bias_meta = meta or {"source": "caller"}
        log.info("gyro bias set to (%.5f, %.5f, %.5f) rad/s", *self._bias)

    def bias_info(self) -> dict:
        with self._lock:
            d = dict(self._bias_meta)
            d["bias_rad_s"] = self._bias
            d["bias_deg_s"] = tuple(math.degrees(v) for v in self._bias)
        return d

    def calibrate_bias(self, seconds: float = 10.0, sample_hz: float = BIAS_SAMPLE_HZ,
                       max_std: float = BIAS_MAX_STD, max_abs: float = BIAS_MAX_ABS):
        """Average the gyro while the robot is STILL, and use that as the bias.

        Works whether or not the polling thread is running. Raises
        MovingDuringCalibration if the readings are too spread out or too large
        to be a zero-rate offset -- a bias measured while moving is worse than
        no bias at all, so this refuses rather than guessing.
        """
        n = max(20, int(seconds * sample_hz))
        period = 1.0 / sample_hz
        gx_s, gy_s, gz_s = [], [], []

        # pause the polling thread: two threads reading the same I2C device is
        # asking for interleaved transactions
        self._pause.set()
        time.sleep(2.0 / self._poll_hz)
        t_start = time.monotonic()
        try:
            for _ in range(n):
                try:
                    gx, gy, gz = self._sensor.gyro          # raw, un-corrected
                except Exception as exc:
                    log.warning("bias sample failed: %s", exc)
                    time.sleep(period)
                    continue
                gx_s.append(gx); gy_s.append(gy); gz_s.append(gz)
                time.sleep(period)
        finally:
            self._pause.clear()

        if len(gz_s) < 20:
            raise RuntimeError("gyro bias: only %d samples — sensor not responding"
                               % len(gz_s))

        def mean(v):
            return sum(v) / len(v)

        def std(v):
            m = mean(v)
            return math.sqrt(sum((x - m) ** 2 for x in v) / len(v))

        bias = (mean(gx_s), mean(gy_s), mean(gz_s))
        spread = (std(gx_s), std(gy_s), std(gz_s))
        elapsed = time.monotonic() - t_start

        if max(abs(b) for b in bias) > max_abs:
            raise MovingDuringCalibration(
                "mean rate %.3f rad/s is too large to be a zero-rate offset — "
                "was the robot moving?" % max(abs(b) for b in bias))
        if max(spread) > max_std:
            raise MovingDuringCalibration(
                "readings vary by %.4f rad/s (limit %.4f) — the robot was not "
                "still" % (max(spread), max_std))

        meta = {
            "source": "measured",
            "seconds": round(elapsed, 2),
            "samples": len(gz_s),
            "std_rad_s": spread,
            "measured_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        }
        try:
            meta["temperature_c"] = round(self._sensor.temperature, 1)
        except Exception:
            pass
        self.set_bias(bias, meta)

        log.info("gyro bias measured over %.1f s: z = %.5f rad/s (%.3f deg/s)",
                 elapsed, bias[2], math.degrees(bias[2]))
        return self.bias_info()

    def save_bias(self, path: str = None) -> str:
        """Write the current bias to JSON so another script can reuse it."""
        path = path or self._bias_path
        d = self.bias_info()
        d["bias_rad_s"] = list(d["bias_rad_s"])
        d["bias_deg_s"] = list(d["bias_deg_s"])
        if "std_rad_s" in d:
            d["std_rad_s"] = list(d["std_rad_s"])
        with open(path, "w") as fh:
            json.dump(d, fh, indent=1)
        log.info("gyro bias saved to %s", path)
        return path

    def load_bias(self, path: str = None) -> dict:
        """Read a saved bias. Warns if it is old: the offset moves with temperature."""
        path = path or self._bias_path
        with open(path) as fh:
            d = json.load(fh)
        bias = d.get("bias_rad_s")
        if not bias or len(bias) != 3:
            raise ValueError("%s has no usable bias_rad_s" % path)
        stamp = d.get("measured_utc")
        if stamp:
            try:
                age_h = (time.time() - time.mktime(
                    time.strptime(stamp, "%Y-%m-%dT%H:%M:%SZ"))) / 3600.0
                if age_h > BIAS_MAX_AGE_H:
                    log.warning("gyro bias in %s is %.1f h old — measure a fresh "
                                "one if the robot has warmed up or cooled down",
                                path, age_h)
            except Exception:
                pass
        d["source"] = "file:%s" % os.path.basename(path)
        self.set_bias(bias, d)
        return self.bias_info()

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
            if self._pause.is_set():
                # calibrate_bias() owns the sensor. Skip this tick entirely --
                # including the dt, so the pause is not integrated as motion.
                time.sleep(0.02)
                last_tick = time.monotonic()
                next_tick = last_tick + self._dt
                continue

            actual_dt = time.monotonic() - last_tick
            last_tick = time.monotonic()
            next_tick += self._dt

            try:
                ax, ay, az = self._sensor.acceleration   # m/s²
                gx, gy, gz = self._sensor.gyro            # rad/s, raw
                temp       = self._sensor.temperature     # °C

                # zero-rate bias FIRST, so the dead-band only has to cover noise
                # rather than a standing offset, and integration starts from a
                # true zero. get_state() reports the corrected values.
                bx, by, bz = self._bias
                gx -= bx
                gy -= by
                gz -= bz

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
