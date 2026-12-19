"""
tof_v2.py — VL53L4CX / VL53L4CD ToF sensor array driver for aruco_finder
=========================================================================
Drop-in replacement for tof.py (same ToFArray interface, same get_state() keys).

v2 changes (Dec 5 2026), after the right sensor dropped off mid-run with
Errno 121 and the driver kept reporting its last value (R=53) as if live:
  - A sensor whose read fails now reports None, never a stale value.
  - A sensor that stays silent for 2 s also reports None.
  - After 3 consecutive errors the driver restarts that one sensor
    (its XSHUT low/high, re-init, re-address), at most once every 2 s;
    the other sensors keep running throughout.
  - get_state()["recoveries"] counts restarts per sensor, and the log says
    whether the sensor had fallen back to 0x29 (a power reset) or vanished
    entirely (a wiring / connector fault).
  - No more 0.5 s pause after an error, which held up the healthy sensors.

Changes from tof.py
-------------------
  - Rear XSHUT moved to GPIO23 (the GPIO22 path is faulty, found Dec 4 2026).
  - A sensor that fails at start-up is logged, held in reset and skipped;
    the others keep running and its *_mm value stays None.
    Use start(require_all=True) to make any failure raise instead.
  - Before waking each sensor, confirms 0x29 is free (another sensor's XSHUT
    not holding would otherwise collide on the default address).
  - If start() raises, it cleans up (XSHUT low, I2C closed) before re-raising,
    so a retry starts from a clean bus.
  - Timing budget set explicitly: 50 ms, continuous (20 Hz per sensor).
  - Works with VL53L4CX and VL53L4CD (same die, model ID 0xEBAA) using the
    adafruit_vl53l4cd driver.

Hardware
--------
  Left   — XSHUT GPIO17 — I2C address 0x30
  Right  — XSHUT GPIO27 — I2C address 0x31
  Rear   — XSHUT GPIO23 — I2C address 0x32   (was GPIO22)
  Forward direction is covered by LiDAR — no ToF sensor there.

Mounting offset from robot center (lateral only, confirmed):
  Left / Right sensors: 2.19 inches from centerline.
  NOTE: forward/back offset of L/R sensors, and rear sensor's lateral
  offset, are not yet confirmed — get_state() returns RAW mm only.

Interface
---------
  tof = ToFArray()
  tof.start()                  # or tof.start(require_all=True)
  state = tof.get_state()      # non-blocking
  tof.missing()                # names of sensors that failed start-up
  tof.stop()

get_state() returns:
  {
    "left_mm":  float | None,
    "right_mm": float | None,
    "rear_mm":  float | None,
    "timestamp": float,        # time.monotonic()
    "error": str | None,       # last read error, None when healthy
    "missing": list[str],      # sensors that failed start-up
    "recoveries": dict,        # name -> number of automatic restarts (v2)
  }
  A *_mm value is None if that sensor's last read failed or it has given no
  fresh reading for STALE_S seconds.
"""

import threading
import time
import logging

import board
import digitalio
import busio
import adafruit_vl53l4cd

log = logging.getLogger(__name__)

VERSION = "tof v2 (rear XSHUT GPIO23, stale=None, auto-recover)"

# ── Hardware config (confirmed Dec 4 2026) ────────────────────────────────────
SENSORS = [
    ("left",  board.D17, 0x30),
    ("right", board.D27, 0x31),
    ("rear",  board.D23, 0x32),     # was D22 — that path failed Dec 4 2026
]
DEFAULT_I2C_ADDR = 0x29
EXPECTED_MODEL_ID = 0xEBAA
BOOT_DELAY_S     = 0.10
POLL_HZ          = 10
TIMING_BUDGET_MS = 50
STALE_S          = 2.0     # no fresh reading for this long -> report None
RECOVER_AFTER    = 3       # consecutive read errors before a restart
RECOVER_GAP_S    = 2.0     # minimum time between restarts of one sensor

# Confirmed lateral offset (inches) of left/right sensors from robot centerline.
LATERAL_OFFSET_IN = 2.19


def correct_lateral(raw_mm: float | None, side: str) -> float | None:
    """
    Apply the confirmed lateral mounting offset to a raw left/right ToF
    reading, returning distance-from-robot-centerline in mm.
    NOTE: assumes sensor boresight is parallel to the lateral axis and
    the sensor sits on the robot's front-back centerline. If that's not
    true, this needs a full 2D transform instead — flagged as open.
    """
    if raw_mm is None or side not in ("left", "right"):
        return raw_mm
    return raw_mm + (LATERAL_OFFSET_IN * 25.4)


class ToFArray:
    """Background-threaded ToF ×3 driver. Thread-safe public methods."""

    def __init__(self, poll_hz: int = POLL_HZ):
        self._poll_hz = poll_hz
        self._dt = 1.0 / poll_hz
        self._lock = threading.Lock()
        self._sensors: dict = {}
        self._missing: dict = {}          # name -> reason
        self._state = {
            "left_mm": None, "right_mm": None, "rear_mm": None,
            "timestamp": 0.0, "error": None, "missing": [],
            "recoveries": {},
        }
        self._last_ok: dict = {}          # name -> monotonic time of last good read
        self._err_count: dict = {}        # name -> consecutive read errors
        self._last_recover: dict = {}     # name -> monotonic time of last restart
        self._recoveries: dict = {}       # name -> restart count
        self._running = False
        self._thread: threading.Thread | None = None
        self._i2c = None
        self._xshuts: list = []           # kept so stop() can pull them LOW

    # ── public ────────────────────────────────────────────────────────────────

    def start(self, require_all: bool = False) -> None:
        log.info("ToFArray starting — %s", VERSION)
        try:
            self._init_sensors()
            if not self._sensors:
                raise RuntimeError("no ToF sensors came up: %s" % self._missing)
            if require_all and self._missing:
                raise RuntimeError("ToF sensor(s) failed start-up: %s" % self._missing)
        except Exception:
            self.stop()
            raise
        with self._lock:
            self._state["missing"] = sorted(self._missing)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="tof-poll")
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        for vl53 in self._sensors.values():
            try:
                vl53.stop_ranging()
            except Exception:
                pass
        self._sensors.clear()
        # Pull all XSHUT LOW — resets every sensor back to 0x29
        # so the next run can find them at the default address.
        for xshut in self._xshuts:
            try:
                xshut.value = False
                xshut.deinit()
            except Exception:
                pass
        self._xshuts.clear()
        if self._i2c:
            try:
                self._i2c.deinit()
            except Exception:
                pass
            self._i2c = None
        log.info("ToFArray stopped")

    def get_state(self) -> dict:
        """Non-blocking. Returns latest snapshot (raw mm, no offset correction)."""
        with self._lock:
            s = dict(self._state)
            s["missing"] = list(self._state["missing"])
            s["recoveries"] = dict(self._state["recoveries"])
            return s

    def missing(self) -> dict:
        """Sensors that failed start-up, name -> reason."""
        return dict(self._missing)

    # ── internal ──────────────────────────────────────────────────────────────

    def _scan(self) -> set:
        while not self._i2c.try_lock():
            time.sleep(0.001)
        try:
            return set(self._i2c.scan())
        finally:
            self._i2c.unlock()

    def _init_sensors(self) -> None:
        self._sensors.clear()
        self._missing.clear()
        self._i2c = busio.I2C(board.SCL, board.SDA)

        self._xshuts = []
        for _, pin, _ in SENSORS:
            x = digitalio.DigitalInOut(pin)
            x.direction = digitalio.Direction.OUTPUT
            x.value = False
            self._xshuts.append(x)
        time.sleep(0.05)

        for idx, (name, _, address) in enumerate(SENSORS):
            reason = self._bring_up(idx, name, address)
            if reason:
                self._xshuts[idx].value = False   # hold failed sensor in reset
                self._missing[name] = reason
                log.error("ToF %s FAILED: %s", name, reason)
            else:
                log.info("ToF %s ready @ 0x%02X", name, address)

    def _bring_up(self, idx: int, name: str, address: int) -> str | None:
        """Wake one sensor and move it to its address. Returns None or a failure reason."""
        try:
            present = self._scan()
            if DEFAULT_I2C_ADDR in present:
                return "0x29 occupied before wake — another sensor's XSHUT not holding"
            if address in present:
                return "0x%02X already in use" % address

            self._xshuts[idx].value = True
            time.sleep(BOOT_DELAY_S)
            if DEFAULT_I2C_ADDR not in self._scan():
                return "no ACK at 0x29 after XSHUT high (power / SDA / SCL / XSHUT wire)"

            vl53 = adafruit_vl53l4cd.VL53L4CD(self._i2c, address=DEFAULT_I2C_ADDR)
            vl53.set_address(address)
            time.sleep(0.01)
            present = self._scan()
            if address not in present or DEFAULT_I2C_ADDR in present:
                return "address change to 0x%02X did not stick" % address

            vl53.inter_measurement = 0
            vl53.timing_budget = TIMING_BUDGET_MS
            vl53.start_ranging()
            self._sensors[name] = vl53
            return None
        except Exception as exc:          # OSError 121/110, RuntimeError on model ID
            return "%s: %s" % (type(exc).__name__, exc)

    @staticmethod
    def _read_mm(sensor) -> float | None:
        if sensor.data_ready:
            d_cm = sensor.distance
            sensor.clear_interrupt()
            if d_cm is not None:
                return d_cm * 10.0
        return None

    def _recover(self, name: str) -> None:
        """Restart one sensor in place. Runs in the poll thread (sole I2C user)."""
        idx = [n for n, _, _ in SENSORS].index(name)
        address = SENSORS[idx][2]
        try:
            present = self._scan()
        except Exception as exc:
            log.error("ToF %s recover: bus scan failed: %s", name, exc)
            return
        if DEFAULT_I2C_ADDR in present:
            cause = "sensor had reset to 0x29 (power glitch / brown-out)"
        elif address in present:
            cause = "sensor still ACKs 0x%02X but reads fail" % address
        else:
            cause = "sensor gone from bus (wiring / connector)"
        old = self._sensors.pop(name, None)
        if old is not None:
            try:
                old.stop_ranging()
            except Exception:
                pass
        self._xshuts[idx].value = False
        time.sleep(0.02)
        reason = self._bring_up(idx, name, address)
        self._recoveries[name] = self._recoveries.get(name, 0) + 1
        if reason:
            self._xshuts[idx].value = False
            log.error("ToF %s recover #%d FAILED (%s): %s",
                      name, self._recoveries[name], cause, reason)
        else:
            self._err_count[name] = 0
            log.warning("ToF %s recovered #%d (%s)", name, self._recoveries[name], cause)

    def _loop(self) -> None:
        names = [n for n, _, _ in SENSORS if n not in self._missing]
        start = time.monotonic()
        for n in names:
            self._last_ok[n] = start
            self._err_count[n] = 0
        next_tick = time.monotonic()
        while self._running:
            now = time.monotonic()
            if now < next_tick:
                time.sleep(next_tick - now)
            next_tick = max(next_tick + self._dt, time.monotonic())

            readings, errors = {}, []
            for name in names:
                sensor = self._sensors.get(name)
                if sensor is None:                    # down, awaiting restart
                    errors.append("%s: down" % name)
                    self._err_count[name] = self._err_count.get(name, 0) + 1
                    continue
                try:
                    mm = self._read_mm(sensor)
                    if mm is not None:
                        readings[name] = mm
                        self._last_ok[name] = time.monotonic()
                    self._err_count[name] = 0
                except Exception as exc:
                    errors.append("%s: %s" % (name, exc))
                    self._err_count[name] = self._err_count.get(name, 0) + 1

            now = time.monotonic()
            with self._lock:
                for name in names:
                    key = name + "_mm"
                    if name in readings:
                        self._state[key] = readings[name]
                    elif self._err_count.get(name, 0) > 0 or now - self._last_ok.get(name, 0) > STALE_S:
                        self._state[key] = None        # never report a stale value
                self._state["timestamp"] = now
                self._state["error"] = "; ".join(errors) or None
                self._state["recoveries"] = dict(self._recoveries)

            if errors:
                log.warning("ToF read error: %s", "; ".join(errors))
            for name in names:
                if (self._err_count.get(name, 0) >= RECOVER_AFTER
                        and now - self._last_recover.get(name, 0) >= RECOVER_GAP_S):
                    self._last_recover[name] = now
                    self._recover(name)

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    print(VERSION)
    tof = ToFArray()
    tof.start()
    if tof.missing():
        print("MISSING:", tof.missing())
    print("ToF array running — Ctrl-C to stop\n")
    try:
        while True:
            s = tof.get_state()
            print(
                f"  L={s['left_mm']!s:>7} mm  "
                f"R={s['right_mm']!s:>7} mm  "
                f"Rear={s['rear_mm']!s:>7} mm"
                + (f"  ERR {s['error']}" if s['error'] else "")
                + (f"  restarts {s['recoveries']}" if s['recoveries'] else "")
            )
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        tof.stop()   # always pulls XSHUT LOW and deinits I2C
