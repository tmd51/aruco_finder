"""
tof.py — VL53L4CD ToF sensor array driver for aruco_finder
=============================================================
Background-thread driver matching the imu.py / lidar.py pattern:
  - Non-blocking get_state() returns latest readings for all 3 sensors
  - Same XSHUT init sequence validated in tof_test.py

Hardware
--------
 # Left   — XSHUT GPIO17 — I2C address 0x30
  Right  — XSHUT GPIO27 — I2C address 0x31
  Rear   — XSHUT GPIO22 — I2C address 0x32
  Forward direction is covered by LiDAR — no ToF sensor there.

Mounting offset from robot center (lateral only, confirmed):
  Left / Right sensors: 2.19 inches from centerline.
  NOTE: forward/back offset of L/R sensors, and rear sensor's lateral
  offset, are not yet confirmed — get_state() returns RAW mm only.
  Use correct_lateral() below for the confirmed lateral component,
  and treat any forward/back offset as an open item until confirmed.

Interface
---------
  tof = ToFArray()
  tof.start()
  state = tof.get_state()   # non-blocking
  tof.stop()

get_state() returns:
  {
    "left_mm":  float | None,
    "right_mm": float | None,
    "rear_mm":  float | None,
    "timestamp": float,       # time.monotonic()
    "error": str | None,
  }
"""

import threading
import time
import logging

import board
import digitalio
import busio
import adafruit_vl53l4cd

log = logging.getLogger(__name__)

# ── Hardware config (confirmed) ───────────────────────────────────────────────
SENSORS = [
     ("left",  board.D17, 0x30),
     ("right", board.D27, 0x31),
     ("rear",  board.D22, 0x32),
]
DEFAULT_I2C_ADDR = 0x29
BOOT_DELAY_S     = 0.10
POLL_HZ          = 10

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
    """Background-threaded VL53L4CD ×3 driver. Thread-safe public methods."""

    def __init__(self, poll_hz: int = POLL_HZ):
        self._poll_hz = poll_hz
        self._dt = 1.0 / poll_hz
        self._lock = threading.Lock()
        self._sensors: dict = {}
        self._state = {
            "left_mm": None, "right_mm": None, "rear_mm": None,
            "timestamp": 0.0, "error": None,
        }
        self._running = False
        self._thread: threading.Thread | None = None
        self._i2c = None
        self._xshuts: list = []   # kept so stop() can pull them LOW

    def start(self) -> None:
        log.info("ToFArray starting (left/right/rear @ 0x30/0x31/0x32)")
        self._init_sensors()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="tof-poll")
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        for vl53 in self._sensors.values():
            try:
                vl53.stop_ranging()
            except Exception:
                pass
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
            return dict(self._state)

    # ── internal ──────────────────────────────────────────────────────────────

    def _init_sensors(self) -> None:
        self._i2c = busio.I2C(board.SCL, board.SDA)

        self._xshuts = []
        for _, pin, _ in SENSORS:
            x = digitalio.DigitalInOut(pin)
            x.direction = digitalio.Direction.OUTPUT
            x.value = False
            self._xshuts.append(x)
        time.sleep(0.05)

        for idx, (name, _, address) in enumerate(SENSORS):
            self._xshuts[idx].value = True
            time.sleep(BOOT_DELAY_S)
            vl53 = adafruit_vl53l4cd.VL53L4CD(self._i2c, address=DEFAULT_I2C_ADDR)
            vl53.set_address(address)
            vl53.start_ranging()
            self._sensors[name] = vl53
            log.info("ToF %s ready @ 0x%02X", name, address)

    @staticmethod
    def _read_mm(sensor) -> float | None:
        if sensor.data_ready:
            d_cm = sensor.distance
            sensor.clear_interrupt()
            if d_cm is not None:
                return d_cm * 10.0
        return None

    def _loop(self) -> None:
        next_tick = time.monotonic()
        while self._running:
            now = time.monotonic()
            if now < next_tick:
                time.sleep(next_tick - now)
            next_tick += self._dt

            try:
                left = self._read_mm(self._sensors["left"])
                right = self._read_mm(self._sensors["right"])
                rear = self._read_mm(self._sensors["rear"])
                with self._lock:
                    if left is not None:
                        self._state["left_mm"] = left
                    if right is not None:
                        self._state["right_mm"] = right
                    if rear is not None:
                        self._state["rear_mm"] = rear
                    self._state["timestamp"] = time.monotonic()
                    self._state["error"] = None
            except Exception as exc:
                log.warning("ToF read error: %s", exc)
                with self._lock:
                    self._state["error"] = str(exc)
                time.sleep(0.5)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    tof = ToFArray()
    tof.start()
    print("ToF array running — Ctrl-C to stop\n")
    try:
        while True:
            s = tof.get_state()
            print(
                f"  L={s['left_mm']!s:>7} mm  "
                f"R={s['right_mm']!s:>7} mm  "
                f"Rear={s['rear_mm']!s:>7} mm"
            )
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        tof.stop()   # always pulls XSHUT LOW and deinits I2C
