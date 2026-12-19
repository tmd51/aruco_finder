"""
lidar.py — STL-19P (D500) LiDAR driver for aruco_finder
=========================================================
Matches the project's sensor-module pattern:
  - Runs as a background thread
  - Non-blocking get_state() returns the latest full 360° scan
  - Handles upside-down mounting via angle remapping
  - Pure Python / pyserial, no ROS required

Hardware notes
--------------
  Port    : /dev/ttyUSB0  (CP2102 USB adapter on the D500 kit)
  Baudrate: 230400
  Protocol: DTOF binary, 47-byte packets, 12 points each, CRC8

Angle convention (robot frame)
------------------------------
  180° = forward  (robot front)
    0° = rear wall  (robot back / home wall)
   90° = right
  270° = left

  This is achieved with inverted=True and angle_offset_deg=90.0.
  The inversion mirrors the raw angle (upside-down mount), then the
  offset rotates so the sensor's physical forward lands at 180°.

  All ±15° sector queries in get_sector_max() use angular distance
  computed via the wrap-safe _angle_dist() helper, so the 0°/360°
  seam is never inside any query window.

Usage
-----
  from lidar import LidarDriver

  lidar = LidarDriver(port="/dev/ttyUSB0")
  lidar.start()

  # In your navigation loop:
  state = lidar.get_state()
  if state:
      scan = state["scan"]   # list of {angle, distance, intensity}
      rpm  = state["rpm"]
      ts   = state["timestamp"]

  # Convenience: longest clear distance in the forward ±15° sector
  fwd = lidar.get_sector_max(center=180, half_width=15)
  # Returns {"angle": float, "distance": int, "intensity": int} or None

  lidar.stop()
"""

import struct
import threading
import time
import serial

# ── CRC8 lookup table (DTOF protocol) ─────────────────────────────────────────
_CRC8_TABLE = [
    0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE,
    0xF2, 0xBF, 0x68, 0x25, 0x8B, 0xC6, 0x11, 0x5C,
    0xA9, 0xE4, 0x33, 0x7E, 0xD0, 0x9D, 0x4A, 0x07,
    0x5B, 0x16, 0xC1, 0x8C, 0x22, 0x6F, 0xB8, 0xF5,
    0x1F, 0x52, 0x85, 0xC8, 0x66, 0x2B, 0xFC, 0xB1,
    0xED, 0xA0, 0x77, 0x3A, 0x94, 0xD9, 0x0E, 0x43,
    0xB6, 0xFB, 0x2C, 0x61, 0xCF, 0x82, 0x55, 0x18,
    0x44, 0x09, 0xDE, 0x93, 0x3D, 0x70, 0xA7, 0xEA,
    0x3E, 0x73, 0xA4, 0xE9, 0x47, 0x0A, 0xDD, 0x90,
    0xCC, 0x81, 0x56, 0x1B, 0xB5, 0xF8, 0x2F, 0x62,
    0x97, 0xDA, 0x0D, 0x40, 0xEE, 0xA3, 0x74, 0x39,
    0x65, 0x28, 0xFF, 0xB2, 0x1C, 0x51, 0x86, 0xCB,
    0x21, 0x6C, 0xBB, 0xF6, 0x58, 0x15, 0xC2, 0x8F,
    0xD3, 0x9E, 0x49, 0x04, 0xAA, 0xE7, 0x30, 0x7D,
    0x88, 0xC5, 0x12, 0x5F, 0xF1, 0xBC, 0x6B, 0x26,
    0x7A, 0x37, 0xE0, 0xAD, 0x03, 0x4E, 0x99, 0xD4,
    0x7C, 0x31, 0xE6, 0xAB, 0x05, 0x48, 0x9F, 0xD2,
    0x8E, 0xC3, 0x14, 0x59, 0xF7, 0xBA, 0x6D, 0x20,
    0xD5, 0x98, 0x4F, 0x02, 0xAC, 0xE1, 0x36, 0x7B,
    0x27, 0x6A, 0xBD, 0xF0, 0x5E, 0x13, 0xC4, 0x89,
    0x63, 0x2E, 0xF9, 0xB4, 0x1A, 0x57, 0x80, 0xCD,
    0x91, 0xDC, 0x0B, 0x46, 0xE8, 0xA5, 0x72, 0x3F,
    0xCA, 0x87, 0x50, 0x1D, 0xB3, 0xFE, 0x29, 0x64,
    0x38, 0x75, 0xA2, 0xEF, 0x41, 0x0C, 0xDB, 0x96,
    0x42, 0x0F, 0xD8, 0x95, 0x3B, 0x76, 0xA1, 0xEC,
    0xB0, 0xFD, 0x2A, 0x67, 0xC9, 0x84, 0x53, 0x1E,
    0xEB, 0xA6, 0x71, 0x3C, 0x92, 0xDF, 0x08, 0x45,
    0x19, 0x54, 0x83, 0xCE, 0x60, 0x2D, 0xFA, 0xB7,
    0x5D, 0x10, 0xC7, 0x8A, 0x24, 0x69, 0xBE, 0xF3,
    0xAF, 0xE2, 0x35, 0x78, 0xD6, 0x9B, 0x4C, 0x01,
    0xF4, 0xB9, 0x6E, 0x23, 0x8D, 0xC0, 0x17, 0x5A,
    0x06, 0x4B, 0x9C, 0xD1, 0x7F, 0x32, 0xE5, 0xA8,
]

# ── Protocol constants ─────────────────────────────────────────────────────────
_HEADER_BYTE  = 0x54
_VER_LEN_BYTE = 0x2C
_PACKET_LEN   = 47      # 19 Dec 2026: was 49. The LD19 / STL-19P packet is 47 bytes
                        # (2 header, 2 speed, 2 start, 36 data, 2 end, 2 time, 1 CRC).
                        # Reading 49 ate the next packet's header, so every second
                        # packet was lost: ~250 of ~500 points per turn.
_POINTS_PER   = 12

# ── Named sectors used by navigation code ─────────────────────────────────────
#   All centered on the robot-frame angles defined in the docstring above.
#   Each entry: (label, center_deg)
SECTORS = [
    ("FORWARD",        180),
    ("FORWARD_RIGHT",  225),
    ("RIGHT",          270),
    ("REAR_RIGHT",     315),
    ("REAR",             0),   # ← at 0°; _angle_dist() handles the seam safely
    ("REAR_LEFT",       45),
    ("LEFT",            90),
    ("FORWARD_LEFT",   135),
]


def _crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = _CRC8_TABLE[(crc ^ b) & 0xFF]
    return crc


def _angle_dist(a: float, b: float) -> float:
    """Wrap-safe angular distance between two angles in [0, 360).  Result in [0, 180]."""
    d = abs(a - b) % 360.0
    return d if d <= 180.0 else 360.0 - d


def _parse_packet(packet: bytes) -> dict | None:
    """Parse one 47-byte DTOF packet.  Returns dict or None on error."""
    if len(packet) != _PACKET_LEN:
        return None
    if packet[0] != _HEADER_BYTE or packet[1] != _VER_LEN_BYTE:
        return None

    # CRC covers bytes [0..45] (the timestamp is 44-45); byte 46 is the CRC
    received_crc = packet[46]
    if received_crc != _crc8(packet[:46]):
        return None

    _, _, speed_raw, start_raw = struct.unpack_from("<BBHH", packet, 0)

    points_raw = []
    offset = 6
    for _ in range(_POINTS_PER):
        dist, inten = struct.unpack_from("<HB", packet, offset)
        points_raw.append((dist, inten))
        offset += 3

    end_raw, timestamp = struct.unpack_from("<HH", packet, 42)

    start_angle = (start_raw % 36000) / 100.0
    end_angle   = (end_raw   % 36000) / 100.0
    angle_diff  = (end_angle - start_angle + 360.0) % 360.0
    angle_inc   = angle_diff / (_POINTS_PER - 1) if _POINTS_PER > 1 else 0.0

    scan_points = [
        {
            "angle":     (start_angle + i * angle_inc) % 360.0,
            "distance":  dist,
            "intensity": inten,
        }
        for i, (dist, inten) in enumerate(points_raw)
    ]

    return {
        "rpm":       speed_raw / 100.0,
        "start":     start_angle,
        "end":       end_angle,
        "timestamp": timestamp,
        "points":    scan_points,
    }


class LidarDriver:
    """
    Background-thread driver for the LDRobot STL-19P (D500 kit).

    Parameters
    ----------
    port            : serial port, default "/dev/ttyUSB0"
    baudrate        : 230400 (fixed for STL-19P)
    inverted        : True when the LiDAR is mounted upside-down (default True)
    angle_offset_deg: applied after inversion; 90.0 places robot forward at 180°
    min_dist_mm     : discard readings below this (avoids chassis self-reflection)
    max_dist_mm     : discard readings above this (3000 mm covers the arena)
    """

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 230400,
        inverted: bool = True,
        angle_offset_deg: float = 90.0,   # ← 90° offset → forward = 180°
        min_dist_mm: int = 50,
        max_dist_mm: int = 3000,
    ):
        self._port       = port
        self._baudrate   = baudrate
        self._inverted   = inverted
        self._offset     = angle_offset_deg
        self._min_dist   = min_dist_mm
        self._max_dist   = max_dist_mm

        self._lock   = threading.Lock()
        self._state: dict | None = None
        self._running = False
        self._thread: threading.Thread | None = None
        self._ser: serial.Serial | None = None

        self._sweep_buf: list[dict] = []
        self._last_start: float | None = None

    # ── Public API ─────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Open serial port and begin background reading."""
        self._ser = serial.Serial(self._port, baudrate=self._baudrate, timeout=1.0)
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True, name="lidar")
        self._thread.start()

    def stop(self) -> None:
        """Stop background thread and close serial port."""
        self._running = False
        if self._thread:
            self._thread.join(timeout=3.0)
        if self._ser and self._ser.is_open:
            self._ser.close()

    def get_state(self) -> dict | None:
        """
        Non-blocking.  Returns the most recent complete 360° scan, or None.

        Keys
        ----
        "scan"      : list of {"angle": float°, "distance": int mm, "intensity": int}
                      sorted by angle ascending; 0°/360° seam is at the robot rear.
        "rpm"       : float — rotor speed
        "timestamp" : float — time.monotonic() at sweep completion
        """
        with self._lock:
            return self._state

    def get_sector_max(
        self,
        center: float,
        half_width: float = 15.0,
        scan: list | None = None,
    ) -> dict | None:
        """
        Return the point with the LONGEST distance within center ± half_width degrees.
        Uses wrap-safe angular distance so the 0°/360° seam is never a problem.

        Parameters
        ----------
        center     : sector centre angle in robot frame (e.g. 180 for forward)
        half_width : half-width of the window in degrees (default 15)
        scan       : pass an already-fetched scan list to avoid a second lock;
                     if None the current state is fetched automatically.

        Returns {"angle", "distance", "intensity"} or None if no points found.
        """
        if scan is None:
            state = self.get_state()
            if state is None:
                return None
            scan = state["scan"]

        candidates = [
            p for p in scan
            if _angle_dist(p["angle"], center) <= half_width
        ]
        return max(candidates, key=lambda p: p["distance"]) if candidates else None

    def get_all_sectors(self, half_width: float = 15.0) -> dict:
        """
        Return get_sector_max() for all 8 named directions in one call.

        Returns a dict keyed by sector label, e.g.:
          {
            "FORWARD":       {"angle": 180.3, "distance": 845, "intensity": 187},
            "FORWARD_RIGHT": {"angle": 224.8, "distance": 612, "intensity": 201},
            ...
            "REAR":          {"angle":   0.5, "distance": 210, "intensity": 193},
          }
        Missing sectors (no data) map to None.
        """
        state = self.get_state()
        if state is None:
            return {label: None for label, _ in SECTORS}
        scan = state["scan"]
        return {
            label: self.get_sector_max(center, half_width, scan)
            for label, center in SECTORS
        }

    # ── Internal ───────────────────────────────────────────────────────────────

    def _correct(self, angle: float) -> float:
        """Apply inversion and offset to a raw sensor angle."""
        if self._inverted:
            angle = (360.0 - angle) % 360.0
        return (angle + self._offset) % 360.0

    def _run(self) -> None:
        ser = self._ser
        while self._running:
            try:
                raw = ser.read_until(bytes([_HEADER_BYTE, _VER_LEN_BYTE]))
                if len(raw) < 2:
                    continue
                rest = ser.read(_PACKET_LEN - 2)
                if len(rest) != _PACKET_LEN - 2:
                    continue

                parsed = _parse_packet(bytes([_HEADER_BYTE, _VER_LEN_BYTE]) + rest)
                if parsed is None:
                    continue

                self._accumulate(parsed)

            except serial.SerialException as exc:
                print(f"[lidar] Serial error: {exc}")
                time.sleep(0.1)
            except Exception as exc:
                print(f"[lidar] Unexpected: {exc}")
                time.sleep(0.1)

    def _accumulate(self, parsed: dict) -> None:
        start = parsed["start"]

        # Revolution boundary: angle resets near 0° after ~360°
        if self._last_start is not None and start < self._last_start - 10.0:
            self._publish_sweep(parsed["rpm"])
            self._sweep_buf = []

        self._last_start = start

        for pt in parsed["points"]:
            if pt["distance"] == 0:
                continue
            if not (self._min_dist <= pt["distance"] <= self._max_dist):
                continue
            self._sweep_buf.append({
                "angle":     self._correct(pt["angle"]),
                "distance":  pt["distance"],
                "intensity": pt["intensity"],
            })

    def _publish_sweep(self, rpm: float) -> None:
        if not self._sweep_buf:
            return
        sweep = sorted(self._sweep_buf, key=lambda p: p["angle"])
        with self._lock:
            self._state = {
                "scan":      sweep,
                "rpm":       rpm,
                "timestamp": time.monotonic(),
            }


# ── Standalone test ────────────────────────────────────────────────────────────
if __name__ == "__main__":
    import sys

    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"

    print(f"[lidar_test] Opening {port} at 230400 baud")
    print("[lidar_test] Mount: INVERTED, offset 90° → forward = 180°, rear = 0°")
    print("[lidar_test] Reporting max distance in ±15° sectors at 45° spacings")
    print("[lidar_test] Press Ctrl-C to stop\n")

    lidar = LidarDriver(port=port, inverted=True, angle_offset_deg=90.0)
    lidar.start()

    # Wait for first sweep
    print("[lidar_test] Waiting for first sweep … ", end="", flush=True)
    while lidar.get_state() is None:
        time.sleep(0.1)
    print("OK\n")

    last_ts = None
    try:
        while True:
            state = lidar.get_state()
            if state is None or state["timestamp"] == last_ts:
                time.sleep(0.05)
                continue

            last_ts = state["timestamp"]
            scan    = state["scan"]
            rpm     = state["rpm"]
            dists   = [p["distance"] for p in scan]

            print(
                f"RPM: {rpm:6.1f}  |  points: {len(scan):4d}  |  "
                f"dist min: {min(dists):5d} mm  max: {max(dists):5d} mm"
            )

            # Print all 8 sectors
            sectors = lidar.get_all_sectors(half_width=15.0)
            for label, center in SECTORS:
                hit = sectors[label]
                if hit:
                    print(
                        f"  {label:<16s} ({center:3d}°) → "
                        f"{hit['distance']:5d} mm  "
                        f"@ {hit['angle']:6.1f}°  "
                        f"int {hit['intensity']:3d}"
                    )
                else:
                    print(f"  {label:<16s} ({center:3d}°) → no data")
            print()

            time.sleep(0.2)   # ~5 Hz display rate; sweeps arrive at ~10 Hz

    except KeyboardInterrupt:
        print("\n[lidar_test] Stopping …")
    finally:
        lidar.stop()
        print("[lidar_test] Done.")
