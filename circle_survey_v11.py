#!/usr/bin/env python3
"""
circle_survey_v11.py — circle-touch survey for aruco_finder
===========================================================
Drives the survey map out at 0.35, touches each target, comes home at race
speed, plans the 150 s race from what it measured, shows the results and asks
whether to accept the plan.

    cd ~/aruco_finder && source venv/bin/activate

    python3 circle_survey_v11.py --dry-run              # no motors: check the map, show the plan
    python3 circle_survey_v11.py --dwell 5              # first record-only run, 5 s target stops
    python3 circle_survey_v11.py --fwd 7 --strafe 5     # race speeds for this run's return trip
    python3 circle_survey_v11.py                        # asks for race speeds (Enter = column D)
    python3 circle_survey_v11.py --correct              # nudge back onto each waypoint at stops
    python3 circle_survey_v11.py --sim --fwd 7 --strafe 5   # the whole flow against a simulated robot

SPACE BAR stops the robot at any time and goes straight to planning with what was
measured. Ctrl-C does the same.

What happens, in order (the agreed plan, 6-8 Oct 2026)
  1. Load survey_map_v1.ods and check it before anything moves: rebuild the
     coordinates, compare with the point table, check every move against the
     wall file, check the speeds, predict the time. Work out a fallback race plan
     from the sheet alone.
  2. Preflight: Pico, firmware, odometry, IMU drift, LiDAR, three ToF, log, and a
     wall check at home.
  3. Drive out at 0.35, holding heading North the whole way. Forward moves end on
     encoder distance, strafes on lateral counts; rear ToF or front LiDAR holds the
     along-track position during a strafe when one wall is in range for the
     whole strafe.
  4. Stop at every corner for a wall snapshot, and at every target for the full
     one: LED on as the measurement starts, lit for 5 s while the robot drives on.
     Stops end when the readings are steady (about 1 s, 2 s ceiling) unless
     --dwell is given. The stops file is rewritten after every stop.
  5. Return home at race speed by reversing the moves and skipping the stubs.
  6. Plan the race from the measured times (1 s per touch, 150 s).
  7. Show the stops, the per-move speed report, all messages and the plan.
  8. Ask: accept / new survey map / quit.

Everything is written to ~/aruco_data/survey_<stamp>/. Each run's speed report is
also appended to ~/aruco_data/segments_all.csv so runs can be compared.

ASSUMPTIONS THAT THE FIRST RUNS CHECK (constants below, all in one place)
  * Sensor positions: side ToFs 55.6 mm either side of the centre line at the
    robot's centre fore/aft; rear ToF on the rear face; LiDAR at the centre.
    A consistent offset between predicted and measured wall distances at every
    stop is these, not driving error.
  * LiDAR handedness: lidar.py says 270 = left, run1 says 90 = left. Preflight
    measures it at home against the left ToF and uses what it finds.
  * Lateral counts per mm 10.39 (28 Sep strafe test).
"""

import argparse
import csv
import json
import math
import os
import select
import signal
import statistics
import subprocess
import sys
import threading
import time
import zipfile
from xml.etree import ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SCRIPT_VERSION = "circle-survey-v11"
# v11 (19 Nov 2026): preflight recovers a silent Pico by itself. PICO_BUSY
# refuses if another program holds the port; any other silence gets one hard
# reset (machine.reset(), from main.py hung, >>> or raw REPL) before
# ODOM_STALE refuses. ToF starts before the IMU (OSError 121 when the IMU
# was already polling) and is retried up to 3 times.

# ============================================================================
# CONSTANTS
# ============================================================================

IN = 25.4

# --- speeds -----------------------------------------------------------------
SURVEY_DUTY        = 0.35          # outbound, forward and strafe (agreed 8 Oct)
FWD_LAW            = (372.0, -24.5)   # v = a * duty + b, mm/s  (Run 1, 21 Sep)
STRAFE_LAW         = (310.0, -27.0)   # 28 Sep strafe sweep
FWD_FLOOR_DUTY     = 0.09          # just above the 0.066 forward breakaway
STRAFE_FLOOR_DUTY  = 0.17          # just above the 0.15 strafe breakaway
COUNTS_PER_MM_FWD  = 8.34
COUNTS_PER_MM_LAT  = 10.39

# limits on a speed code (tens of percent: 7 = 70 %)
FWD_WARN, FWD_MAX, FWD_MIN       = 8.5, 9.0, 0.7
STRAFE_WARN, STRAFE_MAX, STRAFE_MIN = 5.0, 7.0, 1.5

# --- the ramp ("acceleration similar to the square test", made explicit) -----
A_UP_MM_S2         = 300.0
A_DN_MM_S2         = 300.0
V_APPROACH_MM_S    = 25.0          # speed the decel ramp aims to arrive at
COAST_S            = 0.11          # the robot keeps moving this long after a cut
ARRIVE_TOL_MM      = 6.0           # survey out: land tight, the map is built from here
CREEP_MAX_S        = 1.5
RACE_ARRIVE_TOL_MM = 15.0          # race-speed moves: the circles are 6 in across, and
RACE_CREEP_MAX_S   = 0.5           #   creeping cost 1-2 s a move (9 Oct, fwd 8 / strafe 6)
TWIST_HZ           = 20.0

# --- stops ------------------------------------------------------------------
SETTLE_S           = 0.35
CORNER_COLLECT_S   = 0.5
TARGET_MIN_S       = 0.5
TARGET_MAX_S       = 2.0
STEADY_MM          = 4.0
LED_ON_S           = 5.0
LED_BLANK_S        = 0.3
LED_BCM            = 25            # LED on the Pi 5 header, BCM 25 (physical 22)

# --- race and planning --------------------------------------------------------
RACE_S             = 150.0
RACE_MARGIN_S      = 5.0
TOUCH_S            = 1.0
RACE_CORNER_S      = 0.25
SURVEY_LIMIT_S     = 240.0

# --- robot geometry and sensor positions --------------------------------------
# Defaults below; robot_geometry.json beside this script overrides them.
# Reference point = wheel centre (midway between the axles, on the centreline).
GEOMETRY_FILE      = os.path.join(HERE, "robot_geometry.json")
HALF_W             = 75.0          # 150 mm wide (X)
BODY_FRONT         = 154.5         # wheel centre to the front-most point
BODY_REAR          = 63.5          # wheel centre to the rear face
TOF_SIDE_OFF       = 55.6          # 2.19 in from the centre line (tof.py)
TOF_SIDE_FWD       = 0.0
TOF_REAR_OFF       = 63.5          # rear ToF on the rear face
LIDAR_FWD_OFF      = 88.9          # LiDAR 3.5 in ahead of the wheel centre
TOF_BIAS           = 15.0          # ToF raw reads this much long
LIDAR_BIAS         = 17.0          # LiDAR raw reads this much short
SIDE_TOF_TRUST     = 150.0
GEOMETRY_SOURCE    = "built-in defaults"


def load_geometry(path=None):
    """Read robot_geometry.json (keys starting '_' are notes)."""
    global HALF_W, BODY_FRONT, BODY_REAR, TOF_SIDE_OFF, TOF_SIDE_FWD, TOF_REAR_OFF
    global LIDAR_FWD_OFF, TOF_BIAS, LIDAR_BIAS, SIDE_TOF_TRUST, TOF_BODY_INSET
    global COUNTS_PER_MM_LAT, COUNTS_PER_MM_FWD, GEOMETRY_SOURCE
    path = path or GEOMETRY_FILE
    if not os.path.exists(path):
        GEOMETRY_SOURCE = "built-in defaults (no %s)" % os.path.basename(path)
        return
    with open(path) as fh:
        g = json.load(fh)
    HALF_W = float(g.get("body_half_width_mm", HALF_W))
    BODY_FRONT = float(g.get("body_front_mm", BODY_FRONT))
    BODY_REAR = float(g.get("body_rear_mm", BODY_REAR))
    TOF_SIDE_OFF = float(g.get("side_tof_lateral_mm", TOF_SIDE_OFF))
    TOF_SIDE_FWD = float(g.get("side_tof_forward_mm", TOF_SIDE_FWD))
    TOF_REAR_OFF = float(g.get("rear_tof_back_mm", TOF_REAR_OFF))
    LIDAR_FWD_OFF = float(g.get("lidar_forward_mm", LIDAR_FWD_OFF))
    TOF_BIAS = float(g.get("tof_reads_long_mm", TOF_BIAS))
    LIDAR_BIAS = float(g.get("lidar_reads_short_mm", LIDAR_BIAS))
    SIDE_TOF_TRUST = float(g.get("side_tof_trust_mm", SIDE_TOF_TRUST))
    COUNTS_PER_MM_LAT = float(g.get("lateral_counts_per_mm", COUNTS_PER_MM_LAT))
    COUNTS_PER_MM_FWD = float(g.get("forward_counts_per_mm", COUNTS_PER_MM_FWD))
    TOF_BODY_INSET = HALF_W - TOF_SIDE_OFF
    GEOMETRY_SOURCE = path


def home_placement(home_mm):
    """How to set the robot down so its wheel centre is on home."""
    return ((home_mm[1] - BODY_REAR) / IN,            # rear face to the south wall
            (home_mm[0] - TOF_SIDE_OFF) / IN)         # left ToF face to the west wall


def correct_sensors(robot):
    """Wrap the robot's ToF and LiDAR so every reader gets bias-corrected mm."""
    raw_tof, raw_lidar = robot.tof_state, robot.lidar_state
    cache = {"ts": object(), "out": None}

    def tof_state():
        s = dict(raw_tof())
        for k in ("left", "right", "rear"):
            if s.get(k) is not None:
                s[k] = s[k] - TOF_BIAS
        return s

    def lidar_state():
        st = raw_lidar()
        if not st or not st.get("scan"):
            return st
        if st.get("timestamp") != cache["ts"]:
            out = dict(st)
            out["scan"] = [dict(p, distance=(p["distance"] + LIDAR_BIAS) if p["distance"] else 0)
                           for p in st["scan"]]
            cache["ts"], cache["out"] = st.get("timestamp"), out
        return cache["out"]

    robot.tof_state = tof_state
    robot.lidar_state = lidar_state
    return robot


TOF_BODY_INSET     = HALF_W - TOF_SIDE_OFF   # side ToF to body edge
TOF_VALID          = (15.0, 300.0)
LIDAR_VALID        = (60.0, 800.0)
LIDAR_FRONT, LIDAR_REAR = 180.0, 0.0

# --- controllers --------------------------------------------------------------
TRACK_GAINS        = (3.0, 0.6)    # strafe-tuned, 29 Sep
SIDE_GAINS         = (2.0, 0.4)    # forward/reverse moves on the 10 Hz side LiDAR (first guess)
REAR_TRACK_RANGE   = (30.0, 140.0)
SIDE_TRACK_RANGE   = (70.0, 600.0)     # side LiDAR to a wall, for forward/reverse moves    # rear ToF reads junk beyond ~150 mm
FRONT_TRACK_RANGE  = (60.0, 700.0)

# --- messages: thresholds (first guesses, tuned from the first runs) ----------
TIGHT_MM           = 15.0
HOME_WARN_MM, HOME_REFUSE_MM = 15.0, 40.0
POS_WARN_MM, POS_STOP_MM     = 15.0, 40.0
CORR_MIN_MM        = 8.0
HEADING_WARN, HEADING_STOP   = 2.0, 5.0
HEADING_STOP_WARN  = 1.5
SLIDE_WARN, SLIDE_STOP       = 20.0, 40.0
WALL_CLOSE_MM      = 15.0
WHEEL_MISMATCH     = 0.10
HOME_CLOSE_MM      = 25.0
ODOM_LOST_S        = 0.5
SENSOR_LOST_S      = 1.0
IMU_DRIFT_WARN     = 0.05          # deg/s, left after re-measuring
IMU_RECAL_DEG_S    = 0.02          # re-measure the bias above this (9 Oct: 0.043 walked 6 deg)
LIDAR_SPARSE_PTS   = 100
TIME_SPARE_WARN_S  = 30.0

DATA_DIR_DEFAULT   = os.path.expanduser("~/aruco_data")
MAP_DEFAULT        = os.path.join(HERE, "survey_map_v1.ods")
WALLS_DEFAULT      = os.path.join(HERE, "test_table_walls.json")

AXIS_OF = {"W": "Y", "S": "Y", "A": "X", "D": "X"}
SIGN_OF = {"W": +1, "S": -1, "A": -1, "D": +1}     # in table coordinates
KEY_FOR = {("Y", 1): "W", ("Y", -1): "S", ("X", -1): "A", ("X", 1): "D"}


# ============================================================================
# MESSAGES
# ============================================================================

class StopRun(Exception):
    """A STOP-level message: motors stop, go straight to planning."""


class OperatorStop(Exception):
    """Space bar or Ctrl-C."""


class Messages:
    def __init__(self, clock=None, log=None):
        self.items = []
        self.clock = clock
        self.log = log
        self._once = set()

    def add(self, code, level, text, where="", once_key=None, **data):
        if once_key is not None:
            k = (code, once_key)
            if k in self._once:
                return
            self._once.add(k)
        t = self.clock.now() if self.clock else time.monotonic()
        rec = dict(code=code, level=level, text=text, where=where, data=data,
                   t=round(t, 2))
        self.items.append(rec)
        tag = {"REFUSE": "REFUSE", "STOP": "STOP  ", "WARN": "WARN  ",
               "INFO": "info  "}.get(level, level)
        loc = (" [%s]" % where) if where else ""
        print("  %s %-16s%s %s" % (tag, code, loc, text), flush=True)
        if self.log:
            self.log.put("message", **{k: v for k, v in rec.items() if k != "t"})
        if level == "STOP":
            raise StopRun("%s: %s" % (code, text))

    def refusals(self):
        return [m for m in self.items if m["level"] == "REFUSE"]

    def for_where(self, where):
        return [m["code"] for m in self.items if m["where"] == where]

    def counts(self):
        out = {}
        for m in self.items:
            if m["level"] == "INFO":
                continue
            k = (m["code"], m["level"])
            out[k] = out.get(k, 0) + 1
        return out


# ============================================================================
# THE SURVEY MAP (.ods, read with the standard library)
# ============================================================================

_NS = {"table": "urn:oasis:names:tc:opendocument:xmlns:table:1.0",
       "text": "urn:oasis:names:tc:opendocument:xmlns:text:1.0",
       "office": "urn:oasis:names:tc:opendocument:xmlns:office:1.0"}
_T = "{%s}" % _NS["table"]
_O = "{%s}" % _NS["office"]
_X = "{%s}" % _NS["text"]


def read_ods_rows(path, max_cols=26):
    """First sheet as a list of rows; each cell is a number, a string or None."""
    with zipfile.ZipFile(path) as z:
        root = ET.fromstring(z.read("content.xml"))
    sheet = next(root.iter(_T + "table"))
    rows = []
    for row in sheet.iter(_T + "table-row"):
        rep = min(int(row.get(_T + "number-rows-repeated", "1")), 2000)
        cells = []
        for c in row:
            if c.tag not in (_T + "table-cell", _T + "covered-table-cell"):
                continue
            n = min(int(c.get(_T + "number-columns-repeated", "1")), max_cols)
            val = c.get(_O + "value")
            if val is not None:
                try:
                    v = float(val)
                except ValueError:
                    v = val
            else:
                txt = " ".join("".join(p.itertext()) for p in c.iter(_X + "p")).strip()
                v = txt if txt else None
            cells += [v] * n
            if len(cells) >= max_cols:
                break
        cells = (cells + [None] * max_cols)[:max_cols]
        for _ in range(rep if any(x is not None for x in cells) else 1):
            rows.append(list(cells))
    return rows


def _num(v):
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, str):
        try:
            return float(v.strip())
        except ValueError:
            return None
    return None


def _name(s):
    return str(s).strip().upper().replace("-", "_").replace(" ", "") if s else None


class Move:
    """One drive: a key, a length, and where it starts and ends (table mm)."""

    def __init__(self, key, mm, start, end, rows, race_code, label):
        self.key = key
        self.axis = AXIS_OF[key]
        self.sign = SIGN_OF[key]
        self.mm = mm
        self.start = start
        self.end = end
        self.rows = rows               # sheet row numbers this move came from
        self.race_code = race_code     # column D (may be None)
        self.label = label

    def __repr__(self):
        return "Move(%s %s %.0f mm)" % (self.label, self.key, self.mm)


class SurveyMap:
    def __init__(self, path, msgs):
        self.path = path
        self.msgs = msgs
        self.moves = []          # outbound, merged
        self.targets = []        # dicts: name, value, pos, after_move (index)
        self.points = {}         # point table: name -> (x_in, y_in)
        self.home = None
        self._load()

    def _load(self):
        m = self.msgs
        try:
            rows = read_ods_rows(self.path)
        except Exception as e:
            m.add("MAP_READ", "REFUSE", "cannot open %s (%s)" % (self.path, e))
            return

        # point table: name in Q, X in R, Y in S
        for r in rows:
            nm, x, y = r[16], _num(r[17]), _num(r[18])
            if isinstance(nm, str) and x is not None and y is not None:
                self.points[_name(nm)] = (x, y)
        hx, hy = self.points.get("HOME", (7.0, 7.0))
        self.home = (hx * IN, hy * IN)

        raw = []          # (row_no, key, mm, race, value, label)
        started = False
        for i, r in enumerate(rows, start=1):
            a = r[0]
            if not isinstance(a, str):
                continue
            key = a.strip().upper()
            if key == "HOME":
                started = True
                continue
            if key not in ("W", "S", "A", "D", "X"):
                if started and key not in ("MOVE",):
                    m.add("MAP_ROW", "REFUSE", "row %d: unknown move key %r" % (i, a))
                continue
            started = True
            label = r[7] if isinstance(r[7], str) else None
            if key == "X":
                raw.append((i, "X", 0.0, None, _num(r[5]), label))
                continue
            mm = _num(r[1])
            if mm is None or mm < 0:
                m.add("MAP_ROW", "REFUSE", "row %d: distance missing or negative" % i)
                continue
            raw.append((i, key, mm, _num(r[3]), None, label))

        if not raw:
            m.add("MAP_READ", "REFUSE", "no moves found in columns A-F")
            return

        pos = self.home
        pending = None            # move being built (same-key rows join)
        for (i, key, mm, race, value, label) in raw:
            if key == "X":
                if pending:
                    self.moves.append(pending)
                    pending = None
                name = _name(label) or "T%d" % (len(self.targets) + 1)
                if value is None:
                    m.add("MAP_ROW", "REFUSE", "row %d: target has no value in F" % i)
                    value = 0
                self.targets.append(dict(name=name, value=int(round(value)),
                                         pos=pos, after_move=len(self.moves) - 1,
                                         row=i))
                continue
            if mm < 0.5:
                continue                      # zero-length row: skipped
            ax, sg = AXIS_OF[key], SIGN_OF[key]
            end = (pos[0] + sg * mm, pos[1]) if ax == "X" else (pos[0], pos[1] + sg * mm)
            end = (round(end[0], 1), round(end[1], 1))
            to_name = None
            if label and ">" in label:
                to_name = _name(label.split(">")[-1])
            if pending and pending.key == key:
                pending.mm += mm
                pending.end = end
                pending.rows.append(i)
                rc = [c for c in (pending.race_code, race) if c is not None]
                pending.race_code = min(rc) if rc else None
                pending.label = "%s>%s" % (pending.label.split(">")[0], to_name or "?")
            else:
                if pending:
                    self.moves.append(pending)
                from_name = self.name_at(pos)
                pending = Move(key, mm, pos, end, [i], race,
                               "%s>%s" % (from_name, to_name or "?"))
            pos = end
        if pending:
            self.moves.append(pending)

        # names for waypoints, from the labels
        self.names = {self._k(self.home): "HOME"}
        for mv in self.moves:
            to = mv.label.split(">")[-1]
            if to and to != "?":
                self.names.setdefault(self._k(mv.end), to)
        for t in self.targets:
            self.names[self._k(t["pos"])] = t["name"]
        for mv in self.moves:
            mv.label = "%s>%s" % (self.name_at(mv.start), self.name_at(mv.end))

        # MAP_POINT: do the moves land where the point table says?
        for k, nm in self.names.items():
            if nm in self.points:
                px, py = self.points[nm]
                if abs(px * IN - k[0]) > 6.0 or abs(py * IN - k[1]) > 6.0:
                    m.add("MAP_POINT", "WARN",
                          "%s: moves land at (%.1f, %.1f) in, point table says (%.1f, %.1f)"
                          % (nm, k[0] / IN, k[1] / IN, px, py), where=nm)

    @staticmethod
    def _k(p):
        return (round(p[0], 1), round(p[1], 1))

    def name_at(self, p):
        return getattr(self, "names", {}).get(self._k(p), "(%.1f,%.1f)" % (p[0] / IN, p[1] / IN))

    def target_after(self, move_index):
        return [t for t in self.targets if t["after_move"] == move_index]


# ============================================================================
# WALLS AND GEOMETRY
# ============================================================================

class Walls:
    """Axis-aligned walls as rectangles (mm), plus the table's inside faces."""

    def __init__(self, path, msgs):
        self.ok = False
        self.rects = []
        self.labels = []
        self.size = None
        self.name = None
        if not path or not os.path.exists(path):
            msgs.add("MAP_WALL", "WARN", "no wall file (%s) — wall checks and "
                     "predicted readings are off for this run" % path)
            return
        with open(path) as fh:
            d = json.load(fh)
        self.name = d.get("name", os.path.basename(path))
        w, l = d["table_in"]
        self.size = (w * IN, l * IN)
        t = d.get("wall_thickness_in", 0.5) * IN / 2.0
        for x0, y0, x1, y1 in d["walls_in"]:
            self.rects.append((min(x0, x1) * IN - t, min(y0, y1) * IN - t,
                               max(x0, x1) * IN + t, max(y0, y1) * IN + t))
            self.labels.append("wall (%g, %g)-(%g, %g)" % (x0, y0, x1, y1))
        self.ok = True

    def clearance(self, start, end):
        """Least gap (mm) between the robot body swept from start to end and any
        wall or table edge. Negative = overlap."""
        if not self.ok:
            return None, None
        sw = (min(start[0], end[0]) - HALF_W, min(start[1], end[1]) - BODY_REAR,
              max(start[0], end[0]) + HALF_W, max(start[1], end[1]) + BODY_FRONT)
        best, which = float("inf"), None
        for i, r in enumerate(self.rects):
            g = _rect_gap(sw, r)
            if g < best:
                best, which = g, self.labels[i]
        W, L = self.size
        for g, nm in ((sw[0], "west wall"), (W - sw[2], "east wall"),
                      (sw[1], "south wall"), (L - sw[3], "north wall")):
            if g < best:
                best, which = g, nm
        return best, which

    def ray(self, p, d):
        """Distance from point p along unit axis direction d to the first wall
        face. d is one of (1,0),(-1,0),(0,1),(0,-1)."""
        if not self.ok:
            return None
        x, y = p
        W, L = self.size
        if d == (1, 0):
            best = W - x
        elif d == (-1, 0):
            best = x
        elif d == (0, 1):
            best = L - y
        else:
            best = y
        for (x0, y0, x1, y1) in self.rects:
            if d[0] != 0:
                if y0 < y < y1:
                    if d[0] > 0 and x0 >= x:
                        best = min(best, x0 - x)
                    elif d[0] < 0 and x1 <= x:
                        best = min(best, x - x1)
            else:
                if x0 < x < x1:
                    if d[1] > 0 and y0 >= y:
                        best = min(best, y0 - y)
                    elif d[1] < 0 and y1 <= y:
                        best = min(best, y - y1)
        return best

    def robust_ray(self, p, d, spread=25.0, tol=8.0):
        """The ray, but only if nudging the start sideways by +/-spread mm hits
        the same face — i.e. not next to a wall end, where a small position error
        would change which wall the sensor sees."""
        base = self.ray(p, d)
        if base is None:
            return None
        perp = (d[1], d[0])
        for s in (-spread, spread):
            q = (p[0] + perp[0] * s, p[1] + perp[1] * s)
            v = self.ray(q, d)
            if v is None or abs(v - base) > tol:
                return None
        return base


def _rect_gap(a, b):
    dx = max(b[0] - a[2], a[0] - b[2])
    dy = max(b[1] - a[3], a[1] - b[3])
    if dx <= 0 and dy <= 0:
        return max(dx, dy)
    if dx > 0 and dy > 0:
        return math.hypot(dx, dy)
    return max(dx, dy)


DIR = {"front": (0, 1), "rear": (0, -1), "left": (-1, 0), "right": (1, 0)}


def expected_readings(walls, pos):
    """What each sensor should read at pos if the map and offsets are right."""
    x, y = pos
    e = {}
    if not walls.ok:
        return e
    r = walls.robust_ray((x, y + LIDAR_FWD_OFF), DIR["front"], spread=50.0)
    e["lidar_front"] = r
    for side, sgn in (("left", -1), ("right", 1)):
        r = walls.robust_ray((x, y + LIDAR_FWD_OFF), DIR[side], spread=50.0)
        e["lidar_" + side] = r
        r = walls.robust_ray((x + sgn * TOF_SIDE_OFF, y + TOF_SIDE_FWD), DIR[side])
        e["tof_" + side] = r
    r = walls.robust_ray((x, y - TOF_REAR_OFF), DIR["rear"])
    e["tof_rear"] = r
    return e


def position_error(expected, measured):
    """(err_x, err_y, sources) in mm: how far the robot is from where the map
    says, from wall readings. Positive err_x = further East, err_y = further North.
    ToF is preferred over LiDAR where both are in range."""
    def ok(name, rng):
        e, m = expected.get(name), measured.get(name)
        return (e is not None and m is not None and rng[0] <= e <= rng[1]
                and rng[0] * 0.5 <= m <= rng[1] * 1.3)

    xs_tof, xs_lid, ys_tof, ys_lid = [], [], [], []
    src = []
    if ok("tof_left", (15.0, SIDE_TOF_TRUST)):
        xs_tof.append(measured["tof_left"] - expected["tof_left"]); src.append("tof_left")
    if ok("tof_right", (15.0, SIDE_TOF_TRUST)):
        xs_tof.append(expected["tof_right"] - measured["tof_right"]); src.append("tof_right")
    if ok("lidar_left", LIDAR_VALID):
        xs_lid.append(measured["lidar_left"] - expected["lidar_left"]); src.append("lidar_left")
    if ok("lidar_right", LIDAR_VALID):
        xs_lid.append(expected["lidar_right"] - measured["lidar_right"]); src.append("lidar_right")
    if ok("tof_rear", (15.0, SIDE_TOF_TRUST)):
        ys_tof.append(measured["tof_rear"] - expected["tof_rear"]); src.append("tof_rear")
    if ok("lidar_front", LIDAR_VALID):
        ys_lid.append(expected["lidar_front"] - measured["lidar_front"]); src.append("lidar_front")
    ex = statistics.median(xs_tof) if xs_tof else (statistics.median(xs_lid) if xs_lid else None)
    ey = statistics.median(ys_tof) if ys_tof else (statistics.median(ys_lid) if ys_lid else None)
    return ex, ey, src


# ============================================================================
# ROUTE GRAPH (for the return trip and the race paths)
# ============================================================================

class Graph:
    """The floor the outbound moves drove over, split at every junction. Every
    path between two places on it is a sequence of these edges."""

    def __init__(self, smap):
        self.adj = {}
        self.edge_rows = {}
        pts = {SurveyMap._k(smap.home)}
        for mv in smap.moves:
            pts.add(SurveyMap._k(mv.start))
            pts.add(SurveyMap._k(mv.end))
        for mv in smap.moves:
            a, b = SurveyMap._k(mv.start), SurveyMap._k(mv.end)
            on = [p for p in pts if _on_segment(p, a, b)]
            on.sort(key=lambda p: abs(p[0] - a[0]) + abs(p[1] - a[1]))
            for p, q in zip(on, on[1:]):
                self._add(p, q, mv)

    def _add(self, p, q, mv):
        self.adj.setdefault(p, set()).add(q)
        self.adj.setdefault(q, set()).add(p)
        self.edge_rows.setdefault((p, q), []).append(mv)

    def path(self, a, b):
        import heapq
        a, b = SurveyMap._k(a), SurveyMap._k(b)
        dist, prev, pq = {a: 0.0}, {}, [(0.0, a)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == b:
                break
            if d > dist.get(u, 1e18):
                continue
            for v in self.adj.get(u, ()):
                nd = d + abs(u[0] - v[0]) + abs(u[1] - v[1])
                if nd < dist.get(v, 1e18):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(pq, (nd, v))
        if b not in dist:
            return None
        out = [b]
        while out[-1] != a:
            out.append(prev[out[-1]])
        return out[::-1]

    def moves_along(self, pts, race_override=None, names=None):
        """Join a point path into moves; each carries its race speed code
        (column D of the row that drove that floor, same direction preferred)."""
        moves = []
        for p, q in zip(pts, pts[1:]):
            if p[0] == q[0]:
                ax, sg = "Y", (1 if q[1] > p[1] else -1)
            else:
                ax, sg = "X", (1 if q[0] > p[0] else -1)
            key = KEY_FOR[(ax, sg)]
            rows = self.edge_rows.get((p, q), []) + self.edge_rows.get((q, p), [])
            same = [mv for mv in rows if mv.key == key]
            src = (same or rows)
            codes = [mv.race_code for mv in src if mv.race_code is not None]
            code = min(codes) if codes else None
            L = abs(q[0] - p[0]) + abs(q[1] - p[1])
            if moves and moves[-1].key == key:
                m = moves[-1]
                m.mm += L
                m.end = q
                if code is not None:
                    m.race_code = code if m.race_code is None else min(m.race_code, code)
            else:
                moves.append(Move(key, L, p, q, [], code, ""))
        for m in moves:
            if names:
                m.label = "%s>%s" % (names(m.start), names(m.end))
            if race_override:
                m.race_code = race_override["fwd"] if m.axis == "Y" else race_override["strafe"]
        return moves


def _on_segment(p, a, b):
    if a[0] == b[0] == p[0]:
        return min(a[1], b[1]) - 0.05 <= p[1] <= max(a[1], b[1]) + 0.05
    if a[1] == b[1] == p[1]:
        return min(a[0], b[0]) - 0.05 <= p[0] <= max(a[0], b[0]) + 0.05
    return False


# ============================================================================
# SPEED MODEL AND PLANNER
# ============================================================================

def speed_mm_s(axis, duty):
    a, b = FWD_LAW if axis == "Y" else STRAFE_LAW
    return max(0.0, a * abs(duty) + b)


def duty_for(axis, v):
    a, b = FWD_LAW if axis == "Y" else STRAFE_LAW
    floor = FWD_FLOOR_DUTY if axis == "Y" else STRAFE_FLOOR_DUTY
    return max(floor, (v - b) / a)


def model_move_time(L, axis, duty):
    """Predicted time for one move at this duty, with this script's ramp."""
    v = speed_mm_s(axis, duty)
    if v <= 1.0 or L <= 0:
        return 0.0
    a = min(A_UP_MM_S2, A_DN_MM_S2)
    if L < v * v / a:
        t = 2.0 * math.sqrt(L / a)
    else:
        t = L / v + v / a
    return t + 0.15 + V_APPROACH_MM_S / A_DN_MM_S2


def code_to_duty(code):
    return None if code is None else float(code) / 10.0


GRAND_TOUR_BONUS   = 3      # rules: touch all circles and return to base
HOME_PAUSE_S       = 0.5    # a short stop on base to bank a trip


def plan_race(nodes, values, leg_time, touch_s=TOUCH_S, race_s=RACE_S,
              margin_s=RACE_MARGIN_S, scale=1.0, start=None):
    """Best sequence of touches for the race, under the competition rules:
      * touching a circle earns its value; the same circle scores again only
        after a DIFFERENT circle has been touched in between (base doesn't count)
      * points are collected on a trip and banked only on returning to base
      * returning to base also earns the value of the highest circle touched on
        that trip
      * Grand Tour Bonus (+3): all circles touched and back to base — taken here
        as all circles within one trip, once per race (ask the referee)
      * the robot must be back on base by race_s - margin_s
    The sequence may contain "HOME" in the middle (bank and go out again).
    start: (place, last_circle, trip_max, trip_mask, grand_done, banked, t0) to
    plan the rest of a race already under way. Exact DP on a 0.1 s grid."""
    dt = 0.1
    N = int((race_s - margin_s) / dt)
    names = list(values)
    bit = {n: 1 << k for k, n in enumerate(names)}
    full = (1 << len(names)) - 1
    if start is None:
        start = ("HOME", None, 0, 0, False, 0, 0.0)
    place, last, tmax, mask, gt, banked, t0 = start
    i0 = int(math.ceil(t0 / dt))
    # state key: (place, last_circle, trip_max, trip_mask, grand_done)
    # value: points (banked + collected on this trip)
    layers = {i0: {(place, last, tmax, mask, gt): banked}}
    prev = {}
    best = None
    lt_cache = {}

    def lt(a, b):
        k = (a, b)
        if k not in lt_cache:
            v = leg_time(a, b)
            lt_cache[k] = None if v is None else v * scale
        return lt_cache[k]

    if place == "HOME" and tmax == 0 and mask == 0:
        best = (banked, -t0, i0, (place, last, tmax, mask, gt))
    for i in range(i0, N + 1):
        layer = layers.pop(i, None)
        if not layer:
            continue
        for key, pts in layer.items():
            p, lc, tm, mk, g = key
            # out to a circle
            for q in names:
                if q == p or q == lc:
                    continue
                t = lt(p, q)
                if t is None:
                    continue
                j = i + int(math.ceil((t + touch_s) / dt))
                if j > N:
                    continue
                nk = (q, q, max(tm, values[q]), mk | bit[q], g)
                nv = pts + values[q]
                L = layers.setdefault(j, {})
                if nv > L.get(nk, -1):
                    L[nk] = nv
                    prev[(j, nk)] = (i, key)
            # back to base: bank the trip
            if p != "HOME" and mk:
                t = lt(p, "HOME")
                if t is None:
                    continue
                j = i + int(math.ceil((t + HOME_PAUSE_S) / dt))
                if j > N + int(math.ceil(HOME_PAUSE_S / dt)):
                    continue
                bonus = tm
                ng = g
                if mk == full and not g:
                    bonus += GRAND_TOUR_BONUS
                    ng = True
                nk = ("HOME", lc, 0, 0, ng)
                nv = pts + bonus
                arrive = i * dt + t
                if arrive <= N * dt:
                    cand = (nv, -arrive, j, nk)
                    if best is None or cand[:2] > best[:2]:
                        best = cand
                        prev[(j, nk, "final")] = (i, key)
                L = layers.setdefault(j, {})
                if nv > L.get(nk, -1):
                    L[nk] = nv
                    prev[(j, nk)] = (i, key)
    if best is None:
        return dict(score=banked, sequence=[], home_s=round(t0, 1),
                    margin_s=round(race_s - t0, 1), breakdown={})
    seq = []
    node = (best[2], best[3])
    step = prev.get((node[0], node[1], "final"))
    if step is not None:
        seq.append("HOME")
        node = step
    while node in prev:
        seq.append(node[1][0])
        node = prev[node]
    seq.reverse()
    while seq and seq[-1] == "HOME":   # the final return is implied
        seq.pop()
    return dict(score=best[0], sequence=seq, home_s=round(-best[1], 1),
                margin_s=round(race_s + best[1], 1),
                breakdown=score_breakdown(seq, values))


def score_breakdown(seq, values):
    """Points for a sequence (final return to base implied)."""
    circles = home = grand = 0
    tmax, mask, gt = 0, set(), False
    for n in list(seq) + ["HOME"]:
        if n == "HOME":
            if mask:
                home += tmax
                if len(mask) == len(values) and not gt:
                    grand, gt = GRAND_TOUR_BONUS, True
            tmax, mask = 0, set()
        else:
            circles += values[n]
            tmax = max(tmax, values[n])
            mask.add(n)
    return dict(circles=circles, base=home, grand_tour=grand, total=circles + home + grand)


# ============================================================================
# CLOCK, LED, SPACE BAR
# ============================================================================

class RealClock:
    def now(self):
        return time.monotonic()

    def sleep(self, s):
        if s > 0:
            time.sleep(s)


class Led:
    """Non-blocking: flash() turns it on now and it goes off LED_ON_S later.
    update() is called from every loop. A flash while still lit blanks briefly
    and relights, so each touch is its own flash."""

    def __init__(self, clock, sim=False):
        self.clock = clock
        self.off_at = None
        self.relight_at = None
        self._set = lambda on: None
        self.ok = False
        if sim:
            self.ok = True
            self.history = []
            self._set = lambda on: self.history.append((round(clock.now(), 2), on))
            return
        try:
            import board
            import digitalio
            pin = digitalio.DigitalInOut(getattr(board, "D%d" % LED_BCM))
            pin.direction = digitalio.Direction.OUTPUT
            pin.value = False
            self._pin = pin
            self._set = lambda on: setattr(pin, "value", bool(on))
            self.ok = True
        except Exception:
            try:
                import lgpio
                h = None
                for chip in (0, 4):
                    try:
                        h = lgpio.gpiochip_open(chip)
                        lgpio.gpio_claim_output(h, LED_BCM, 0)
                        break
                    except Exception:
                        h = None
                if h is not None:
                    self._set = lambda on: lgpio.gpio_write(h, LED_BCM, 1 if on else 0)
                    self.ok = True
            except Exception:
                pass

    def flash(self, seconds=LED_ON_S):
        now = self.clock.now()
        if self.off_at is not None and now < self.off_at:
            self._set(False)
            self.relight_at = now + LED_BLANK_S
        else:
            self._set(True)
            self.relight_at = None
        self.off_at = now + seconds

    def update(self):
        now = self.clock.now()
        if self.relight_at is not None and now >= self.relight_at:
            self._set(True)
            self.relight_at = None
        if self.off_at is not None and now >= self.off_at:
            self._set(False)
            self.off_at = None

    def off(self):
        self._set(False)
        self.off_at = self.relight_at = None


class SpaceBar:
    """Watches the terminal for the space bar while the robot is driving."""

    def __init__(self):
        self.pressed = False
        self._old = None
        self._run = False
        self._t = None

    def start(self):
        if not sys.stdin.isatty():
            return
        import termios
        import tty
        fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        while self._run:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r:
                ch = sys.stdin.read(1)
                if ch == " ":
                    self.pressed = True

    def stop(self):
        self._run = False
        if self._t:
            self._t.join(timeout=0.5)
        if self._old is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old)
            self._old = None


# ============================================================================
# THE REAL ROBOT
# ============================================================================

def pico_port_holders(port):
    """Other processes holding the Pico's port, as 'pid (command)' strings.
    Empty if none — or if fuser isn't there to ask, in which case carry on."""
    try:
        r = subprocess.run(["fuser", port], capture_output=True, text=True, timeout=3)
    except Exception:
        return []
    out = []
    for tok in r.stdout.split():
        pid = "".join(ch for ch in tok if ch.isdigit())
        if not pid or int(pid) == os.getpid():
            continue
        try:
            with open("/proc/%s/cmdline" % pid, "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode("utf-8", "replace").strip()
        except Exception:
            cmd = "?"
        out.append("%s (%s)" % (pid, cmd[:60] or "?"))
    return out


def pico_hard_reset(port, candidates, back_s=10.0):
    """machine.reset() on the Pico, the way `mpremote reset` does it: Ctrl-C
    twice to break out of main.py, Ctrl-B to leave raw REPL if it is stuck
    there, Ctrl-A into raw REPL, run machine.reset(), Ctrl-D. Works from
    main.py running, hung, at >>> or at raw REPL. Then waits for USB to come
    back. Returns (ok, message)."""
    import serial
    try:
        s = serial.Serial(port, 115200, timeout=0.3, write_timeout=1.0,
                          dsrdtr=False, rtscts=False)
    except Exception as e:
        return False, "could not open %s for the reset: %r" % (port, e)
    try:
        s.write(b"\r\x03\x03"); time.sleep(0.2)
        s.write(b"\x02");       time.sleep(0.2)     # out of raw REPL if stuck there
        s.write(b"\r\x03");     time.sleep(0.2)
        s.reset_input_buffer()
        s.write(b"\x01");       time.sleep(0.2)     # into raw REPL
        s.write(b"import machine\nmachine.reset()\n\x04")
        time.sleep(0.3)
    except Exception:
        pass        # the reset drops USB mid-write — expected, not a failure
    finally:
        try:
            s.close()
        except Exception:
            pass

    # USB drops and comes back (possibly as ttyACM1). Wait for it to go, then
    # for a port to reappear, then give main.py a moment to start streaming.
    t0 = time.monotonic()
    while os.path.exists(port) and time.monotonic() - t0 < 3.0:
        time.sleep(0.1)
    while time.monotonic() - t0 < back_s:
        if any(os.path.exists(p) for p in candidates):
            time.sleep(1.5)
            return True, "Pico reset; USB back after %.1f s" % (time.monotonic() - t0)
        time.sleep(0.1)
    return False, "USB did not come back within %.0f s" % back_s


class SniffLogger:
    """Factory for run1's Logger that also spots a MicroPython prompt."""

    @staticmethod
    def make(path):
        import run1_speed_sweep_v5 as v5

        class _L(v5.Logger):
            def __init__(self, p):
                self.saw_prompt = False
                super().__init__(p)

            def put(self, src, **kw):
                if src == "pico_raw":
                    line = kw.get("line", "")
                    if ">>>" in line or "MicroPython v" in line:
                        self.saw_prompt = True
                super().put(src, **kw)
        return _L(path)


class RealRobot:
    """Pico, IMU, ToF and LiDAR, opened the way run1 / straight_test open them."""

    sim = False

    def __init__(self, log, msgs):
        import run1_speed_sweep_v5 as v5
        self.v5 = v5
        self.log = log
        self.msgs = msgs
        self.clock = RealClock()
        self.pico = self.imu = self.tof = self.lidar = None

        ports = [p for p in v5.PICO_PORTS if os.path.exists(p)]
        if not ports:
            msgs.add("PICO_MISSING", "REFUSE", "no Pico on %s" % " or ".join(v5.PICO_PORTS))
            return
        # v11: another program holding the port is step 1 of the recovery list
        # and the one thing a reset cannot fix — name it and stop.
        busy = pico_port_holders(ports[0])
        if busy:
            msgs.add("PICO_BUSY", "REFUSE",
                     "%s is held by %s — quit it, or run: fuser -k %s"
                     % (ports[0], ", ".join(busy), ports[0]))
            return
        self.pico = v5.PicoLink(log)
        if not self._wait_odom(4.0):
            # v11: any silence gets one hard reset before refusing. It covers
            # every state seen so far — main.py hung, stopped at >>>, or left in
            # raw REPL by an interrupted mpremote (19 Nov), where a soft reboot
            # never runs main.py — and it clears the PIO scratch registers,
            # which a soft reboot does not.
            print("  No odometry — hard-resetting the Pico ...", flush=True)
            log.put("event", name="pico_hard_reset", port=self.pico.port)
            old_port = self.pico.port
            try:
                self.pico.ser.write_timeout = 1.0     # a wedged Pico must not hang close()
            except Exception:
                pass
            try:
                self.pico.close()
            except Exception as e:
                log.put("error", where="pico_close_before_reset", msg=repr(e))
            ok, why = pico_hard_reset(old_port, v5.PICO_PORTS)
            print("  %s" % why, flush=True)
            log.put("event", name="pico_hard_reset_done", ok=ok, msg=why)
            if ok:
                self.pico = v5.PicoLink(log)
                if self._wait_odom(9.0):
                    print("  Pico back after hard reset.", flush=True)
                else:
                    msgs.add("ODOM_STALE", "REFUSE",
                             "no odometry even after a hard reset — power-cycle the "
                             "Pico (motor pack off too)")
            else:
                self.pico = None
                msgs.add("ODOM_STALE", "REFUSE",
                         "no odometry and the hard reset failed (%s) — power-cycle "
                         "the Pico (motor pack off too)" % why)
        # v11: ToF start-up can NACK (OSError 121, 19 Nov) while the IMU is
        # already polling the shared 10 kHz bus. A failed start leaves the
        # XSHUT pins and the I2C handle claimed, so release them with stop()
        # (safe on a half-started array), let XSHUT-low reset the sensors to
        # 0x29, and try again.
        for attempt in range(1, 4):
            self.tof = v5.TofPoller(log)
            if self.tof.ok:
                if attempt > 1:
                    print("  ToF array started on attempt %d." % attempt, flush=True)
                break
            print("  ToF array did not start (attempt %d of 3)%s" %
                  (attempt, " — releasing and retrying ..." if attempt < 3 else ""),
                  flush=True)
            log.put("event", name="tof_init_retry", attempt=attempt)
            if self.tof.dev is not None:
                try:
                    self.tof.dev.stop()
                except Exception as e:
                    log.put("error", where="tof_release", msg=repr(e))
            time.sleep(0.5)
        if not self.tof.ok:
            msgs.add("TOF_NONE", "REFUSE",
                     "the ToF array did not start after 3 tries — see tof_init in the "
                     "log; run tof.py on its own to check the sensors")
        # v11: the IMU starts AFTER the ToF array. With the IMU already polling
        # at 100 Hz on the shared 10 kHz bus, ToF start-up NACKed (121) three
        # tries out of three on 19 Nov, while tof.py alone started every time.
        # Once addressed, the two poll side by side without trouble.
        self.imu = v5.ImuPoller(log, 0.0)     # gyro dead-band 0, as heading_hold needs
        if not self.imu.ok:
            msgs.add("IMU_NONE", "REFUSE", "the IMU did not start — see the log")
        self.lidar = v5.LidarPoller(log, full=False)
        if not self.lidar.ok:
            msgs.add("LIDAR_NONE", "REFUSE", "the LiDAR did not start")

    def _wait_odom(self, s):
        t0 = time.monotonic()
        while self.pico.odom_count == 0 and time.monotonic() - t0 < s:
            time.sleep(0.05)
        return self.pico.odom_count > 0

    # --- the interface the survey uses -------------------------------------
    def set_twist(self, vx, vy=0.0, om=0.0):
        self.pico.set_twist(vx, vy, om)

    def enc(self):
        return self.pico.enc()

    def odom_age(self):
        return time.monotonic() - self.pico.last_odom_t

    def odom_count(self):
        return self.pico.odom_count

    def odom_time(self):
        return self.pico.last_odom_t

    def banner(self):
        return self.pico.banner

    @property
    def imu_dev(self):
        return self.imu.dev

    def heading(self):
        return float(self.imu.dev.get_state()["heading"])

    def tof_state(self):
        try:
            s = self.tof.dev.get_state()
            return dict(left=s["left_mm"], right=s["right_mm"], rear=s["rear_mm"],
                        t=s["timestamp"])
        except Exception:
            return dict(left=None, right=None, rear=None, t=0.0)

    def lidar_state(self):
        try:
            return self.lidar.dev.get_state()
        except Exception:
            return None

    def close(self):
        if self.pico:
            try:
                self.pico.stop()
            except Exception:
                pass
        for src in (self.pico, self.imu, self.tof, self.lidar):
            if src:
                try:
                    src.close()
                except Exception as e:
                    print("  close error: %r" % e)


# ============================================================================
# SENSOR HELPERS

class SideHold:
    """Keeps a forward / reverse move straight from one side wall. P only (the
    crab is steady, so P alone leaves ~2 mm), no integral to wind up, and no
    correction at all when the wall is out of view or a reading jumps.
    Interface matches TrackHold where the survey uses it."""

    KP = 2.0              # (mm/s) per mm
    MAX_MM_S = 40.0       # largest sideways correction speed
    STRAFE_MM_S_PER_DUTY = 310.0
    JUMP_MM = 40.0

    def __init__(self, get_reading, side, clock):
        self.get = get_reading
        self.side = side
        self.clock = clock
        self.base = None
        self.hist = []
        self.last_key = None
        self._last_err = 0.0
        self._max_abs = 0.0
        self._n = 0
        self._sum_sq = 0.0
        self.fresh = False

    def set_target(self):
        r = self.get()                 # the wall may only come into view later
        if r is not None:
            self.base, self.last_key = r[1], r[0]
            self.hist = [r[1]]

    def correction(self, now=None):
        r = self.get()
        if r is None:
            self.fresh = False
            return 0.0
        key, v = r
        if self.base is None:          # first sight of the wall: hold from here
            self.base, self.last_key, self.hist = v, key, [v]
            return 0.0
        if key != self.last_key:
            self.last_key = key
            self.hist.append(v)
            self.hist = self.hist[-3:]
        med = sorted(self.hist)[len(self.hist) // 2] if self.hist else v
        # + = moved LEFT (robot +vy): the left reading shrinks, the right grows
        err = (self.base - med) if self.side == "left" else (med - self.base)
        if abs(err - self._last_err) > self.JUMP_MM and self._n > 0:
            self.fresh = False
            return 0.0
        self.fresh = True
        self._last_err = err
        self._n += 1
        self._sum_sq += err * err
        self._max_abs = max(self._max_abs, abs(err))
        rate = max(-self.MAX_MM_S, min(self.MAX_MM_S, self.KP * err))
        return -rate / self.STRAFE_MM_S_PER_DUTY

    @property
    def last_error_mm(self):
        return self._last_err

    def stats(self):
        rms = math.sqrt(self._sum_sq / self._n) if self._n else 0.0
        return {"max_abs_err_mm": round(self._max_abs, 1),
                "last_err_mm": round(self._last_err, 1), "rms_err_mm": round(rms, 1)}


class DriftImu:
    """The IMU with the gyro's left-over drift taken out. The drift rate is
    measured at preflight and refined at every stop (the robot is still there),
    so heading hold follows the table, not the gyro's walk (9 Oct run: the
    gyro walked +0.04-0.055 deg/s, which turned the robot ~6 deg over 140 s and
    made forward moves crab sideways ~10 %)."""

    def __init__(self, dev, clock):
        self.dev, self.clock = dev, clock
        self.rate = 0.0
        self.acc = 0.0
        self.t = clock.now()

    def correction(self):
        return self.acc + self.rate * (self.clock.now() - self.t)

    def get_state(self):
        st = dict(self.dev.get_state())
        st["heading"] = float(st["heading"]) - self.correction()
        return st

    def heading(self):
        return self.get_state()["heading"]

    def reset_heading(self):
        self.dev.reset_heading()
        self.acc, self.t = 0.0, self.clock.now()

    def set_rate(self, rate):
        now = self.clock.now()
        self.acc += self.rate * (now - self.t)
        self.t = now
        self.rate = float(rate)

    def __getattr__(self, k):
        return getattr(self.dev, k)


# ============================================================================

def lidar_cone(scan, centre, widths=(5.0, 8.0, 12.0), min_pts=2):
    """Median distance within a narrow cone (not get_sector_max — 28 Sep)."""
    if not scan:
        return None
    for hw in widths:
        d = [p["distance"] for p in scan
             if abs(((p["angle"] - centre + 180.0) % 360.0) - 180.0) <= hw and p["distance"]]
        if len(d) >= min_pts:
            d.sort()
            return float(d[len(d) // 2])
    return None


def lateral_counts(enc, base):
    d = [a - b for a, b in zip(enc, base)]
    return (-d[0] + d[1] + d[2] - d[3]) / 4.0


def forward_counts(enc, base):
    d = [a - b for a, b in zip(enc, base)]
    return sum(d) / 4.0


def _med(v):
    v = [x for x in v if x is not None]
    return float(statistics.median(v)) if v else None


# ============================================================================
# THE SURVEY
# ============================================================================

class Survey:
    def __init__(self, robot, smap, walls, args, msgs, log, outdir, stamp):
        self.r = robot
        self.clock = robot.clock
        self.map = smap
        self.walls = walls
        self.args = args
        self.msgs = msgs
        self.log = log
        self.outdir = outdir
        self.stamp = stamp
        self.led = Led(self.clock, sim=robot.sim)
        self.space = SpaceBar()
        self.hh = None
        self.lidar_left = 270.0            # replaced by the measurement at home
        self.stops = []
        self.segments = []
        self.home_snap = None
        self.end_reason = "complete"
        self.t_start = None
        self.pose_err = (0.0, 0.0)         # last known (x, y) error from walls
        self.abort_flag = False
        self.imu = None                    # DriftImu, set after preflight
        self.preflight_drift = 0.0

    # ----------------------------------------------------------- utilities
    def check_abort(self):
        if self.abort_flag or self.space.pressed:
            raise OperatorStop("operator stop")

    def wait(self, s):
        t_end = self.clock.now() + s
        while self.clock.now() < t_end:
            self.check_abort()
            self.led.update()
            self.clock.sleep(max(0.001, min(0.05, t_end - self.clock.now())))

    def heading(self):
        return self.imu.heading() if self.imu is not None else self.r.heading()

    def lidar_dir(self, scan, name):
        if name == "front":
            return lidar_cone(scan, LIDAR_FRONT)
        if name == "left":
            return lidar_cone(scan, self.lidar_left)
        if name == "right":
            return lidar_cone(scan, (self.lidar_left + 180.0) % 360.0)
        return None

    # ----------------------------------------------------------- snapshots
    def snapshot(self, name, planned, kind, dwell=None):
        """Robot standing still: read every sensor until steady. kind is
        'corner', 'target' or 'home'."""
        self.r.set_twist(0.0, 0.0, 0.0)
        self.wait(SETTLE_S)
        if kind == "target":
            self.led.flash(LED_ON_S)
        t0 = self.clock.now()
        if dwell is not None:
            t_min = t_max = dwell
        elif kind == "corner":
            t_min = t_max = CORNER_COLLECT_S
        else:
            t_min, t_max = TARGET_MIN_S, TARGET_MAX_S
        sweeps, tofs, last_ts, steady = [], [], None, False
        h0 = self.heading()
        while True:
            self.check_abort()
            self.led.update()
            st = self.r.lidar_state()
            if st and st.get("timestamp") != last_ts:
                last_ts = st.get("timestamp")
                sweeps.append(dict(front=self.lidar_dir(st["scan"], "front"),
                                   left=self.lidar_dir(st["scan"], "left"),
                                   right=self.lidar_dir(st["scan"], "right"),
                                   n=len(st["scan"]), scan=st["scan"]))
            tofs.append(self.r.tof_state())
            el = self.clock.now() - t0
            if el >= t_min and len(sweeps) >= 3:
                last3 = sweeps[-3:]
                steady = all(
                    (lambda v: not v or max(v) - min(v) <= STEADY_MM)(
                        [s[k] for s in last3 if s[k] is not None])
                    for k in ("front", "left", "right"))
                if steady and dwell is None:
                    break
            if el >= t_max:
                break
            self.clock.sleep(0.05)
        el = self.clock.now() - t0
        if kind == "target" and dwell is None and not steady:
            self.msgs.add("NOT_STEADY", "WARN", "readings had not settled after %.1f s; "
                          "best available used" % el, where=name)
        h1 = self.heading()
        drift_resid = (h1 - h0) / el if el > 0.4 else None
        if self.imu is not None and drift_resid is not None and abs(drift_resid) < 0.2:
            w = 0.7 if el >= 2.0 else 0.35
            self.imu.set_rate(self.imu.rate + w * drift_resid)
        meas = dict(
            lidar_front=_med([s["front"] for s in sweeps]),
            lidar_left=_med([s["left"] for s in sweeps]),
            lidar_right=_med([s["right"] for s in sweeps]),
            tof_left=_med([t["left"] for t in tofs]),
            tof_right=_med([t["right"] for t in tofs]),
            tof_rear=_med([t["rear"] for t in tofs]),
        )
        exp = expected_readings(self.walls, planned)
        ex, ey, src = position_error(exp, meas)
        snap = dict(name=name, kind=kind, planned_in=[round(planned[0] / IN, 2),
                                                      round(planned[1] / IN, 2)],
                    t=round(self.clock.now() - (self.t_start or self.clock.now()), 2),
                    seconds=round(el, 2), sweeps=len(sweeps), steady=steady,
                    measured=meas, expected=exp,
                    err_x_mm=None if ex is None else round(ex, 1),
                    err_y_mm=None if ey is None else round(ey, 1),
                    err_sources=src,
                    heading_deg=round(h1, 2),
                    gyro_drift_deg_s=None if drift_resid is None else round(drift_resid, 4),
                    drift_removed_deg_s=None if self.imu is None else round(self.imu.rate, 4),
                    lidar_points=sweeps[-1]["n"] if sweeps else 0,
                    enc=self.r.enc())
        if kind in ("target", "home") and sweeps:
            snap["scan"] = [[round(p["angle"], 2), p["distance"]] for p in sweeps[-1]["scan"]]
        self.stops.append(snap)
        self._save_stops()
        self.log.put("snapshot", **{k: v for k, v in snap.items() if k != "scan"})
        ex_s = "  -" if ex is None else "%+5.0f" % ex
        ey_s = "  -" if ey is None else "%+5.0f" % ey
        print("   %-6s %-6s  off by X %s  Y %s mm   heading %+5.2f   %.1f s"
              % (kind, name, ex_s, ey_s, h1, el), flush=True)
        if ex is not None or ey is not None:
            self.pose_err = (ex or 0.0, ey or 0.0)
        return snap

    def _save_stops(self):
        path = os.path.join(self.outdir, "stops.json")
        tmp = path + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(dict(stamp=self.stamp, stops=self.stops), fh)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)

    def check_position(self, snap, correctable):
        """POSITION_OFF and HEADING_OFF at a stop; the --correct nudge."""
        name = snap["name"]
        for ax in ("x", "y"):
            e = snap["err_%s_mm" % ax]
            if e is None:
                continue
            if abs(e) > POS_STOP_MM and self.args.correct:
                self.msgs.add("POSITION_OFF", "STOP", "%s off by %+.0f mm" % (ax.upper(), e),
                              where=name)
            if abs(e) > POS_WARN_MM:
                self.msgs.add("POSITION_OFF", "WARN", "%s off by %+.0f mm" % (ax.upper(), e),
                              where=name)
        if abs(snap["heading_deg"]) > HEADING_STOP_WARN:
            self.msgs.add("HEADING_OFF", "WARN", "heading %+.2f deg off North"
                          % snap["heading_deg"], where=name)
        if not (self.args.correct and correctable):
            return snap
        did = False
        for ax, key_pos, key_neg in (("x", "D", "A"), ("y", "W", "S")):
            e = snap["err_%s_mm" % ax]
            if e is None or abs(e) < CORR_MIN_MM:
                continue
            key = key_neg if e > 0 else key_pos
            fix = Move(key, abs(e), None, None, [], None, "nudge %s" % name)
            print("   nudge  %s %+.0f mm" % (ax.upper(), -e), flush=True)
            self.drive(fix, 0.25 if ax == "y" else 0.30, "nudge", "nudge", record=False)
            did = True
        if did:
            planned = (snap["planned_in"][0] * IN, snap["planned_in"][1] * IN)
            return self.snapshot(name + "*", planned, "corner")
        return snap

    # ----------------------------------------------------------- one move
    def pick_track_source(self, mv):
        """For a strafe: a wall that stays in range the whole way, behind (rear
        ToF) or ahead (front LiDAR). Otherwise encoders (blind to slide, but
        slide at 0.35 is a few mm)."""
        if not self.walls.ok or mv.start is None:
            return "encoders" if mv.axis == "X" else None
        if mv.axis == "Y" and getattr(getattr(self, "args", None), "no_side_hold", False):
            return None
        if mv.axis == "Y":
            sp = self._side_plan(mv)
            return ("side_" + sp[0]) if sp else None
        pts = []
        n = max(2, int(mv.mm / 5.0))
        for i in range(n + 1):
            f = i / n
            pts.append((mv.start[0] + (mv.end[0] - mv.start[0]) * f, mv.start[1]))
        rear = [self.walls.ray((x, y - TOF_REAR_OFF), DIR["rear"]) for x, y in pts]
        front = [self.walls.ray((x, y + LIDAR_FWD_OFF), DIR["front"]) for x, y in pts]
        if max(rear) - min(rear) < 3 and REAR_TRACK_RANGE[0] <= min(rear) <= REAR_TRACK_RANGE[1]:
            return "rear"
        if max(front) - min(front) < 3 and FRONT_TRACK_RANGE[0] <= min(front) <= FRONT_TRACK_RANGE[1]:
            return "lidar"
        # front wall that changes along the way (e.g. the stub on L>M): track
        # the LiDAR against what the map says it should read at each point
        exp = [self.walls.robust_ray((x, y + LIDAR_FWD_OFF), DIR["front"], spread=50.0)
               for x, y in pts]
        ok = [v for v in exp if v is not None and FRONT_TRACK_RANGE[0] <= v <= FRONT_TRACK_RANGE[1]]
        if len(ok) >= 0.6 * len(exp):
            return "lidar_map"
        return "encoders"

    def map_gap(self, mv, along, side, centre_only=False):
        """Gap the map expects between the body and a wall on 'side', with the
        robot 'along' mm into the move. None when the move has no map position
        (nudges). Keeps sensor junk (rear ToF reads 30-70 mm with nothing behind)
        from stopping the robot where the map has no wall."""
        if mv.start is None or not self.walls.ok:
            return None
        dx, dy = (mv.sign, 0) if mv.axis == "X" else (0, mv.sign)
        x = mv.start[0] + dx * along
        y = mv.start[1] + dy * along
        d = DIR[side]
        if side in ("front", "rear"):
            yy = y + (BODY_FRONT if side == "front" else -BODY_REAR)
            pts = [(x + o, yy) for o in (-HALF_W + 5, 0.0, HALF_W - 5)]
        else:
            xx = x + (HALF_W if side == "right" else -HALF_W)
            pts = [(xx, y + o) for o in (-BODY_REAR + 5, 0.0, BODY_FRONT - 5)]
        if centre_only:
            pts = pts[1:2]
        v = [self.walls.ray(p, d) for p in pts]
        v = [g for g in v if g is not None]
        return min(v) if v else None

    def _lidar_vs_map(self, mv):
        """Front LiDAR minus what the map says it should read here (None near a
        wall end, so track hold coasts on its last error there)."""
        x = mv.start[0] + mv.sign * self._along_now
        y = mv.start[1]
        # wide margin: at race speed the LiDAR lags ~30 mm, and a thin wall end
        # (the stub) must not be read as a slide (9 Oct, M>L at fwd 8: 44 mm
        # "slide" that was the stub passing through the beam)
        e = self.walls.robust_ray((x, y + LIDAR_FWD_OFF), DIR["front"], spread=90.0)
        if e is None or not FRONT_TRACK_RANGE[0] <= e <= FRONT_TRACK_RANGE[1]:
            return None
        v = lidar_cone((self.r.lidar_state() or {}).get("scan"), LIDAR_FRONT)
        if v is None:
            return None
        off = v - e
        ref = self._map_ref.setdefault(mv.label, off)
        if abs(off - ref) > 30.0:      # a jump, not a slide: coast
            return None
        return off + 1000.0            # +1000 keeps it positive like a range

    def _side_plan(self, mv):
        """Forward / reverse moves: the side whose LiDAR sees ONE wall (same
        map distance) for at least 60 % of the move, at 70-600 mm. Only that
        wall is used; where another wall (or none) is in view the hold coasts.
        9 Oct: switching between walls whose real positions differ from the map
        by 10-30 mm kicked the old hold into a 60 mm sideways slide on A>B.
        Returns (side, mm) or None."""
        pts = []
        n = max(2, int(mv.mm / 5.0))
        for i in range(n + 1):
            pts.append((mv.start[0], mv.start[1] + (mv.end[1] - mv.start[1]) * i / n))
        best = None
        for side in ("left", "right"):
            exp = [self.walls.robust_ray((x, y + LIDAR_FWD_OFF), DIR[side], spread=50.0)
                   for x, y in pts]
            vals = [round(v / 5.0) * 5.0 for v in exp
                    if v is not None and SIDE_TRACK_RANGE[0] <= v <= SIDE_TRACK_RANGE[1]]
            if not vals:
                continue
            mode = max(set(vals), key=vals.count)
            share = vals.count(mode) / float(len(exp))
            if share >= 0.6 and (best is None or mode < best[1]):
                best = (side, mode)
        return best

    def _side_reading(self, mv, side, wall_mm):
        """Side LiDAR, only while the map says the chosen wall is the one in view."""
        x = mv.start[0]
        y = mv.start[1] + mv.sign * self._along_now
        e = self.walls.robust_ray((x, y + LIDAR_FWD_OFF), DIR[side], spread=50.0)
        if e is None or abs(e - wall_mm) > 5.0:
            return None
        st = self.r.lidar_state() or {}
        v = self.lidar_dir(st.get("scan"), side)
        if v is None or abs(v - e) > 80.0:
            return None
        return (st.get("timestamp"), v)

    def pick_end_sensor(self, mv):
        """A LiDAR direction that the map says sees a wall at a reliable range at
        the end of the move: (sensor, expected mm, +1 if it faces the direction of
        travel / -1 if it faces away). Ahead is preferred.
        LiDAR only: the side ToFs report the floor when no wall is close (looks
        like a wall 110-170 mm away) and the rear ToF can't be cross-checked."""
        if getattr(self.args, "no_wall_end", False) or not self.walls.ok or mv.end is None:
            return None, None, 0
        e = expected_readings(self.walls, mv.end)
        if mv.axis == "X":
            ahead = "right" if mv.key == "D" else "left"
            behind = "left" if ahead == "right" else "right"
            options = (("lidar_" + ahead, 1), ("lidar_" + behind, -1))
        else:
            options = (("lidar_front", 1 if mv.key == "W" else -1),)
        for name, sign in options:
            v = e.get(name)
            if v is not None and 80.0 <= v <= LIDAR_VALID[1] - 100.0:
                return name, v, sign
        return None, None, 0

    def end_reading(self, sensor):
        """(freshness key, mm, typical age s) for an end sensor."""
        kind, side = sensor.split("_")
        if kind == "tof":
            ts = self.r.tof_state()
            v = ts.get(side)
            if v is None or v > SIDE_TOF_TRUST + 60.0:
                return None, None, 0.0
            return ("tof", ts.get("t"), v), v, 0.03
        st = self.r.lidar_state() or {}
        v = self.lidar_dir(st.get("scan"), side)
        if v is None or v < LIDAR_VALID[0] or v > LIDAR_VALID[1]:
            return None, None, 0.0
        return ("lidar", st.get("timestamp")), v, 0.08

    def drive(self, mv, duty, phase, source, record=True):
        """Drive one move with the ramp, heading hold and (strafes) track hold.
        Returns the segment row."""
        from track_hold import TrackHold
        r, clk = self.r, self.clock
        where = mv.label
        axis = mv.axis
        # sign in robot terms: vx forward = +Y; vy positive = LEFT = -X
        sgn = mv.sign if axis == "Y" else -mv.sign
        cpm = COUNTS_PER_MM_FWD if axis == "Y" else COUNTS_PER_MM_LAT
        v_max = speed_mm_s(axis, duty)
        pred = model_move_time(mv.mm, axis, duty)
        timeout = 2.0 * pred + 3.0

        t_wait = clk.now()
        while r.odom_age() > 0.3:
            self.check_abort()
            if clk.now() - t_wait > 3.0:
                self.msgs.add("ODOM_LOST", "STOP", "no odometry before the move", where=where)
            clk.sleep(0.02)
        base = r.enc()
        self._along_now = 0.0
        self._map_ref = {}

        track_src = self.pick_track_source(mv)
        th = None
        ref = {}

        def steady(v, key):
            # drop a reading that jumps away from where the move started (a thin
            # wall end such as the stub passing through the beam): coast instead
            if v is None:
                return None
            ref.setdefault(key, v)
            return v if abs(v - ref[key]) <= 60.0 else None

        if track_src == "rear":
            th = TrackHold.from_range(lambda: steady(self.r.tof_state()["rear"], "rear"),
                                      facing="rear", kp=TRACK_GAINS[0], ki=TRACK_GAINS[1])
        elif track_src == "lidar":
            th = TrackHold.from_range(
                lambda: steady(lidar_cone((self.r.lidar_state() or {}).get("scan"),
                                          LIDAR_FRONT), "front"),
                facing="front", kp=TRACK_GAINS[0], ki=TRACK_GAINS[1])
        elif track_src == "lidar_map":
            th = TrackHold.from_range(lambda: self._lidar_vs_map(mv), facing="front",
                                      kp=TRACK_GAINS[0], ki=TRACK_GAINS[1])
        elif track_src in ("side_left", "side_right"):
            sd, wall_mm = self._side_plan(mv)
            th = SideHold(lambda sd=sd, w=wall_mm: self._side_reading(mv, sd, w), sd,
                          clock=self.clock)
        elif track_src == "encoders":
            th = TrackHold.from_encoders(self.r.enc, kp=TRACK_GAINS[0], ki=TRACK_GAINS[1])
        if th is not None:
            try:
                th.set_target()
            except RuntimeError:
                self.msgs.add("SENSOR_LOST", "WARN", "no %s reading at the start; "
                              "holding on encoders" % track_src, where=where)
                if axis == "X":
                    track_src = "encoders"
                    th = TrackHold.from_encoders(self.r.enc, kp=TRACK_GAINS[0], ki=TRACK_GAINS[1])
                    th.set_target()
                else:
                    track_src, th = None, None

        # end on the wall ahead when the map puts one in good range at the end
        end_sensor, end_expect, end_sign = self.pick_end_sensor(mv)
        goal = mv.mm                     # encoder distance to drive; walls refine it
        wall_goals, last_wall_key, end_src = [], None, "encoders"
        wall_tol = max(60.0, 0.15 * mv.mm)

        trace = []                       # (t, along_mm, side_mm, cmd_duty)
        hd_max, closest, closest_src = 0.0, None, None
        close_count = 0
        cut_t, travelled, warned_hd = None, 0.0, False
        last_tof_t = r.tof_state()["t"]
        last_tof_change = clk.now()
        last_lidar_ts = (r.lidar_state() or {}).get("timestamp")
        last_lidar_change = clk.now()
        t0 = clk.now()
        nxt = t0
        period = 1.0 / TWIST_HZ
        budget_warned = False
        try:
            while True:
                self.check_abort()
                self.led.update()
                now = clk.now()
                if r.odom_age() > ODOM_LOST_S:
                    self.msgs.add("ODOM_LOST", "STOP", "no odometry for %.1f s" % r.odom_age(),
                                  where=where)
                enc = r.enc()
                along = (forward_counts(enc, base) / cpm if axis == "Y"
                         else lateral_counts(enc, base) / cpm) * sgn
                side = (lateral_counts(enc, base) / COUNTS_PER_MM_LAT if axis == "Y"
                        else forward_counts(enc, base) / COUNTS_PER_MM_FWD)
                el = now - t0
                self._along_now = along
                if end_sensor is not None:
                    key, reading, lag = self.end_reading(end_sensor)
                    near = (mv.mm - along) + end_expect if end_sign > 0 else end_expect - 200.0
                    if reading is not None and key != last_wall_key and near <= 500.0:
                        last_wall_key = key
                        v_now = 0.0
                        if len(trace) >= 4 and trace[-1][0] > trace[-4][0]:
                            v_now = (trace[-1][1] - trace[-4][1]) / (trace[-1][0] - trace[-4][0])
                        g = along - v_now * lag + end_sign * (reading - end_expect)
                        if abs(g - mv.mm) <= wall_tol:
                            wall_goals.append(g)
                            wall_goals = wall_goals[-3:]
                            goal = statistics.median(wall_goals)
                            end_src = end_sensor
                        elif not wall_goals:
                            self.msgs.add("WALL_END_SKIP", "WARN",
                                          "%s says %.0f mm to go, encoders %.0f — using encoders"
                                          % (end_sensor, g - along, mv.mm - along),
                                          where=where, once_key=where + "wallend")
                rem = goal - along
                # measured speed over the last few samples
                v_meas = 0.0
                if len(trace) >= 4 and trace[-1][0] > trace[-4][0]:
                    v_meas = (trace[-1][1] - trace[-4][1]) / (trace[-1][0] - trace[-4][0])
                if rem <= max(2.0, v_meas * COAST_S):
                    cut_t = now
                    travelled = along
                    break
                if el > 0.6 and along < -15.0:
                    self.msgs.add("WRONG_WAY", "STOP", "moving opposite to the command "
                                  "(%.0f mm)" % along, where=where)
                if el > timeout:
                    self.msgs.add("MOVE_TIMEOUT", "STOP", "%.1f s, predicted %.1f s"
                                  % (el, pred), where=where)

                v_cmd = min(v_max, A_UP_MM_S2 * el + 10.0,
                            math.sqrt(V_APPROACH_MM_S ** 2 + 2.0 * A_DN_MM_S2 * max(0.0, rem)))
                d = min(duty, duty_for(axis, v_cmd))
                om = self.hh.correction(now) if self.hh else 0.0
                vx_corr = th.correction(now) if th is not None else 0.0
                if axis == "Y":
                    vx, vy = sgn * d, vx_corr
                else:
                    vx, vy = vx_corr, sgn * d
                if abs(vx) + abs(vy) + abs(om) > 1.0 and not budget_warned:
                    budget_warned = True
                    self.msgs.add("WHEEL_BUDGET", "WARN", "speed plus corrections %.2f > 1; "
                                  "the Pico scales every wheel down"
                                  % (abs(vx) + abs(vy) + abs(om)), where=where)
                r.set_twist(vx, vy, om)

                # heading
                he = self.hh.last_error_deg if self.hh else 0.0
                hd_max = max(hd_max, abs(he))
                if abs(he) > HEADING_STOP:
                    self.msgs.add("HEADING_DRIFT", "STOP", "heading off by %.1f deg" % he,
                                  where=where)
                if abs(he) > HEADING_WARN and not warned_hd:
                    warned_hd = True
                    self.msgs.add("HEADING_DRIFT", "WARN", "heading off by %.1f deg" % he,
                                  where=where)
                # slide (strafes)
                if th is not None:
                    sl = th.last_error_mm
                    if abs(sl) > SLIDE_STOP:
                        self.msgs.add("SLIDE", "STOP", "slid %.0f mm along the table" % sl,
                                      where=where)
                    if abs(sl) > SLIDE_WARN:
                        self.msgs.add("SLIDE", "WARN", "slid %.0f mm along the table" % sl,
                                      where=where, once_key=where)
                    side = sl
                # sensors alive?
                ts = r.tof_state()
                if ts["t"] != last_tof_t:
                    last_tof_t, last_tof_change = ts["t"], now
                elif now - last_tof_change > SENSOR_LOST_S:
                    lvl = "STOP" if track_src == "rear" else "WARN"
                    self.msgs.add("SENSOR_LOST", lvl, "ToF not updating", where=where,
                                  once_key=where + "tof")
                ls = r.lidar_state() or {}
                if ls.get("timestamp") != last_lidar_ts:
                    last_lidar_ts, last_lidar_change = ls.get("timestamp"), now
                elif now - last_lidar_change > SENSOR_LOST_S:
                    lvl = "STOP" if track_src == "lidar" else "WARN"
                    self.msgs.add("SENSOR_LOST", lvl, "LiDAR not updating", where=where,
                                  once_key=where + "lidar")
                # closest wall, as sensed, and WALL_CLOSE in the direction of travel
                gaps = {}
                # side ToFs only close in (beyond SIDE_TOF_TRUST they see the
                # floor); otherwise the LiDAR side reading
                for sd in ("left", "right"):
                    tv = ts[sd]
                    if tv and tv <= SIDE_TOF_TRUST:
                        gaps[sd] = tv - TOF_BODY_INSET
                    else:
                        lv = self.lidar_dir(ls.get("scan"), sd)
                        if lv and lv >= LIDAR_VALID[0]:
                            gaps[sd] = lv - HALF_W
                if ts["rear"] and ts["rear"] <= SIDE_TOF_TRUST:
                    gaps["rear"] = ts["rear"] - (BODY_REAR - TOF_REAR_OFF)
                fr = lidar_cone(ls.get("scan"), LIDAR_FRONT)
                if fr and fr >= LIDAR_VALID[0]:
                    gaps["front"] = fr - (BODY_FRONT - LIDAR_FWD_OFF)
                for k, g in gaps.items():
                    mg = self.map_gap(mv, along, k, centre_only=True)
                    if mg is not None and g < mg - 60.0:
                        continue                   # sensor junk: no wall there on the map
                    if closest is None or g < closest:
                        closest, closest_src = g, k
                ahead = {"W": "front", "S": "rear", "A": "left", "D": "right"}[mv.key]
                limit = WALL_CLOSE_MM + abs(v_meas) * 0.12
                map_gap = self.map_gap(mv, along, ahead)
                line_gap = self.map_gap(mv, along, ahead, centre_only=True)
                if (ahead in gaps and gaps[ahead] < limit
                        and (map_gap is None or map_gap < limit + 60.0)
                        and (line_gap is None or gaps[ahead] > line_gap - 60.0)):
                    close_count += 1
                    if close_count >= 2:
                        self.msgs.add("WALL_CLOSE", "STOP", "%s wall %.0f mm away"
                                      % (ahead, gaps[ahead]), where=where)
                else:
                    close_count = 0

                ot = r.odom_time()
                if not trace or ot != trace[-1][0]:
                    trace.append((ot, along, side, d))
                nxt += period
                clk.sleep(max(0.0, nxt - clk.now()))
        finally:
            r.set_twist(0.0, 0.0, 0.0)

        # coast and settle
        t_stop = clk.now()
        prev_a, still = None, 0
        while clk.now() - t_stop < 1.0:
            self.led.update()
            enc = r.enc()
            a = (forward_counts(enc, base) / cpm if axis == "Y"
                 else lateral_counts(enc, base) / cpm) * sgn
            if prev_a is not None and abs(a - prev_a) < 0.3:
                still += 1
                if still >= 3:
                    break
            else:
                still = 0
            prev_a = a
            clk.sleep(0.05)
        enc = r.enc()
        final = (forward_counts(enc, base) / cpm if axis == "Y"
                 else lateral_counts(enc, base) / cpm) * sgn
        coast = final - travelled

        # arrival creep: short pulses at the floor duty until inside tolerance
        creep_t0 = clk.now()
        tol, creep_max = ((RACE_ARRIVE_TOL_MM, RACE_CREEP_MAX_S) if phase == "return"
                          else (ARRIVE_TOL_MM, CREEP_MAX_S))
        while abs(goal - final) > tol and clk.now() - creep_t0 < creep_max:
            self.check_abort()
            dirn = 1.0 if goal > final else -1.0
            fd = (FWD_FLOOR_DUTY if axis == "Y" else STRAFE_FLOOR_DUTY) + 0.03
            vx, vy = (sgn * dirn * fd, 0.0) if axis == "Y" else (0.0, sgn * dirn * fd)
            r.set_twist(vx, vy, 0.0)
            clk.sleep(0.1)
            r.set_twist(0.0, 0.0, 0.0)
            clk.sleep(0.25)
            enc = r.enc()
            final = (forward_counts(enc, base) / cpm if axis == "Y"
                     else lateral_counts(enc, base) / cpm) * sgn
        t_end = clk.now()

        # wheel mismatch (long moves only)
        d = [abs(a - b) for a, b in zip(enc, base)]
        if mv.mm > 150 and min(d) > 0:
            mean = sum(d) / 4.0
            worst = max(d, key=lambda x: abs(x - mean))
            if abs(worst - mean) / mean > WHEEL_MISMATCH:
                self.msgs.add("WHEEL_MISMATCH", "WARN", "one wheel %.0f %% off the others"
                              % (100.0 * (worst - mean) / mean), where=where)

        seg = dict(phase=phase, segment=where, key=mv.key,
                   axis="forward" if axis == "Y" else "strafe",
                   speed_used=round(duty * 10.0, 2), speed_source=source,
                   distance_planned_mm=round(mv.mm, 1),
                   distance_driven_mm=round(final, 1),
                   time_s=round(t_end - t0, 2), cut_s=round((cut_t or t_end) - t0, 2),
                   coast_mm=round(coast, 1), track_source=track_src or "-",
                   end_source=end_src, wall_goal_mm=round(goal, 1),
                   heading_max_deg=round(hd_max, 2),
                   closest_wall_mm=None if closest is None else round(closest, 0),
                   closest_wall_side=closest_src,
                   predicted_s=round(pred, 2))
        seg.update(_trace_metrics(trace, v_max))
        if th is not None:
            stt = th.stats()
            seg["slide_max_mm"] = stt["max_abs_err_mm"]
            seg["slide_end_mm"] = stt["last_err_mm"]
        self.log.put("event", name="move_end", **seg)
        if record:
            self.segments.append(seg)
        print("   move   %-12s %s %5.0f mm in %4.1f s  peak %4.0f mm/s  heading max %.2f  end: %s%s"
              % (where, mv.key, final, seg["time_s"], seg.get("peak_mm_s") or 0, hd_max,
                 end_src, "" if end_src == "encoders" else " (encoders %+.0f)" % (final - mv.mm)),
              flush=True)
        return seg

    # ----------------------------------------------------------- the run
    def run(self, return_moves):
        smap = self.map
        self.space.start()
        try:
            self.t_start = self.clock.now()
            print("\n  OUT at %.2f" % SURVEY_DUTY, flush=True)
            prev_snap = self.home_snap
            for i, mv in enumerate(smap.moves):
                seg = self.drive(mv, SURVEY_DUTY, "out", "fixed 0.35")
                tg = smap.target_after(i)
                kind = "target" if tg else "corner"
                name = tg[0]["name"] if tg else smap.name_at(mv.end)
                dwell = self.args.dwell if (tg and self.args.dwell) else None
                snap = self.snapshot(name, mv.end, kind, dwell=dwell)
                snap = self.check_position(snap, correctable=True)
                _walls_distance(seg, prev_snap, snap, mv)
                seg["end_err_along_mm"], seg["end_err_side_mm"] = _along_side(snap, mv)
                seg["messages"] = " ".join(self.msgs.for_where(mv.label))
                prev_snap = snap
            print("\n  BACK at race speed", flush=True)
            for mv in return_moves:
                src = self.speed_source
                duty = code_to_duty(mv.race_code)
                seg = self.drive(mv, duty, "return", src)
                last = mv is return_moves[-1]
                name = "HOME" if last else smap.name_at(mv.end)
                snap = self.snapshot(name, mv.end, "home" if last else "corner")
                if not last:
                    snap = self.check_position(snap, correctable=True)
                _walls_distance(seg, prev_snap, snap, mv)
                seg["end_err_along_mm"], seg["end_err_side_mm"] = _along_side(snap, mv)
                seg["messages"] = " ".join(self.msgs.for_where(mv.label))
                prev_snap = snap
            self.end_reason = "complete"
        except OperatorStop:
            self.r.set_twist(0.0, 0.0, 0.0)
            self.end_reason = "operator stop"
            self.msgs.add("OPERATOR_STOP", "INFO", "stopped by the operator")
        except StopRun as e:
            self.r.set_twist(0.0, 0.0, 0.0)
            self.end_reason = "stopped: %s" % e
        finally:
            self.r.set_twist(0.0, 0.0, 0.0)
            self.space.stop()
        self.elapsed = self.clock.now() - self.t_start
        return self.end_reason


def _trace_metrics(trace, v_cmd_max):
    """Speed figures from the encoder trace: one entry per odometry sample, each
    (odom time, distance along the move). Speeds use a 3-sample window (~0.12 s)
    so the 25 Hz odometry doesn't read as jitter."""
    out = dict(avg_mm_s=None, peak_mm_s=None, reached_speed=None,
               time_to_peak_s=None, accel_up_mm_s2=None, accel_down_mm_s2=None)
    if len(trace) < 6:
        return out
    t0 = trace[0][0]
    v = []
    for i in range(3, len(trace)):
        dt = trace[i][0] - trace[i - 3][0]
        if dt > 0:
            v.append(((trace[i][0] + trace[i - 3][0]) / 2 - t0,
                      (trace[i][1] - trace[i - 3][1]) / dt))
    if not v:
        return out
    span = trace[-1][0] - t0
    out["avg_mm_s"] = round(trace[-1][1] / span, 1) if span > 0 else None
    pk_t, pk = max(v, key=lambda x: x[1])
    out["peak_mm_s"] = round(pk, 1)
    out["reached_speed"] = "yes" if pk >= 0.9 * v_cmd_max else "no"
    t90 = next((t for t, s in v if s >= 0.9 * pk), pk_t)
    out["time_to_peak_s"] = round(t90, 2)
    t10 = next((t for t, s in v if s >= 0.1 * pk), None)
    if t10 is not None and t90 > t10:
        out["accel_up_mm_s2"] = round(0.8 * pk / (t90 - t10), 0)
    # braking: from the last sample at >= 90 % of peak to the first one after it
    # at or below 30 % (or the end of the trace)
    last_hi = max((i for i, (t, s) in enumerate(v) if s >= 0.9 * pk), default=None)
    if last_hi is not None and last_hi < len(v) - 1:
        ta, sa = v[last_hi]
        nxt = next(((t, s) for t, s in v[last_hi + 1:] if s <= 0.3 * pk), v[-1])
        if nxt[0] > ta and sa > nxt[1]:
            out["accel_down_mm_s2"] = round((sa - nxt[1]) / (nxt[0] - ta), 0)
    return out


def _along_side(snap, mv):
    ex, ey = snap.get("err_x_mm"), snap.get("err_y_mm")
    if mv.axis == "Y":
        along = None if ey is None else round(ey * mv.sign, 1)
        side = ex
    else:
        along = None if ex is None else round(ex * mv.sign, 1)
        side = ey
    return along, side


def _walls_distance(seg, before, after, mv):
    """Distance driven as the walls saw it: planned length plus the change in
    position error along the move's axis."""
    k = "err_y_mm" if mv.axis == "Y" else "err_x_mm"
    a, b = (before or {}).get(k), (after or {}).get(k)
    if a is None or b is None:
        seg["distance_by_walls_mm"] = None
    else:
        seg["distance_by_walls_mm"] = round(mv.mm + (b - a) * mv.sign, 1)


# ============================================================================
# PREFLIGHT
# ============================================================================

def check_speeds(msgs, codes, where):
    for axis, code in codes:
        if code is None:
            continue
        if axis == "Y":
            warn, mx, mn, nm = FWD_WARN, FWD_MAX, FWD_MIN, "forward"
        else:
            warn, mx, mn, nm = STRAFE_WARN, STRAFE_MAX, STRAFE_MIN, "strafe"
        if code > mx:
            msgs.add("SPEED_HIGH", "REFUSE", "%s %.1f is above %.1f, the fastest tested"
                     % (nm, code, mx), where=where)
        elif code > warn:
            msgs.add("SPEED_HIGH", "WARN", "%s %.1f is above %.1f" % (nm, code, warn),
                     where=where, once_key=(nm, code))
        if code < mn:
            msgs.add("SPEED_LOW", "REFUSE", "%s %.1f is below %.1f; the robot won't move"
                     % (nm, code, mn), where=where)


def hardware_preflight(robot, survey, msgs, clock):
    r = robot
    # firmware
    b = r.banner()
    if b:
        if "v8" not in b:
            msgs.add("FIRMWARE", "REFUSE", "banner %r is not the v8 build" % b)
    else:
        msgs.add("FIRMWARE", "WARN", "no FIRMWARE_ID banner seen (Pico was already "
                 "running) — checking the odometry rate instead")
    c0, t0 = r.odom_count(), clock.now()
    clock.sleep(2.0)
    rate = (r.odom_count() - c0) / max(1e-6, clock.now() - t0)
    if rate < 5:
        msgs.add("ODOM_STALE", "REFUSE", "odometry at %.1f Hz" % rate)
    elif not 20.0 <= rate <= 30.0:
        msgs.add("FIRMWARE", "WARN", "odometry at %.1f Hz; v8 sends 25" % rate)
    print("  odometry  %.1f Hz%s" % (rate, ("   banner: %s" % b) if b else ""))

    # IMU: saved bias, then a still drift check; re-measure if it has walked
    dev = r.imu_dev
    try:
        info = dev.load_bias()
        print("  gyro bias %+.4f deg/s (%s)" % (info["bias_deg_s"][2], info.get("source")))
    except Exception:
        print("  no saved gyro bias")
    dev.reset_heading()
    clock.sleep(0.2)
    h0, ta = r.heading(), clock.now()
    clock.sleep(3.0)
    drift = (r.heading() - h0) / (clock.now() - ta)
    if abs(drift) > IMU_RECAL_DEG_S:
        print("  gyro drifting %+.3f deg/s — re-measuring the bias (keep the robot still) ..."
              % drift, flush=True)
        try:
            dev.calibrate_bias(seconds=8.0)
            dev.reset_heading()
            clock.sleep(0.2)
            h0, ta = r.heading(), clock.now()
            clock.sleep(3.0)
            drift = (r.heading() - h0) / (clock.now() - ta)
        except Exception as e:
            msgs.add("IMU_MOVING", "REFUSE", "bias measurement refused: %s" % e)
        if abs(drift) > IMU_DRIFT_WARN:
            msgs.add("IMU_DRIFT", "WARN", "gyro still drifting %+.3f deg/s" % drift)
    print("  gyro drift %+.4f deg/s" % drift)

    # sensors present
    ts = r.tof_state()
    for k in ("left", "right", "rear"):
        if ts[k] is None:
            msgs.add("TOF_NONE", "REFUSE", "the %s ToF isn't answering" % k)
    st = r.lidar_state()
    if not st:
        msgs.add("LIDAR_NONE", "REFUSE", "no LiDAR scans")
    elif len(st["scan"]) < LIDAR_SPARSE_PTS:
        msgs.add("LIDAR_SPARSE", "WARN", "%d points per scan — check for sunlight on the "
                 "table" % len(st["scan"]))
    return drift


def lidar_handedness(survey, msgs):
    """Which LiDAR angle is LEFT? Compare 90 and 270 with the left ToF at home."""
    r = survey.r
    st = r.lidar_state()
    tl = r.tof_state()["left"]
    if not st or tl is None:
        return
    a90, a270 = lidar_cone(st["scan"], 90.0), lidar_cone(st["scan"], 270.0)
    want = tl + TOF_SIDE_OFF
    d90 = abs(a90 - want) if a90 else 1e9
    d270 = abs(a270 - want) if a270 else 1e9
    if min(d90, d270) < 80 and abs(d90 - d270) > 80:
        survey.lidar_left = 90.0 if d90 < d270 else 270.0
        print("  LiDAR left is %.0f deg (left ToF %.0f mm, LiDAR 90: %s, 270: %s)"
              % (survey.lidar_left, tl, a90, a270))
    else:
        msgs.add("LIDAR_SIDE", "WARN", "couldn't tell LiDAR left from right at home "
                 "(90: %s, 270: %s, left ToF %.0f); using 270 = left" % (a90, a270, tl))


# ============================================================================
# REPORTS
# ============================================================================

SEG_COLS = ["run", "time", "phase", "segment", "key", "axis", "speed_used",
            "speed_source", "distance_planned_mm", "distance_driven_mm",
            "distance_by_walls_mm", "time_s", "predicted_s", "avg_mm_s", "peak_mm_s",
            "reached_speed", "time_to_peak_s", "accel_up_mm_s2", "accel_down_mm_s2",
            "coast_mm", "end_err_along_mm", "end_err_side_mm", "slide_max_mm",
            "slide_end_mm", "heading_max_deg", "closest_wall_mm", "closest_wall_side",
            "track_source", "end_source", "messages"]


def write_segments(segments, stamp, outdir, data_dir):
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    rows = []
    for s in segments:
        row = {k: s.get(k) for k in SEG_COLS}
        row["run"], row["time"] = stamp, now
        rows.append(row)
    path = os.path.join(outdir, "segments_%s.csv" % stamp)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=SEG_COLS)
        w.writeheader()
        w.writerows(rows)
    allp = os.path.join(data_dir, "segments_all.csv")
    new = not os.path.exists(allp)
    if not new:
        with open(allp, newline="") as fh:
            head = next(csv.reader(fh), [])
        if head != SEG_COLS:                       # columns changed: start a fresh file
            os.replace(allp, allp.replace(".csv", "_%s_old.csv" % stamp))
            new = True
    with open(allp, "a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=SEG_COLS)
        if new:
            w.writeheader()
        w.writerows(rows)
    return path, allp


def _f(v, fmt="%.0f", none="-"):
    return none if v is None else fmt % v


def print_segments(segments):
    print("\n  SPEED REPORT (one row per move)")
    print("  %-6s %-12s %-3s %5s %6s %6s %5s %5s %5s %4s %5s %5s %6s %6s %5s %5s %s"
          % ("phase", "move", "key", "speed", "plan", "driven", "time", "avg", "peak", "hit",
             "acc+", "acc-", "endAlg", "endSid", "slide", "hdg", "closest/msgs"))
    for s in segments:
        print("  %-6s %-12s %-3s %5.1f %6.0f %6.0f %5.1f %5s %5s %4s %5s %5s %6s %6s %5s %5.2f %s %s"
              % (s["phase"], s["segment"][:12], s["key"], s["speed_used"],
                 s["distance_planned_mm"], s["distance_driven_mm"], s["time_s"],
                 _f(s.get("avg_mm_s")), _f(s.get("peak_mm_s")), s.get("reached_speed") or "-",
                 _f(s.get("accel_up_mm_s2")), _f(s.get("accel_down_mm_s2")),
                 _f(s.get("end_err_along_mm"), "%+.0f"), _f(s.get("end_err_side_mm"), "%+.0f"),
                 _f(s.get("slide_max_mm"), "%.0f"), s["heading_max_deg"],
                 _f(s.get("closest_wall_mm")), s.get("messages") or ""))


def print_stops(stops):
    print("\n  STOPS (error from the walls; + is East / North of the waypoint)")
    print("  %-8s %-7s %13s %7s %7s %8s %6s  %s"
          % ("stop", "kind", "planned (in)", "X mm", "Y mm", "heading", "secs", "sources"))
    for s in stops:
        print("  %-8s %-7s %13s %7s %7s %+8.2f %6.1f  %s"
              % (s["name"], s["kind"], "(%.1f, %.1f)" % tuple(s["planned_in"]),
                 _f(s["err_x_mm"], "%+.0f"), _f(s["err_y_mm"], "%+.0f"),
                 s["heading_deg"], s["seconds"], ",".join(s["err_sources"])))


# ============================================================================
# MAIN
# ============================================================================

def build_return(smap, graph, override):
    last = smap.targets[-1]["pos"] if smap.targets else smap.moves[-1].end
    pts = graph.path(last, smap.home)
    if pts is None:
        return []
    return graph.moves_along(pts, race_override=override, names=smap.name_at)


def race_legs(smap, graph, override):
    """Moves for every pair of places the race visits."""
    places = {"HOME": smap.home}
    for t in smap.targets:
        places[t["name"]] = t["pos"]
    legs = {}
    for a, pa in places.items():
        for b, pb in places.items():
            if a == b:
                continue
            pts = graph.path(pa, pb)
            if pts:
                legs[(a, b)] = graph.moves_along(pts, race_override=override,
                                                 names=smap.name_at)
    return places, legs


def leg_time_fn(legs, measured=None, scale=1.0):
    """measured: {(start_key, end_key): seconds} from race-speed moves."""
    measured = measured or {}
    used = {"measured": 0, "modelled": 0}

    def t(a, b):
        mvs = legs.get((a, b))
        if mvs is None:
            return None
        total = 0.0
        for m in mvs:
            k1 = (SurveyMap._k(m.start), SurveyMap._k(m.end))
            k2 = (k1[1], k1[0])
            if k1 in measured or k2 in measured:
                total += measured.get(k1, measured.get(k2))
                used["measured"] += 1
            else:
                duty = code_to_duty(m.race_code)
                if duty is None:
                    return None
                total += model_move_time(m.mm, m.axis, duty)
                used["modelled"] += 1
            total += RACE_CORNER_S
        return total * scale
    return t, used


def ask_speeds(args, smap):
    """Per-run race speeds: command line, else ask; Enter = column D."""
    if args.fwd is not None or args.strafe is not None:
        if args.fwd is None or args.strafe is None:
            raise SystemExit("give both --fwd and --strafe, or neither")
        return dict(fwd=args.fwd, strafe=args.strafe), "command line"
    if not sys.stdin.isatty() or args.sim or args.dry_run:
        return None, "column D"
    colD = sorted({(mv.axis, mv.race_code) for mv in smap.moves if mv.race_code is not None})
    print("\n  Race speeds for the return trip (tens of percent, 7 = 70 %).")
    print("  Column D has: forward %s, strafe %s"
          % (sorted({c for a, c in colD if a == "Y"}), sorted({c for a, c in colD if a == "X"})))
    f = input("  forward [Enter = column D]: ").strip()
    s = input("  strafe  [Enter = column D]: ").strip()
    if not f and not s:
        return None, "column D"
    try:
        return dict(fwd=float(f), strafe=float(s)), "typed at start"
    except ValueError:
        raise SystemExit("speeds must be numbers, e.g. 7 and 5")


def main():
    ap = argparse.ArgumentParser(description="circle-touch survey")
    ap.add_argument("--map", default=MAP_DEFAULT, help="survey map .ods")
    ap.add_argument("--walls", default=WALLS_DEFAULT, help="wall file .json")
    ap.add_argument("--fwd", type=float, default=None, help="race forward speed, e.g. 7")
    ap.add_argument("--strafe", type=float, default=None, help="race strafe speed, e.g. 5")
    ap.add_argument("--dwell", type=float, default=None,
                    help="fixed seconds at each target (first run: 5); default = until steady")
    ap.add_argument("--correct", action="store_true",
                    help="nudge back onto each waypoint at stops (default: record only)")
    ap.add_argument("--dry-run", action="store_true", help="no motors: checks and plan only")
    ap.add_argument("--sim", action="store_true", help="simulated robot (survey_sim.py)")
    ap.add_argument("--sim-stop-at", type=float, default=None,
                    help="sim only: press the stop key this many seconds in")
    ap.add_argument("--yes", action="store_true", help="skip the start confirmation")
    ap.add_argument("--data-dir", default=DATA_DIR_DEFAULT)
    ap.add_argument("--note", default="")
    ap.add_argument("--no-wall-end", action="store_true",
                    help="end every move on the encoders (default: end on the wall ahead "
                         "when the map puts one in range)")
    ap.add_argument("--geometry", default=GEOMETRY_FILE, help="robot_geometry.json")
    ap.add_argument("--no-side-hold", action="store_true",
                    help="don't hold the line from the side LiDAR on forward/reverse moves")
    args = ap.parse_args()
    load_geometry(args.geometry)

    print("=" * 76)
    print("  %s   [%s]" % (os.path.basename(__file__), SCRIPT_VERSION))
    print("=" * 76)
    robot = None
    log = None
    map_path = args.map
    try:
        while True:
            holder = {"robot": robot, "log": log}
            outcome = one_survey(args, map_path, holder)
            robot, log = holder["robot"], holder["log"]
            if outcome == "new":
                p = input("\n  Path to the new survey map [%s]: " % map_path).strip()
                map_path = p or map_path
                input("  Put the robot at HOME facing North, then press Enter ")
                continue
            break
    finally:
        if robot:
            robot.close()
        if log:
            log.close()


def one_survey(args, map_path, holder):
    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = os.path.join(args.data_dir, "survey_%s" % stamp)
    os.makedirs(outdir, exist_ok=True)

    # ---------------------------------------------------- 1. the map
    print("\n  MAP   %s" % map_path)
    print("  WALLS %s" % args.walls)
    print("  ROBOT %s" % GEOMETRY_SOURCE)
    msgs = Messages()
    smap = SurveyMap(map_path, msgs)
    walls = Walls(args.walls, msgs)
    if msgs.refusals():
        print("\n  Map refused — fix the sheet and run again.")
        return "quit"

    override, speed_src = ask_speeds(args, smap)
    graph = Graph(smap)
    ret = build_return(smap, graph, override)
    check_speeds(msgs, [(m.axis, m.race_code) for m in ret], "return")
    if override:
        check_speeds(msgs, [("Y", override["fwd"]), ("X", override["strafe"])], "this run")
    missing = [m.label for m in ret if m.race_code is None]
    if missing:
        msgs.add("SPEED_LOW", "REFUSE", "no racing speed in column D for %s" % ", ".join(missing))

    print("\n  ROUTE  (%d moves out, %d back)" % (len(smap.moves), len(ret)))
    print("  %-14s %-3s %8s %10s   %s" % ("move", "key", "inches", "room mm", "track source"))
    tmp = Survey.__new__(Survey)
    tmp.walls = walls
    tmp.args = args
    for mv in smap.moves:
        g, which = walls.clearance(mv.start, mv.end)
        if g is not None:
            if g < 0:
                msgs.add("MAP_WALL", "REFUSE", "the robot's body would overlap the %s by %.1f mm" % (which, -g),
                         where=mv.label)
            elif g < TIGHT_MM:
                msgs.add("MAP_TIGHT", "WARN", "%.0f mm from the %s" % (g, which),
                         where=mv.label)
        tg = smap.target_after(smap.moves.index(mv))
        print("  %-14s %-3s %8.1f %10s   %s%s"
              % (mv.label, mv.key, mv.mm / IN, _f(g), Survey.pick_track_source(tmp, mv) or "-",
                 ("   -> %s (%d)" % (tg[0]["name"], tg[0]["value"])) if tg else ""))
    print("  back: " + "  ".join("%s %s %.1f @%s" % (m.label, m.key, m.mm / IN,
                                                     _f(m.race_code, "%.1f")) for m in ret))

    # predicted survey time
    t_out = sum(model_move_time(m.mm, m.axis, SURVEY_DUTY) for m in smap.moves)
    t_stops = (len(smap.moves) - len(smap.targets)) * (SETTLE_S + CORNER_COLLECT_S + 0.3) \
        + len(smap.targets) * (SETTLE_S + (args.dwell or 1.0) + 0.3)
    t_back = sum(model_move_time(m.mm, m.axis, code_to_duty(m.race_code) or SURVEY_DUTY)
                 + SETTLE_S + CORNER_COLLECT_S + 0.3 for m in ret)
    t_total = t_out + t_stops + t_back
    print("\n  predicted: out %.0f s + stops %.0f s + back %.0f s = %.0f s of %.0f"
          % (t_out, t_stops, t_back, t_total, SURVEY_LIMIT_S))
    if SURVEY_LIMIT_S - t_total < TIME_SPARE_WARN_S:
        msgs.add("TIME_BUDGET", "WARN", "predicted %.0f s leaves under %.0f s of the 4 minutes"
                 % (t_total, TIME_SPARE_WARN_S))

    # fallback plan from the sheet alone
    places, legs = race_legs(smap, graph, override)
    values = {t["name"]: t["value"] for t in smap.targets}
    lt, _ = leg_time_fn(legs)
    fallback = plan_race(places, values, lt)
    print("  fallback race plan (sheet only): %s  ->  %d points, home at %.0f s"
          % (" > ".join(fallback["sequence"]) or "-", fallback["score"], fallback["home_s"]))

    if msgs.refusals():
        print("\n  Refused before moving:")
        for m in msgs.refusals():
            print("    %s %s %s" % (m["code"], m["where"], m["text"]))
        return "quit"
    if args.dry_run:
        print("\n  Dry run — nothing moved.")
        return "quit"

    # ---------------------------------------------------- 2. preflight
    log = holder.get("log")
    if log is None:
        log = SniffLogger.make(os.path.join(outdir, "log.jsonl"))
        holder["log"] = log
    msgs.log = log
    log.put("event", name="survey_begin", version=SCRIPT_VERSION, map=map_path,
            walls=args.walls, override=override, dwell=args.dwell, correct=args.correct,
            note=args.note)
    try:
        test = os.path.join(outdir, ".write_test")
        with open(test, "w") as fh:
            fh.write("ok")
        with open(test) as fh:
            assert fh.read() == "ok"
        os.remove(test)
    except Exception as e:
        msgs.add("LOG_WRITE", "REFUSE", "cannot write to %s (%s)" % (outdir, e))
        return "quit"

    robot = holder.get("robot")
    if robot is None:
        print("\n  PREFLIGHT")
        if args.sim:
            import survey_sim
            truth = walls
            if os.environ.get("SIM_TRUE_WALLS"):       # walls slightly off the map
                truth = Walls(os.environ["SIM_TRUE_WALLS"], Messages())
            robot = survey_sim.SimRobot(
                truth, smap.home, stop_at=args.sim_stop_at,
                geom=dict(half_w=HALF_W, front=BODY_FRONT, rear=BODY_REAR,
                          tof_side=TOF_SIDE_OFF, tof_side_fwd=TOF_SIDE_FWD,
                          tof_rear=TOF_REAR_OFF, lidar_fwd=LIDAR_FWD_OFF,
                          tof_bias=TOF_BIAS, lidar_bias=LIDAR_BIAS))
        else:
            robot = RealRobot(log, msgs)
        correct_sensors(robot)
        holder["robot"] = robot
    msgs.clock = robot.clock
    if msgs.refusals():
        print("\n  Refused at preflight — see above.")
        return "quit"
    import heading_hold as hh_mod
    survey = Survey(robot, smap, walls, args, msgs, log, outdir, stamp)
    survey.speed_source = speed_src
    if robot.sim:
        robot.attach_survey(survey)
    survey.preflight_drift = hardware_preflight(robot, survey, msgs, robot.clock)
    lidar_handedness(survey, msgs)
    if msgs.refusals():
        print("\n  Refused at preflight — see above.")
        return "quit"
    survey.imu = DriftImu(robot.imu_dev, robot.clock)
    try:
        survey.hh = hh_mod.HeadingHold(survey.imu)
    except hh_mod.NotCalibrated as e:
        msgs.add("IMU_NONE", "REFUSE", str(e))
        return "quit"
    survey.imu.reset_heading()
    if abs(survey.preflight_drift or 0.0) < 0.2:
        survey.imu.set_rate(survey.preflight_drift or 0.0)
    print("  heading: removing %+.4f deg/s of gyro drift (refined at every stop)"
          % survey.imu.rate)
    robot.clock.sleep(0.1)
    survey.hh.set_target(0.0)
    rear_in, left_in = home_placement(smap.home)
    print("\n  HOME placement: rear face %.2f in from the south wall, left ToF face %.2f in "
          "from the west wall" % (rear_in, left_in))
    survey.home_snap = survey.snapshot("HOME", smap.home, "home")
    for ax in ("x", "y"):
        e = survey.home_snap["err_%s_mm" % ax]
        if e is not None and abs(e) > HOME_REFUSE_MM:
            msgs.add("HOME_OFF", "REFUSE", "%s off by %+.0f mm at home" % (ax.upper(), e))
        elif e is not None and abs(e) > HOME_WARN_MM:
            msgs.add("HOME_OFF", "WARN", "%s off by %+.0f mm at home" % (ax.upper(), e))
    if msgs.refusals():
        print("\n  Refused at preflight — move the robot to HOME (rear face %.2f in, left ToF "
              "%.2f in) and run again." % (rear_in, left_in))
        return "quit"

    print("\n  Ready: out at %.2f, back at %s, %s, %s."
          % (SURVEY_DUTY, "fwd %.1f / strafe %.1f" % (override["fwd"], override["strafe"])
             if override else "column D",
             "record only" if not args.correct else "correcting at stops",
             "target stops %.0f s" % args.dwell if args.dwell else "target stops until steady"))
    print("  SPACE BAR stops the robot at any time.")
    if not args.yes and sys.stdin.isatty():
        input("  Press Enter to start ")

    # ---------------------------------------------------- 3-5. drive
    reason = survey.run(ret)
    print("\n  Run ended: %s after %.1f s" % (reason, survey.elapsed))

    # close the loop at home
    if reason == "complete" and survey.home_snap and survey.stops:
        end = survey.stops[-1]
        dx = (end["err_x_mm"] or 0) - (survey.home_snap["err_x_mm"] or 0)
        dy = (end["err_y_mm"] or 0) - (survey.home_snap["err_y_mm"] or 0)
        close = math.hypot(dx, dy)
        print("  closing error at home: X %+.0f, Y %+.0f  (%.0f mm)" % (dx, dy, close))
        if close > HOME_CLOSE_MM:
            msgs.add("HOME_CLOSE", "WARN", "closing error %.0f mm" % close)

    # ---------------------------------------------------- 6. plan
    measured = {}
    for s, mv in zip([x for x in survey.segments if x["phase"] == "return"], ret):
        measured[(SurveyMap._k(mv.start), SurveyMap._k(mv.end))] = s["time_s"]
    lt, _ = leg_time_fn(legs, measured)
    plan = plan_race(places, values, lt)
    used = {"measured": 0, "modelled": 0}
    seq = ["HOME"] + plan["sequence"] + ["HOME"]
    for a, b in zip(seq, seq[1:]):
        for m in legs.get((a, b), []):
            k1 = (SurveyMap._k(m.start), SurveyMap._k(m.end))
            hit = k1 in measured or (k1[1], k1[0]) in measured
            used["measured" if hit else "modelled"] += 1
    lo, _ = leg_time_fn(legs, measured, scale=1.15)
    hi, _ = leg_time_fn(legs, measured, scale=0.85)
    plan_slow = plan_race(places, values, lo)
    plan_fast = plan_race(places, values, hi)
    fell_back = [t["name"] for t in smap.targets
                 if t["name"] not in {s["name"] for s in survey.stops}]
    if fell_back or not measured:
        msgs.add("PLAN_FALLBACK", "WARN", "not measured this run: %s; sheet values used"
                 % (", ".join(fell_back) if fell_back else "race-speed moves"))
    if smap.targets and smap.targets[-1]["name"] not in plan["sequence"]:
        msgs.add("T4_OUT_OF_REACH", "WARN", "%s isn't in the best 150 s plan at these speeds"
                 % smap.targets[-1]["name"])

    # ---------------------------------------------------- 7. display and save
    print_stops(survey.stops)
    print_segments(survey.segments)
    seg_path, all_path = write_segments(survey.segments, stamp, outdir, args.data_dir)
    counts = msgs.counts()
    print("\n  MESSAGES")
    if not counts:
        print("  none")
    for (code, lvl), n in sorted(counts.items()):
        print("  %-6s %-16s x%d" % (lvl, code, n))
    print("\n  RACE PLAN  (1 s per touch, %.0f s, %.0f s margin)" % (RACE_S, RACE_MARGIN_S))
    print("  best      : HOME > %s > HOME" % " > ".join(plan["sequence"]))
    bd = plan.get("breakdown") or {}
    print("  score     : %d points (%d circles + %d base + %d grand tour), home at %.1f s, %.1f s spare"
          % (plan["score"], bd.get("circles", 0), bd.get("base", 0), bd.get("grand_tour", 0),
             plan["home_s"], plan["margin_s"]))
    print("  if 15 %% slower: %d points (%s)" % (plan_slow["score"], " > ".join(plan_slow["sequence"])))
    print("  if 15 %% faster: %d points (%s)" % (plan_fast["score"], " > ".join(plan_fast["sequence"])))
    print("  moves in this plan timed on this run: %d, modelled: %d"
          % (used["measured"], used["modelled"]))
    print("  speeds: %s (%s)" % ("fwd %.1f / strafe %.1f" % (override["fwd"], override["strafe"])
                                 if override else "column D", speed_src))

    result = dict(version=SCRIPT_VERSION, stamp=stamp, map=map_path, walls=args.walls,
                  end_reason=reason, elapsed_s=round(survey.elapsed, 1),
                  override=override, speed_source=speed_src, correct=args.correct,
                  dwell=args.dwell, lidar_left_deg=survey.lidar_left,
                  plan=plan, plan_slow=plan_slow, plan_fast=plan_fast, fallback=fallback,
                  messages=msgs.items, segments=survey.segments)
    with open(os.path.join(outdir, "result.json"), "w") as fh:
        json.dump(result, fh, indent=1, default=str)
    print("\n  files: %s" % outdir)
    print("         %s" % all_path)
    if robot.sim:
        robot.report()

    # ---------------------------------------------------- 8. accept?
    if not sys.stdin.isatty() or args.sim:
        _write_plan(outdir, plan, legs, smap)
        return "quit"
    while True:
        a = input("\n  [a]ccept plan / [n]ew survey map / [q]uit: ").strip().lower()
        if a.startswith("a"):
            p = _write_plan(outdir, plan, legs, smap)
            print("  Plan saved: %s" % p)
            print("  Holding with the motors off. The race runner is the next script;")
            input("  press Enter to finish. ")
            return "quit"
        if a.startswith("n"):
            return "new"
        if a.startswith("q"):
            return "quit"


def _write_plan(outdir, plan, legs, smap):
    seq = ["HOME"] + plan["sequence"] + ["HOME"]
    route = []
    for a, b in zip(seq, seq[1:]):
        for m in legs.get((a, b), []):
            route.append(dict(frm=a, to=b, key=m.key, mm=round(m.mm, 1),
                              speed=m.race_code, label=m.label))
    p = os.path.join(outdir, "race_plan.json")
    with open(p, "w") as fh:
        json.dump(dict(plan=plan, sequence=seq, moves=route,
                       values={t["name"]: t["value"] for t in smap.targets}), fh, indent=1)
    return p


if __name__ == "__main__":
    main()
