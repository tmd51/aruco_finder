#!/usr/bin/env python3
"""
run1_speed_sweep_v5.py — Run 1 of the motion-characterization test plan.

v2: rewired onto the project's existing sensor modules — imu.IMU, tof.ToFArray,
    lidar.LidarDriver.
v3: Pico link aligned to pico_motor_control.py — port auto-detect, dsrdtr/rtscts
    off, twist rounded to 2 dp, explicit "already running?" boot check, and the
    long zero-twist stop sequence.
v5: ONE change, and it is the one that matters. The port is now opened
    exactly the way pico_motor_control.py opens it — constructor, DTR asserted
    during open, dropped after. See the next section. Everything else is v4.

v4: five changes from the 20 Sep bench session, all kept here.
    1. Recovery attempt when the Pico is silent (the mechanism was wrong — see
       below — but the retry structure stays).
    2. TWIST_HZ 50 -> 20, matching pico_motor_control.py. 50 Hz was a v3
       deviation and it roughly doubled the Pico's loop_ms.
    3. LEG_MM 1000 -> 1200, for the 1800 mm lane. Test plan section 4 sized
       1200 deliberately: ~40 odom samples during the ramp, ~990 mm of plateau.
    4. Two extra low duties. The deadband intercepts are the prize and they
       resolve near the deadband, not at 0.9.
    5. Left ToF printed at every hold, with a drift warning. Lateral
       accumulation across 12 round trips is otherwise invisible until it has
       walked the start line into a wall.

WHY THE PICO GOES SILENT  (corrected in v5)
------------------------------------------
pico_motor_control.py ends like this:

    running = False                 # <-- stops the READER thread
    for _ in range(50):             # <-- then writes for 2.5 seconds
        send_cmd(); time.sleep(0.05)
    ser.close()

It stops draining 2.5 s before it closes. The Pico keeps emitting odom into a
USB buffer nobody is reading, the buffer fills, its print() blocks, and the main
loop hangs. Every clean exit of that script leaves the Pico wedged.

What un-wedges it is NOT a reset. MicroPython on RP2 does not reboot on DTR —
that is an AVR bootloader habit. What un-wedges it is a host asserting DTR,
which is how USB CDC signals "a terminal is attached". The blocked write then
completes and the loop runs on.

pico_motor_control.py does that by accident: it opens with the constructor, so
DTR is asserted for the duration of the open, and only dropped afterwards.
v3/v4 set dtr=False BEFORE open, reasoning that not disturbing a healthy Pico
was safer — which meant they never asserted DTR at all, and so could never
rescue a wedged one. v4's "DTR pulse" was aimed at a reset that does not exist.

v5 opens the way the working script does, and if the Pico is still quiet after
the 6 s settle it reopens once more with DTR held asserted.

(Worth fixing at the source too: move `running = False` in
pico_motor_control.py to AFTER the stop loop, so the reader keeps draining and
the Pico is never wedged in the first place.)

Measures, in a single pass:
    v_cruise(duty)      plateau of the encoder velocity trace
    accel(duty)         slope of the step response
    counts/mm vs speed  encoder distance vs LiDAR wall range  -> slip onset
    crab vs speed       side-ToF drift, mm per 100 mm travelled
    veer vs crab        IMU heading flat while ToF drifts => translation, not yaw
    wheel-speed spread  rpm[4] at constant duty  -> per-wheel velocity loop needed?
    slip during ramp    encoder accel vs accelerometer x
    LiDAR latency       LiDAR range vs encoder-integrated distance at speed
    stopping distance   coast after the command cut

IMPORTANT — the gyro dead-band
------------------------------
imu.py applies GYRO_ZERO_THRESH = 0.01 rad/s = 0.573 deg/s and stores the
*dead-banded* values in the state it reports. The veer this test is trying to
detect is around 0.2 deg per 100 mm — at 200 mm/s that is 0.4 deg/s, i.e. BELOW
the dead-band. Left at its default it would erase the exact signal that separates
veer from crab.

This script therefore sets imu.GYRO_ZERO_THRESH before starting the IMU (default
0.0 for this test) and records the value it used in the log and metadata. It does
not edit imu.py. Use --gyro-deadband to restore the module default if you want a
comparison run.

LANE SETUP
----------
1800 x 600 mm lane. Wall on the LEFT of the robot, robot starting ~120 mm from
it (centreline, so the left edge is ~45 mm off the wall). The robot drifts
RIGHT, so it moves AWAY from the wall and stays inside the VL53L4CD's 300 mm
limit for the whole leg. Do NOT run down the middle — centred, both walls sit
outside ToF range and the crab measurement is lost.

Geometry check for 1200 mm legs: 1200 + 218 robot + ~150 coast = ~1570 mm,
leaving ~230 mm at the far end. Left ToF saturates only if crab exceeds ~21 %.

LiDAR angle convention (from lidar.py): forward = 180, left = 90, right = 270,
rear = 0. So the lane wall appears in the LEFT sector at 90 deg.

BEFORE EVERY RUN
----------------
    fuser -v /dev/ttyACM0        # if this prints ANYTHING, stop and clear it

A pico_motor_control.py left at its ">" prompt holds the port and silently
steals half the odom lines. Typing `quit` matters; closing the window does not.

USAGE
    cd ~/aruco_finder && source venv/bin/activate
    python3 run1_speed_sweep_v5.py --dry-run     # no motion; checks all 4 streams
                                                 # Ctrl-C once preflight passes
    python3 run1_speed_sweep_v5.py               # 6 duties ascending
    python3 run1_speed_sweep_v5.py --sweep both  # ascending then descending (12)
"""

import argparse
import json
import os
import queue
import signal
import sys
import threading
import time

SCRIPT_VERSION = "run1-speed-v5"

# make sure the project modules next to this file are importable
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# --------------------------------------------------------------------------
# CONFIG
# --------------------------------------------------------------------------

PICO_PORTS      = ["/dev/ttyACM0", "/dev/ttyACM1"]   # first that exists wins
PICO_BAUD       = 115200
LIDAR_PORT      = "/dev/ttyUSB0"

DATA_DIR        = os.path.expanduser("~/aruco_data")

COUNTS_PER_MM   = 8.34          # Phase-6 2x decoder, 48 mm wheel, floor-measured
ROBOT_LEN_MM    = 218.0
ROBOT_WID_MM    = 150.0

LEG_MM          = 1200.0        # 1800 mm lane - 218 mm robot - ~150 mm coast
                                # leaves ~230 mm spare. Test plan section 4.
DUTIES_UP       = [0.20, 0.27, 0.35, 0.50, 0.70, 0.90]
                                # 0.27 added in v4: deadband intercepts resolve
                                # best near the deadband (~5 % duty measured),
                                # and drift is worse at low duty, not high.
STATIC_S        = 5.0           # preamble: IMU bias, wall scan, ToF zero
PAUSE_S         = 2.0
TWIST_HZ        = 20.0          # matches pico_motor_control.py. v3 used 50 and
                                # the Pico's loop_ms went 7 -> 15 ms.
STOP_HOLD_S     = 1.0           # zero-twist repeats before the port is closed

IMU_POLL_HZ     = 200.0         # oversample the module's 100 Hz; dups are flagged
TOF_POLL_HZ     = 50.0          # module default is 10; dups are flagged
LIDAR_POLL_HZ   = 50.0          # polls get_state(); a sweep lands ~10 Hz

GYRO_DEADBAND   = 0.0           # rad/s. See the note at the top of this file.

DIST_ABORT_FRAC = 1.15
LEG_TIMEOUT_S   = 60.0
ODOM_STALE_S    = 0.30
COAST_S         = 1.0           # how long to watch the coast after the cut

BOOT_WAIT_S     = 6.0           # MicroPython boot after a reset
DTR_PULSE_S     = 0.15
LEFT_DRIFT_WARN_MM = 40.0       # warn if the lane position has walked this far


# --------------------------------------------------------------------------
# LOGGER
# --------------------------------------------------------------------------

class Logger:
    def __init__(self, path):
        self.path = path
        self.q = queue.Queue(maxsize=300000)
        self.dropped = 0
        self.count = 0
        self._stop = threading.Event()
        self._fh = open(path, "w", buffering=1 << 20)
        self._t = threading.Thread(target=self._run, name="logger", daemon=True)
        self._t.start()

    def put(self, src, **kw):
        kw["t"] = time.monotonic()
        kw["src"] = src
        try:
            self.q.put_nowait(kw)
        except queue.Full:
            self.dropped += 1

    def _run(self):
        while not self._stop.is_set() or not self.q.empty():
            try:
                rec = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            self._fh.write(json.dumps(rec, separators=(",", ":")))
            self._fh.write("\n")
            self.count += 1

    def close(self):
        self._stop.set()
        self._t.join(timeout=15.0)
        self._fh.flush()
        self._fh.close()


# --------------------------------------------------------------------------
# PICO  — local, because the twist cadence and distance loop are the test
# --------------------------------------------------------------------------

class PicoLink:
    def __init__(self, log, port=None, baud=PICO_BAUD, dry_run=False):
        import serial
        self.log = log
        self.dry_run = dry_run
        if port is None:
            port = next((p for p in PICO_PORTS if os.path.exists(p)), PICO_PORTS[0])
        self.port = port
        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0, 0.0)
        self.last_odom = None
        self.last_odom_t = 0.0
        self.odom_count = 0
        self.banner = None
        self.was_reset = False
        self._first = 0
        self._stop = threading.Event()

        # v5: open EXACTLY the way pico_motor_control.py does — constructor,
        # dsrdtr/rtscts off, DTR asserted during open, dropped afterwards.
        #
        # v4 set dtr=False BEFORE open, reasoning that not resetting a healthy
        # Pico was safer. It is not: DTR asserted at open is what tells USB CDC
        # a terminal is attached, and a Pico blocked on a write stays blocked
        # until it sees that. v4 could therefore never rescue a wedged Pico,
        # while pico_motor_control.py did so every time by accident.
        # (MicroPython on RP2 does not reset on DTR — that is an AVR habit —
        # so the v4 "DTR pulse" was treating the wrong mechanism.)
        self.ser = serial.Serial(port, baud, timeout=0.5,
                                 dsrdtr=False, rtscts=False)
        self.ser.dtr = False
        self.dtr_held = False

        if self._hear_odom(tries=3):
            self.booted = True
            self.log.put("event", name="pico_already_running", port=port)
            print("  Pico already talking.", flush=True)
        else:
            # Same 6 s settle pico_motor_control.py uses after a silent probe.
            self.booted = False
            self.was_reset = True
            self.log.put("event", name="pico_settle_wait", port=port, s=BOOT_WAIT_S)
            print("  Pico quiet on first probe — waiting %.0f s ..."
                  % BOOT_WAIT_S, flush=True)
            time.sleep(BOOT_WAIT_S)
            try:
                self.ser.reset_input_buffer()
            except Exception:
                pass

            if self._hear_odom(tries=6):
                print("  Pico talking.", flush=True)
                self.log.put("event", name="pico_ok_after_wait", port=port)
            else:
                # Last resort: reopen and LEAVE DTR asserted. If the Pico is
                # blocked on a USB write, a host that keeps signalling
                # "terminal attached" is what lets that write complete.
                print("  Still quiet — reopening with DTR held asserted ...",
                      flush=True)
                self.log.put("event", name="pico_reopen_dtr_held", port=port)
                try:
                    self.ser.close()
                except Exception:
                    pass
                time.sleep(0.5)
                self.ser = serial.Serial(port, baud, timeout=0.5,
                                         dsrdtr=False, rtscts=False)
                self.dtr_held = True          # deliberately NOT dropped
                time.sleep(BOOT_WAIT_S)
                try:
                    self.ser.reset_input_buffer()
                except Exception:
                    pass
                if self._hear_odom(tries=6):
                    print("  Pico came back with DTR held.", flush=True)
                    self.log.put("event", name="pico_ok_dtr_held", port=port)
                else:
                    print("  STILL SILENT. Check `fuser -v %s` for another"
                          " process; otherwise the Pico needs a power cycle."
                          % port, flush=True)
                    self.log.put("event", name="pico_silent", port=port)

        self.ser.timeout = 0.2
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

        self._rt = threading.Thread(target=self._read_loop, name="pico_rx", daemon=True)
        self._wt = threading.Thread(target=self._write_loop, name="pico_tx", daemon=True)
        self._rt.start()
        self._wt.start()

    def _hear_odom(self, tries=3):
        """Read a few lines looking for an odom message. Runs before the reader
        thread starts, so it owns the port."""
        for _ in range(tries):
            try:
                line = self.ser.readline()
            except Exception:
                return False
            if not line:
                continue
            if b"odom" in line:
                return True
            if self.banner is None and b"FIRMWARE" in line.upper():
                self.banner = line.decode("utf-8", "replace").strip()
        return False

    def _read_loop(self):
        while not self._stop.is_set():
            try:
                raw = self.ser.readline()
            except Exception as e:
                self.log.put("error", where="pico_rx", msg=repr(e))
                time.sleep(0.1)
                continue
            if not raw:
                continue
            txt = raw.decode("utf-8", "replace").strip()
            if not txt:
                continue
            try:
                msg = json.loads(txt)
            except Exception:
                # boot banner / FIRMWARE_ID lines land here — keep them
                if self.banner is None and "FIRMWARE" in txt.upper():
                    self.banner = txt
                self.log.put("pico_raw", line=txt)
                continue
            if msg.get("type") != "odom":
                self.log.put("pico_msg", msg=msg)
                continue

            self._first += 1
            # first odom line after a flash or reset carries one bogus delta:
            # the PIO X register survives a soft reboot. Drop a few.
            if self._first <= 3:
                self.log.put("odom_discard", n=self._first, msg=msg)
                continue

            self.odom_count += 1
            self.last_odom = msg
            self.last_odom_t = time.monotonic()
            self.log.put("odom", enc=msg.get("enc"), rpm=msg.get("rpm"),
                         pwm=msg.get("pwm_pct"), loop_ms=msg.get("loop_ms"))

    def _write_loop(self):
        period = 1.0 / TWIST_HZ
        nxt = time.monotonic()
        while not self._stop.is_set():
            with self.lock:
                vx, vy, om = self.cmd
            if self.dry_run:
                vx = vy = om = 0.0
            # 2 dp, matching pico_motor_control.py
            vx, vy, om = round(vx, 2), round(vy, 2), round(om, 2)
            try:
                self.ser.write((json.dumps(
                    {"type": "twist", "vx": vx, "vy": vy, "omega": om}) + "\n").encode())
            except Exception as e:
                self.log.put("error", where="pico_tx", msg=repr(e))
            self.log.put("cmd", vx=vx, vy=vy, omega=om)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def set_twist(self, vx, vy=0.0, omega=0.0):
        with self.lock:
            self.cmd = (float(vx), float(vy), float(omega))

    def stop(self):
        """Hold zero twist long enough that a dropped frame cannot leave the
        motors running — pico_motor_control.py does the same before closing."""
        self.set_twist(0.0)
        time.sleep(STOP_HOLD_S)

    def enc(self):
        o = self.last_odom
        return list(o["enc"]) if o and o.get("enc") else None

    def odom_fresh(self):
        return (time.monotonic() - self.last_odom_t) < ODOM_STALE_S

    def close(self):
        """Order matters: keep the reader alive until after the final writes,
        or the Pico's TX buffer fills and it wedges — which is exactly the bug
        that stops the next program from starting."""
        self.set_twist(0.0)
        try:
            for _ in range(10):
                self.ser.write(b'{"type":"twist","vx":0,"vy":0,"omega":0}\n')
                time.sleep(0.02)
        except Exception:
            pass
        time.sleep(0.2)                 # let the reader drain what came back
        self._stop.set()
        self._rt.join(timeout=2.0)
        self._wt.join(timeout=2.0)
        try:
            self.ser.close()
        except Exception:
            pass


# --------------------------------------------------------------------------
# SENSOR POLLERS  — thin wrappers over the project modules
# --------------------------------------------------------------------------

class ImuPoller:
    """Oversamples imu.IMU.get_state(); flags unchanged samples as dup=1 so the
    true update instants can be recovered offline."""

    def __init__(self, log, deadband, hz=IMU_POLL_HZ):
        self.log = log
        self.hz = hz
        self.count = 0
        self.fresh = 0
        self.ok = False
        self.dev = None
        self._stop = threading.Event()
        self._t = None
        try:
            import imu as imu_mod
            imu_mod.GYRO_ZERO_THRESH = float(deadband)   # see header note
            self.log.put("event", name="imu_deadband_set", value=float(deadband))
            self.dev = imu_mod.IMU()
            self.dev.start()
            self.ok = True
        except Exception as e:
            self.log.put("error", where="imu_init", msg=repr(e))
            return
        self._t = threading.Thread(target=self._run, name="imu_poll", daemon=True)
        self._t.start()

    def _run(self):
        period = 1.0 / self.hz
        nxt = time.monotonic()
        prev = None
        while not self._stop.is_set():
            try:
                s = self.dev.get_state()
                key = (s["gyro"], s["accel"])
                dup = 1 if key == prev else 0
                if not dup:
                    self.fresh += 1
                prev = key
                self.count += 1
                self.log.put("imu", g=list(s["gyro"]), a=list(s["accel"]),
                             hd=s["heading"], pt=s["pitch"], rl=s["roll"],
                             temp=s["temperature"], dup=dup,
                             err=s["error"])
            except Exception as e:
                self.log.put("error", where="imu_read", msg=repr(e))
                time.sleep(0.05)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def reset_heading(self):
        if self.dev:
            self.dev.reset_heading()

    def close(self):
        self._stop.set()
        if self._t:
            self._t.join(timeout=2.0)
        if self.dev:
            try:
                self.dev.stop()
            except Exception:
                pass


class TofPoller:
    """tof.ToFArray holds the last good value when a sensor isn't ready, and
    refreshes its timestamp every loop regardless — so staleness can't be read
    from the module. Unchanged triples are flagged dup=1 instead."""

    def __init__(self, log, hz=TOF_POLL_HZ):
        self.log = log
        self.hz = hz
        self.count = 0
        self.fresh = 0
        self.ok = False
        self.dev = None
        self.lateral_offset_mm = None
        self._stop = threading.Event()
        self._t = None
        try:
            import tof as tof_mod
            self.lateral_offset_mm = tof_mod.LATERAL_OFFSET_IN * 25.4
            self.dev = tof_mod.ToFArray(poll_hz=int(max(10, hz)))
            self.dev.start()
            self.ok = True
        except Exception as e:
            self.log.put("error", where="tof_init", msg=repr(e))
            return
        self._t = threading.Thread(target=self._run, name="tof_poll", daemon=True)
        self._t.start()

    def left_mm(self):
        if not self.ok or self.dev is None:
            return None
        try:
            return self.dev.get_state()["left_mm"]
        except Exception:
            return None

    def _run(self):
        period = 1.0 / self.hz
        nxt = time.monotonic()
        prev = None
        while not self._stop.is_set():
            try:
                s = self.dev.get_state()
                key = (s["left_mm"], s["right_mm"], s["rear_mm"])
                dup = 1 if key == prev else 0
                if not dup:
                    self.fresh += 1
                prev = key
                self.count += 1
                self.log.put("tof", l=s["left_mm"], r=s["right_mm"], rr=s["rear_mm"],
                             mts=s["timestamp"], dup=dup, err=s["error"])
            except Exception as e:
                self.log.put("error", where="tof_read", msg=repr(e))
                time.sleep(0.05)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def close(self):
        self._stop.set()
        if self._t:
            self._t.join(timeout=2.0)
        if self.dev:
            try:
                self.dev.stop()      # pulls XSHUT low, deinits I2C
            except Exception:
                pass


class LidarPoller:
    """Polls lidar.LidarDriver.get_state() and logs each NEW sweep whole.
    Angles are stored as int hundredths of a degree to keep the file small."""

    SECTORS = [("FWD", 180), ("LEFT", 90), ("RIGHT", 270), ("REAR", 0)]

    def __init__(self, log, hz=LIDAR_POLL_HZ, full=True, port=LIDAR_PORT):
        self.log = log
        self.hz = hz
        self.full = full
        self.count = 0
        self.ok = False
        self.dev = None
        self._stop = threading.Event()
        self._t = None
        try:
            import lidar as lidar_mod
            self.dev = lidar_mod.LidarDriver(port=port)
            self.dev.start()
            self.ok = True
        except Exception as e:
            self.log.put("error", where="lidar_init", msg=repr(e))
            return
        self._t = threading.Thread(target=self._run, name="lidar_poll", daemon=True)
        self._t.start()

    def _run(self):
        period = 1.0 / self.hz
        nxt = time.monotonic()
        last_ts = None
        while not self._stop.is_set():
            try:
                s = self.dev.get_state()
                if s is not None and s["timestamp"] != last_ts:
                    last_ts = s["timestamp"]
                    self.count += 1
                    scan = s["scan"]
                    rec = dict(rpm=s["rpm"], mts=s["timestamp"], n=len(scan))
                    for label, ctr in self.SECTORS:
                        hit = self.dev.get_sector_max(ctr, 15.0, scan)
                        rec[label] = None if hit is None else \
                            [round(hit["angle"], 2), hit["distance"], hit["intensity"]]
                    if self.full:
                        rec["a"] = [int(round(p["angle"] * 100)) for p in scan]
                        rec["d"] = [p["distance"] for p in scan]
                        rec["i"] = [p["intensity"] for p in scan]
                    self.log.put("lidar", **rec)
            except Exception as e:
                self.log.put("error", where="lidar_read", msg=repr(e))
                time.sleep(0.05)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def close(self):
        self._stop.set()
        if self._t:
            self._t.join(timeout=2.0)
        if self.dev:
            try:
                self.dev.stop()
            except Exception:
                pass


# --------------------------------------------------------------------------
# PROFILE
# --------------------------------------------------------------------------

T0 = time.monotonic()


class Aborted(Exception):
    pass


class Runner:
    def __init__(self, log, pico, imu_p, tof_p=None):
        self.log = log
        self.pico = pico
        self.imu = imu_p
        self.tof = tof_p
        self.left_ref = None
        self.abort = threading.Event()
        self.results = []

    def event(self, name, **kw):
        self.log.put("event", name=name, **kw)
        bits = " ".join("%s=%s" % (k, v) for k, v in kw.items())
        print("[%8.2f] %-13s %s" % (time.monotonic() - T0, name, bits), flush=True)

    def hold(self, seconds, tag):
        self.event("hold_begin", tag=tag, s=seconds)
        self.pico.set_twist(0.0)
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            if self.abort.is_set():
                raise Aborted("operator abort")
            time.sleep(0.02)

        # v4: lane position at every hold. Across 12 round trips an unmirrored
        # crab walks the start line, and nothing else on screen would show it.
        left = self.tof.left_mm() if self.tof else None
        self.event("hold_end", tag=tag, left_mm=left)
        if left is not None:
            if self.left_ref is None:
                self.left_ref = left
                print("   lane reference: left ToF = %.0f mm" % left, flush=True)
            elif abs(left - self.left_ref) > LEFT_DRIFT_WARN_MM:
                print("   !! left ToF %.0f mm — drifted %+.0f mm from %.0f. "
                      "Re-center before continuing."
                      % (left, left - self.left_ref, self.left_ref), flush=True)

    def _dist_mm(self, base):
        e = self.pico.enc()
        if e is None or base is None:
            return 0.0
        return (sum(a - b for a, b in zip(e, base)) / len(e)) / COUNTS_PER_MM

    def drive_leg(self, duty, direction, target_mm):
        t0 = time.monotonic()
        while not self.pico.odom_fresh():
            if time.monotonic() - t0 > 3.0:
                raise Aborted("no odom before leg")
            time.sleep(0.02)
        base = self.pico.enc()
        if base is None:
            raise Aborted("no encoder baseline")

        # zero the integrated heading at the start of every leg, so leg-relative
        # veer is read straight off the log without unwrapping a long integral
        self.imu.reset_heading()

        self.event("leg_begin", duty=duty, dir=direction,
                   target_mm=target_mm, enc_base=base)
        t_start = time.monotonic()
        self.pico.set_twist(duty * direction)

        travelled = 0.0
        try:
            while True:
                if self.abort.is_set():
                    raise Aborted("operator abort")
                if not self.pico.odom_fresh():
                    raise Aborted("odom stale")
                travelled = abs(self._dist_mm(base))
                if travelled >= target_mm:
                    break
                # NOTE: a distance-overrun check here would be dead code — the
                # break above fires first. Runaway is guarded by the odom_fresh
                # check and LEG_TIMEOUT_S.
                if time.monotonic() - t_start > LEG_TIMEOUT_S:
                    raise Aborted("leg timeout")
                time.sleep(0.005)
        finally:
            self.pico.set_twist(0.0)

        elapsed = time.monotonic() - t_start
        self.event("cut", duty=duty, dir=direction, at_mm=round(travelled, 1))
        time.sleep(COAST_S)
        coast = abs(self._dist_mm(base)) - travelled
        hd = self.imu.dev.get_state()["heading"] if self.imu.dev else None

        self.event("leg_end", duty=duty, dir=direction,
                   travelled_mm=round(travelled, 1),
                   elapsed_s=round(elapsed, 3),
                   mean_mm_s=round(travelled / elapsed if elapsed else 0, 1),
                   coast_mm=round(coast, 1),
                   heading_deg=None if hd is None else round(hd, 2))
        self.results.append(dict(duty=duty, dir=direction, travelled_mm=travelled,
                                 elapsed_s=elapsed,
                                 mean_mm_s=travelled / elapsed if elapsed else 0.0,
                                 coast_mm=coast, heading_deg=hd))

    def run(self, duties, leg_mm):
        for duty in duties:
            self.hold(STATIC_S, tag="preamble_d%.2f" % duty)
            self.drive_leg(duty, +1, leg_mm)
            self.hold(PAUSE_S, tag="mid_d%.2f" % duty)
            self.drive_leg(duty, -1, leg_mm)
        self.hold(STATIC_S, tag="postamble")


# --------------------------------------------------------------------------
# PREFLIGHT
# --------------------------------------------------------------------------

def preflight(pico, imu_p, tof_p, lidar_p, seconds=4.0, allow_missing=False):
    print("\npreflight: sampling all four streams for %.0f s ..." % seconds)
    c0 = (pico.odom_count, imu_p.fresh, tof_p.fresh, lidar_p.count)
    time.sleep(seconds)
    c1 = (pico.odom_count, imu_p.fresh, tof_p.fresh, lidar_p.count)
    rates = [(b - a) / seconds for a, b in zip(c0, c1)]
    names = ["odom", "imu(fresh)", "tof(fresh)", "lidar(sweeps)"]
    expect = [20.0, 80.0, 8.0, 7.0]
    bad = []
    for n, r, e in zip(names, rates, expect):
        ok = r >= e
        if not ok:
            bad.append(n)
        print("   %-14s %8.1f Hz   (expect >= %5.1f)   %s"
              % (n, r, e, "ok" if ok else "LOW"))

    print("   pico port   : %s%s" % (pico.port, ("  (DTR held)" if pico.dtr_held else "  (after settle)") if pico.was_reset else ""))
    if pico.banner:
        print("   pico banner : %s" % pico.banner)
    if pico.last_odom:
        print("   pico loop_ms (min/max/avg): %s   [baseline idle ~1.1 ms]"
              % (pico.last_odom.get("loop_ms"),))
        print("   pico enc    : %s" % (pico.last_odom.get("enc"),))
    if tof_p.ok:
        s = tof_p.dev.get_state()
        print("   tof now     : L=%s R=%s rear=%s mm"
              % (s["left_mm"], s["right_mm"], s["rear_mm"]))
        print("   -> the lane wall should be on the LEFT at roughly 45 mm")
        print("      (centreline 120 mm minus the 75 mm half-width)")
    if lidar_p.ok:
        st = lidar_p.dev.get_state()
        if st:
            for label, ctr in LidarPoller.SECTORS:
                hit = lidar_p.dev.get_sector_max(ctr, 15.0, st["scan"])
                print("   lidar %-5s : %s" % (label, "none" if not hit else
                                              "%d mm @ %.1f deg" % (hit["distance"], hit["angle"])))
            print("   -> REAR reading 'none' is expected: 135 deg blind arc")

    if bad and not allow_missing:
        print("\n  below expectation: %s" % ", ".join(bad))
        if "odom" in bad:
            print("  odom low/zero is usually ONE of:")
            print("    - another process on the port   -> fuser -v %s" % pico.port)
            print("    - the Pico wedged on a USB write -> unplug/replug")
            print("  it matters because acceleration needs ~40 odom samples")
            print("  across the ramp; at 12 Hz you get 10 and the slope fit fails.")
        print("  fix before running, or pass --allow-missing.")
        return False, rates
    return True, rates


# --------------------------------------------------------------------------
# MAIN
# --------------------------------------------------------------------------

def main():
    global T0
    ap = argparse.ArgumentParser(description="Run 1 — speed / accel / crab sweep")
    ap.add_argument("--sweep", choices=["up", "both"], default="up",
                    help="'up' = duties ascending; 'both' = up then down — this "
                         "is what detects battery droop")
    ap.add_argument("--leg-mm", type=float, default=LEG_MM)
    ap.add_argument("--duties", type=str, default=None,
                    help="comma-separated override, e.g. 0.2,0.4,0.6")
    ap.add_argument("--gyro-deadband", type=float, default=GYRO_DEADBAND,
                    help="rad/s written into imu.GYRO_ZERO_THRESH. Default 0.0 for "
                         "this test; imu.py's own default is 0.01 (= 0.573 deg/s), "
                         "which would hide the veer signal")
    ap.add_argument("--lidar-sectors-only", action="store_true",
                    help="log only the 4 sector maxima instead of full sweeps "
                         "(~20x smaller; use only if disk or CPU is a problem)")
    ap.add_argument("--dry-run", action="store_true",
                    help="motors held at zero; checks logging and all four "
                         "streams. Ctrl-C once preflight passes — otherwise the "
                         "first leg sits until LEG_TIMEOUT_S")
    ap.add_argument("--allow-missing", action="store_true")
    ap.add_argument("--note", type=str, default="")
    args = ap.parse_args()

    leg_mm = args.leg_mm
    duties = DUTIES_UP if args.duties is None else [float(x) for x in args.duties.split(",")]
    if args.sweep == "both":
        duties = list(duties) + list(reversed(duties))

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(DATA_DIR, "run1_%s.jsonl" % stamp)
    meta_path = os.path.join(DATA_DIR, "run1_%s_meta.json" % stamp)

    print("=" * 72)
    print("  %s   [%s]" % (os.path.basename(__file__), SCRIPT_VERSION))
    print("  log      : %s" % log_path)
    print("  duties   : %s" % duties)
    print("  leg      : %.0f mm out-and-back, %d round trips" % (leg_mm, len(duties)))
    print("  lane     : 1800 x 600, wall on the LEFT, centreline ~120 mm from it")
    print("  twist    : %.0f Hz" % TWIST_HZ)
    print("  gyro dead-band: %.4f rad/s (%.3f deg/s)"
          % (args.gyro_deadband, args.gyro_deadband * 57.2958))
    if args.dry_run:
        print("  MODE     : DRY RUN — motors will not move")
    print("=" * 72)

    log = Logger(log_path)
    T0 = time.monotonic()
    log.put("event", name="session_begin", version=SCRIPT_VERSION, duties=duties,
            leg_mm=leg_mm, counts_per_mm=COUNTS_PER_MM, twist_hz=TWIST_HZ,
            gyro_deadband=args.gyro_deadband, dry_run=args.dry_run, note=args.note)

    pico = imu_p = tof_p = lidar_p = runner = None
    status = "ok"
    try:
        pico = PicoLink(log, dry_run=args.dry_run)
        imu_p = ImuPoller(log, args.gyro_deadband)
        tof_p = TofPoller(log)
        lidar_p = LidarPoller(log, full=not args.lidar_sectors_only)

        print("\nwaiting for odom ...", end="", flush=True)
        t0 = time.monotonic()
        while pico.odom_count == 0 and time.monotonic() - t0 < 9.0:
            time.sleep(0.1)
        print(" %s" % ("ok" if pico.odom_count else "NONE"))

        ok, rates = preflight(pico, imu_p, tof_p, lidar_p,
                              allow_missing=args.allow_missing)
        log.put("event", name="preflight", rates=rates, ok=ok)
        if not ok:
            status = "preflight_failed"
            return

        runner = Runner(log, pico, imu_p, tof_p)

        def on_sigint(_s, _f):
            print("\n!! abort requested — stopping motors")
            runner.abort.set()
        signal.signal(signal.SIGINT, on_sigint)

        print("\nstarting in 3 s — clear the lane")
        time.sleep(3.0)
        runner.run(duties, leg_mm)

    except Aborted as e:
        status = "aborted: %s" % e
        print("\nABORTED: %s" % e)
    except Exception as e:
        status = "error: %r" % e
        print("\nERROR: %r" % e)
        import traceback
        traceback.print_exc()
    finally:
        if pico:
            pico.stop()
        log.put("event", name="session_end", status=status)
        # IMU down before ToF: tof.stop() deinits its busio.I2C handle, and on
        # Blinka that can take the shared bus with it.
        for src in (pico, imu_p, tof_p, lidar_p):
            if src:
                try:
                    src.close()
                except Exception as e:
                    print("close error: %r" % e)
        counts = dict(log_records=log.count, dropped=log.dropped,
                      odom=pico.odom_count if pico else 0,
                      imu_polls=imu_p.count if imu_p else 0,
                      imu_fresh=imu_p.fresh if imu_p else 0,
                      tof_polls=tof_p.count if tof_p else 0,
                      tof_fresh=tof_p.fresh if tof_p else 0,
                      lidar_sweeps=lidar_p.count if lidar_p else 0)
        log.close()

        meta = dict(version=SCRIPT_VERSION, stamp=stamp, status=status,
                    duties=duties, leg_mm=leg_mm, counts_per_mm=COUNTS_PER_MM,
                    robot_mm=[ROBOT_WID_MM, ROBOT_LEN_MM],
                    gyro_deadband=args.gyro_deadband,
                    tof_lateral_offset_mm=(tof_p.lateral_offset_mm
                                           if tof_p and tof_p.ok else None),
                    pico_banner=pico.banner if pico else None,
                    pico_port=pico.port if pico else None,
                    pico_was_reset=pico.was_reset if pico else None,
                    pico_dtr_held=pico.dtr_held if pico else None,
                    twist_hz=TWIST_HZ,
                    lidar_full=not args.lidar_sectors_only,
                    dry_run=args.dry_run, note=args.note, counts=counts,
                    results=(runner.results if runner else []))
        with open(meta_path, "w") as fh:
            json.dump(meta, fh, indent=1)

        print("\n" + "=" * 72)
        print("  status : %s" % status)
        print("  records: %d written, %d dropped" % (log.count, log.dropped))
        print("  streams: odom %d | imu %d fresh of %d | tof %d fresh of %d | lidar %d sweeps"
              % (counts["odom"], counts["imu_fresh"], counts["imu_polls"],
                 counts["tof_fresh"], counts["tof_polls"], counts["lidar_sweeps"]))
        if runner and runner.results:
            print("\n  duty  dir  dist_mm  time_s  mean_mm/s  coast_mm  heading")
            for r in runner.results:
                print("  %4.2f  %+d  %7.1f  %6.2f  %9.1f  %8.1f  %7s"
                      % (r["duty"], r["dir"], r["travelled_mm"], r["elapsed_s"],
                         r["mean_mm_s"], r["coast_mm"],
                         "n/a" if r["heading_deg"] is None else "%.2f" % r["heading_deg"]))
            print("\n  mean_mm/s includes the ramp — true cruise comes from the plateau")
            print("  of the velocity trace in the log, not from this column.")
        print("\n  log  : %s" % log_path)
        print("  meta : %s" % meta_path)
        print("=" * 72)


if __name__ == "__main__":
    main()
