"""pico_link.py - the Pico's USB link, no ROS in here.

Opens the port the way run1_speed_sweep_v5 / circle_survey_v11 do (DTR on during
open, then dropped) and sends the command 20 times a second, because the Pico
stops the motors after 500 ms without one.
"""
import glob
import json
import os
import threading
import time

import serial

TWIST_HZ = 20.0


def port_holders(port):
    """Programs that have this port open: ['name (pid n)', ...]."""
    out, real = [], os.path.realpath(port)
    for fd in glob.glob('/proc/[0-9]*/fd/*'):
        try:
            if os.path.realpath(fd) == real:
                pid = fd.split('/')[2]
                if int(pid) != os.getpid():
                    with open('/proc/%s/cmdline' % pid, 'rb') as fh:
                        cmd = fh.read().replace(b'\0', b' ').decode('utf-8', 'replace')
                    out.append('%s (pid %s)' % (cmd.strip()[:80], pid))
        except OSError:
            continue
    return sorted(set(out))


class PicoLink:
    def __init__(self, port, on_odom, baud=115200):
        self.on_odom = on_odom              # called with (message, monotonic time)
        self.last_t = 0.0
        self.error = None
        self._cmd = (0.0, 0.0, 0.0)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.ser = serial.Serial(port, baud, timeout=0.2, write_timeout=0.5,
                                 dsrdtr=False, rtscts=False)
        try:
            self.ser.dtr = False
        except Exception:                   # flaky modem line, not fatal (21 Sep)
            pass
        self.ser.reset_input_buffer()
        self._threads = [threading.Thread(target=f, daemon=True) for f in (self._read, self._write)]
        for t in self._threads:
            t.start()

    def set_duty(self, vx, vy, omega):
        with self._lock:
            self._cmd = (round(vx, 3), round(vy, 3), round(omega, 3))

    def age(self):
        return time.monotonic() - self.last_t

    def _read(self):
        while not self._stop.is_set():
            try:
                line = self.ser.readline()
            except Exception as e:
                self.error = repr(e)
                time.sleep(0.2)
                continue
            try:
                msg = json.loads(line)
            except ValueError:
                continue                    # boot banner, or a garbled line
            if isinstance(msg, dict) and msg.get('type') == 'odom':
                self.last_t = time.monotonic()
                self.on_odom(msg, self.last_t)

    def _send(self, cmd):
        self.ser.write((json.dumps({'type': 'twist', 'vx': cmd[0], 'vy': cmd[1],
                                    'omega': cmd[2]}) + '\n').encode())

    def _write(self):
        nxt = time.monotonic()
        while not self._stop.is_set():
            with self._lock:
                cmd = self._cmd
            try:
                self._send(cmd)
            except Exception as e:
                self.error = repr(e)
            nxt = max(nxt + 1.0 / TWIST_HZ, time.monotonic())
            time.sleep(max(0.0, nxt - time.monotonic()))

    def close(self):
        """Zero the motors first, and keep reading until the last write is out."""
        self.set_duty(0.0, 0.0, 0.0)
        for _ in range(8):
            try:
                self._send((0.0, 0.0, 0.0))
            except Exception:
                break
            time.sleep(0.02)
        self._stop.set()
        for t in self._threads:
            t.join(1.0)
        self.ser.close()
