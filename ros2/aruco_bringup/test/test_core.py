"""Checks that need no robot:  python3 -m pytest test"""
import math
import os
import pty
import struct
import sys
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from aruco_bringup.drivers import lidar                                          # noqa: E402
from aruco_bringup.motion import COUNTS_PER_REV, EncoderFilter, HeadingHold, Odometry, ramp, twist_to_duty  # noqa: E402
from aruco_bringup.scan import N_BINS, STEP, sweep_to_ranges                     # noqa: E402


def wheels(vx, vy, om):                     # the Pico's formula
    return [vx - vy - om, vx + vy + om, vx + vy - om, vx - vy + om]


def test_duty_matches_speed_laws():
    for duty in (0.2, 0.3, 0.5):
        assert abs(twist_to_duty((372 * duty - 24.5) / 1000, 0, 0)[0] - duty) < 1e-3
        assert abs(twist_to_duty(0, (310 * duty - 27) / 1000, 0)[1] - duty) < 2e-3
        assert abs(twist_to_duty(0, 0, math.radians(184 * duty - 16))[2] - duty) < 1e-3


def test_signs():
    fl, fr, rl, rr = wheels(*twist_to_duty(0, 0.1, 0))      # left: FL and RR back
    assert fl < 0 < fr and rr < 0 < rl
    fl, fr, rl, rr = wheels(*twist_to_duty(0, 0, 0.5))      # counter-clockwise
    assert fl < 0 < fr and rl < 0 < rr


def test_stop_cap_and_small_corrections():
    assert twist_to_duty(0, 0, 0) == (0, 0, 0)
    assert max(abs(w) for w in wheels(*twist_to_duty(1, 1, 5, 0.6))) <= 0.6001
    a, b = twist_to_duty(0.15, 0, 0), twist_to_duty(0.15, 0, 0.02)
    assert abs(a[0] - b[0]) < 0.01 and 0 < b[2] < 0.03
    assert ramp(0, 1, .1) == .1 and ramp(0, -1, .1) == -.1 and ramp(.95, 1, .1) == 1


def test_odometry_directions():
    o = Odometry(strafe_creep=0.0)
    o.update([0] * 4, 0.0, 0.0)
    o.update([834] * 4, 0.0, 1.0)                           # 100 mm forward
    assert abs(o.x - 0.1) < 1e-6 and abs(o.y) < 1e-9
    o.update([834 - 945, 834 + 945, 834 + 945, 834 - 945], 0.0, 2.0)   # 100 mm left
    assert abs(o.y - 0.1) < 1e-6 and abs(o.vy - 0.1) < 1e-6
    o.update([834 - 945, 834 + 945, 834 + 945, 834 - 945], math.pi / 2, 3.0)
    o.update([1668 - 945, 1668 + 945, 1668 + 945, 1668 - 945], math.pi / 2, 4.0)
    assert abs(o.y - 0.2) < 1e-6 and abs(o.x - 0.1) < 1e-6  # forward is now left


def test_gyro_wander_is_learned_at_rest():
    w, t, yaw = math.radians(0.05), 0.0, 0.0
    o = Odometry()
    enc = 0
    for i in range(25 * 60):                                # a minute at rest
        t += 0.04
        yaw += w * 0.04
        o.update([enc] * 4, yaw, t)
    assert abs(math.degrees(o.yaw)) < 0.1 and abs(o.drift - w) < 0.1 * w
    for i in range(25 * 60):                                # a minute driving
        t += 0.04
        yaw += w * 0.04
        enc += 30
        o.update([enc] * 4, yaw, t)
    assert abs(math.degrees(o.yaw)) < 0.4                   # 3 deg without this
    y0 = o.yaw
    for i in range(25 * 5):                                 # turned by hand, wheels still
        t += 0.04
        yaw += math.radians(0.8)
        o.update([enc] * 4, yaw, t)
    assert math.degrees(o.yaw - y0) > 85


def test_encoder_filter():
    f = EncoderFilter()
    f.update([1000] * 4, 0.0)
    assert f.update([1050] * 4, 0.04) == [50] * 4
    assert f.update([9] * 4, 0.08) is None                  # garbled, once
    assert f.update([1100] * 4, 0.12) == [100] * 4
    f = EncoderFilter()
    f.update([50000] * 4, 0.0)
    assert f.update([0] * 4, 1.0) is None                   # Pico restarted
    assert f.update([20] * 4, 1.04) == [20] * 4 and f.restarts == 1
    for bad in (None, [1, 2], [1, 2, 3, None], 'x', [1.5] * 4):
        assert f.update(bad, 1.1) is None


def test_scan_directions():
    def at(deg, mm=500):
        r, _ = sweep_to_ranges([dict(angle=deg, distance=mm, intensity=9)])
        k = min(range(N_BINS), key=lambda i: r[i])
        return round(math.degrees(-math.pi + k * STEP)), round(r[k], 3)
    assert at(180) == (0, 0.51) and at(90) == (90, 0.51) and at(270) == (-90, 0.51)
    assert all(math.isinf(v) for v in sweep_to_ranges([dict(angle=90, distance=55)])[0])


def test_lidar_keeps_every_packet():
    m, s = pty.openpty()
    tty.setraw(s)
    tty.setraw(m)
    d = lidar.LidarDriver(port=os.ttyname(s))
    d.start()
    a, t0, best = 0.0, time.time(), 0
    while time.time() - t0 < 1.0:
        b = struct.pack('<BBHH', 0x54, 0x2C, 3600, int(a * 100) % 36000)
        b += struct.pack('<HB', 500, 200) * 12
        b += struct.pack('<HH', int((a + 7.92) * 100) % 36000, 0)
        os.write(m, b + bytes([lidar._crc8(b)]))
        a = (a + 8.64) % 360
        time.sleep(0.002)
        st = d.get_state()
        best = max(best, len(st['scan']) if st else 0)
    d.stop()
    assert best > 480


def test_counts_per_rev():
    assert COUNTS_PER_REV == 1257


def test_heading_hold_beats_the_strafe_skew():
    """20 Dec: 33 deg per metre to the right with no correction."""
    h, yaw, rate, late = HeadingHold(), 0.0, 0.0, [0.0] * 3
    worst = 0.0
    for k in range(200):                    # 1 m at 0.1 m/s, 20 Hz, 0.15 s lag
        wz = h.update(0.0, -0.1, 0.0, late[0], rate, k * 0.05)
        rate = wz - math.radians(33.0) * 0.1
        yaw += rate * 0.05
        late = late[1:] + [yaw]
        worst = max(worst, abs(yaw))
    assert worst < math.radians(2.0) and abs(yaw) < math.radians(0.3)
    assert h.update(0.0, 0.0, 0.5, yaw, 0.0, 11.0) == 0.5       # a turn is never fought
    assert h.target is None
