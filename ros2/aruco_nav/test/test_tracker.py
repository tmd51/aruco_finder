"""Checks that need no robot:  python3 -m pytest test"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from aruco_nav import tracker as T                  # noqa: E402

N = 504
STEP = 2 * math.pi / N


def scan(x, y, yaw, cfg):
    """Empty test table seen from (x, y, yaw), metres."""
    w, h, out = cfg['W'] / 1000, cfg['L'] / 1000, []
    lx, ly = x + T.LIDAR_X * math.cos(yaw), y + T.LIDAR_X * math.sin(yaw)
    for k in range(N):
        th = -math.pi + k * STEP
        c, s = math.cos(yaw + th), math.sin(yaw + th)
        d = min([v for v in ((w - lx) / c if c > 1e-9 else None, -lx / c if c < -1e-9 else None,
                             (h - ly) / s if s > 1e-9 else None, -ly / s if s < -1e-9 else None) if v is not None])
        out.append(d if d < 1.0 and -2.0 < th < 2.09 else math.inf)
    return out


def settle(yaw):
    cfg = T.table_cfg('test')
    k = T.Tracker(cfg)
    true = (0.30, 1.75 if yaw == math.pi / 2 else 0.40, yaw)     # a wall ahead within range
    k.add_odom(0.0, 5.0, -3.0, 0.7)
    k.set_pose((true[0] + 0.02, true[1] - 0.02, true[2] + math.radians(2)))
    s = scan(*true, cfg)
    for i in range(1, 400):
        k.add_odom(i * 0.04, 5.0, -3.0, 0.7)
        if i % 5 == 0:
            k.add_turn(i * 0.04, s, -math.pi, STEP)
    p = k.pose()
    return math.hypot(p[0] - true[0], p[1] - true[1]), abs(math.degrees(T.wrap(p[2] - true[2])))


def test_converges_facing_north_and_west():
    for yaw in (math.pi / 2, math.pi):
        e, a = settle(yaw)
        assert e < 0.006 and a < 0.3, (yaw, e, a)


def test_transforms():
    a, b = (1.0, 2.0, 0.5), (0.3, -0.2, 1.1)
    c = T.compose(T.compose(a, b), T.inverse(b))
    assert all(abs(p - q) < 1e-9 for p, q in zip(a, c))
