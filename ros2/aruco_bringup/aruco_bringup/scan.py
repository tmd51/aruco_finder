"""scan.py - LiDAR sweep -> evenly spaced ranges, no ROS in here.

lidar.py reports 180 = robot front, 90 = left, 270 = right, in mm. ROS wants 0 =
front, counter-clockwise, in metres. The corrections are the ones grid_snap_test's
localiser uses: +10 mm range bias, and points on the robot itself dropped.
"""
import math

N_BINS = 504                                # the LD19 gives ~504 points a turn
STEP = 2.0 * math.pi / N_BINS


def sweep_to_ranges(points, bias_mm=10.0, min_mm=60.0, max_mm=3000.0,
                    lidar_fwd_mm=82.55, rear_mm=95.25, body_half_mm=100.0):
    """points: [{'angle','distance','intensity'}]. Returns (ranges m, intensities),
    starting at -pi. Empty directions are inf."""
    ranges = [math.inf] * N_BINS
    inten = [0.0] * N_BINS
    for p in points:
        d = p['distance']
        if not d:
            continue
        d = d + bias_mm
        if d < min_mm or d > max_mm:
            continue
        th = math.radians(180.0 - p['angle'])
        x, y = lidar_fwd_mm + d * math.cos(th), d * math.sin(th)
        if -rear_mm - 15.0 < x < lidar_fwd_mm + 75.0 and abs(y) < body_half_mm:
            continue                        # wheel, bracket or cable
        k = int(round((th + math.pi) / STEP)) % N_BINS
        if d / 1000.0 < ranges[k]:
            ranges[k], inten[k] = d / 1000.0, float(p.get('intensity', 0))
    return ranges, inten
