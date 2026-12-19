#!/usr/bin/env python3
"""
map_drive_test.py — drive between the taped spots using ONLY the robot's own map
================================================================================
Same robot plumbing as drive_snap_test.py v7 (LiDAR + ToF localiser, turn to
North at every stop, ruler checks), but the routes come from edge_mapper's map
that the robot builds from its own looks. test_table_walls.json is NOT used for
driving — it's only printed for comparison and drawn on the map picture.

Each leg: plan on the map -> cut the route where it first runs onto floor the
robot hasn't seen -> drive to there -> look (adds to the map) -> re-plan, until
the spot is reached. Unseen floor is allowed in a plan but costs 4x, so the
robot prefers floor it has already seen.

    cd ~/aruco_finder/explore_table && source ../venv/bin/activate
    python3 map_drive_test.py --label map1 --order 1,P2,P3,P4,P5,P6,1

EXPLORE MODE (v9): start at HOME and let the robot choose where to look until the
whole table is mapped or the survey time (240 s) is used:

    python3 map_drive_test.py --label explore1 --explore

SPACE BAR stops the robot. Saved to ~/aruco_data/explore_table/mapdrive_<label>_<stamp>/
with edge_map.png (the robot's map, wall file overlaid in green).
"""

import argparse
import edge_mapper as em
import explorer as ex
import tag_map as tm
import cam_cover as cc
import heapq
import json
import re
import math
import os
import statistics
import sys
import time

VERSION = "map-drive-test-v12.7"   # v12.7: side guard — before every strafe the side ToF must show room for it, else the strafe is cut or refused (6 Dec 14:10: a strafe planned from a pose 30 mm off ended with the body ~5 mm from the x20 wall); v12.6: explore stops as soon as all 4 tags are found (--keep-exploring turns that off), tags checked after every hop; v12.5: tag LED held on by its own thread; v12.4: LED and tag zones only for IDs 1-4 (tag_map v4); v12.3: peeks at corner stops (explorer v1.7), camera mode from aruco_config.json; v12.2: tags saved before any prompt, ruler prompt only with --ruler; v12.1: explorer v1.6 peeks from where the robot stands (no drive), --pocket-w; v12: explorer also covers the floor with the camera (cam_cover.py); v11.2   # v11: LED flash on each new tag, --tags tape positions before the run; v10.1   # v10: camera tag search during explore (tag_map.py); v9.2   # 20 Oct: --explore (explorer picks the looks, peek turns); v8: LiDAR self-hits dropped at the sides

IN = 25.4
HOME = os.path.expanduser("~")
HERE = os.path.dirname(os.path.abspath(__file__))
DEF_CS_DIR = os.path.join(HOME, "aruco_finder", "oct24 competition")
DEF_WALLS = os.path.join(HOME, "aruco_finder", "test_table_walls.json")
DEF_DATA = os.path.join(HOME, "aruco_data", "explore_table")


def newest_gridsnap(data_dir):
    import glob
    found = glob.glob(os.path.join(data_dir, "gridsnap_*", "gridsnap.json"))
    return max(found, key=os.path.getmtime) if found else None


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="drive")
    ap.add_argument("--home-rear-in", type=float, default=3.5,
                    help="HOME placement: rear face to the South wall, in")
    ap.add_argument("--home-left-in", type=float, default=4.5,
                    help="HOME placement: left side ToF face to the West wall, in")
    ap.add_argument("--spots", default=None,
                    help="gridsnap.json with the taped spots (default: newest run)")
    ap.add_argument("--order", default=None,
                    help="spot names in driving order, comma separated "
                         "(default: every spot once in the saved order, then back to the first)")
    ap.add_argument("--walls", default=DEF_WALLS, help="wall file, used for ROUTING only")
    ap.add_argument("--margin-mm", type=float, default=30.0,
                    help="clearance kept from mapped walls (test-table walls are off by up to ~30)")
    ap.add_argument("--duty", type=float, default=0.30, help="drive duty for both axes")
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--lidar-bias-mm", type=float, default=10.0)
    ap.add_argument("--rear-mm", type=float, default=95.25)
    ap.add_argument("--half-width-mm", type=float, default=57.2,
                    help="centreline to the 'left' measuring point (side ToF face)")
    ap.add_argument("--settle", type=float, default=0.6)
    ap.add_argument("--scans", type=int, default=15)
    ap.add_argument("--cs-dir", default=DEF_CS_DIR)
    ap.add_argument("--data-dir", default=DEF_DATA)
    ap.add_argument("--pico-port", default="/dev/ttyACM0")
    ap.add_argument("--unknown-cost", type=float, default=4.0,
                    help="cost multiplier for planning over floor the robot hasn't seen")
    ap.add_argument("--max-hops", type=int, default=10, help="re-plans allowed per leg")
    ap.add_argument("--arrive-mm", type=float, default=25.0,
                    help="count the spot reached when less than this is left to drive")
    ap.add_argument("--min-move-mm", type=float, default=15.0, help="skip moves shorter than this")
    ap.add_argument("--side-keep-mm", type=float, default=25.0,
                    help="side guard: a strafe must leave the body at least this far from the wall the side ToF sees")
    ap.add_argument("--no-side-guard", action="store_true", help="turn the v12.7 side guard off")
    ap.add_argument("--tof-weight", type=float, default=15.0,
                    help="a ToF wall counts like a LiDAR face seen in this many scans (0 = ToF off)")
    ap.add_argument("--tof-min", type=float, default=15.0)
    ap.add_argument("--tof-max", type=float, default=250.0,
                    help="ignore ToF readings beyond this (corrected mm)")
    ap.add_argument("--window-mm", type=float, default=50.0,
                    help="localiser may only move the estimate this far from the encoder estimate "
                         "(18 Oct drive5: a wrong wall face put P4 95 mm short)")
    ap.add_argument("--max-psi", type=float, default=10.0,
                    help="ignore localiser headings bigger than this (deg)")
    ap.add_argument("--no-aim", action="store_true",
                    help="v2 behaviour: keep the start heading, don't re-aim at North")
    ap.add_argument("--explore", action="store_true",
                    help="start at HOME and explore the whole table (explorer.py picks each look)")
    ap.add_argument("--budget-s", type=float, default=240.0, help="explore: survey time, s")
    ap.add_argument("--no-peeks", action="store_true", help="explore: never turn to look West/South/East")
    ap.add_argument("--keep-exploring", action="store_true",
                    help="explore: don't stop when all 4 tags are found (v12.5 behaviour)")
    ap.add_argument("--min-gain", type=float, default=25.0, help="explore: unseen cells a look must add")
    ap.add_argument("--min-rate", type=float, default=8.0,
                    help="explore: stop when the best look adds fewer cells per second than this")
    ap.add_argument("--look-s", type=float, default=6.0, help="explore: time of one look (planning model), s")
    ap.add_argument("--aim-min-deg", type=float, default=None,
                    help="skip the turn to North (and the re-look) when off by less than this "
                         "(default: 1.0 when exploring, 0 otherwise)")
    ap.add_argument("--peek-rear-min", type=float, default=70.0,
                    help="explore: rear ToF must read at least this (mm) before a peek turn")
    ap.add_argument("--hops-per-target", type=int, default=6, help="explore: looks allowed per target")
    ap.add_argument("--no-camera", action="store_true", help="explore: don't run the tag camera")
    ap.add_argument("--tags", default=None,
                    help='tape positions measured before the run, inches from the West / South walls: '
                         '"ID,x,y;ID,x,y" e.g. "3,10.5,28;1,40,72"')
    ap.add_argument("--led-s", type=float, default=2.0, help="LED on time when a new tag is first seen, s")
    ap.add_argument("--no-cam-cover", action="store_true", help="explorer ignores camera floor coverage (v11 behaviour)")
    ap.add_argument("--cam-w", type=float, default=6.0, help="weight of camera floor cells in the explorer's choice")
    ap.add_argument("--home-skip-in", type=float, default=14.0,
                    help="square at the start corner (inches from the SW corner) that the explorer doesn't search")
    ap.add_argument("--ruler", action="store_true",
                    help="explore: ask for a ruler check of the end position (off by default)")
    ap.add_argument("--pocket-w", type=float, default=1.0,
                    help="extra weight of camera floor in bays/dead ends (walls on 3 sides)")
    ap.add_argument("--cam-dir", default=os.path.join(HOME, "aruco_finder", "cam_scripts"),
                    help="camera files (aruco_config.json, camera_intrinsics/extrinsics.json, camera_utils.py)")
    a = ap.parse_args()
    if a.aim_min_deg is None:
        a.aim_min_deg = 1.0 if a.explore else 0.0
    return a


# ============================================================================
# routing (wall file + margin) — North-facing robot, axis moves only
# ============================================================================

BODY = dict(left=75.0, right=75.0, front=4.75 * IN, rear=95.25)     # wheel-centre frame


class Router:
    def __init__(self, walls_path, margin):
        with open(walls_path) as fh:
            w = json.load(fh)
        self.W, self.L = w["table_in"][0] * IN, w["table_in"][1] * IN
        t = w.get("wall_thickness_in", 0.5) * IN
        self.rects = []
        for x1, y1, x2, y2 in w["walls_in"]:
            x1, y1, x2, y2 = x1 * IN, y1 * IN, x2 * IN, y2 * IN
            xa, xb = sorted((x1, x2))
            ya, yb = sorted((y1, y2))
            self.rects.append((xa - t / 2, ya - t / 2, xb + t / 2, yb + t / 2))
        self.margin = margin
        self.edge = 15.0                     # perimeter clearance (perimeter is exact)

    def box(self, x0, y0, x1, y1):
        """Swept body box for a straight move from (x0,y0) to (x1,y1)."""
        return (min(x0, x1) - BODY["left"], min(y0, y1) - BODY["rear"],
                max(x0, x1) + BODY["right"], max(y0, y1) + BODY["front"])

    def clear(self, bx):
        xa, ya, xb, yb = bx
        if xa < self.edge or ya < self.edge or xb > self.W - self.edge or yb > self.L - self.edge:
            return False
        m = self.margin
        for rx0, ry0, rx1, ry1 in self.rects:
            if xa < rx1 + m and xb > rx0 - m and ya < ry1 + m and yb > ry0 - m:
                return False
        return True

    def route(self, start, goal, step=0.25 * 7 * IN):
        """A* over a quarter-cell lattice plus the exact start and goal. Returns a
        list of axis moves [(key, mm)], merged, or None."""
        xs = sorted(set([start[0], goal[0]] + [k * step for k in range(1, int(self.W / step) + 1)]))
        ys = sorted(set([start[1], goal[1]] + [k * step for k in range(1, int(self.L / step) + 1)]))
        xs = [x for x in xs if 0 < x < self.W]
        ys = [y for y in ys if 0 < y < self.L]
        ix = {x: i for i, x in enumerate(xs)}
        iy = {y: i for i, y in enumerate(ys)}
        s0 = (ix[start[0]], iy[start[1]])
        g0 = (ix[goal[0]], iy[goal[1]])

        def ok_node(n):
            x, y = xs[n[0]], ys[n[1]]
            return self.clear(self.box(x, y, x, y))

        if not ok_node(s0):
            return None, "start position too close to a mapped wall"
        if not ok_node(g0):
            return None, "goal too close to a mapped wall"
        TURN = 150.0                          # mm-equivalent cost of a stop/turn
        pq = [(0.0, 0.0, s0, None)]
        best = {(s0, None): 0.0}
        came = {}
        while pq:
            f, g, n, d = heapq.heappop(pq)
            if n == g0:
                path = [n]
                key = (n, d)
                while key in came:
                    key = came[key]
                    path.append(key[0])
                path.reverse()
                return self._moves(path, xs, ys), None
            for dn in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                m = (n[0] + dn[0], n[1] + dn[1])
                if not (0 <= m[0] < len(xs) and 0 <= m[1] < len(ys)):
                    continue
                x0, y0, x1, y1 = xs[n[0]], ys[n[1]], xs[m[0]], ys[m[1]]
                if not self.clear(self.box(x0, y0, x1, y1)):
                    continue
                c = g + abs(x1 - x0) + abs(y1 - y0) + (TURN if (d is not None and d != dn) else 0.0)
                k2 = (m, dn)
                if c < best.get(k2, 1e18):
                    best[k2] = c
                    came[k2] = (n, d)
                    h = abs(xs[g0[0]] - x1) + abs(ys[g0[1]] - y1)
                    heapq.heappush(pq, (c + h, c, m, dn))
        return None, "no route with this margin"

    @staticmethod
    def _moves(path, xs, ys):
        moves = []
        for a, b in zip(path, path[1:]):
            dx, dy = xs[b[0]] - xs[a[0]], ys[b[1]] - ys[a[1]]
            key, mm = (("D" if dx > 0 else "A"), abs(dx)) if dx else (("W" if dy > 0 else "S"), abs(dy))
            if moves and moves[-1][0] == key:
                moves[-1] = (key, moves[-1][1] + mm)
            else:
                moves.append((key, mm))
        return moves


DELTA = {"W": (0, 1), "S": (0, -1), "A": (-1, 0), "D": (1, 0)}


# ============================================================================
# main
# ============================================================================

def parse_tag_truth(text, found_ids=()):
    """'3,10.5,28; 1 40 72' or 'x 10.5 y 28' (one tag found) -> {id: (x_mm, y_mm)}; None if unreadable."""
    nums = re.findall(r"[-+]?\d+(?:\.\d+)?", text or "")
    if len(nums) == 2 and len(found_ids) == 1:
        nums = [str(list(found_ids)[0])] + nums
    if not nums or len(nums) % 3:
        return None
    try:
        return {int(float(nums[k])): (float(nums[k + 1]) * IN, float(nums[k + 2]) * IN)
                for k in range(0, len(nums), 3)}
    except ValueError:
        return None


def fmt(v, f="%+.0f"):
    return "-" if v is None else f % v


def main():
    args = parse_args()
    sys.path.insert(0, args.cs_dir)
    sys.path.insert(0, HERE)
    if os.path.isdir(args.cam_dir):
        sys.path.insert(1, args.cam_dir)
    import grid_snap_test as gs

    spots_path = args.spots or newest_gridsnap(args.data_dir)
    if not spots_path or not os.path.exists(spots_path):
        print("  no gridsnap.json found — run grid_snap_test.py first or pass --spots")
        return 2
    with open(spots_path) as fh:
        gdata = json.load(fh)
    spots = {"HOME": (args.home_left_in * IN + args.half_width_mm,
                      args.home_rear_in * IN + args.rear_mm)}
    placement = {"HOME": (args.home_rear_in, args.home_left_in)}
    for sp in gdata["spots"]:
        if sp["name"] in spots:
            continue                          # same name twice: keep the first
        spots[sp["name"]] = (sp["left_in"] * IN + args.half_width_mm,
                             sp["rear_in"] * IN + args.rear_mm)
        placement[sp["name"]] = (sp["rear_in"], sp["left_in"])
    names = list(spots)
    # drop exact duplicates (e.g. the same tape mark measured twice)
    uniq = []
    for n in names:
        if not any(abs(spots[n][0] - spots[u][0]) < 5 and abs(spots[n][1] - spots[u][1]) < 5 for u in uniq):
            uniq.append(n)
    order = args.order.split(",") if args.order else uniq + ["HOME"]   # uniq starts with HOME
    if args.explore:
        order = ["HOME"]
    for n in order:
        if n not in spots:
            print("  unknown spot %r — known: %s" % (n, ", ".join(names)))
            return 2

    router = Router(args.walls, args.margin_mm)
    dropped = []
    if not args.order:                        # drop spots the router can't reach safely
        while True:
            bad = None
            for a, b in zip(order, order[1:]):
                if router.route(spots[a], spots[b])[0] is None:
                    bad = b if b != order[0] else a
                    break
            if bad is None or len(order) <= 3:
                break
            dropped.append(bad)
            order = [n for n in order if n != bad]
    print("=" * 76)
    print("  map_drive_test.py   [%s]  edge_mapper [%s]" % (VERSION, em.VERSION))
    print("  routes come from the robot's own map; the wall-file routes below are for comparison only")
    print("  spots from %s" % spots_path)
    print("  wall file %s — comparison only, NOT used for driving or localising" % args.walls)
    w35 = [w_ for w_ in json.load(open(args.walls))["walls_in"] if w_[:3] == [35, 35, 35]]
    print("  wall x35 north of y35 runs to y %s in%s" % (w35[0][3] if w35 else "?",
          "" if (w35 and w35[0][3] >= 49) else "   <-- OLD wall file: should be 49 (copy test_table_walls.json)"))
    print("  order: %s" % " > ".join(order))
    if dropped:
        print("  left out (no route with a %.0f mm margin): %s" % (args.margin_mm, ", ".join(dropped)))
    print("=" * 76)
    legs = []
    for a, b in zip(order, order[1:]):
        mv, why = router.route(spots[a], spots[b])
        if mv is None:
            print("  %-5s > %-5s  NO ROUTE (%s)" % (a, b, why))
        else:
            print("  %-5s > %-5s  %s" % (a, b, "  ".join("%s %.1f in" % (k, mm / IN) for k, mm in mv)))
        legs.append((a, b, mv))
    if any(mv is None for _, _, mv in legs):
        print("\n  (some legs have no wall-file route — doesn't matter, the robot routes on its own map)")
    if args.plan_only:
        return 0

    import circle_survey as cs
    import wall_peek_test as wp
    cs.load_geometry()
    # v12.7 note: the drive's own WALL_CLOSE check takes the side gap as
    # ToF - (HALF_W - side_tof_lateral_mm) with robot_geometry.json's 63.5 mm
    # (inset 11.5); measured 16-18 Oct the side ToF is 57.2 mm out (inset 17.8), so
    # that check sees the body ~6 mm further from a wall than it is. Left as it is
    # here (a WALL_CLOSE STOP ends the whole run, and planned 15-30 mm passes would
    # start tripping it); the side guard below uses the measured inset instead.
    # Update robot_geometry.json when the Oct 24 folder is unfrozen.
    side_inset = cs.HALF_W - args.half_width_mm

    class Cfg:
        pass
    ns = argparse.Namespace(**gdata["cfg_args"])
    cfg = gs.make_cfg(ns, args.lidar_bias_mm, args.rear_mm, args.half_width_mm)
    gs_W = cfg["W"]
    emap = em.EdgeMap(cfg["W"], cfg["L"], wall_t=cfg["wall"])

    stamp = time.strftime("%Y%m%d_%H%M%S")
    label = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.label)
    outdir = os.path.join(args.data_dir, "mapdrive_%s_%s" % (label, stamp))
    os.makedirs(outdir, exist_ok=True)

    print("\n  PREFLIGHT")
    if not wp.pico_ready(args.pico_port):
        return 2
    log = cs.SniffLogger.make(os.path.join(outdir, "log.jsonl"))
    msgs = cs.Messages(log=log)
    # open the robot the way wall_peek_test does, but keep the RAW LiDAR for the
    # localiser (correct_sensors would add robot_geometry.json's 21 mm bias)
    robot = cs.RealRobot(log, msgs)
    raw_lidar = robot.lidar_state
    cs.correct_sensors(robot)
    # 20 Oct map16: leaving P2 eastward, the drive stopped with "WALL_CLOSE right
    # wall -1 mm away" with nothing there (right ToF: no reading). The survey's
    # WALL_CLOSE uses the LiDAR straight right (270 deg) when the side ToF has
    # nothing close, and it read 74 mm — inside the robot's own width, so a
    # reading of the robot itself (wheel / bracket / cable), not a wall. Real
    # side walls closer than ~130 mm are the ToFs' job (they trust <= 150 mm).
    # Blank such points in the side sectors for the drive's checks only; the
    # localiser and the map keep using the raw scan (they filter self-hits
    # themselves).
    corr_lidar = robot.lidar_state
    self_hits = dict(n=0, last=None)
    SELF_SIDE_MM = 130.0

    def lidar_no_self():
        st = corr_lidar()
        if not st or not st.get("scan"):
            return st
        if st.get("timestamp") == self_hits["last"] and "cache" in self_hits:
            return self_hits["cache"]
        out, hit = dict(st), False
        sc = []
        for p in st["scan"]:
            a, d = p["angle"] % 360.0, p["distance"]
            side = abs(a - 90.0) <= 60.0 or abs(a - 270.0) <= 60.0
            if d and side and d < SELF_SIDE_MM:
                sc.append(dict(p, distance=0)); hit = True
            else:
                sc.append(p)
        out["scan"] = sc
        if hit:
            self_hits["n"] += 1
        self_hits["last"], self_hits["cache"] = st.get("timestamp"), out
        return out
    robot.lidar_state = lidar_no_self
    msgs.clock = robot.clock
    stops, s = [], None
    plot_extra = dict(f=None)          # tag stars on the map picture
    cam_box = dict(cam=None)

    def save_run(quiet=False):
        try:
            emap.merge_all()
            with open(os.path.join(outdir, "edge_map.json"), "w") as fh:
                json.dump(emap.to_json(), fh)
            truth_w = json.load(open(args.walls))["walls_in"] if os.path.exists(args.walls) else None
            emap.plot(os.path.join(outdir, "edge_map.png"), truth_w, extra=plot_extra["f"])
            if not quiet:
                print("\n  map: %s" % os.path.join(outdir, "edge_map.png"))
        except Exception as e:                  # never lose the run data over a plot
            print("  (map save failed: %s)" % e)
        try:
            with open(os.path.join(outdir, "drivesnap.json"), "w") as fh:
                json.dump(dict(version=VERSION, spots_file=spots_path, order=order, args=vars(args),
                               cfg_args=gdata["cfg_args"], stops=stops), fh, default=str)
            if not quiet:
                print("  saved: %s" % os.path.join(outdir, "drivesnap.json"))
        except Exception as e:
            print("  (drivesnap save failed: %s)" % e)
    try:
        if msgs.refusals():
            print("  Refused at preflight — see above.")
            return 2
        import heading_hold as hh_mod
        walls = cs.Walls.__new__(cs.Walls)
        walls.ok, walls.rects, walls.labels, walls.size, walls.name = False, [], [], None, None
        sargs = argparse.Namespace(no_side_hold=True, no_wall_end=True, correct=False, dwell=None)
        s = cs.Survey(robot, None, walls, sargs, msgs, log, outdir, stamp)
        # the survey's own LiDAR side defaults to 270 until circle_survey measures
        # it at home; this script never did, so its WALL_CLOSE check read the
        # LiDAR's LEFT as "right" (19 Oct map8: "right wall 13 mm" = the wall on
        # the left). Use the side grid_snap measured: left = 90.
        s.lidar_left = float(gdata["cfg_args"].get("lidar_left", 90.0))
        s.preflight_drift = cs.hardware_preflight(robot, s, msgs, robot.clock)
        if msgs.refusals():
            print("  Refused at preflight — see above.")
            return 2
        s.imu = cs.DriftImu(robot.imu_dev, robot.clock)
        s.hh = hh_mod.HeadingHold(s.imu)
        s.imu.reset_heading()
        if abs(s.preflight_drift or 0.0) < 0.2:
            s.imu.set_rate(s.preflight_drift or 0.0)
        robot.clock.sleep(0.1)
        s.hh.set_target(0.0)

        class RawView:                         # gives grid_snap_test.collect the raw LiDAR
            lidar_state = staticmethod(raw_lidar)

        tof_health = dict(ok=True, restarts=0)

        def tof_alive(wait=0.4):
            t0 = (robot.tof_state() or {}).get("t") or 0.0
            robot.clock.sleep(wait)
            t1 = (robot.tof_state() or {}).get("t") or 0.0
            return t1 > t0 > 0.0

        def tof_check(where):
            """19 Oct map11: while the robot sat at the P6 ruler prompt the ToF array
            stopped answering ([Errno 121] Remote I/O error) and the run was lost.
            Now: if the ToFs have gone quiet, restart them once; if they still
            won't answer, carry on with the LiDAR alone."""
            if not tof_health["ok"] or tof_alive():
                return
            print("    ToF array not answering at %s — restarting it ..." % where)
            try:
                robot.tof.close()
            except Exception:
                pass
            try:
                robot.clock.sleep(0.5)
                robot.tof = robot.v5.TofPoller(log)
                robot.clock.sleep(1.0)
            except Exception as e:
                print("    (ToF restart failed: %r)" % e)
            tof_health["restarts"] += 1
            if tof_alive(0.6):
                print("    ToF array back.")
            else:
                tof_health["ok"] = False
                print("    ToF array still silent — continuing with the LiDAR only "
                      "(check the ToF cable / i2cdetect -y 1 after the run)")

        _tof_read = robot.tof_state

        def _tof_guarded():
            # a dead ToF array would leave its last readings frozen in place, and
            # the drive's WALL_CLOSE check would keep acting on them — report
            # "no reading" instead once the array is given up on
            if not tof_health["ok"]:
                return dict(left=None, right=None, rear=None, t=0.0)
            return _tof_read()
        robot.tof_state = _tof_guarded

        def tof_faces(n=7):
            """Walls the ToFs see, as localiser faces. 18 Oct drive5 log: rear ToF
            put P4 at y ~1090 (ruler 1096) while the LiDAR-only localiser said 1001
            — the LiDAR can't see behind the robot. ToFs agreed with the ruler to
            ~5 mm at every stop (corrected readings, TOF_BIAS already removed)."""
            vals = {"left": [], "right": [], "rear": []}
            if not tof_health["ok"]:
                return dict(ns=[], ew=[], raw=dict(left=None, right=None, rear=None))
            for _ in range(n):
                st = robot.tof_state() or {}
                for k in vals:
                    v = st.get(k)
                    if v is not None and args.tof_min <= v <= args.tof_max:
                        vals[k].append(float(v))
                robot.clock.sleep(0.04)
            med = {k: (statistics.median(v) if len(v) >= (n + 1) // 2 else None) for k, v in vals.items()}
            w = float(args.tof_weight)
            ns, ew = [], []
            if w <= 0:
                return dict(ns=ns, ew=ew, raw=med)
            if med["left"] is not None:
                ns.append((-(med["left"] + args.half_width_mm), w, 0.0))
            if med["right"] is not None:
                ns.append((med["right"] + args.half_width_mm, w, 0.0))
            if med["rear"] is not None:
                ew.append((-(med["rear"] + args.rear_mm), w, 0.0))
            return dict(ns=ns, ew=ew, raw=med)

        cov = dict(c=cc.CamCover(emap))      # camera floor coverage (default 17 Oct numbers)
        track = tm.TagTrack(enc_to_mm=lambda enc, base: (cs.forward_counts(enc, base) / cs.COUNTS_PER_MM_FWD,
                                                         cs.lateral_counts(enc, base) / cs.COUNTS_PER_MM_LAT))

        def look(prior):
            s.wait(args.settle)
            t_look0 = time.monotonic()
            scans = gs.collect(RawView, args.scans)
            tof = tof_faces()
            r = gs.localise(gs.scan_to_robot(scans, cfg), prior, cfg, window=args.window_mm,
                            extra_ns=tof["ns"], extra_ew=tof["ew"])
            r["tof"] = tof["raw"]
            pose = (r["x"] if r["x"] is not None else prior[0],
                    r["y"] if r["y"] is not None else prior[1], r["psi"] or 0.0)
            emap.add_look(scans, pose, cfg, tof=tof["raw"])
            track.add_still(t_look0 - args.settle * 0.5, time.monotonic(), pose[0], pose[1], pose[2], "look")
            cov["c"].add_view(pose[0], pose[1], pose[2])
            for key, i_ in (("x", 0), ("y", 1)):
                if r[key] is None:
                    print("    (localiser: no wall face within %.0f mm on %s — keeping the encoder estimate %.0f)"
                          % (args.window_mm, key, prior[i_]))
            return r, scans

        def turn_to(target_deg, tmax=3.0, tol=0.5, om_min=0.15):      # breakaway 0.13 (29 Sep)
            """Rotate in place until the IMU reads target_deg (heading hold does
            the steering; a minimum duty gets the wheels past stiction)."""
            s.hh.set_target(target_deg)
            t0 = robot.clock.now()
            good = 0
            try:
                while robot.clock.now() - t0 < tmax:
                    now = robot.clock.now()
                    om = s.hh.correction(now)
                    err = s.hh.last_error_deg
                    if abs(err) <= tol:
                        good += 1
                        if good >= 5:
                            break
                        om = 0.0
                    else:
                        good = 0
                        if 0.0 < abs(om) < om_min:
                            om = math.copysign(om_min, om)
                    robot.set_twist(0.0, 0.0, om)
                    robot.clock.sleep(0.02)
            finally:
                robot.set_twist(0.0, 0.0, 0.0)
            return s.imu.heading()

        aim = dict(k=None)        # North (IMU) = IMU + k * psi; k measured at the start

        def measure_sign(r0):
            """Turn 4 deg by the IMU, look again, and see which way psi moved.
            v3 assumed k = +1; on 18 Oct psi grew as the corrections were applied,
            so measure it instead of trusting the conventions."""
            h0 = s.imu.heading()
            h1 = turn_to(h0 + 4.0)
            r1, _ = look(tuple(sn))
            if r0.get("psi") is None or r1.get("psi") is None:
                print("    sign test: no heading from the localiser — heading aiming OFF")
                return None
            d_imu, d_psi = h1 - h0, r1["psi"] - r0["psi"]
            print("    sign test: IMU moved %+.1f deg, localiser heading moved %+.1f deg" % (d_imu, d_psi))
            if abs(d_imu) < 2.0 or abs(d_psi) < 2.0 or not (0.5 < abs(d_psi / d_imu) < 1.6):
                print("    sign test: unclear (expected both about 4 deg) — heading aiming OFF")
                return None
            k = -1.0 if d_psi / d_imu > 0 else 1.0
            print("    sign test: North (IMU) = IMU %s localiser heading  (k = %+.0f)"
                  % ("+" if k > 0 else "-", k))
            return k, r1

        def aim_north(r, where):
            """Turn in place to true North (from the localiser heading) and hold it."""
            psi = r.get("psi")
            if args.no_aim or aim["k"] is None:
                return
            if psi is None or abs(psi) > args.max_psi:
                print("    heading: psi %s — not trusted, heading hold left at %+.1f"
                      % (fmt(psi, "%+.1f"), s.hh.target))
                return
            if abs(psi) < args.aim_min_deg:
                return                 # close enough: no turn, so no re-look needed
            now = s.imu.heading()
            new_t = now + aim["k"] * psi
            got = turn_to(new_t)
            print("    heading at %s: robot %+.1f deg off North; IMU %+.1f -> target %+.1f, turned to %+.1f"
                  % (where, psi, now, new_t, got))
            return True

        def relook(where):
            """Turning on the spot shifts the robot a little (up to ~20 mm, 18 Oct
            drive4), so look again and plan the next leg from where it really is."""
            r2, sc2 = look(tuple(sn))
            moved = []
            for i_, key in ((0, "x"), (1, "y")):
                if r2[key] is not None:
                    moved.append(r2[key] - sn[i_])
                    sn[i_] = r2[key]
                else:
                    moved.append(0.0)
            print("    after turning at %s: localiser (%s, %s), heading %s deg; turn shifted it (%+.0f, %+.0f) mm"
                  % (where, fmt(r2["x"], "%.0f"), fmt(r2["y"], "%.0f"), fmt(r2["psi"], "%+.1f"),
                     moved[0], moved[1]))
            return r2, sc2

        try:
            import termios
            _tty_normal = termios.tcgetattr(sys.stdin.fileno()) if sys.stdin.isatty() else None
        except Exception:
            _tty_normal = None

        def quiet_keyboard():
            """Make sure nothing else is reading the keyboard before a prompt.
            20 Oct map14: at P3 typed characters went missing ("w37.8" arrived as
            "w37www") and at P4 the prompt never took the answer — the space-bar
            watcher was still reading keys. Stop it properly, put the terminal
            back to normal line mode and throw away stray keystrokes."""
            sp = s.space
            sp.stop()
            th = getattr(sp, "_t", None)
            if th is not None and th.is_alive():
                sp._run = False
                th.join(2.0)
            if _tty_normal is not None:
                try:
                    import termios
                    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, _tty_normal)
                    termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
                except Exception:
                    pass

        def ask_truth():
            quiet_keyboard()
            while True:
                a = input("  ruler check (take your time): r<in> w<in>, or Enter to skip: ").strip().lower()
                if not a:
                    return None
                vals = {k: float(v) for k, v in re.findall(r"([rw])\s*([-+]?\d+(?:\.\d+)?)", a)}
                if "r" in vals and "w" in vals:
                    print("        read as: r %.2f in, w %.2f in" % (vals["r"], vals["w"]))
                    return (vals["w"] * IN + args.half_width_mm, vals["r"] * IN + args.rear_mm)
                print("  couldn't read that (need both, e.g.  r16.0 w37.8) — try again, or Enter to skip")

        first = order[0]
        pr, pl = placement[first]
        print("\n  Put the robot on %s, facing North:" % ("HOME" if first == "HOME" else "spot " + first))
        print("    rear face %.2f in from the South wall, left side ToF %.2f in from the West wall"
              % (pr, pl))
        input("  Press Enter when it's placed (SPACE BAR stops the robot once moving) ")
        dr = list(spots[first])                # dead reckoning, never corrected
        sn = list(spots[first])                # snapped estimate, drives the plan
        r, scans = look(tuple(sn))
        # refuse to drive if the LiDAR doesn't see the perimeter where it should
        # be from this start (18 Oct: robot was at HOME while the script assumed
        # spot 1, 21 in away)
        bad = []
        for lab, dist, faces in (("West wall", -spots[first][0], r["faces_ns"]),
                                 ("East wall", gs_W - spots[first][0], r["faces_ns"])):
            if abs(dist) < 900:
                if not any(abs(f[0] - dist) < 60 for f in faces):
                    bad.append("%s expected %.0f mm %s, not seen" % (lab, abs(dist),
                                                                    "left" if dist < 0 else "right"))
        expected = sum(1 for d_ in (-spots[first][0], gs_W - spots[first][0]) if abs(d_) < 900)
        if bad and len(bad) == expected:      # none of the expected perimeter faces seen
            print("  START CHECK FAILED — the robot doesn't look like it's where the script thinks:")
            for b_ in bad:
                print("    " + b_)
            print("  Faces seen (mm, - = west): %s" % ", ".join("%+.0f" % f[0] for f in r["faces_ns"]))
            print("  Check the placement and run again.")
            return 2
        if r["x"] is not None:
            sn[0] = r["x"]
        if r["y"] is not None:
            sn[1] = r["y"]
        print("  start: placed (%.0f, %.0f), localiser (%s, %s), heading %+.1f deg"
              % (spots[first][0], spots[first][1], fmt(r["x"], "%.0f"), fmt(r["y"], "%.0f"), r["psi"]))
        if not args.no_aim:
            res = measure_sign(r)
            if res:
                aim["k"], r = res
        if aim_north(r, "start"):
            r, scans = relook("start")
        stops.append(dict(name=first, kind="start", target=spots[first], dr=list(dr), snap=list(sn),
                          loc=(r["x"], r["y"]), psi=r["psi"], scans=scans))

        cur = dict(r=r, loc=(r["x"], r["y"]), scans=scans)
        t_run = dict(t0=None)

        def elapsed():
            return 0.0 if t_run["t0"] is None else time.monotonic() - t_run["t0"]

        def side_room(key):
            """v12.7: (room_mm, gap_mm) for a strafe: gap = body edge to the wall the
            side ToF sees now; room = how far the strafe may go and still leave
            --side-keep-mm. (None, None) when the ToF sees nothing it trusts (the wall
            is further than ~150 mm, or the sensor is down) — then only the drive's
            own WALL_CLOSE check protects the move."""
            sd = "left" if key == "A" else "right"
            vals = []
            for _ in range(3):
                st = robot.tof_state() or {}
                v = st.get(sd)
                if v is not None and 0.0 < v <= cs.SIDE_TOF_TRUST:
                    vals.append(float(v))
                robot.clock.sleep(0.03)
            if len(vals) < 2:
                return None, None
            gap = statistics.median(vals) - side_inset
            return gap - args.side_keep_mm, gap

        def drive_to(target, a, b, max_hops, final=None, keep_going=None, budget=None, corner=None,
                     after_hop=None):
            """Plan on the map, cut at unseen floor, drive, look, re-plan, until the
            target is reached. Returns 'arrived', 'no route', 'stuck', 'hops',
            'seen' (keep_going said the target isn't worth it any more) or 'time'."""
            for hop in range(max_hops):
                mr = em.MapRouter(emap, args.margin_mm, args.unknown_cost)
                if final is not None:
                    mr.FINAL_APPROACH = final
                mv, why, used = mr.route_fallback((sn[0], sn[1]), target)
                if mv is None:
                    print("    no route on the map (%s)" % why)
                    return "no route"
                if sum(mm for _, mm in mv) <= args.arrive_mm:
                    # already there: what's left is smaller than the arrival
                    # tolerance (19 Oct map9: 8 mm from P3, "W 0.3 in" was filtered
                    # out as too short to drive and the leg was given up)
                    return "arrived"
                if used < args.margin_mm:
                    print("    (margin %.0f mm near the start/goal: %s)" % (used, why))
                nb = len(emap.blockers)
                drive, complete = mr.cut_at_unknown((sn[0], sn[1]), mv)
                drive2, c2 = mr.cut_before_tight((sn[0], sn[1]), drive)
                if not c2:
                    drive, complete = drive2, False
                if used < args.margin_mm - 4 and len(drive) > 1:
                    # planned tighter than normal: look again after every move
                    k = 2 if drive[0][1] < 40 else 1
                    drive, complete = drive[:k], False
                drive = mr.drop_short((sn[0], sn[1]), drive, args.min_move_mm)
                if corner is not None and drive:
                    d2 = corner((sn[0], sn[1]), drive)
                    if len(d2) < len(drive):
                        print("    (a look at the corner on the way is worth it)")
                        drive, complete = d2, False
                if not drive and not complete:
                    if len(emap.blockers) > nb:
                        print("    plan %s runs into something the LiDAR saw — planning round it"
                              % " ".join("%s%.1f" % (k, mm / IN) for k, mm in mv))
                        continue
                    print("    plan %s runs straight onto unseen floor — nothing safe to drive"
                          % " ".join("%s%.1f" % (k, mm / IN) for k, mm in mv))
                    return "stuck"
                print("    plan  %s" % "  ".join("%s %.1f in" % (k, mm / IN) for k, mm in mv))
                if not complete:
                    print("    drive %s  then look (unseen floor / something ahead, or a tight pass)"
                          % "  ".join("%s %.1f in" % (k, mm / IN) for k, mm in drive))
                if t_run["t0"] is None:
                    t_run["t0"] = time.monotonic()
                guard_hit = False
                n_driven = 0
                for key, mm in drive:
                    if key in ("A", "D") and not args.no_side_guard:
                        room, gap = side_room(key)
                        if room is not None and mm > room:
                            sd_ = "left" if key == "A" else "right"
                            guard_hit = True
                            if room < args.min_move_mm:
                                msgs.add("SIDE_GUARD", "WARN", "%s strafe %.0f mm refused, body %.0f mm from the %s wall"
                                         % (key, mm, gap, sd_), where="%s>%s" % (a, b))
                                break
                            msgs.add("SIDE_GUARD", "WARN", "%s strafe cut %.0f -> %.0f mm, body %.0f mm from the %s wall"
                                     % (key, mm, room, gap, sd_), where="%s>%s" % (a, b))
                            mm = room
                    p0 = (sn[0], sn[1])
                    base = list(robot.enc())
                    t_mv0 = time.monotonic()
                    seg = s.drive(cs.Move(key, mm, None, None, [], None, "%s>%s" % (a, b)),
                                  args.duty, "out", "map drive", record=False)
                    end = list(robot.enc())
                    track.add_move(t_mv0, time.monotonic(), base, p0, 0.0, "%s>%s" % (a, b))
                    cov["c"].add_path(p0, (p0[0] - cs.lateral_counts(end, base) / cs.COUNTS_PER_MM_LAT,
                                           p0[1] + cs.forward_counts(end, base) / cs.COUNTS_PER_MM_FWD))
                    f_mm = cs.forward_counts(end, base) / cs.COUNTS_PER_MM_FWD
                    l_mm = cs.lateral_counts(end, base) / cs.COUNTS_PER_MM_LAT
                    dr[0] += -l_mm
                    dr[1] += f_mm
                    sn[0] += -l_mm
                    sn[1] += f_mm
                    emap.mark_path(p0, (sn[0], sn[1]))
                    print("      %s %4.0f mm  encoders: fwd %+5.0f  left %+5.0f   %.1f s"
                          % (key, mm, f_mm, l_mm, seg.get("time_s", 0.0)))
                    n_driven += 1
                    if guard_hit:
                        break          # the rest was planned from a pose the ToF disagrees with
                if guard_hit and n_driven == 0:
                    # refused before moving: the same plan would come back every hop
                    print("    side guard refused the first move — giving this target up")
                    return "stuck"
                if guard_hit:
                    complete = False   # look again and re-plan from where the robot really is
                r, scans = look(tuple(sn))
                loc = (r["x"], r["y"])
                cur.update(r=r, loc=loc, scans=scans)
                if complete:
                    return "arrived"
                print("    look at (%s, %s), heading %+.1f   map known %.0f %%%s"
                      % (fmt(loc[0], "%.0f"), fmt(loc[1], "%.0f"), r["psi"], 100 * emap.known_fraction(),
                         ("   t %.0f s" % elapsed()) if args.explore else ""))
                stops.append(dict(name="%s>%s.%d" % (a, b, hop + 1), kind="hop", target=target,
                                  dr=list(dr), snap=list(sn), loc=loc, psi=r["psi"],
                                  tof=r.get("tof"), scans=scans))
                for i_ in (0, 1):
                    if loc[i_] is not None:
                        sn[i_] = loc[i_]
                if aim_north(r, "hop"):
                    relook("hop")
                if after_hop is not None:
                    after_hop()
                if budget is not None and all_tags_found():
                    return "tags"
                if budget is not None and elapsed() >= budget:
                    return "time"
                if keep_going is not None and not keep_going():
                    return "seen"
            return "hops"

        class ImuView:                         # heading_hold.Turn reads imu.get_state()["heading"]
            @staticmethod
            def get_state():
                return {"heading": s.imu.heading()}

        def big_turn(angle_deg):
            """Turn in place by angle_deg (IMU degrees, CW+) with heading_hold.Turn
            (29 Sep angle sweep: 90 deg 4.8 s, 180 deg 6.8 s, error < 1 deg)."""
            t = hh_mod.Turn(ImuView(), angle_deg)
            try:
                while not t.done():
                    s.check_abort()
                    robot.set_twist(0.0, 0.0, t.omega())
                    robot.clock.sleep(0.05)
            finally:
                robot.set_twist(0.0, 0.0, 0.0)
            return s.imu.heading()

        PEEK_NAME = {90.0: "West", 180.0: "South", 270.0: "East"}
        no_peek = []

        def peek_look(hd, where):
            """Turn to face hd (deg CCW from North: 90 West, 180 South, 270 East),
            take a set of scans for the map, turn back to North and look again.
            The LiDAR can't see behind the robot, and the robot always drives
            facing North — so pockets to the South are only seen this way."""
            st = robot.tof_state() or {}
            rear = st.get("rear")
            if rear is not None and rear < args.peek_rear_min:
                print("    peek %s skipped: rear ToF %.0f mm, needs %.0f to turn" % (PEEK_NAME[hd], rear, args.peek_rear_min))
                no_peek.append((sn[0], sn[1]))
                return False
            k = aim["k"] or 1.0
            h_north = s.hh.target
            ang = -k * hd                                  # psi is CCW+, the IMU CW+
            ang = ((ang + 180.0) % 360.0) - 180.0
            t0 = time.monotonic()
            got = big_turn(ang)
            s.wait(args.settle)
            t_pk0 = time.monotonic()
            scans_p = gs.collect(RawView, args.scans)
            c_, s_ = math.cos(math.radians(hd)), math.sin(math.radians(hd))
            rot = [[(x * c_ - y * s_, x * s_ + y * c_, d) for x, y, d in sc] for sc in gs.scan_to_robot(scans_p, cfg)]
            rp = gs.localise(rot, tuple(sn), cfg, window=args.window_mm)
            res = rp["psi"] if (rp["psi"] is not None and abs(rp["psi"]) <= args.max_psi) else 0.0
            px = rp["x"] if rp["x"] is not None else sn[0]
            py = rp["y"] if rp["y"] is not None else sn[1]
            emap.add_look(scans_p, (px, py, hd + res), cfg, tof=None)
            track.add_still(t_pk0 - args.settle * 0.5, time.monotonic(), px, py, hd + res, "%s.peek" % where)
            cov["c"].add_view(px, py, hd + res)
            stops.append(dict(name="%s.peek%s" % (where, PEEK_NAME[hd][0]), kind="peek", heading=hd + res,
                              target=None, dr=list(dr), snap=list(sn), loc=(rp["x"], rp["y"]), psi=hd + res,
                              scans=scans_p))
            back = big_turn(((h_north - s.imu.heading() + 180.0) % 360.0) - 180.0)
            turn_to(h_north)
            print("    peek %s: turned %+.0f (IMU %+.1f), map known %.0f %%, back to North (IMU %+.1f)   %.1f s"
                  % (PEEK_NAME[hd], ang, got, 100 * emap.known_fraction(), s.imu.heading(), time.monotonic() - t0))
            r2, _ = relook(where)
            cur.update(r=r2, loc=(r2["x"], r2["y"]))
            return True

        tags_seen = set()

        def cam_records():
            cam = cam_box["cam"]
            if cam is None:
                return []
            fr, rc = cam.window(-1e18, 1e18)
            track.frames = fr               # (t, enc, ...) per frame: encoders at the picture time
            return rc

        def tag_news():
            if cam_box["cam"] is None:
                return
            est = track.estimates(cam_records())
            # the LiDAR sees a tag's white paper as a "wall" (21 Oct tags3): clear it
            emap.set_tag_zones([(e["x"], e["y"]) for e in est.values()])
            for tid, e in sorted(est.items()):
                if tid not in tags_seen:
                    tags_seen.add(tid)
                    print("    TAG %d (value %s) seen at (%.1f, %.1f) in   [%d sightings, %d standing]   t %.0f s"
                          % (tid, e["value"], e["x"] / IN, e["y"] / IN, e["n_all"], e["n_still"], elapsed()))

        def all_tags_found():
            """v12.6: True once every scoring tag (IDs 1-4) has a position, unless --keep-exploring."""
            if args.keep_exploring or cam_box["cam"] is None or not tm.VALID_IDS:
                return False
            tag_news()
            return tm.VALID_IDS <= tags_seen

        def start_led_watch(cam):
            """Flash the LED the moment a tag ID is seen for the first time, so it
            can be matched to the tags on the table (Tom, 21 Oct)."""
            import threading as _th
            seen_ids = set()

            def run():
                while cam.run:
                    try:
                        for r_ in cam.window(-1e18, 1e18)[1][-50:]:
                            if r_["id"] not in seen_ids and (not tm.VALID_IDS or r_["id"] in tm.VALID_IDS):
                                seen_ids.add(r_["id"])
                                print("\n    *** LED: tag %d (value %s) in view   t %.0f s"
                                      % (r_["id"], tm.VALUES.get(r_["id"]), elapsed()), flush=True)
                                # drive the pin from this thread for the whole flash and
                                # keep it on (23 Oct wide2: of 4 flashes asked for while
                                # driving and turning, only 2 were seen — the shared
                                # Led's timing is run by the drive loops)
                                t_end = time.monotonic() + args.led_s
                                while time.monotonic() < t_end:
                                    try:
                                        s.led.off_at = s.led.relight_at = None
                                        s.led._set(True)
                                    except Exception:
                                        pass
                                    time.sleep(0.1)
                                try:
                                    s.led._set(False)
                                except Exception:
                                    pass
                                time.sleep(0.5)                  # one flash per tag
                                break
                    except Exception:
                        pass
                    time.sleep(0.1)
            _th.Thread(target=run, daemon=True).start()
            if not getattr(s.led, "ok", False):
                print("  (LED not available — tag sightings are printed only)")

        def explore_loop():
            xp = ex.Explorer(emap, cfg, margin=args.margin_mm, look_s=args.look_s, min_gain=args.min_gain,
                             peeks=not args.no_peeks, min_rate=args.min_rate,
                             cam=None if args.no_camera or args.no_cam_cover else cov["c"], cam_w=args.cam_w,
                             pocket_w=args.pocket_w, home_skip=args.home_skip_in * IN)
            xp.no_peek = no_peek
            if not args.no_camera:
                try:
                    cam = wp.Camera(args.cam_dir, None, robot)
                    cam.start()
                    cam_box["cam"] = cam
                    start_led_watch(cam)
                    try:
                        K, ex2 = cam.K, cam.extr
                        old_c = cov["c"]
                        cov["c"] = cc.CamCover(emap, dict(
                            fx=float(K[0][0]), fy=float(K[1][1]), cx=float(K[0][2]), cy=float(K[1][2]),
                            w=int(cam.stream.width if hasattr(cam.stream, "width") else 1296),
                            h=int(cam.stream.height if hasattr(cam.stream, "height") else 972),
                            x=float(ex2["camera_x_r_m"]), y=float(ex2["camera_y_r_m"]), z=float(ex2["camera_z_r_m"]),
                            pitch=float(ex2["pitch_deg"]), yaw=float(ex2.get("yaw_deg", 0.0)),
                            roll=float(ex2.get("roll_deg", 0.0))))
                        cov["c"].seen = old_c.seen
                        cov["c"].skip_mm = getattr(old_c, "skip_mm", 0.0)
                        xp.cam = cov["c"]
                    except Exception as e:
                        print("  (camera coverage uses the default camera numbers: %r)" % e)
                    ex_ = cam.extr
                    if abs(float(ex_["pitch_deg"]) - 45.0) < 0.01 and abs(float(ex_["camera_x_r_m"]) - 0.107) < 1e-4:
                        print("  WARN  camera_extrinsics.json still has the old guesses (x 0.107, pitch 45).\n"
                              "        17 Oct calibration: x 0.131, y 0.001, z 0.105 m, pitch 40.5, yaw 3.4 deg")
                except Exception as e:
                    print("  CAMERA NOT RUNNING (%r) — exploring without tag search" % e)
            if t_run["t0"] is None:
                t_run["t0"] = time.monotonic()
            if args.tags:
                tt_ = parse_tag_truth(args.tags)
                print("  tape positions given: %s" % ("unreadable — will ask at the end" if tt_ is None else
                      ", ".join("ID%d (%.1f, %.1f)" % (k, v[0] / IN, v[1] / IN) for k, v in sorted(tt_.items()))))
            print("\n  EXPLORE  [%s]  survey time %.0f s%s" % (ex.VERSION, args.budget_s,
                  "" if not args.no_peeks else ", no peek turns"))
            failed = []
            n = 0
            why_end = "time used"
            while elapsed() < args.budget_s:
                visited = [lk["pose"][:2] for lk in emap.looks]
                t_pick = time.monotonic()
                tgt = xp.next_target((sn[0], sn[1]), exclude=failed + visited)
                info = xp.last
                if tgt is None:
                    why_end = "nothing left worth a look (%d unseen cells, %d reachable points, %d checked)" % (
                        info["unknown"], info["n_reach"], info["n_eval"])
                    break
                b = info["best"]
                pk = b.get("peek") or 0.0
                n += 1
                where = "X%d" % n
                here = bool(b.get("here"))
                print("\n  %s  t %3.0f s  %s (%.0f, %.0f)%s: gain %.0f cells, est %.0f s, %.0f mm away"
                      "   [map known %.0f %%, camera floor %.0f %%, chosen in %.1f s]"
                      % (where, elapsed(), "peek from here" if here else "look at", tgt[0], tgt[1],
                         (" + peek " + PEEK_NAME[pk]) if pk else "",
                         b["gain"], b["t"], b["d"], 100 * emap.known_fraction(), 100 * cov["c"].fraction(),
                         time.monotonic() - t_pick))
                g0 = b["gain"]

                def keep_going():
                    g = xp.target_gain(tgt, pk)
                    if g < max(args.min_gain, 0.3 * g0):
                        print("    target mostly seen on the way (gain %.0f of %.0f) — choosing again" % (g, g0))
                        return False
                    return True

                p_before = (sn[0], sn[1])
                rate = b["gain"] / b["t"]
                def corner_peek():
                    # explorer v1.7: the corner stop came with a peek
                    cp = xp.corner_peek
                    xp.corner_peek = None
                    if not cp or abs(cp[0] - sn[0]) + abs(cp[1] - sn[1]) > 80.0 or elapsed() >= args.budget_s:
                        return
                    pg_ = xp.peek_gain((sn[0], sn[1]), cp[2])
                    if pg_ >= args.min_gain and xp.turn_ok(sn[0], sn[1], slack=15.0):
                        print("    peek %s at the corner (gain %.0f)" % (PEEK_NAME[cp[2]], pg_))
                        peek_look(cp[2], where)

                if here:
                    res = "here"        # explorer v1.6: turn and look from where it stands
                else:
                    res = drive_to(tgt, where, "", args.hops_per_target, final=0.0,
                                   keep_going=keep_going, budget=args.budget_s,
                                   corner=lambda st, mv: xp.corner_stop(st, mv, rate),
                                   after_hop=corner_peek)
                moved = abs(sn[0] - p_before[0]) + abs(sn[1] - p_before[1])
                if res == "arrived":
                    r, loc = cur["r"], cur["loc"]
                    print("    at %s: localiser (%s, %s), heading %+.1f, map known %.0f %%, t %.0f s"
                          % (where, fmt(loc[0], "%.0f"), fmt(loc[1], "%.0f"), r["psi"],
                             100 * emap.known_fraction(), elapsed()))
                    stops.append(dict(name=where, kind="look", target=tgt, dr=list(dr), snap=list(sn),
                                      loc=loc, psi=r["psi"], tof=r.get("tof"), scans=cur["scans"]))
                    for i_ in (0, 1):
                        if loc[i_] is not None:
                            sn[i_] = loc[i_]
                    if aim_north(r, where):
                        relook(where)
                if res in ("arrived", "seen", "here") and pk and elapsed() < args.budget_s:
                    pg = xp.peek_gain((sn[0], sn[1]), pk)
                    if pg >= args.min_gain and xp.turn_ok(sn[0], sn[1], slack=15.0):
                        peek_look(pk, where)
                    else:
                        print("    peek %s not needed now (gain %.0f) or no room to turn" % (PEEK_NAME[pk], pg))
                        if here:
                            no_peek.append((sn[0], sn[1]))     # don't choose it again
                tag_news()
                if res == "tags" or all_tags_found():
                    why_end = "all %d tags found" % len(tm.VALID_IDS)
                    break
                if res == "time":
                    break
                if (res not in ("arrived", "seen") or moved < 20.0) and res != "here":
                    failed.append(tgt)
            n_peeks = sum(1 for st in stops if st["kind"] == "peek")
            print("\n  EXPLORE DONE: %s.  %.0f s, %d targets, %d looks (%d peeks), map known %.0f %%, camera floor %.0f %%"
                  % (why_end, elapsed(), n, len(emap.looks), n_peeks, 100 * emap.known_fraction(),
                     100 * cov["c"].fraction()))
            print("  at: localiser (%.0f, %.0f)   dead reckoning (%.0f, %.0f)" % (sn[0], sn[1], dr[0], dr[1]))
            save_run(quiet=True)               # before any prompt (21 Oct tags1 lost its map)
            print("  (map and drivesnap saved)")
            s.space.stop()
            robot.set_twist(0.0, 0.0, 0.0)
            # tags first, saved before any prompt (22 Oct tags8: the I2C bus hung at
            # the ruler prompt, Ctrl-C, and tags.json / detections.jsonl were lost)
            cam = cam_box["cam"]
            est, recs, truth_t = {}, [], {}
            if cam is not None:
                cam.stop()
                recs = cam_records()
                est = track.estimates(recs)
                truth_t = (parse_tag_truth(args.tags) if args.tags else None) or {}

                def save_tags():
                    tm.save(os.path.join(outdir, "tags.json"), est,
                            dict(truth={str(k): v for k, v in truth_t.items()}, windows=track.windows))
                    with open(os.path.join(outdir, "detections.jsonl"), "w") as fh:
                        for r_ in recs:
                            fh.write(json.dumps(r_) + "\n")
                save_tags()
                print("\n  TAGS FOUND: %d   (camera: %d frames, %d detections%s)   (tags.json saved)"
                      % (len(est), cam.n, len(recs), (", error %s" % cam.err) if cam.err else ""))
                if est:
                    print(tm.report(est))
            truth = None
            try:
                if args.ruler:
                    truth = ask_truth()
                if cam is not None and not args.tags:
                    while True:
                        a_ = input("  tape positions to compare: ID x y for each tag, inches from the West / South "
                                   "walls (e.g.  3 10.5 28  1 40 72), or Enter: ").strip()
                        if not a_:
                            break
                        tt_ = parse_tag_truth(a_, est.keys())
                        if tt_ is None:
                            print("  couldn't read that — give the ID first, e.g.  3 10.5 28")
                            continue
                        truth_t = tt_
                        save_tags()
                        break
            except (KeyboardInterrupt, EOFError):
                print("\n  (prompt skipped)")
            if truth:
                print("        vs ruler: localiser (%+.0f, %+.0f)  dead reckoning (%+.0f, %+.0f) mm"
                      % (sn[0] - truth[0], sn[1] - truth[1], dr[0] - truth[0], dr[1] - truth[1]))
            stops.append(dict(name="END", kind="final", target=None, dr=list(dr), snap=list(sn),
                              loc=(sn[0], sn[1]), psi=None, truth=truth))
            if cam is not None:
                if truth_t:
                    print(tm.report(est, truth_t))
                    for tid in sorted(set(truth_t) - set(est)):
                        print("  %-4d NOT FOUND (tape %.1f, %.1f in)" % (tid, truth_t[tid][0] / IN, truth_t[tid][1] / IN))
                plot_extra["f"] = lambda ax: [
                    (ax.plot(e["x"] / IN, e["y"] / IN, "*", color="#d62828", ms=14),
                     ax.annotate("ID%d (%s)" % (tid, e["value"]), (e["x"] / IN, e["y"] / IN),
                                 textcoords="offset points", xytext=(6, 6), color="#d62828", fontsize=9))
                    for tid, e in est.items()] + [
                    ax.plot(t_[0] / IN, t_[1] / IN, "+", color="#2a9d8f", ms=14, mew=2) for t_ in truth_t.values()]

        s.space.start()
        try:
            if args.explore:
                explore_loop()
            for i, (a, b) in enumerate(zip(order, order[1:])):
                target = spots[b]
                print("\n  LEG %d  %s > %s" % (i + 1, a, b))
                res = drive_to(target, a, b, args.max_hops)
                if res != "arrived":
                    print("    didn't reach %s (%s) — stopping" % (b, res))
                    break
                r, loc = cur["r"], cur["loc"]
                print("  at %s: target (%.0f, %.0f)  dead-reckoned (%.0f, %.0f)  localiser (%s, %s)  heading %+.1f"
                      % (b, target[0], target[1], dr[0], dr[1], fmt(loc[0], "%.0f"), fmt(loc[1], "%.0f"), r["psi"]))
                print("        ToF (mm, corrected): left %s  right %s  rear %s   map known %.0f %%"
                      % (tuple(fmt(r["tof"].get(k), "%.0f") for k in ("left", "right", "rear"))
                         + (100 * emap.known_fraction(),)))
                if loc[0] is not None and loc[1] is not None:
                    print("        robot stopped (%+.0f, %+.0f) mm from the target"
                          % (loc[0] - target[0], loc[1] - target[1]))
                s.space.stop()
                robot.set_twist(0.0, 0.0, 0.0)
                truth = ask_truth()             # waits as long as you like
                tof_check(b)
                s.space.start()
                if truth:
                    print("        vs ruler: localiser (%s, %s)  dead reckoning (%+.0f, %+.0f) mm"
                          % (fmt(None if loc[0] is None else loc[0] - truth[0]),
                             fmt(None if loc[1] is None else loc[1] - truth[1]),
                             dr[0] - truth[0], dr[1] - truth[1]))
                stops.append(dict(name=b, kind="arrive", target=target, dr=list(dr), snap=list(sn),
                                  loc=loc, psi=r["psi"], truth=truth, tof=r.get("tof"), scans=cur["scans"]))
                for i_ in (0, 1):
                    if loc[i_] is not None:
                        sn[i_] = loc[i_]
                if aim_north(r, b):
                    relook(b)
        except cs.OperatorStop:
            print("\n  stopped by the operator")
        except cs.StopRun as e:
            print("\n  stopped: %s" % e)
        finally:
            robot.set_twist(0.0, 0.0, 0.0)
            s.space.stop()
    finally:
        # save first: 21 Oct tags1 lost its map — the I2C bus hung while the run
        # waited at a prompt, robot.close() then never returned, and the map was
        # saved after it
        save_run()
        try:
            robot.set_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        if cam_box["cam"] is not None:
            try:
                cam_box["cam"].stop()
            except Exception:
                pass
        import threading as _th
        closer = _th.Thread(target=lambda: robot.close(), daemon=True)
        closer.start()
        closer.join(5.0)
        if closer.is_alive():
            print("  (robot.close() didn't return in 5 s — I2C bus stuck? power-cycle before the next run)")
        log.close()
        if self_hits["n"]:
            print("  LiDAR self-hits blanked for the drive checks: %d scans had points "
                  "< %.0f mm at the sides" % (self_hits["n"], SELF_SIDE_MM))

    # ---------------------------------------------------------------- summary
    arr = [st for st in stops if st["kind"] == "arrive"]
    if arr:
        print("\n  SUMMARY")
        print("  %-5s %16s %16s %14s %16s" % ("stop", "DR - localiser", "stop - target",
                                              "loc - ruler", "DR - ruler"))
        for st in arr:
            lx, ly = st["loc"]
            t = st.get("truth")
            print("  %-5s %16s %16s %14s %16s" % (
                st["name"],
                "-" if lx is None or ly is None else "(%+4.0f, %+4.0f)" % (st["dr"][0] - lx, st["dr"][1] - ly),
                "-" if lx is None or ly is None else "(%+4.0f, %+4.0f)" % (lx - st["target"][0], ly - st["target"][1]),
                "-" if not t or lx is None or ly is None else "(%+3.0f, %+3.0f)" % (lx - t[0], ly - t[1]),
                "-" if not t else "(%+4.0f, %+4.0f)" % (st["dr"][0] - t[0], st["dr"][1] - t[1])))
        print("  DR = dead reckoning (encoders only, never corrected).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
