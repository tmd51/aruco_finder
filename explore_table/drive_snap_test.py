#!/usr/bin/env python3
"""
drive_snap_test.py — drive between the taped spots, localise at each stop
==========================================================================
The robot starts on one of the taped spots from the grid-snap run, then drives
itself spot to spot (North-facing straight and strafe moves, routed around the
walls in test_table_walls.json with a safety margin). At every stop it:
  1. works out where it is from one LiDAR look (perimeter + 7 in grid only,
     the same localiser as grid_snap_test.py — the wall file is used ONLY for
     routing, never for localising), and
  2. lets you type a ruler check (r<in> w<in>) or press Enter to skip.

Two position estimates are tracked side by side:
  dead reckoning   encoders only, never corrected — shows how drift builds
  snapped          reset to the localiser's answer at every stop; this is the
                   one the robot plans its next moves from
So each stop reports: how far dead reckoning has drifted, what the localiser
says, and (if you measure) how far each is from the truth.

    cd ~/aruco_finder/explore_table && source ../venv/bin/activate
    python3 drive_snap_test.py --label drive1
    python3 drive_snap_test.py --label drive1 --order 1,P2,P4,P5,P6,P8,P3,1 --duty 0.30
    python3 drive_snap_test.py --plan-only          # print the routes, no robot

SPACE BAR stops the robot. Saved to ~/aruco_data/explore_table/drivesnap_<label>_<stamp>/.
"""

import argparse
import heapq
import json
import re
import math
import os
import statistics
import sys
import time

VERSION = "drive-snap-test-v7"   # v7: ToF walls feed the localiser; gated to +-50 mm of the encoders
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
    ap.add_argument("--margin-mm", type=float, default=35.0,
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
    return ap.parse_args()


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

def fmt(v, f="%+.0f"):
    return "-" if v is None else f % v


def main():
    args = parse_args()
    sys.path.insert(0, args.cs_dir)
    sys.path.insert(0, HERE)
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
    print("  drive_snap_test.py   [%s]" % VERSION)
    print("  (v7: LiDAR + ToF walls; localiser can only correct the encoders by up to --window-mm)")
    print("  spots from %s" % spots_path)
    print("  routing walls %s (margin %.0f mm) — NOT used for localising" % (args.walls, args.margin_mm))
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
        print("\n  Some legs have no route — try a smaller --margin-mm or a different --order.")
        if not args.plan_only:
            return 2
    if args.plan_only:
        return 0

    import circle_survey as cs
    import wall_peek_test as wp
    cs.load_geometry()

    class Cfg:
        pass
    ns = argparse.Namespace(**gdata["cfg_args"])
    cfg = gs.make_cfg(ns, args.lidar_bias_mm, args.rear_mm, args.half_width_mm)
    gs_W = cfg["W"]

    stamp = time.strftime("%Y%m%d_%H%M%S")
    label = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.label)
    outdir = os.path.join(args.data_dir, "drivesnap_%s_%s" % (label, stamp))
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
    msgs.clock = robot.clock
    stops, s = [], None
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

        def tof_faces(n=7):
            """Walls the ToFs see, as localiser faces. 18 Oct drive5 log: rear ToF
            put P4 at y ~1090 (ruler 1096) while the LiDAR-only localiser said 1001
            — the LiDAR can't see behind the robot. ToFs agreed with the ruler to
            ~5 mm at every stop (corrected readings, TOF_BIAS already removed)."""
            vals = {"left": [], "right": [], "rear": []}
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

        def look(prior):
            s.wait(args.settle)
            scans = gs.collect(RawView, args.scans)
            tof = tof_faces()
            r = gs.localise(gs.scan_to_robot(scans, cfg), prior, cfg, window=args.window_mm,
                            extra_ns=tof["ns"], extra_ew=tof["ew"])
            r["tof"] = tof["raw"]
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

        def ask_truth():
            a = input("  ruler check: r<in> w<in>, or Enter to skip: ").strip().lower()
            if not a:
                return None
            try:
                vals = {k: float(v) for k, v in
                        re.findall(r"([rw])\s*([-+]?\d+(?:\.\d+)?)", a)}   # "r17.2 w 38.5" ok
                return (vals["w"] * IN + args.half_width_mm, vals["r"] * IN + args.rear_mm)
            except (KeyError, ValueError, IndexError):
                print("  (couldn't read that — skipped)")
                return None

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

        s.space.start()
        try:
            for i, (a, b) in enumerate(zip(order, order[1:])):
                target = spots[b]
                mv, why = router.route((sn[0], sn[1]), target)
                if mv is None:
                    # stopped a little close to a wall (18 Oct drive4: 25 mm from the
                    # y35 wall vs a 35 mm margin) — the localiser saw where that wall
                    # really is, so accept a smaller margin rather than give up
                    keep = router.margin
                    for m_ in (25.0, 15.0, 8.0):
                        router.margin = m_
                        mv, why2 = router.route((sn[0], sn[1]), target)
                        if mv is not None:
                            print("  (margin reduced to %.0f mm for this leg: %s)" % (m_, why))
                            break
                    router.margin = keep
                if mv is None:
                    print("\n  %s > %s: no route from the snapped position (%s) — stopping" % (a, b, why))
                    break
                print("\n  LEG %d  %s > %s : %s" % (i + 1, a, b,
                                                     "  ".join("%s %.1f in" % (k, mm / IN) for k, mm in mv)))
                for key, mm in mv:
                    base = list(robot.enc())
                    seg = s.drive(cs.Move(key, mm, None, None, [], None, "%s>%s" % (a, b)),
                                  args.duty, "out", "drive snap", record=False)
                    end = list(robot.enc())
                    f_mm = cs.forward_counts(end, base) / cs.COUNTS_PER_MM_FWD
                    l_mm = cs.lateral_counts(end, base) / cs.COUNTS_PER_MM_LAT
                    dr[0] += -l_mm
                    dr[1] += f_mm
                    sn[0] += -l_mm             # measured, not planned (v6)
                    sn[1] += f_mm
                    print("    %s %4.0f mm  encoders: fwd %+5.0f  left %+5.0f   %.1f s"
                          % (key, mm, f_mm, l_mm, seg.get("time_s", 0.0)))
                r, scans = look(tuple(sn))
                loc = (r["x"], r["y"])
                print("  at %s: target (%.0f, %.0f)  dead-reckoned (%.0f, %.0f)  localiser (%s, %s)  heading %+.1f"
                      % (b, target[0], target[1], dr[0], dr[1], fmt(loc[0], "%.0f"), fmt(loc[1], "%.0f"), r["psi"]))
                print("        ToF (mm, corrected): left %s  right %s  rear %s"
                      % tuple(fmt(r["tof"].get(k), "%.0f") for k in ("left", "right", "rear")))
                if loc[0] is not None and loc[1] is not None:
                    print("        dead reckoning differs from the localiser by (%+.0f, %+.0f) mm; "
                          "robot stopped (%+.0f, %+.0f) mm from the target"
                          % (dr[0] - loc[0], dr[1] - loc[1], loc[0] - target[0], loc[1] - target[1]))
                s.space.stop()
                truth = ask_truth()
                s.space.start()
                if truth:
                    print("        vs ruler: localiser (%s, %s)  dead reckoning (%+.0f, %+.0f) mm"
                          % (fmt(None if loc[0] is None else loc[0] - truth[0]),
                             fmt(None if loc[1] is None else loc[1] - truth[1]),
                             dr[0] - truth[0], dr[1] - truth[1]))
                stops.append(dict(name=b, kind="arrive", target=target, dr=list(dr), snap=list(sn),
                                  loc=loc, psi=r["psi"], truth=truth, scans=scans))
                if loc[0] is not None:
                    sn[0] = loc[0]
                if loc[1] is not None:
                    sn[1] = loc[1]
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
        try:
            robot.set_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        try:
            robot.close()
        except Exception:
            pass
        log.close()
        with open(os.path.join(outdir, "drivesnap.json"), "w") as fh:
            json.dump(dict(version=VERSION, spots_file=spots_path, order=order, args=vars(args),
                           cfg_args=gdata["cfg_args"], stops=stops), fh, default=str)
        print("\n  saved: %s" % os.path.join(outdir, "drivesnap.json"))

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
