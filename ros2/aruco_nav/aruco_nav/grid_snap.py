#!/usr/bin/env python3
"""
grid_snap_test.py — test the grid-snap localiser at hand-measured spots
=========================================================================
The robot works out where it is from ONE stationary LiDAR look, using only
  - the table's perimeter (inside faces at x = 0 and W, y = 0 and L), and
  - the 7 in grid rule (every internal wall sits on a grid line, centred on it)
It does NOT read the test table's wall file, so it behaves as on an unknown
table. To mimic odometry drift it is also started from deliberately wrong
guesses (up to ~3 in off) and must snap back to the same answer.

Frame: (0,0) = inside corner of the SW perimeter walls, x East, y North, mm.
Robot position = wheel centre. Robot faces North for these tests.

For each spot you type two ruler measurements (inches):
  rear  = robot's rear face to the South wall
  left  = robot's left side to the West wall

    cd ~/aruco_finder/explore_table && source ../venv/bin/activate
    python3 grid_snap_test.py --label spots1
    python3 grid_snap_test.py --replay ~/aruco_data/explore_table/gridsnap_spots1_<stamp>/gridsnap.json

At each prompt:  r<in> w<in>  (e.g. r12.5 w20)  then Enter on an empty line
to look;  q to finish. A spot name is optional: n<name>.

Saved: ~/aruco_data/explore_table/gridsnap_<label>_<stamp>/gridsnap.json
(raw LiDAR scans included, so the localiser can be re-run offline: --replay).
"""

import argparse
import json
import math
import os
import statistics
import sys
import time

VERSION = "grid-snap-test-v5"   # v5: localise() takes extra (ToF) faces
IN = 25.4
HOME = os.path.expanduser("~")
DEF_CS_DIR = os.path.join(HOME, "aruco_finder", "oct24 competition")
DEF_DATA = os.path.join(HOME, "aruco_data", "explore_table")

TABLES = {"test": (46.6, 93.0), "competition": (48.0, 96.0)}


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="spots")
    ap.add_argument("--table", choices=sorted(TABLES), default="test")
    ap.add_argument("--table-w-in", type=float, default=None, help="override inside width (E-W)")
    ap.add_argument("--table-l-in", type=float, default=None, help="override inside length (N-S)")
    ap.add_argument("--grid-in", type=float, default=7.0)
    ap.add_argument("--wall-in", type=float, default=0.5, help="internal wall thickness, in")
    ap.add_argument("--lidar-fwd-in", type=float, default=3.25,
                    help="LiDAR centre ahead of the wheel centre, in")
    ap.add_argument("--lidar-left", type=float, default=90.0, choices=(90.0, 270.0),
                    help="LiDAR angle that points LEFT (forward is 180)")
    ap.add_argument("--lidar-bias-mm", type=float, default=10.0,
                    help="added to every LiDAR distance (18 Oct fit: 10 mm makes the West and "
                         "East perimeter agree; robot_geometry.json says 21)")
    ap.add_argument("--min-mm", type=float, default=60.0)
    ap.add_argument("--max-mm", type=float, default=1000.0,
                    help="ignore LiDAR points further than this (reliable to ~800 mm)")
    ap.add_argument("--scans", type=int, default=15, help="LiDAR scans per look")
    ap.add_argument("--rear-mm", type=float, default=95.25,
                    help="wheel centre to the point the 'rear' measurement is taken from "
                         "(18 Oct: rear face to LiDAR centre 7.0 in measured, LiDAR 3.25 in ahead "
                         "of the wheel centre -> 3.75 in = 95.25 mm)")
    ap.add_argument("--half-width-mm", type=float, default=57.2,
                    help="centreline to the point the 'left' measurement is taken from "
                         "(18 Oct: Tom measures to the side ToF face, 2.25 in = 57.2 mm)")
    ap.add_argument("--side-tof-mm", type=float, default=57.2,
                    help="side ToF face out from the centreline (measured 2.25 in)")
    ap.add_argument("--replay", default=None, help="re-run the localiser on a saved gridsnap.json")
    ap.add_argument("--cs-dir", default=DEF_CS_DIR)
    ap.add_argument("--data-dir", default=DEF_DATA)
    ap.add_argument("--pico-port", default="/dev/ttyACM0")
    return ap.parse_args()


# ============================================================================
# the localiser (pure functions — also used offline by --replay)
# ============================================================================

def make_cfg(args, bias, rear, half_w):
    W, L = TABLES[args.table]
    W = args.table_w_in if args.table_w_in else W
    L = args.table_l_in if args.table_l_in else L
    g = args.grid_in
    lines_x = [k * g * IN for k in range(1, 100) if k * g < W - 0.01]
    lines_y = [k * g * IN for k in range(1, 100) if k * g < L - 0.01]
    return dict(W=W * IN, L=L * IN, lines_x=lines_x, lines_y=lines_y, wall=args.wall_in * IN,
                lidar_fwd=args.lidar_fwd_in * IN, lidar_left=args.lidar_left, bias=bias,
                min_mm=args.min_mm, max_mm=args.max_mm, rear=rear, half_w=half_w,
                grid=g * IN)


def scan_to_robot(scans, cfg):
    """Raw scans [[ [angle, dist], ...], ...] -> per scan, robot-frame points
    (x fwd, y left, range) in angle order, mm."""
    out = []
    for sc in scans:
        pts = []
        for a, d in sorted(sc):
            if not d:
                continue
            d = d + cfg["bias"]
            if d < cfg["min_mm"] or d > cfg["max_mm"]:
                continue
            th = math.radians(180.0 - a) if cfg["lidar_left"] == 90.0 else math.radians(a - 180.0)
            x, y = cfg["lidar_fwd"] + d * math.cos(th), d * math.sin(th)
            # the LiDAR also sees parts of the robot (~55 mm away, 18 Oct): drop
            # anything inside the robot's own outline plus a margin
            if -cfg["rear"] - 15 < x < cfg["lidar_fwd"] + 75 and abs(y) < 100.0:      # body half width 75 + margin
                continue
            pts.append((x, y, d))
        out.append(pts)
    return out


def to_world_rel(pts, psi_deg):
    """Robot-frame points -> (east, north) offsets from the robot, for a robot
    facing North turned psi degrees to the LEFT (counter-clockwise)."""
    s, c = math.sin(math.radians(psi_deg)), math.cos(math.radians(psi_deg))
    out = []
    for x, y in pts:
        # forward = (-s, c), left = (-c, -s) in (E, N)
        out.append((-s * x - c * y, c * x - s * y))
    return out


def _hist(vals, bin_mm):
    h = {}
    for v in vals:
        k = int(math.floor(v / bin_mm))
        h[k] = h.get(k, 0) + 1
    return h


def find_heading(pts, span=8.0, step=0.1, bin_mm=4.0):
    """The rotation that makes the walls line up with the axes best."""
    def score(psi):
        rel = to_world_rel(pts, psi)
        he = _hist([e for e, n in rel], bin_mm)
        hn = _hist([n for e, n in rel], bin_mm)
        return sum(v * v for v in he.values()) + sum(v * v for v in hn.values())
    best = max((score(p * step), p * step) for p in range(int(-span / step), int(span / step) + 1))
    psi0 = best[1]
    fine = max((score(psi0 + k * 0.02), psi0 + k * 0.02) for k in range(-6, 7))
    return fine[1]


def _split(run, out, max_dev=8.0, min_len=50.0, min_pts=5):
    """Recursive split of an ordered run of (e, n) points into straight segments."""
    if len(run) < min_pts:
        return
    (e0, n0), (e1, n1) = run[0], run[-1]
    L = math.hypot(e1 - e0, n1 - n0)
    if L < 1e-6:
        return
    ux, uy = (e1 - e0) / L, (n1 - n0) / L
    devs = [abs((e - e0) * uy - (n - n0) * ux) for e, n in run]
    k = max(range(len(run)), key=lambda i: devs[i])
    if devs[k] > max_dev:
        _split(run[:k + 1], out, max_dev, min_len, min_pts)
        _split(run[k:], out, max_dev, min_len, min_pts)
    elif L >= min_len:
        out.append(run)


def scan_segments(scan_rel, scan_rng):
    """Straight segments in one ordered scan: break where neighbours are far apart."""
    segs, run = [], []
    prev = None
    for (e, n), d in zip(scan_rel, scan_rng):
        if prev is not None:
            gap = math.hypot(e - prev[0], n - prev[1])
            # the LD19 data arrives in 12-point chunks with gaps between them
            # (18 Oct), so bridge gaps up to ~20% of the range; corners and
            # different walls are still separated by the straightness split
            if gap > max(60.0, 0.20 * d):
                _split(run, segs)
                run = []
        run.append((e, n))
        prev = (e, n)
    _split(run, segs)
    return segs


def find_faces(scans_rel, scans_rng, axis, ang_tol=5.0, clus=8.0):
    """Wall faces perpendicular to `axis` (0 = N-S walls, seen as constant east;
    1 = E-W walls, constant north), from straight segments in every scan,
    clustered across scans. Returns [(offset_mm, n_segments, extent_mm)]."""
    found = []
    for rel, rng in zip(scans_rel, scans_rng):
        for seg in scan_segments(rel, rng):
            de = seg[-1][0] - seg[0][0]
            dn = seg[-1][1] - seg[0][1]
            ang = math.degrees(math.atan2(abs(de), abs(dn)))     # 0 = runs N-S
            if axis == 0 and ang <= ang_tol:
                found.append((statistics.median(p[0] for p in seg), abs(dn)))
            elif axis == 1 and ang >= 90.0 - ang_tol:
                found.append((statistics.median(p[1] for p in seg), abs(de)))
    found.sort()
    clusters = []
    for off, ext in found:
        if clusters and off - clusters[-1][-1][0] <= clus:
            clusters[-1].append((off, ext))
        else:
            clusters.append([(off, ext)])
    nsc = max(1, len(scans_rel))
    faces = []
    for c in clusters:
        if len(c) < max(3, nsc // 3):        # seen in at least a third of the scans
            continue
        faces.append((statistics.median(o for o, _ in c), len(c), max(x for _, x in c)))
    return faces


def axis_candidates(off, size, lines, wall):
    """Where the robot could be on this axis, given a face seen at `off` (mm,
    + = east/north of the robot). Each candidate: (pos, label, is_perimeter)."""
    out = []
    if off > 0:     # face is ahead of the robot on this axis: its near side
        out.append((size - off, "far perimeter", True))
        for g in lines:
            out.append((g - wall / 2 - off, "line %.0f in (near face)" % (g / IN), False))
    else:
        out.append((-off, "zero perimeter", True))
        for g in lines:
            out.append((g + wall / 2 - off, "line %.0f in (near face)" % (g / IN), False))
    return out


def snap_axis(faces, prior, size, lines, wall, window, tol=12.0):
    """Pick the position on one axis that the most faces agree on, within
    `window` of the prior. Returns dict or None when no face fits."""
    cands = []
    for i, (off, n, ext) in enumerate(faces):
        for pos, lab, per in axis_candidates(off, size, lines, wall):
            if abs(pos - prior) <= window:
                cands.append((pos, i, lab, per, n))
    if not cands:
        return None
    # the perimeter is exact (table size); internal walls can sit off their grid
    # line (18 Oct: ~25 mm on the test table). If a perimeter face fits, use the
    # perimeter alone for the fine position.
    per_c = [c for c in cands if c[3] and faces[c[1]][1] >= 3]
    if per_c:
        sel = {}
        for c in per_c:                       # one candidate per face, nearest the prior
            if c[1] not in sel or abs(c[0] - prior) < abs(sel[c[1]][0] - prior):
                sel[c[1]] = c
        tot = sum(c[4] for c in sel.values())
        pos = sum(c[0] * c[4] for c in sel.values()) / tot
        used = [dict(face_mm=round(faces[i][0], 1), as_=c[2], pos=round(c[0], 1),
                     resid=round(c[0] - pos, 1)) for i, c in sel.items()]
        return dict(pos=pos, used=used, n_faces=len(faces), perimeter=True)
    best = None
    for pos, i, lab, per, n in cands:
        match = {}
        for p2, i2, l2, per2, n2 in cands:
            if abs(p2 - pos) <= tol and (i2 not in match or abs(p2 - pos) < abs(match[i2][0] - pos)):
                match[i2] = (p2, l2, per2, n2)
        # weight by how often each face was seen (perimeter counts double),
        # minus the faces this position leaves unexplained (18 Oct: a stray or
        # off-grid face must not outvote the perimeter)
        weight = sum(m[3] * (2.0 if m[2] else 1.0) for m in match.values())
        weight -= 0.5 * sum(f[1] for j, f in enumerate(faces)
                            if j not in match and any(c[1] == j for c in cands))
        key = (weight, -abs(pos - prior))
        if best is None or key > best[0]:
            best = (key, match)
    match = best[1]
    wts = [(m[0], m[3] * (2.0 if m[2] else 1.0)) for m in match.values()]
    pos = sum(p * w for p, w in wts) / sum(w for p, w in wts)
    used = [dict(face_mm=round(faces[i][0], 1), as_=m[1], pos=round(m[0], 1),
                 resid=round(m[0] - pos, 1)) for i, m in match.items()]
    return dict(pos=pos, used=used, n_faces=len(faces), perimeter=False)


def localise(scans, prior, cfg, window=None, extra_ns=(), extra_ew=()):
    """scans = scan_to_robot() output; prior = (x, y) mm. Returns dict(x, y, psi, ...).
    extra_ns / extra_ew: more faces [(offset_mm, weight, extent)] from other
    sensors (the ToFs see the walls behind and beside the robot, which the
    LiDAR's rear arc misses)."""
    window = window if window is not None else cfg["grid"] / 2 - 1.0
    flat = [(x, y) for sc in scans for x, y, d in sc]
    psi = find_heading(flat)
    srel = [to_world_rel([(x, y) for x, y, d in sc], psi) for sc in scans]
    srng = [[d for x, y, d in sc] for sc in scans]
    fe = find_faces(srel, srng, 0) + list(extra_ns)
    fn = find_faces(srel, srng, 1) + list(extra_ew)
    pts = flat
    sx = snap_axis(fe, prior[0], cfg["W"], cfg["lines_x"], cfg["wall"], window)
    sy = snap_axis(fn, prior[1], cfg["L"], cfg["lines_y"], cfg["wall"], window)
    return dict(psi=psi, faces_ns=fe, faces_ew=fn, sx=sx, sy=sy,
                x=sx["pos"] if sx else None, y=sy["pos"] if sy else None, n_pts=len(flat))


PRIOR_OFFSETS = [(0, 0), (60, 60), (-60, 40), (75, -75), (-85, -50), (40, -85)]


def evaluate(spot, cfg):
    pts = scan_to_robot(spot["scans"], cfg)
    tx = spot["left_in"] * IN + cfg["half_w"]
    ty = spot["rear_in"] * IN + cfg["rear"]
    res = localise(pts, (tx, ty), cfg)
    robust = []
    for dx, dy in PRIOR_OFFSETS[1:]:
        r = localise(pts, (tx + dx, ty + dy), cfg)
        ok = (r["x"] is not None and res["x"] is not None and abs(r["x"] - res["x"]) < 15
              and r["y"] is not None and res["y"] is not None and abs(r["y"] - res["y"]) < 15)
        robust.append(dict(offset=(dx, dy), ok=ok, x=r["x"], y=r["y"]))
    return dict(truth=(tx, ty), res=res, robust=robust)


def fmt(v, f="%+.0f"):
    return "-" if v is None else f % v


def report_spot(name, ev, cfg, verbose=True):
    tx, ty = ev["truth"]
    r = ev["res"]
    ex = None if r["x"] is None else r["x"] - tx
    ey = None if r["y"] is None else r["y"] - ty
    nrob = sum(1 for q in ev["robust"] if q["ok"])
    print("  %-8s truth (%5.0f, %5.0f) mm  found (%s, %s)  err x %s  y %s mm  heading %+.1f deg"
          "  | drifted guesses snapped back %d/%d"
          % (name, tx, ty, fmt(r["x"], "%5.0f"), fmt(r["y"], "%5.0f"), fmt(ex), fmt(ey),
             r["psi"], nrob, len(ev["robust"])))
    if verbose:
        for lab, s, faces in (("x", r["sx"], r["faces_ns"]), ("y", r["sy"], r["faces_ew"])):
            if s is None:
                print("           %s: no usable wall (%d faces seen) — kept the guess" % (lab, len(faces)))
            else:
                print("           %s: " % lab + "; ".join("face %+.0f mm = %s (resid %+.0f)"
                                                       % (u["face_mm"], u["as_"], u["resid"])
                                                       for u in s["used"])
                      + ("   [%d faces seen]" % s["n_faces"]))
    return ex, ey, nrob


def summary(rows):
    exs = [r[0] for r in rows if r[0] is not None]
    eys = [r[1] for r in rows if r[1] is not None]
    print("\n  SUMMARY over %d spots" % len(rows))
    if exs:
        print("    x error: mean %+.1f  spread %.1f  worst %+.0f mm" % (
            statistics.mean(exs), statistics.pstdev(exs), max(exs, key=abs)))
    if eys:
        print("    y error: mean %+.1f  spread %.1f  worst %+.0f mm" % (
            statistics.mean(eys), statistics.pstdev(eys), max(eys, key=abs)))
    print("    drifted guesses that snapped back: %d/%d"
          % (sum(r[2] for r in rows), sum(len(PRIOR_OFFSETS) - 1 for r in rows)))
    print("    (a mean error the same at every spot = a measuring/offset constant;"
          " spread = the localiser's real accuracy)")


# ============================================================================
# robot
# ============================================================================

def collect(robot, n, timeout=6.0):
    scans, last = [], None
    t_end = time.monotonic() + timeout
    while len(scans) < n and time.monotonic() < t_end:
        st = robot.lidar_state()
        if st and st.get("scan") and st.get("timestamp") != last:
            last = st.get("timestamp")
            scans.append([[float(p["angle"]), float(p["distance"] or 0)] for p in st["scan"]])
        time.sleep(0.02)
    return scans


def handedness_check(robot, scans, cfg, side_tof):
    """Compare the left ToF with LiDAR 90 and 270 (both bias-corrected)."""
    t = robot.tof_state()
    lt = t.get("left")
    if lt is None or not (15 <= lt <= 300):
        return "left ToF out of range — handedness not checked"
    lt = lt - TOF_BIAS
    want = lt + side_tof

    def at(ang):
        v = []
        for sc in scans:
            for a, d in sc:
                if d and abs(((a - ang + 180) % 360) - 180) <= 5:
                    v.append(d + cfg["bias"])
        return statistics.median(v) if v else None
    a90, a270 = at(90.0), at(270.0)
    good = 90.0 if (a90 is not None and (a270 is None or abs(a90 - want) < abs(a270 - want))) else 270.0
    flag = "" if good == cfg["lidar_left"] else "   <-- DISAGREES with --lidar-left %.0f" % cfg["lidar_left"]
    return ("left ToF says the wall is %.0f mm from the centreline; LiDAR 90: %s, 270: %s -> left = %.0f%s"
            % (want, fmt(a90, "%.0f"), fmt(a270, "%.0f"), good, flag))


TOF_BIAS = 0.0


def main():
    global TOF_BIAS
    args = parse_args()
    sys.path.insert(0, args.cs_dir)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

    if args.replay:
        with open(args.replay) as fh:
            data = json.load(fh)
        c = data["cfg_args"]
        for k, v in vars(args).items():           # command-line overrides win
            if k in c and v is not None and k not in ("replay",) and \
                    v != argparse.ArgumentParser().get_default(k):
                c[k] = v
        ns = argparse.Namespace(**{**vars(args), **c})
        cfg = make_cfg(ns, args.lidar_bias_mm if args.lidar_bias_mm is not None else data["bias"],
                       args.rear_mm or data["rear"], args.half_width_mm or data["half_w"])
        if args.lidar_left != 90.0:
            cfg["lidar_left"] = args.lidar_left
        print("  REPLAY %s  (%d spots)  bias %.0f mm, LiDAR left %.0f, wall %.2f in"
              % (args.replay, len(data["spots"]), cfg["bias"], cfg["lidar_left"], cfg["wall"] / IN))
        rows = []
        for sp in data["spots"]:
            rows.append(report_spot(sp["name"], evaluate(sp, cfg), cfg))
        summary(rows)
        return 0

    import circle_survey as cs
    import wall_peek_test as wp
    cs.load_geometry()
    TOF_BIAS = cs.TOF_BIAS
    bias = args.lidar_bias_mm if args.lidar_bias_mm is not None else cs.LIDAR_BIAS
    rear = args.rear_mm if args.rear_mm is not None else cs.BODY_REAR
    half_w = args.half_width_mm if args.half_width_mm is not None else cs.HALF_W
    cfg = make_cfg(args, bias, rear, half_w)

    print("=" * 76)
    print("  grid_snap_test.py   [%s]" % VERSION)
    print("  table %s: %.1f x %.1f in inside, grid %.0f in at wall centres, walls %.2f in"
          % (args.table, cfg["W"] / IN, cfg["L"] / IN, args.grid_in, args.wall_in))
    print("  LiDAR %.2f in ahead of the wheel centre, left = %.0f deg, +%.0f mm bias"
          % (args.lidar_fwd_in, cfg["lidar_left"], bias))
    print("  robot: rear face %.1f mm behind the wheel centre, left side %.1f mm from it"
          % (rear, half_w))
    print("=" * 76)

    stamp = time.strftime("%Y%m%d_%H%M%S")
    label = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.label)
    outdir = os.path.join(args.data_dir, "gridsnap_%s_%s" % (label, stamp))
    os.makedirs(outdir, exist_ok=True)

    print("\n  PREFLIGHT")
    if not wp.pico_ready(args.pico_port):
        return 2
    log = cs.SniffLogger.make(os.path.join(outdir, "log.jsonl"))
    msgs = cs.Messages(log=log)
    robot = cs.RealRobot(log, msgs)          # raw sensors: biases applied here, explicitly
    spots, rows = [], []
    try:
        if robot.lidar is None or not getattr(robot.lidar, "ok", False):
            print("  LiDAR did not start — see above")
            return 2
        print("\n  Robot faces North. Type  r<in> w<in>  (rear face to the South wall, left side"
              "\n  to the West wall), optionally n<name>, then Enter on an empty line to look.")
        rear_in = left_in = None
        name = None
        k = 1
        while True:
            a = input("\n  [spot %s  rear %s in  left %s in]  r<in> w<in> n<name> Enter=look q=finish: "
                      % (name or "P%d" % k, fmt(rear_in, "%.2f"), fmt(left_in, "%.2f"))).strip()
            if a.lower().startswith("q"):
                break
            if a:
                try:
                    for tok in a.replace(",", " ").split():
                        t0, v = tok[0].lower(), tok[1:]
                        if t0 == "r":
                            rear_in = float(v)
                        elif t0 == "w":
                            left_in = float(v)
                        elif t0 == "n":
                            name = v
                        else:
                            raise ValueError
                except ValueError:
                    print("  e.g.  r12.5 w20   or   n_pocket r40 w8.5")
                continue
            if rear_in is None or left_in is None:
                print("  set both first, e.g. r12.5 w20")
                continue
            scans = collect(robot, args.scans)
            if not scans:
                print("  no LiDAR scans — is it spinning?")
                continue
            sp = dict(name=name or "P%d" % k, rear_in=rear_in, left_in=left_in, scans=scans,
                      handed=handedness_check(robot, scans, cfg, args.side_tof_mm),
                      tof=robot.tof_state())
            print("  %d scans, %d points.  %s" % (len(scans), sum(len(s) for s in scans), sp["handed"]))
            rows.append(report_spot(sp["name"], evaluate(sp, cfg), cfg))
            spots.append(sp)
            k += 1
            name = None
    finally:
        try:
            robot.close()
        except Exception:
            pass
        log.close()
        if spots:
            with open(os.path.join(outdir, "gridsnap.json"), "w") as fh:
                json.dump(dict(version=VERSION, stamp=stamp, bias=bias, rear=rear, half_w=half_w,
                               cfg_args=dict(table=args.table, table_w_in=args.table_w_in,
                                             table_l_in=args.table_l_in, grid_in=args.grid_in,
                                             wall_in=args.wall_in, lidar_fwd_in=args.lidar_fwd_in,
                                             lidar_left=args.lidar_left, min_mm=args.min_mm,
                                             max_mm=args.max_mm),
                               spots=spots), fh, default=str)
            print("\n  saved: %s" % os.path.join(outdir, "gridsnap.json"))
    if rows:
        summary(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
