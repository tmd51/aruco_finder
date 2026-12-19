#!/usr/bin/env python3
"""map_drive_sim.py — drive a list of spots in the simulator using ONLY the
robot's own map (edge_mapper), never the wall file. The wall file is the
simulator's hidden truth.

    python3 map_drive_sim.py --order 1,P2,P3,P4,P5,P6,1

Each leg: plan on the map -> cut where the route enters unseen floor -> drive
-> look -> add to map -> re-plan, until the spot is reached.
"""
import argparse
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import edge_mapper as em      # noqa: E402
import grid_snap_test as gs   # noqa: E402
import table_sim as ts        # noqa: E402

IN = 25.4
VERSION = "map-drive-sim-v1"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--walls", default=os.path.expanduser("~/aruco_finder/test_table_walls.json"))
    ap.add_argument("--spots", required=True, help="gridsnap.json (spot positions)")
    ap.add_argument("--order", default="1,P2,P3,P4,P5,P6,1")
    ap.add_argument("--margin-mm", type=float, default=35.0)
    ap.add_argument("--unknown-cost", type=float, default=4.0)
    ap.add_argument("--pos-noise", type=float, default=8.0, help="arrival error sd, mm")
    ap.add_argument("--max-looks", type=int, default=10, help="re-plans per leg")
    ap.add_argument("--out", default="map_drive_sim.png")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    rnd = random.Random(args.seed)

    table = ts.Table(args.walls)
    d = json.load(open(args.spots))
    ca = argparse.Namespace(**d["cfg_args"])
    cfg = gs.make_cfg(ca, 10.0, 95.25, 57.2)
    spots = {sp["name"]: (sp["left_in"] * IN + 57.2, sp["rear_in"] * IN + 95.25) for sp in d["spots"]}
    order = args.order.split(",")

    m = em.EdgeMap(cfg["W"], cfg["L"])
    pose = (spots[order[0]][0], spots[order[0]][1], 0.0)
    trail = [pose[:2]]
    looks = 0
    crashes = []
    dist = 0.0

    def look(p):
        nonlocal looks
        sc = table.scan(p, cfg, seed=rnd.random())
        m.add_look(sc, p, cfg, tof=table.tof(p, cfg))
        looks += 1

    look(pose)
    for a, b in zip(order, order[1:]):
        goal = spots[b]
        print("\n  %s > %s" % (a, b))
        for k in range(args.max_looks):
            r = em.MapRouter(m, args.margin_mm, args.unknown_cost)
            mv, why, used = r.route_fallback(pose[:2], goal)
            if mv is not None and used < args.margin_mm:
                print("    (margin %.0f mm for this hop)" % used)
            if mv is None:
                print("    no route: %s" % why)
                with open(os.path.splitext(args.out)[0] + "_fail.json", "w") as fh:
                    json.dump(dict(map=m.to_json(), start=pose, goal=goal), fh)
                if why.startswith("start"):
                    b = em.body_box(pose[0], pose[1], pose[0], pose[1])
                    for rr in m.wall_rects():
                        if b[0] < rr[2] and b[2] > rr[0] and b[1] < rr[3] and b[3] > rr[1]:
                            print("      overlaps mapped wall %s" % [round(v) for v in rr])
                    print("      true collision: %s" % table.collides(b))
                    for mg in (0.0, 8.0):
                        print("      blocked at margin %.0f: %s" % (mg, m.blocked(b, mg, unknown_blocks=False)))
                    i0, j0 = m.ij(b[0], b[1]); i1, j1 = m.ij(b[2], b[3])
                    for jj in range(j0, j1 + 1):
                        for ii in range(i0, i1 + 1):
                            h, f = m.hit[jj][ii], m.free[jj][ii]
                            if h >= 2 and h >= 0.25 * (h + f) and not m.stood[jj][ii]:
                                print("      hit cell", ii * 20, jj * 20, h, f)
                break
            nb = len(m.blockers)
            drive, complete = r.cut_at_unknown(pose[:2], mv)
            drive2, c2 = r.cut_before_tight(pose[:2], drive)
            if not c2:
                drive, complete = drive2, False
            drive = [(q, mm) for q, mm in drive if mm >= 15.0]
            print("    plan %-40s -> drive %-30s %s" % (
                " ".join("%s%.1f" % (q, mm / IN) for q, mm in mv),
                " ".join("%s%.1f" % (q, mm / IN) for q, mm in drive) or "-",
                "" if complete else "(then look again)"))
            if not drive and not complete:
                if len(m.blockers) > nb:
                    print("    runs into something seen — planning round it")
                    continue
                print("    stuck at the edge of the map")
                break
            x, y = pose[:2]
            if os.environ.get("SIM_DUMP"):
                with open(os.environ["SIM_DUMP"] + "_%s%s_%d.json" % (a, b, k), "w") as fh:
                    json.dump(dict(map=m.to_json(), pose=pose, drive=drive, plan=mv), fh)
            for q, mm in drive:
                dx, dy = em.DELTA[q]
                nx, ny = x + dx * mm, y + dy * mm
                if table.collides(em.body_box(x, y, nx, ny)):
                    crashes.append((a, b, q, round(x), round(y)))
                    print("    !!! CRASH on %s %.0f mm from (%.0f, %.0f)" % (q, mm, x, y))
                m.mark_path((x, y), (nx, ny))
                trail.append((nx, ny))
                dist += mm
                x, y = nx, ny
            pose = (x + rnd.gauss(0, args.pos_noise), y + rnd.gauss(0, args.pos_noise), 0.0)
            look(pose)
            if complete:
                break
        print("    at (%.0f, %.0f), goal (%.0f, %.0f)   map known %.0f %%"
              % (pose[0], pose[1], goal[0], goal[1], 100 * m.known_fraction()))
    m.merge_all()
    print("\n  looks %d, driven %.1f m, crashes %d" % (looks, dist / 1000.0, len(crashes)))

    def extra(ax):
        ax.plot([p[0] / IN for p in trail], [p[1] / IN for p in trail], "-", color="#1d3557", lw=1.2)
    m.plot(args.out, table.walls_in, extra=extra,
           title="simulated drive on the robot's own map\nnavy = path, orange = mapped faces, green = hidden truth")
    print("  picture: %s" % args.out)


if __name__ == "__main__":
    main()
