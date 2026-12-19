#!/usr/bin/env python3
"""tag_map.py — turn camera detections into tag positions on the table.

The camera thread (wall_peek_test.Camera) logs every detection with its time,
an encoder snapshot and the tag centre on the floor in the ROBOT frame
(x forward, y left, mm — the floor ray through the tag's centre pixel).
This module keeps a timeline of where the robot was:

  still windows  the robot standing at a look or a peek: pose from the
                 localiser (x, y, heading) — the good sightings
  move windows   a straight move: start pose plus the encoder change since
                 the move began (heading held at the start heading)

and maps each detection to world coordinates (mm, origin = inside SW corner,
x East, y North). A tag's position is the median of its still sightings
within `max_range` (the floor ray gets worse with distance), else of its
moving ones.

Values (Tom, 18 Oct): ID1 = 1, ID2 = 2, ID3 = 5, ID4 = 10.
"""
import json
import math
import statistics

VERSION = "tag-map-v4"   # v4: only IDs 1-4 (23 Oct wide1: a phantom ID17 at the picture edge), at least 2 different pictures; v3   # v3: repeated frames dropped; v2   # v2: encoders interpolated at the picture time (camera delay)
IN = 25.4
VALUES = {1: 1, 2: 2, 3: 5, 4: 10}
VALID_IDS = set(VALUES)     # detections of any other ID are ignored


def to_world(x, y, psi, rx, ry):
    """Robot pose (x, y, psi deg CCW from North) + robot-frame point (rx fwd, ry left)."""
    s, c = math.sin(math.radians(psi)), math.cos(math.radians(psi))
    fwd = (-s, c)
    left = (-c, -s)
    return x + rx * fwd[0] + ry * left[0], y + rx * fwd[1] + ry * left[1]


class TagTrack:
    MIN_PICTURES = 2            # different pictures needed before a tag counts

    def __init__(self, delay=0.2, max_range=900.0, enc_to_mm=None):
        self.delay = delay              # camera frame is this old when it's stamped (17 Oct: ~0.2 s)
        self.max_range = max_range
        self.enc_to_mm = enc_to_mm      # (enc, base) -> (forward_mm, left_mm)
        self.windows = []               # dicts: kind, t0, t1, pose / base, p0, psi, name
        self.frames = []                # [(t, enc, ...)] from the camera thread, for enc_at()

    def add_still(self, t0, t1, x, y, psi, name=""):
        self.windows.append(dict(kind="still", t0=t0, t1=t1, x=x, y=y, psi=psi or 0.0, name=name))

    def add_move(self, t0, t1, base_enc, p0, psi, name=""):
        self.windows.append(dict(kind="move", t0=t0, t1=t1, base=list(base_enc), x=p0[0], y=p0[1],
                                 psi=psi or 0.0, name=name))

    def enc_at(self, t):
        """Encoders at time t, interpolated from the camera thread's frame log
        (each frame is stamped with an encoder snapshot when it ARRIVES — the
        picture itself is ~0.2 s older, so a strafing robot's tag came out
        ~15 mm too far along the strafe: 21 Oct tags1/2, ID3 30 mm east)."""
        fr = self.frames
        if not fr:
            return None
        lo, hi = 0, len(fr) - 1
        if t <= fr[0][0]:
            return fr[0][1]
        if t >= fr[-1][0]:
            return fr[-1][1]
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if fr[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        (t0, e0), (t1, e1) = fr[lo][:2], fr[hi][:2]
        if e0 is None or e1 is None:
            return e0 or e1
        u = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return [a + (b - a) * u for a, b in zip(e0, e1)]

    def pose_at(self, t, enc):
        for w in self.windows:
            if w["t0"] <= t <= w["t1"]:
                if w["kind"] == "still":
                    return w, (w["x"], w["y"], w["psi"])
                if self.frames:
                    enc = self.enc_at(t)
                if enc is None or self.enc_to_mm is None:
                    return None, None
                f_mm, l_mm = self.enc_to_mm(enc, w["base"])
                return w, (w["x"] - l_mm, w["y"] + f_mm, w["psi"])
        return None, None

    def sightings(self, records):
        out = []
        seen = set()
        for r in records:
            # the camera thread re-reads the latest frame faster than new frames
            # arrive (22 Oct tags5: 184 detections, 20 different pictures); a
            # repeat carries a LATER timestamp and encoder reading than the picture
            # it came from, so keep only the first time each picture was seen
            if VALID_IDS and int(r["id"]) not in VALID_IDS:
                continue                    # not one of the course tags: a misread
            key = (r["id"], r.get("px"), r.get("py"), r.get("area"))
            if key in seen:
                continue
            seen.add(key)
            if r.get("x_ray") is None:
                continue
            w, pose = self.pose_at(r["t"] - self.delay, r.get("enc"))
            if pose is None:
                continue
            rng = math.hypot(r["x_ray"], r["y_ray"])
            wx, wy = to_world(pose[0], pose[1], pose[2], r["x_ray"], r["y_ray"])
            out.append(dict(id=int(r["id"]), x=wx, y=wy, kind=w["kind"], range=rng, where=w["name"],
                            t=r["t"]))
        return out

    def estimates(self, records):
        """{id: dict(x, y, n_still, n_move, spread, value, kind)}"""
        by = {}
        for s_ in self.sightings(records):
            by.setdefault(s_["id"], []).append(s_)
        est = {}
        for tid, ss in sorted(by.items()):
            if len(ss) < self.MIN_PICTURES:
                continue                    # one picture is not a tag
            still = [s_ for s_ in ss if s_["kind"] == "still" and s_["range"] <= self.max_range]
            move = [s_ for s_ in ss if s_["kind"] == "move" and s_["range"] <= self.max_range]
            use = still or move or ss
            # nearest views are the most exact: keep the closest half (at least 5)
            use = sorted(use, key=lambda q: q["range"])
            use = use[:max(5, len(use) // 2)]
            xs, ys = [q["x"] for q in use], [q["y"] for q in use]
            mx, my = statistics.median(xs), statistics.median(ys)
            spread = statistics.median([math.hypot(q["x"] - mx, q["y"] - my) for q in use])
            est[tid] = dict(id=tid, value=VALUES.get(tid), x=mx, y=my, n_still=len(still), n_move=len(move),
                            n_all=len(ss), spread=spread, kind="still" if still else ("move" if move else "far"),
                            nearest=use[0]["range"], where=sorted(set(q["where"] for q in use)))
        return est


def report(est, truth=None):
    lines = ["  %-4s %-5s %16s %8s %8s %7s  %s" % ("ID", "value", "position (in)", "still", "moving",
                                                   "spread", "vs tape (mm)")]
    for tid, e in sorted(est.items()):
        t = truth.get(tid) if truth else None
        err = "" if not t else "(%+.0f, %+.0f)" % (e["x"] - t[0], e["y"] - t[1])
        lines.append("  %-4d %-5s  (%5.1f, %5.1f) %8d %8d %6.0f   %s"
                     % (tid, e["value"], e["x"] / IN, e["y"] / IN, e["n_still"], e["n_move"], e["spread"], err))
    return "\n".join(lines)


def save(path, est, extra=None):
    d = dict(version=VERSION, values=VALUES, tags=[dict(e, x_in=e["x"] / IN, y_in=e["y"] / IN)
                                                  for _, e in sorted(est.items())])
    if extra:
        d.update(extra)
    with open(path, "w") as fh:
        json.dump(d, fh, indent=1)
