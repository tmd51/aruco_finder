"""planner.py - where to drive next to find the tags soonest. No ROS.

The robot can stand on any 20 mm cell in four headings. Dijkstra gives the time
to reach every one of them (forward is fast, strafing slow, a quarter turn costs
about 2 s). Each is worth the unsearched floor the camera would see on the way
there and on arrival; the best floor-per-second wins.
"""
import math

import numpy as np
from scipy import ndimage, signal
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .survey_map import CELL

FRONT, REAR, HALF, TURN_R = 120.65, 95.25, 75.0, 143.0
STEPS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]


class Plan:
    def __init__(self, path, rate, gain, time, goal):
        self.path = path            # [(x, y, heading 0-3)]
        self.rate, self.gain, self.time, self.goal = rate, gain, time, goal


class Planner:
    def __init__(self, m, view, v_fwd=160.0, v_side=85.0, v_rev=95.0, turn_s=2.0, margin=26.0,
                 settle_s=1.2, stick=1.25, min_gain=12, home=(171.5, 184.2)):
        self.m, self.view = m, view
        self.v = (v_fwd, v_side, v_rev)
        self.turn_s, self.margin, self.settle, self.stick, self.min_gain = turn_s, margin, settle_s, stick, min_gain
        self.home = home
        self.kern = [view.kernel(h).astype(np.float32) for h in range(4)]
        self.goal = None
        self.why = ''
        self._edges()

    def _edges(self):
        """The graph without walls: from, to, seconds."""
        m, n = self.m, self.m.nx * self.m.ny
        J, I = np.mgrid[0:m.ny, 0:m.nx]
        A, B, C = [], [], []
        for h in range(4):
            for di, dj in STEPS:
                i2, j2 = I + di, J + dj
                ok = (i2 >= 0) & (j2 >= 0) & (i2 < m.nx) & (j2 < m.ny)
                a = math.atan2(dj, di) - h * math.pi / 2.0
                f, s = math.cos(a), abs(math.sin(a))
                if f > -0.1 and s > 0.1 and f > 0.1:
                    sec = 1.0 / (0.55 * self.v[0])          # forward and sideways at once
                else:
                    sec = max(f, 0.0) / self.v[0] + max(-f, 0.0) / self.v[2] + s / self.v[1]
                A.append((h * n + J * m.nx + I)[ok])
                B.append((h * n + j2 * m.nx + i2)[ok])
                C.append(np.full(int(ok.sum()), math.hypot(di, dj) * CELL * sec))
            for dh in (1, 3):
                A.append((h * n + J * m.nx + I).ravel())
                B.append((((h + dh) % 4) * n + J * m.nx + I).ravel())
                C.append(np.full(n, self.turn_s))
        self.A, self.B, self.C = (np.concatenate(v) for v in (A, B, C))
        self.n = n
        self.is_turn = self.A // n != self.B // n

    def _boxes(self, grid, margin):
        """Per heading: how many marked cells lie under the body (+ margin)."""
        sat = np.pad(grid.astype(np.int32), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        m, out = self.m, []
        for h in range(4):
            e = [0.0] * 4                                   # +x, +y, -x, -y reach
            e[h], e[(h + 2) % 4], e[(h + 1) % 4], e[(h + 3) % 4] = FRONT, REAR, HALF, HALF
            e = [v + margin for v in e]
            i0 = np.clip(np.ceil((m.cx - e[2]) / CELL - 0.5).astype(int), 0, m.nx)
            i1 = np.clip(np.floor((m.cx + e[0]) / CELL + 0.5).astype(int), 0, m.nx)
            j0 = np.clip(np.ceil((m.cy - e[3]) / CELL - 0.5).astype(int), 0, m.ny)
            j1 = np.clip(np.floor((m.cy + e[1]) / CELL + 0.5).astype(int), 0, m.ny)
            cnt = sat[np.ix_(j1, i1)] - sat[np.ix_(j0, i1)] - sat[np.ix_(j1, i0)] + sat[np.ix_(j0, i0)]
            edge = min(margin, 12.0)                        # the perimeter is known exactly
            q = [v - margin + edge for v in e]
            off = ((m.cx[None, :] < q[2]) | (m.cx[None, :] > m.W - q[0])
                   | (m.cy[:, None] < q[3]) | (m.cy[:, None] > m.L - q[1]))
            out.append(cnt + 999 * off)
        return np.stack(out)

    def turn_room(self, walls, margin):
        m, r = self.m, TURN_R + margin
        k = int(r // CELL) + 1
        o = np.arange(-k, k + 1) * CELL
        disc = np.hypot(*np.meshgrid(o, o)) < r
        ok = ~ndimage.binary_dilation(walls, disc)
        q = TURN_R + min(margin, 8.0)
        return ok & (m.X > q) & (m.Y > q) & (m.X < m.W - q) & (m.Y < m.L - q)

    def reach(self, walls, known, start, margin):
        """Seconds to every (heading, cell) from start, and how to get there."""
        m = self.m
        hit, dark = self._boxes(walls, margin), self._boxes(~known, 0.0)
        close, near = self._boxes(walls, margin + 20.0) > 0, self._boxes(walls, margin + 40.0) > 0
        ok = (hit == 0).reshape(4, -1).ravel()
        s = self.index(start)
        if not ok[s]:
            return None
        turn = np.tile((self.turn_room(walls, min(margin, 12.0)) & ~m.noturn).ravel(), 4)
        cost = np.where(dark.ravel() > 4, 1.6, 1.0) * np.where(close.ravel(), 2.0, np.where(near.ravel(), 1.2, 1.0))
        use = ok[self.A] & ok[self.B] & (~self.is_turn | turn[self.A])
        g = csr_matrix((self.C[use] * cost[self.B[use]], (self.A[use], self.B[use])), shape=(4 * self.n, 4 * self.n))
        d, pre = dijkstra(g, indices=s, return_predecessors=True)
        return d, pre, dark

    def index(self, p):
        m = self.m
        i, j = min(m.nx - 1, max(0, int(p[0] // CELL))), min(m.ny - 1, max(0, int(p[1] // CELL)))
        return (p[2] % 4) * self.n + j * m.nx + i

    def state(self, k):
        j, i = divmod(int(k) % self.n, self.m.nx)
        return (i + 0.5) * CELL, (j + 0.5) * CELL, int(k) // self.n

    def walk(self, pre, k):
        out = []
        while k >= 0:
            out.append(k)
            k = pre[k]
        return [self.state(q) for q in out[::-1]]

    def solve(self, walls, known, start):
        for mg in (self.margin, 0.6 * self.margin, 0.25 * self.margin, 0.0, -8.0):
            r = self.reach(walls, known, start, mg)
            # stuck in a tiny patch: try with less margin
            if r is not None and np.isfinite(r[0]).sum() > 150:
                return r
        return r

    def next_view(self, walls, known, todo, start, again=None):
        """The best place to search from, as a Plan, or None when nothing is left.
        again: floor to look at once more even when it can be seen from here."""
        r = self.solve(walls, known, start)
        if r is None:
            self.why = 'no room to move'
            return None
        d, pre, dark = r
        T = d.reshape(4, self.m.ny, self.m.nx)
        # the camera gets what it can see from here anyway
        todo = todo.copy()
        todo.ravel()[self.view.seen(start[0], start[1], start[2] * math.pi / 2.0, walls)] = False
        if again is not None:
            todo |= again
        want = todo.astype(np.float32)
        gain = np.stack([np.maximum(0.0, signal.fftconvolve(want, k[::-1, ::-1], 'same')) for k in self.kern])
        gain[~np.isfinite(T)] = 0.0
        score = gain / (np.where(np.isfinite(T), T, 1e9) + self.settle)
        # candidates: the best state in each 100 mm block and heading
        c = []
        for h in range(4):
            s = score[h]
            top = ndimage.maximum_filter(s, 5)
            j, i = np.nonzero((s == top) & (gain[h] >= self.min_gain))
            c += [(s[a, b], h * self.n + a * self.m.nx + b) for a, b in zip(j, i)]
        c = [k for _, k in sorted(c, reverse=True)[:45]]
        if self.goal is not None and np.isfinite(d[self.goal]):
            c.append(self.goal)
        best, flat = None, todo.ravel()
        for k in c:
            path = self.walk(pre, k)
            got = np.zeros(self.n, bool)
            for p in self._views(path):
                got[self.view.seen(p[0], p[1], p[2] * math.pi / 2.0, walls)] = True
            g = int((got & flat).sum())
            if g < self.min_gain:
                continue
            rate = g / (d[k] + self.settle) * (self.stick if k == self.goal else 1.0)
            if best is None or rate > best.rate:
                best = Plan(path, rate, g, float(d[k]), k)
        self.goal = None if best is None else best.goal
        self.why = '' if best else 'no unsearched floor within reach'
        if best:
            best.path = self.cut(best.path, dark)
        return best

    def _views(self, path):
        """Every ~80 mm, every turn, and the end."""
        out, last = [], None
        for p in path:
            if last is None or p[2] != last[2] or math.hypot(p[0] - last[0], p[1] - last[1]) >= 79.0:
                out.append(p)
                last = p
        if out[-1] != path[-1]:
            out.append(path[-1])
        return out

    def cut(self, path, dark):
        """Drive only as far as the floor is known; the rest is planned on the way."""
        for q, p in enumerate(path):
            if q > 3 and dark.ravel()[self.index(p)] > 12:
                return path[:max(2, q - 2)]
        return path

    def go_to(self, walls, known, start, x, y, heading):
        """Route to (x, y) arriving facing heading. If it can't be reached, the
        reachable spot nearest to it, as the crow flies."""
        r = self.solve(walls, known, start)
        if r is None:
            return None
        d, pre, dark = r
        m = self.m
        T = d.reshape(4, m.ny, m.nx)[heading]
        if not np.isfinite(T).any():
            return None
        goal = heading * self.n + min(m.ny - 1, int(y // CELL)) * m.nx + min(m.nx - 1, int(x // CELL))
        if not np.isfinite(d[goal]):
            # never trade distance for time here: at half speed that made it stop
            # short and park (20 Dec 2026)
            far = np.where(np.isfinite(T), np.hypot(m.X - x, m.Y - y), np.inf)
            goal = heading * self.n + int(np.argmin(far + 1e-3 * np.nan_to_num(T, posinf=0.0)))
        path = self.walk(pre, goal)
        return Plan(self.cut(path, dark), 0.0, 0, float(d[goal]), goal)

    def to_tags(self, walls, known, start, tags, home):
        """One search from start. tags: {id: (x, y)}. For each tag the quickest way
        to stand with part of it under the body (a tag next to a wall can be reached
        from beside it), and the time to HOME facing North: ({id: Plan}, home seconds).
        A tag close to a wall is tried again with less wall clearance."""
        r = self.solve(walls, known, start)
        if r is None:
            return {}, math.inf
        out = self._tags(r, tags)
        hk = self.index((home[0], home[1], 1))
        home_s = float(r[0][hk])
        rest = {t: p for t, p in tags.items() if t not in out}
        if rest:
            r2 = self.reach(walls, known, start, 12.0)
            if r2 is not None:
                out.update(self._tags(r2, rest))
        return out, home_s

    def _tags(self, r, tags):
        d, pre, dark = r
        m, T = self.m, d.reshape(4, self.m.ny, self.m.nx)
        out = {}
        for tid, (tx, ty) in tags.items():
            best = None
            for h in range(4):
                c, s_ = math.cos(h * math.pi / 2.0), math.sin(h * math.pi / 2.0)
                dx, dy = tx - m.X, ty - m.Y
                f, l = c * dx + s_ * dy, -s_ * dx + c * dy
                # aim 28 mm inside; arrival is checked at 8 mm (survey.on_tag), so stopping
                # a little short still counts
                under = (f < FRONT - 28.0) & (f > -REAR + 28.0) & (np.abs(l) < HALF - 28.0)
                t = np.where(under & np.isfinite(T[h]), T[h] + 1e-4 * np.hypot(f, l), np.inf).ravel()
                k = int(np.argmin(t))
                if np.isfinite(t[k]) and (best is None or t[k] < best[0]):
                    best = (float(t[k]), h * self.n + k)
            if best:
                out[tid] = Plan(self.cut(self.walk(pre, best[1]), dark), 0.0, 0, best[0], best[1])
        return out
