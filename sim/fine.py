"""Certified "no way" for a carried item under continuous motion (sim/native/fine.cc), and the geometry behind it."""
import ctypes as C
import hashlib
import os
import subprocess
from pathlib import Path

import numpy as np

from .boxes import A6, BACK, D6, FLOOR, FRONT, NUM, R0, RXP, STRIP, TOP, WIDE, XY, hull2, hull3, rz

TURNS = 1024                                           # angles of joint 7 at which the outline of link 6 is stored; what lies between is allowed for
BOUNDS = "4"                                           # change this when a bound in native/fine.cc changes: stored tables are then built again
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))
D, U = C.c_double, C.c_uint64
WALLS = np.array([[FRONT, -0.385, 0.0, 0.705, 0.385, FLOOR], [FRONT, -WIDE, TOP, BACK, WIDE, 1.15], [BACK, -0.385, 0.55, 0.705, 0.385, 1.18]])
CEILING = [FRONT, -0.385, 1.15, 0.705, 0.385, 1.18]            # the real one. WALLS has the planner's, 0.10 m above the tallest item


def library():
    here = Path(__file__).parent / "native"
    text = (here / "fine.cc").read_text()
    so = Path(os.environ.get("ARM_BUILD", here)) / f"fine-{hashlib.sha256(text.encode()).hexdigest()[:12]}.so"
    if not so.exists():
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-fno-math-errno", "-fno-trapping-math", "-fopenmp-simd", "-shared", "-fPIC", str(here / "fine.cc"), "-o", str(tmp)], check=True)
        tmp.replace(so)
    L = C.CDLL(str(so))
    L.fine_found.restype = C.c_int64
    L.fine_new.restype = L.fine_layers.restype = C.c_void_p
    return L


def cloud(pieces, off=3e-4, more=60):
    """Points of convex pieces that reach as far as their common hull in every direction, up to `off`. Fewer points only make the test for a sure hit weaker."""
    from scipy.spatial import ConvexHull
    pts = np.concatenate(pieces)
    h, d = pts[ConvexHull(pts).vertices], np.random.default_rng(0).normal(size=(20000, 3))
    d = np.concatenate([d / np.linalg.norm(d, axis=1)[:, None], np.eye(3), -np.eye(3)])
    far = h @ d.T
    want, got, keep = far.max(0), np.full(len(d), -np.inf), []
    while (want - got).max() > off:
        j = int(far[:, int((want - got).argmax())].argmax())
        keep.append(j)
        got = np.maximum(got, far[j])
    keep = [*map(tuple, h[keep])]
    # near the edges of the shelf points in between count as well: spread evenly over vertices and edges of the pieces
    pts = []
    for v in pieces:
        c = ConvexHull(v)
        pts.append(v[c.vertices])
        for s in c.simplices:
            for a, b in ((0, 1), (1, 2), (0, 2)):
                p, q = v[s[a]], v[s[b]]
                m = int(np.linalg.norm(q - p) / 0.01)
                if m > 1:
                    pts.append(p + (q - p) * (np.arange(1, m)[:, None] / m))
    pts = np.concatenate(pts)
    dist = np.linalg.norm(pts[:, None] - np.array(keep)[None], axis=2).min(1) if len(pts) < 20000 else np.min([np.linalg.norm(pts - k, axis=1) for k in keep], axis=0)
    for _ in range(more):
        i = int(dist.argmax())
        keep.append(tuple(pts[i]))
        dist = np.minimum(dist, np.linalg.norm(pts - pts[i], axis=1))
    return np.array(keep)


class Fine:
    def __init__(self, B, step, nf, margin, folder=None, extra=0, only=None, sure=True, shift=(0, 0, 0), item=1.0, arm=1.0, depth=0, clear=0.003, skip=0, ball=0.0, stop=0.0, ends=0):
        """B: sim.boxes.bodies(). sure=False: no slack, box centres only; for finding motions, not for proofs. folder: keeps the tables of the arm's space.
        shift: another shelf: moved by (dx, dz) as seen from the robot, dx <= 0 (nearer), and its ceiling lower by the third number. Cells move along.
        depth: boxes on a way that nothing blocks are halved up to this often before the way is believed. What was found out is kept by keep().
        skip: conditions to leave out (native/fine.cc, SKIP): "no" is then weaker, and still holds for the real arm. One value for all tables of a process.
        ball: a way to the front may start anywhere within this distance (m) of the cell centre. With items up to d off their cells, use ball = d and margin - d (docs/removal.md).
        stop: the same, but in a square of this half width (m) instead of whole boxes; at most half a box.
        ends: how often the states exactly at a cell (or within stop) are halved, if more than depth.
        One value of the hand (sim.boxes.bodies) and of clear for all tables of a process.
        margin, clear: least distance to other items and to the shelf (m).
        item, arm: experiments only. Shares of the box size that are allowed for around items and for the arm; below 1 nothing is proved.
        """
        dx, dz, low = shift
        self.L = library()
        self.L.fine_scale(D(arm))
        self.L.fine_clear(D(clear))
        self.L.fine_skip(int(skip))
        self.L.fine_ball(D(ball))
        self.L.fine_stop(D(stop))
        self.L.fine_ends(int(ends))
        self.skip, self.ball, self.stop, self.ends = skip, ball, stop, ends if ends > depth else 0
        assert 0 <= stop <= step / 2 and not (stop and ball)
        assert dx <= 0, "native/fine.cc has the back wall of the original shelf: too strict for one that is farther away"
        walls = WALLS.copy()
        empty = B.get("hand") == "empty"
        self.L.fine_empty(int(empty))
        if B.get("hand", "planner") != "planner":
            walls[1] = CEILING
        walls += np.array([dx, 0, dz, dx, 0, dz])
        walls[1, 2] -= low
        self.step, self.nf, self.margin = step, nf, margin
        lim = np.zeros(6)
        self.L.fine_limits(P(lim, D))
        lo, hi = B["limits"]
        assert max(-lo[1], hi[1]) <= lim[0] + 1e-6 and lim[1] <= lo[3] + 1e-6 and hi[3] <= lim[2] + 1e-6 and lim[3] <= lo[5] + 1e-6 and hi[5] <= lim[4] + 1e-6 and max(hi[::2].max(), -lo[::2].min()) <= lim[5] + 1e-6 and -lo[1] <= 2.0595, "native/fine.cc has narrower joint limits than the planner"
        X = 0.2325 + step * np.arange(-round(0.0825 / step), round(0.435 / step) + 1)
        Y = 0.0375 + step * np.arange(-round(0.39 / step), round(0.315 / step) + 1)
        self.X, self.Y, nx, ny = X, Y, len(X), len(Y)
        at = np.round((XY - [X[0], Y[0]]) / step).astype(int)
        assert np.allclose(X[at[:, 0]], XY[:, 0]) and np.allclose(Y[at[:, 1]], XY[:, 1])
        cell = (at[:, 0] * ny + at[:, 1]).astype(np.int32)
        goal = np.repeat(X <= STRIP + (step / 2 if sure else 1e-9), ny).astype(np.uint8)
        self.f = C.c_void_p(self.L.fine_new(nx, ny, nf, D(X[0] + dx), D(Y[0]), D(step), P(cell, C.c_int32), int(np.ceil(0.36 / step)), P(goal, C.c_uint8)))
        flat, half, limit, yaws = item * step / 2 ** 0.5 + NUM if sure else 0, np.pi / nf, R0 + margin, {}
        turn = (lambda r: item * 2 * r * np.sin(half / 2)) if sure else (lambda r: 0)
        self.made, self.stats, self.depth, self.folder, shaped = [], [], depth, folder, set()
        for k in range(len(B["grasps"])) if only is None else only:
            g = B["grasps"][k]
            R7 = np.ascontiguousarray(g["R"] @ B["site"][0].T)
            p7 = np.ascontiguousarray(np.array([0, 0, g["z"] + dz]) - R7 @ B["site"][1])
            if g["az"] not in yaws:
                y = yaws[g["az"]] = self.L.fine_yaw(self.f)
                mark = lambda n, q, lim: self.L.fine_mark(self.f, y, n, P(np.ascontiguousarray(q), D), len(q), D(lim))
                a = np.arange(24) * np.pi / 12
                if not empty:
                    mark(-1, hull2(1e-7 * np.stack([np.cos(a), np.sin(a)], 1)), R0 + limit - flat - 1e-6)          # the carried item, as a point
                for f, v in B["parts"]:
                    if f > 6:
                        mark(-1, hull2((v @ R7.T + p7)[:, :2]), limit - flat)
                        continue
                    r = np.hypot(v[:, 0] - A6, v[:, 2]).max()
                    for n in range(nf):
                        R6 = R7 @ rz(np.pi - 2 * np.pi * n / nf) @ RXP
                        mark(n, hull2((v @ R6.T + p7 + R6 @ [-A6, -D6, 0])[:, :2]), limit - flat - turn(r))
            pts = [B["cloud"][x] for x in ("hand", "6", "3", "4", "5")]
            key = hashlib.sha256(b"".join(np.ascontiguousarray(x).tobytes() for x in (*pts, R7, p7, walls, X + dx, Y)) + f"{'empty ' if empty else str()}{nf} {extra}{arm if arm < 1 else str()}{f' {clear}' if clear != 0.003 else str()}{f' skip {skip & 6}' if skip & 6 else str()}".encode() + BOUNDS.encode()).hexdigest()[:16]
            f = folder and Path(folder) / f"o{k:02d}-{key}.npy"
            if f and f.exists():
                o = np.load(f)
                self.L.fine_load(self.f, yaws[g["az"]], P(o, U))
            else:
                s, all_ = np.zeros(3, np.int64), np.ascontiguousarray(np.concatenate(pts), float)
                i = self.L.fine_table(self.f, yaws[g["az"]], P(R7, D), P(p7, D), P(all_, D), P(np.array([len(x) for x in pts], np.int32), C.c_int32), P(walls, D), len(walls), extra, P(s, C.c_int64))
                o = np.zeros((nx * ny, (nf + 63) // 64), np.uint64)
                self.L.fine_open(self.f, i, P(o, U))
                self.stats.append(s.tolist())
                if f:
                    Path(folder).mkdir(parents=True, exist_ok=True)
                    tmp = f.with_suffix(f".{os.getpid()}.tmp.npy")
                    np.save(tmp, o)
                    tmp.replace(f)
            self.made.append((k, key, int(np.bitwise_count(o).sum())))
            if depth:
                assert arm == item == 1 and sure and folder
                y = yaws[g["az"]]
                if g["az"] not in shaped:
                    shaped.add(g["az"])
                    shape = lambda n, q, spin=0: self.L.fine_shape(self.f, y, n, TURNS, P(np.ascontiguousarray(q), D), len(q), D(limit), D(spin))
                    a = np.arange(24) * np.pi / 12
                    if not empty:
                        shape(-1, hull2(R0 * np.cos(np.pi / 24) * np.stack([np.cos(a), np.sin(a)], 1)))           # the carried item, a little smaller than it is
                    for f_, v in B["parts"]:
                        if f_ > 6:
                            shape(-1, hull2((v @ R7.T + p7)[:, :2]))
                    v = B["cloud"]["6"]
                    for n in range(TURNS):
                        R6 = R7 @ rz(np.pi - 2 * np.pi * n / TURNS) @ RXP
                        shape(n, hull2((v @ R6.T + p7 + R6 @ [-A6, -D6, 0])[:, :2]), np.hypot(v[:, 0] - A6, v[:, 2]).max())
                pts += [B["cloud"][x] for x in ("3i", "4i", "5i")]
                all_ = np.ascontiguousarray(np.concatenate(pts), float)
                self.L.fine_closer(self.f, len(self.made) - 1, depth, P(R7, D), P(p7, D), P(all_, D), P(np.array([len(x) for x in pts], np.int32), C.c_int32), P(walls, D), len(walls))
                c = self.found(k, key, depth, margin)
                if c.exists():
                    z = np.load(c)
                    if "made" in z.files and str(z["made"]) != self.name(k, key, depth, margin):      # files from before 31 December 2026 do not say it
                        raise ValueError(f"{c} was made for {z['made']}")
                    self.L.fine_set_open(self.f, len(self.made) - 1, P(np.ascontiguousarray(z["open"]), U))
                    self.L.fine_learn(self.f, len(self.made) - 1, C.c_int64(len(z["box"])), P(z["box"], C.c_int64), P(z["cells"], U), P(z["kind"], C.c_uint8))

    def found(self, k, key, depth, margin):
        return Path(self.folder) / f"{self.name(k, key, depth, margin)}.npz"

    def name(self, k, key, depth, margin):
        return f"c{k:02d}-{key}-{depth}-{margin * 1e3:g}{f'-s{self.skip}' if self.skip else ''}{f'-b{self.ball * 1e3:g}' if self.ball else ''}{f'-e{self.stop * 1e3:g}' if self.stop else ''}{f'-x{self.ends}' if self.ends else ''}"

    def results(self, t):
        """What was found out about single boxes of a table: open boxes, and rows (box, cells, kind), kind 0: shut while the cells are occupied, 1: open while empty, 100 + d: undecided after d halvings."""
        o = np.zeros((len(self.X) * len(self.Y), (self.nf + 63) // 64), np.uint64)
        self.L.fine_open(self.f, t, P(o, U))
        n = self.L.fine_found(self.f, t, None, None, None, C.c_int64(0))
        box, cells, kind = np.zeros(n, np.int64), np.zeros(n, np.uint64), np.zeros(n, np.uint8)
        self.L.fine_found(self.f, t, P(box, C.c_int64), P(cells, U), P(kind, C.c_uint8), C.c_int64(n))
        return dict(open=o, box=box, cells=cells, kind=kind)

    def keep(self):
        """Store what was found out, for later runs and for checks."""
        for t, (k, key, _) in enumerate(self.made):
            c = self.found(k, key, self.depth, self.margin)
            tmp = c.with_suffix(f".{os.getpid()}.tmp.npz")
            np.savez_compressed(tmp, made=self.name(k, key, self.depth, self.margin), **self.results(t))
            tmp.replace(c)

    def looked(self):
        s, t = np.zeros(5, np.int64), C.c_double()
        self.L.fine_closer_stats(self.f, P(s, C.c_int64), C.byref(t))
        return dict(boxes=int(s[0]), shut_by_shelf=int(s[1]), shut_by_items=int(s[2]), rounds=int(s[3]), parts=int(s[4]), seconds=round(t.value, 1))

    def ask(self, a, b, o):
        """False: no motion takes the item from cell a to b (a cell, or 36 for out) with an item in each cell of o."""
        n = C.c_int64()
        return bool(self.L.fine_ask(self.f, a, b, U(o), C.byref(n)))

    def flood(self, t, a, b, o):
        return bool(self.L.fine_flood(self.f, t, a, b, U(o)))

    def boxes(self, x, y, q7):
        """(place, joint-7 step) of the box around each state, joint 7 from -pi; and which states lie inside the boxed area."""
        i, j = (np.round((np.asarray(v) - o[0]) / self.step).astype(np.int32) for v, o in ((x, self.X), (y, self.Y)))
        s = np.round((np.asarray(q7) + np.pi) / (2 * np.pi) * self.nf).astype(np.int32) % self.nf
        return i * len(self.Y) + j, s, (i >= 0) & (j >= 0) & (i < len(self.X)) & (j < len(self.Y))

    def blocked(self, t, place, step):
        """Cells whose item shuts each box; bit 63: shut by the shelf or out of reach."""
        out = np.zeros(len(place), np.uint64)
        a, b = np.ascontiguousarray(place, np.int32), np.ascontiguousarray(step, np.int32)
        self.L.fine_blocked(self.f, t, len(place), P(a, C.c_int32), P(b, C.c_int32), P(out, U))
        return out


class Layers:
    """The same tables at several resolutions, coarse first: fine geometry is used only for tables in which the coarse one leaves a way."""
    def __init__(self, fs, front=False):
        """front: a relocated item may also be taken out, turned freely outside and put back with another grasp."""
        self.fs, self.L = fs, fs[0].L
        assert len({tuple(k for k, *_ in f.made) for f in fs}) == 1
        self.l = C.c_void_p(self.L.fine_layers((C.c_void_p * len(fs))(*[f.f for f in fs]), len(fs)))
        self.L.fine_layers_front(self.l, int(front))

    def __del__(self):
        if getattr(self, "l", None):
            self.L.fine_layers_drop(self.l)
            self.l = None

    def ask(self, a, b, o):
        return bool(self.L.fine_layers_ask(self.l, a, b, U(o), None))

    def stats(self):
        s = np.zeros(3 + 3 * len(self.fs), np.int64)
        self.L.fine_layers_stats(self.l, P(s, C.c_int64))
        return dict(asked=int(s[0]), yes=int(s[1]), closer=self.fs[-1].looked(), needed=int(s[-1]), of=sum(len(f.X) * len(f.Y) * len(f.made) for f in self.fs[-1:]), levels=[dict(step=f.step, floods=int(s[2 + 3 * i]), shut=int(s[3 + 3 * i]), places=int(s[4 + 3 * i])) for i, f in enumerate(self.fs)])
