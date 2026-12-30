"""The hand alone: how many items fit within K relocations if only the open hand has to get in, whatever arm holds it? (docs/removal.md)

  python -m sim.hand outline --out outline.json [--gap 6]                       the hand's outline from above, once (needs the simulator)
  python -m sim.hand capacity --outline outline.json --moves 0 1 --step 1.25    numbers of items that fit, from both sides

The hand is level and keeps its direction, one of 16, from the cell centre to the front of the first row. Items are upright and as tall as the space, so all that counts
is seen from above: a rigid outline slides among discs. The plane of grasp points is cut into squares of side `step`.
  outer  a square is shut only if every point in it is (a distance changes by at most half a diagonal). "No way" then holds for every motion.
  inner  a square is open only if every point in it is. "A way" is then a real one.
Arm, wrist, joint limits and boards are left out. What the outer model excludes is excluded for every arm that carries this hand this way.
"""
import argparse
import json
import time

import numpy as np

from .boxes import BACK, NUM, R0, STRIP, XY, distance
from .cover import ALL, Cover, cells_of, decide, write_proof

AZ = tuple(22.5 * k for k in range(16))
LOW, HIGH, SIDE = 0.150, 0.669, 0.354                   # the area for grasp points in docs/cover.md; the way in may start anywhere at x <= STRIP


def turn(p, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.asarray(p) @ np.array([[c, s], [-s, c]])


def rectangle(half, front, back):
    """A made-up hand: a rectangle around the grasp point, `front` metres beyond it and `back` metres behind."""
    return [np.array([[-back, -half], [front, -half], [front, half], [-back, half]])]


class Plane:
    """Squares of grasp points and which cells shut them, for each direction."""
    def __init__(self, pieces, step, margin=0.005, clear=0.003, outer=True, az=AZ, sides=None):
        """pieces: convex outlines (m) seen from above, the grasp point at 0, the palm towards +x: at azimuth 180 the hand comes straight from the front.
        sides: walls at |y| = sides (m) that the shelf does not have; None: open, as it is."""
        self.step, self.outer = step, outer
        s = step
        X = 0.2325 + s * np.arange(-int(np.floor((0.2325 - LOW) / s + 1e-9)) - outer, int(np.floor((HIGH - 0.2325) / s + 1e-9)) + 1 + outer)
        Y = 0.0375 + s * np.arange(-int(np.floor((SIDE + 0.0375) / s + 1e-9)) - outer, int(np.floor((SIDE - 0.0375) / s + 1e-9)) + 1 + outer)
        at = np.round((XY - [X[0], Y[0]]) / s).astype(int)
        assert np.allclose(X[at[:, 0]], XY[:, 0]) and np.allclose(Y[at[:, 1]], XY[:, 1]), "the step must divide 75 mm"
        slack = (1 if outer else -1) * (s / 2 ** 0.5 + NUM)
        gx, gy = (g.ravel() for g in np.meshgrid(X, Y, indexing="ij"))
        self.at, self.goal, self.X, self.Y = at[:, 0] * len(Y) + at[:, 1], gx <= STRIP + (s / 2 if outer else 1e-9), X, Y
        self.tables = []
        n = int(np.ceil(0.75 / s))
        off = s * np.arange(-n, n + 1)
        ox, oy = np.meshgrid(off, off, indexing="ij")
        for a in az:
            near, far, centre = np.zeros(ox.shape, bool), -np.inf, np.zeros(36, np.uint64)
            for p in pieces:
                q = turn(p, a)
                assert np.linalg.norm(q - np.roll(q, -1, 0), axis=1).min() > 1e-7
                far = max(far, q[:, 0].max())
                box = (ox > q[:, 0].min() - R0 - margin) & (ox < q[:, 0].max() + R0 + margin) & (oy > q[:, 1].min() - R0 - margin) & (oy < q[:, 1].max() + R0 + margin)
                pts = np.stack([ox[box], oy[box]], 1)
                near[box] |= distance(q, pts) < R0 + margin - slack
                for c in range(36):                                            # exactly at the centre, without slack
                    centre[c] |= np.bitwise_or.reduce(np.where(distance(q, XY - XY[c]) < R0 + margin - NUM, np.uint64(1) << np.arange(36, dtype=np.uint64), np.uint64(0)))
            place = np.zeros(gx.size, np.uint64)
            ix, iy = (g.ravel() for g in np.meshgrid(np.arange(len(X)), np.arange(len(Y)), indexing="ij"))
            for c, (i, j) in enumerate(at):
                place |= np.where(near[i - ix + n, j - iy + n], np.uint64(1) << np.uint64(c), np.uint64(0))
            wall = gx + far > BACK - clear + slack                                # the back wall
            if sides:
                q = np.concatenate([turn(p, a) for p in pieces])
                wall |= (gy + q[:, 1].max() > sides - clear + slack) | (gy + q[:, 1].min() < -sides + clear - slack)
            for c in range(36):
                centre[c] &= ~(np.uint64(1) << np.uint64(c))
                if XY[c, 0] + far > BACK - clear + NUM:                           # the hand does not fit at this cell at all
                    centre[c] |= np.uint64(1) << np.uint64(63)
            self.tables.append((place, ~wall, centre))

    def cover(self):
        M = Cover()
        for place, free, centre in self.tables:
            first = np.r_[0, np.cumsum(free)].astype(np.int32)
            k = int(first[-1])
            M.table(len(self.X), len(self.Y), 1, first, np.zeros(k, np.uint8), np.zeros(k, np.uint64), place, self.goal, self.at)
            if self.outer:
                M.spot(centre)
        return M


def capacity(M, k, top=36, among=ALL, seconds=3600, log=None, known=None, first=False):
    """Most items for which M leaves a layout within k relocations: (number, layout, conflicts of the size above, facts). number None: stopped."""
    known, facts = {} if known is None else known, {}
    for n in range(top, 0, -1):
        st, x, facts = decide_among(M, k, n, known, among, seconds, first)
        if log:
            log(k, n, st, cells_of(x) if x else "", facts, flush=True)
        if st == "found":
            return n, x, facts
        if st == "stopped":
            return None, 0, facts
    return 0, 0, facts


def decide_among(M, k, n, known, among, seconds, first):
    if among == ALL:
        return decide(M, k, n, known, seconds=seconds, first=first)
    master = M.master
    M.master = lambda c, n_, seed=0, seconds=3600, most=0: master(c, n_, seed, seconds, most, among)
    try:
        return decide(M, k, n, known, seconds=seconds, first=first)
    finally:
        M.master = master


def corners(p):
    """To a thousandth of a millimetre, each corner once."""
    p = p.round(6)
    return p[np.linalg.norm(p - np.roll(p, 1, 0), axis=1) > 0]


def outline(gap=0.006, frames=(8,)):
    """The hand's convex pieces from above, as the planner models them, in one frame: grasp point at 0, palm towards +x."""
    from . import boxes
    B, out = boxes.bodies("empty", gap), None
    for g in B["grasps"]:
        R7 = g["R"] @ B["site"][0].T
        p7 = -R7 @ B["site"][1]
        P = [turn(boxes.hull2((v @ R7.T + p7)[:, :2]), -g["az"]) for f, v in B["parts"] if f in frames]
        if out is None:
            out, low = P, min((v @ R7.T + p7)[:, 2].min() + g["z"] for f, v in B["parts"] if f in frames)
        low = min(low, min((v @ R7.T + p7)[:, 2].min() + g["z"] for f, v in B["parts"] if f in frames))
        dirs = np.array([0, 0.0])
        for p, q in zip(P, out):                                                  # the same outline in every direction and at every height
            assert max(distance(q, p).max(), distance(p, q).max()) < 2e-6, (g["az"], g["level"])
    assert low > boxes.FLOOR + 0.003, "the hand would touch the board"
    return out, sorted({g["az"] % 360 for g in B["grasps"]})


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("outline", "capacity"))
    ap.add_argument("--outline")
    ap.add_argument("--gap", type=float, default=6, help="mm by which each finger is open beyond the item")
    ap.add_argument("--wrist", action="store_true", help="outline: with link 7")
    ap.add_argument("--moves", type=int, nargs="+", default=[0, 1])
    ap.add_argument("--step", type=float, default=2.5, help="mm")
    ap.add_argument("--margin", type=float, default=5, help="mm")
    ap.add_argument("--clear", type=float, default=3, help="mm")
    ap.add_argument("--sides", type=float, help="mm: walls at both sides, which this shelf does not have")
    ap.add_argument("--inner", action="store_true")
    ap.add_argument("--top", type=int, default=26)
    ap.add_argument("--seconds", type=float, default=3600)
    ap.add_argument("--out")
    a = ap.parse_args()
    if a.do == "outline":
        P, az = outline(a.gap / 1000, (7, 8) if a.wrist else (8,))
        json.dump(dict(gap_mm=a.gap, wrist=a.wrist, azimuth=az, pieces=[corners(p).tolist() for p in P]), open(a.out, "w"))
        print(len(P), "pieces", [p.shape[0] for p in P], az, "extent", np.concatenate(P).min(0), np.concatenate(P).max(0))
    else:
        d, t0 = json.load(open(a.outline)), time.time()
        M = Plane([np.array(p) for p in d["pieces"]], a.step / 1000, a.margin / 1000, a.clear / 1000, not a.inner, d["azimuth"], a.sides and a.sides / 1000).cover()
        M.gone()
        print("tables", round(time.time() - t0, 1), "s", flush=True)
        for k in a.moves:
            known = {}
            n, x, f = capacity(M, k, a.top, seconds=a.seconds, log=print, known=known)
            print("RESULT", "inner" if a.inner else "outer", "gap", d["gap_mm"], "sides", a.sides, "margin", a.margin, "step", a.step, "K", k, "items", n, cells_of(x) if x else "", flush=True)
            if a.out and not a.inner and n:
                print(write_proof(M, k, n + 1, known, f"{a.out}_{k}_{n + 1}.json.gz", about=dict(rule=f"hand alone, gap {d['gap_mm']} mm, {a.margin:g}/{a.clear:g} mm, squares {a.step:g} mm{f', sides {a.sides:g} mm' if a.sides else ''}", model="docs/removal.md"), gone=True)["digest"])
