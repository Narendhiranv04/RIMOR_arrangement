"""The same arm at another shelf: moved nearer or in height, with a lower ceiling, or with another clearance. Grid states of the arm for sim.cover.

  python -m sim.moved --shift -0.03 0 0 --margin 0.005 --out grid/near          (dx, dz, how much lower the ceiling is; about 2 min on one core)

States are joined only if they are neighbours on the grid and have the same posture. A layout found with them is an arrangement on the grid, not a checked plan:
the empty hand's way in, the lift and the joint-space moves are not included."""
import argparse
import os
from pathlib import Path

import numpy as np

from . import arm
from .arm import AX, AY, NPHI, Arm
from .boxes import WIDTH
from .cover import Cover
from .reach import BIT, GX, GY, NODE, R0, XY, opening

SHELF = "floor_board", "back_wall", "ceiling", "front_step"


class Moved(Arm):
    def __init__(self, shift=(0, 0, 0), clear=0.003, hand="planner", gap=None):
        """hand, gap: as in sim.boxes.bodies."""
        dx, dz, low = self.shift = shift
        self.beside = (0.0, 0.0)
        self.clear, self.gap = clear, -1.0 if gap is None else gap
        real = arm.Shelf

        def shelf(*a, **k):
            s = real(*a, **k)
            s.TS.STATIC_MARGIN = clear                                         # least distance to the shelf, in this process
            e, at = s.e, s.e.cell_xy
            for m in (e.model, e.static_ck.m):
                for n in SHELF:
                    g = m.geom(n).id
                    assert m.geom_bodyid[g] == 0, n
                    m.geom_pos[g] += [dx, 0, dz - (low if n == "ceiling" else 0)]
            if hand != "planner":                                                          # the planner's own ceiling, out of the way
                q = e.static_ck.m.geom("arm_ceiling").id
                assert e.static_ck.m.geom_bodyid[q] == 0
                e.static_ck.m.geom_pos[q, 2] += 5
            for g in e._col_ids:
                e.model.geom_pos[g, 2] += dz
            e.cell_xy = lambda c: np.asarray(at(c)) + [dx, 0]
            return s
        arm.Shelf = shelf
        try:
            super().__init__(width=WIDTH[hand] if gap is None else 2 * R0 + 2 * gap)
        finally:
            arm.Shelf = real

    def states(self, k, margin):
        """Every clear state of one grasp on the grid of sim.arm, in the coordinates of the original shelf. With `beside` the hand is that far from the grid point and holds the item off
        its middle; the grid point is where the item is, so at a cell the hand stops beside the centre of the item."""
        g, (dx, dz, _) = self.grasps[k], self.shift
        lift = self.s.TS.CARRY_LIFT
        z, zi = g["position"][2] + lift + dz, self.e.obj_pos("i00")[2] + lift + dz
        first, K, M, H = [0], [], [], []
        ox, oy = self.beside
        for x in AX:
            for y in AY:
                a, _, c, h = self.pose(np.array([x + dx + ox, y + oy, z]), g["R"], margin=margin, item=(x + dx, y, zi))
                K.append(a), M.append(c), H.append(h), first.append(first[-1] + len(a))
        return dict(first=np.array(first, np.int32), key=np.concatenate(K), mask=np.concatenate(M), hand=np.array(H, np.uint64))


def cover(folder, margin, postures=True, into=None):
    """A Cover on these states. into: add them to this one, as further ways. postures: neighbours are joined only within one of the arm's eight postures; else in any (more ways)."""
    M, (goal, fit) = into or Cover(), opening(True)
    item = np.zeros(GX.size, np.uint64)
    for k, (x, y) in enumerate(XY):
        item |= np.where(np.hypot(GX - x, GY - y).ravel() < 2 * R0 + margin, np.uint64(BIT[k]), np.uint64(0))
    for f in sorted(Path(folder).glob("t??.npz")):
        z = np.load(f)
        assert abs(float(z["margin"]) - margin) < 1e-9, f"{f} was made for another clearance"
        place = np.repeat(np.arange(GX.size), np.diff(z["first"]))
        ok, posture = fit[place].astype(bool), z["key"] & 7
        for p in range(8) if postures else (None,):
            o = ok if p is None else ok & (posture == p)
            rows = np.unique(np.stack([place[o].astype(np.uint64), (z["key"][o] >> 3).astype(np.uint64), z["mask"][o]], 1), axis=0)
            if len(rows):
                M.table(len(AX), len(AY), NPHI, np.searchsorted(rows[:, 0], np.arange(GX.size + 1)), rows[:, 1], rows[:, 2], z["hand"] | item, goal, np.array(NODE))
    return M


def drawn(n):
    """Random shelf number n: up to 40 mm nearer or 20 mm farther, 40 mm lower or higher, ceiling up to 25 mm lower, 4 to 7 mm clearance to items."""
    u = np.random.default_rng([2026, 12, n]).random(4)
    return tuple(round(float(x), 4) for x in (-0.04 + 0.06 * u[0], -0.04 + 0.08 * u[1], 0.025 * u[2])), round(float(0.004 + 0.003 * u[3]), 4)


def build(A, out, margin, count=32):
    """Tables of all grasps of an arm, kept if they were made for the same clearances."""
    for k in range(count):
        f = out / f"t{k:02d}.npz"
        if f.exists() and np.allclose(np.load(f)["shift"], A.shift) and float(np.load(f)["margin"]) == margin and float(dict(np.load(f)).get("clear", 0.003)) == A.clear and float(dict(np.load(f)).get("gap", -1.0)) == getattr(A, "gap", -1.0) \
                and np.allclose(dict(np.load(f)).get("beside", (0, 0)), A.beside):
            continue
        s = A.states(k, margin)
        tmp = f.with_suffix(f".{os.getpid()}.tmp.npz")
        np.savez(tmp, shift=np.array(A.shift), margin=margin, clear=A.clear, gap=getattr(A, "gap", -1.0), beside=np.array(A.beside), **s)
        tmp.replace(f)
        print(k, s["first"][-1], flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--shift", type=float, nargs=3, default=(0, 0, 0))
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--clear", type=float, default=0.003, help="least distance to the shelf")
    ap.add_argument("--gap", type=float, help="opening of the empty hand on each side in mm, in place of the planner's 6")
    ap.add_argument("--beside", type=float, nargs=2, default=(0, 0), metavar=("X", "Y"), help="mm: the hand stops this far from the centre of the item it takes, and holds it so")
    ap.add_argument("--draw", type=int, help="shelf number of the comparison in docs/final_protocol.md, part B, in place of --shift and --margin")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if a.draw is not None:
        a.shift, a.margin = drawn(a.draw)
        print("shelf", a.draw, "shift", a.shift, "margin", a.margin, flush=True)
    os.nice(15)
    a.out.mkdir(parents=True, exist_ok=True)
    A = Moved(tuple(a.shift), a.clear, *(() if a.gap is None else ("empty", a.gap / 1000)))
    A.beside = tuple(v / 1000 for v in a.beside)
    build(A, a.out, a.margin)
