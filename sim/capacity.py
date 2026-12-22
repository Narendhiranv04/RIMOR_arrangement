"""How many identical items can all leave directly under the planar hand-and-reach model?

  GRID_MM=1 python -m sim.capacity --out out/capacity.json

A bound over all layouts, not a layout optimizer. An item leaves directly if some yaw gives its hand
and item outline a route to the front, inside the arm's length and in front of the back wall. Deleting
items never closes a route, so every blocked item yields a valid cut "these items cannot all be present".
The integer program is solved to optimality each round. Its value always bounds the capacity from above;
when a round needs no new cut, the bound is attained by that layout.
Links 1 to 5, IK and motion planning are ignored (and links 6 and 7 too unless the case says so), so the true capacity can only be lower.
"""
import argparse
import json
import time

import mujoco
import numpy as np
from scipy import ndimage, optimize, sparse

from .extract import FRONT, HALF_WIDTH, TOL, Shelf
from .footprint import SLACK, STEP, X, Y, behind_wall, clearance

CELLS = [(r, c) for r in range(6) for c in range(6)]

# (name, item radius, hand outline, margin in metres, links 6 and 7 must also clear the items at the grasp)
# "open": real hand with the fingers pre-opened, as every check of the source planner has them. The source margin is 5 mm.
# "solid": fingers at the item's width, a looser test than the source's.
CASES = (("reference, open hand and wrist, 5 mm", 0.018, "open", 0.005, True),
         ("reference, open hand and wrist, 3 mm", 0.018, "open", 0.003, True),
         ("reference, open hand and wrist, 0 mm", 0.018, "open", 0.0, True),
         ("thinnest RIMOR item, open hand and wrist, 5 mm", 0.013, "open", 0.005, True),
         ("reference, closed hand and wrist, 5 mm", 0.018, "solid", 0.005, True),
         ("reference, open hand without wrist, 5 mm", 0.018, "open", 0.005, False),
         ("reference, planner carry outline, 6 mm", 0.018, "rule", 0.006, False),
         ("thinnest RIMOR item, planner carry outline, 6 mm", 0.013, "rule", 0.006, False))


class Planar:
    def __init__(self, size, height, outline, gap, wrist=False):
        obj = dict(id="i00", shape="cylinder", size=size, height=height, color="blue")
        s = Shelf([obj], {"i00": (0, 0)})
        self.xy = [s.e.cell_xy(c) for c in CELLS]
        gx, gy = np.meshgrid(X, Y, indexing="ij")
        margin, gap = gap, gap - SLACK
        base = ~((gx > FRONT - size) & (abs(gy) > HALF_WIDTH + SLACK - size)) & (gx <= 0.685 + SLACK - size)
        grasps = s.grasps("i00")
        self.az = sorted({g["azimuth_deg"] for g in grasps})
        self.open, self.block = [], []
        for az in self.az:
            gs = [g for g in grasps if g["azimuth_deg"] == az]
            hand = s.hand(gs[0]["open_width"]) if outline == "rule" else s.solid(gs[0]["open_width" if outline == "open" else "width"])
            self.open.append(base & s.reach_mask(gs) & ~behind_wall(gx, gy, az, s.outline(gs[0]["width"]), 0.685 + SLACK))
            self.block.append(np.array([clearance(gx, gy, az, [(*p, size)], hand, size) < gap for p in self.xy]))
        self.at = [(int(round((p[0] - X[0]) / STEP)), int(round((p[1] - Y[0]) / STEP))) for p in self.xy]
        self.outside = X <= FRONT - size - TOL
        self.memo = {}
        self.wrist = self.wrist_table(s, grasps, margin) if wrist else None

    def wrist_table(self, s, grasps, margin):
        """[yaw][target cell]: rows are (grasp height, joint-7 angle), columns say which cells may be occupied."""
        e, d, c = s.e, s.e.ik_data, int(s.e._col_ids[0])
        d.qpos[:] = e.data.qpos
        mujoco.mj_kinematics(e.model, d)
        z, away = d.geom_xpos[c][2], {}
        table = [[None] * len(CELLS) for _ in self.az]
        for k, az in enumerate(self.az):
            gs = [g for g in grasps if g["azimuth_deg"] == az]
            for dr in range(-5, 6):
                for dc in range(-5, 6):               # only the offset between target and other item matters
                    d.geom_xpos[c] = [*(np.array(self.xy[0]) + 0.075 * np.array([dr, dc])), z]
                    away[dr, dc] = np.concatenate([s.wrist_gaps(np.array(g["position"]), g["R"], [c])[:, 0] >= margin
                                                   for g in gs])
            for t, (r0, c0) in enumerate(CELLS):
                table[k][t] = np.stack([away[r - r0, q - c0] for r, q in CELLS], 1)
        return table

    def leaves(self, t, present, k):
        """Route for the item at cell t with the given other cells occupied, at yaw index k?"""
        key = t, present, k
        if key not in self.memo:
            i, j = self.at[t]
            others = [b for b in present if b != t]
            free = self.open[k].copy()
            wrist = self.wrist is None or not others or self.wrist[k][t][:, others].all(1).any()
            if wrist and free[i, j] and not (others and self.block[k][others, i, j].any()):
                if others:
                    free &= ~self.block[k][others].any(0)
                lab, _ = ndimage.label(free, np.ones((3, 3)))
                self.memo[key] = bool((lab[self.outside] == lab[i, j]).any())
            else:
                self.memo[key] = False
        return self.memo[key]

    def direct(self, t, present):
        return any(self.leaves(t, present, k) for k in range(len(self.az)))

    def cut(self, t, present, rng):
        """A minimal set of others that still blocks t at every yaw."""
        keep = set(present) - {t}
        for b in rng.permutation(sorted(keep)):
            if not self.direct(t, frozenset(keep - {b, })):
                keep.discard(int(b))
        return sorted(keep)


def capacity(model, rounds=3000, stop_below=None, seconds=1500):
    n, rng, t0 = len(CELLS), np.random.default_rng(0), time.time()
    dead = [t for t in range(n) if not model.direct(t, frozenset())]
    rows, seen, bound, log = [], set(), n, []
    for it in range(rounds):
        A = sparse.lil_matrix((max(1, len(rows)), n))
        ub = np.full(max(1, len(rows)), np.inf)
        for k, (t, C) in enumerate(rows):
            A[k, [t, *C]] = 1
            ub[k] = len(C)
        hi = np.ones(n)
        hi[dead] = 0
        res = optimize.milp(-np.ones(n) - 1e-4 * rng.random(n), integrality=np.ones(n), bounds=optimize.Bounds(0, hi),
                            constraints=optimize.LinearConstraint(A.tocsr(), -np.inf, ub),
                            options=dict(time_limit=300))
        # the tie-breaking noise is below 36e-4, so the rounded dual bound stays valid
        bound = min(bound, int(np.floor(-res.mip_dual_bound + 1e-6)))
        S = frozenset(np.flatnonzero(res.x > 0.5).tolist())
        new = 0
        for t in sorted(S):
            if not model.direct(t, S):
                for _ in range(4):
                    C = tuple(model.cut(t, S, rng))
                    if (t, C) not in seen:
                        seen.add((t, C)); rows.append((t, C)); new += 1
                    # the scene is left-right symmetric for the outline; mirrored cuts are re-checked, not assumed
                    m = lambda b: (b // 6) * 6 + 5 - b % 6
                    t2, C2 = m(t), tuple(sorted(map(m, C)))
                    if (t2, C2) not in seen and not model.direct(t2, frozenset(C2)):
                        seen.add((t2, C2)); rows.append((t2, C2)); new += 1
        log.append((it, bound, len(S), len(rows), round(time.time() - t0)))
        if it % 10 == 0 or not new:
            print(log[-1], flush=True)
        if not new:
            return dict(capacity=len(S), bound=bound, exact=bound == len(S), layout=[CELLS[t] for t in sorted(S)],
                        cuts=len(rows), rounds=it + 1, unreachable=[CELLS[t] for t in dead], seconds=log[-1][-1])
        if (stop_below and bound < stop_below) or time.time() - t0 > seconds:
            break
    return dict(capacity=None, bound=bound, exact=False, cuts=len(rows), rounds=it + 1,
                unreachable=[CELLS[t] for t in dead], seconds=log[-1][-1])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=1500)
    ap.add_argument("--case", type=int, choices=range(len(CASES)))
    a, out = ap.parse_args(), {}
    for name, size, *rest in CASES if a.case is None else [CASES[a.case]]:
        print(name, flush=True)
        out[name] = capacity(Planar(size, 0.15, *rest), seconds=a.seconds)
        print(name, out[name], flush=True)
        json.dump(out, open(a.out, "w"), indent=1)
