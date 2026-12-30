"""Second check of the blocks in a proof for continuous motion, with other code than the search: NumPy and SciPy instead of native/fine.cc.

  python -m sim.recheck out/cont_0_16.json.gz --folder data/fine --step 3.75 --steps 128 --extra 2 --depth 9 --margin 0.006 --clear 0.005 [--part 0/2] [--front]

For each block (a, b, B) and each of the 32 grasps: the boxes that are stored as shut (by the shelf, or while cells of B are occupied) are taken as shut, those that an item in B
certainly shuts by the hand, link 7, the carried item or link 6 are computed here again, and no chain of the remaining boxes may join a to b, with the item exactly at the cell centre at both ends. What this trusts are the stored
statements about single boxes; checks/test_fine.py tests those against the planner's own collision checks.
"""
import argparse
import os
import sys
import time

import numpy as np

from . import boxes
from .boxes import A6, D6, NUM, R0, RXP, STRIP, XY, distance, hull2, rz


class Table:
    def __init__(self, F, B, k, margin):
        """F: a sim.fine.Fine that holds only grasp k. Used for its stored tables and settings alone."""
        self.F, self.nf, self.step, g = F, F.nf, F.step, B["grasps"][k]
        self.shape = len(F.X), len(F.Y), F.nf
        r = F.results(0)
        self.open = np.unpackbits(r["open"].view(np.uint8).reshape(len(F.X) * len(F.Y), -1), axis=1, bitorder="little")[:, :F.nf].reshape(self.shape).astype(bool)
        ok, boxes = r["kind"] == 0, np.prod(self.shape)
        exact = ok & (r["box"] >= boxes)                                        # statements about an item exactly at a cell centre
        self.spot = [(*divmod(int(x) - int(boxes), F.nf), int(c)) for x, c in zip(r["box"][exact], r["cells"][exact])]
        ok &= r["box"] < boxes
        self.box, self.cells = r["box"][ok], r["cells"][ok]
        R7 = g["R"] @ B["site"][0].T
        p7 = np.array([0, 0, g["z"]]) - R7 @ B["site"][1]
        flat = F.step / 2 ** 0.5 + NUM
        gx, gy = np.meshgrid(F.X, F.Y, indexing="ij")
        self.hits = {}
        hands = [hull2((v @ R7.T + p7)[:, :2]) for f, v in B["parts"] if f > 6]
        wrist = []
        for f, v in B["parts"]:
            if f == 6:
                w = np.hypot(v[:, 0] - A6, v[:, 2]).max()
                for n in range(F.nf):
                    R6 = R7 @ rz(np.pi - 2 * np.pi * n / F.nf) @ RXP
                    wrist.append((n, hull2((v @ R6.T + p7 + R6 @ [-A6, -D6, 0])[:, :2]), R0 + margin - flat - 2 * w * np.sin(np.pi / F.nf / 2)))

        def cell(c):
            rel = np.stack([XY[c][0] - gx.ravel(), XY[c][1] - gy.ravel()], 1)
            hit = np.zeros((len(rel), F.nf), bool)
            near = np.hypot(*rel.T) < 0.36
            if B["hand"] != "empty":
                hit[np.hypot(*rel.T) < 2 * R0 + margin - flat - 1e-6] = True
            for h in hands:
                hit[np.flatnonzero(near)[distance(h, rel[near]) < R0 + margin - flat]] = True
            for n, h, lim in wrist:
                hit[np.flatnonzero(near)[distance(h, rel[near]) < lim], n] = True
            return hit.reshape(self.shape)
        self.cell = cell
        self.at = [(int(np.argmin(abs(F.X - x))), int(np.argmin(abs(F.Y - y)))) for x, y in XY]
        self.goal = F.X <= STRIP + F.step / 2

    def joined(self, a, b, B, front=False):
        if getattr(self, "last", None) != tuple(B):                             # the same items as in the question before: the same pieces
            self.last, self.pieces = tuple(B), self.split(B)
        ids = lambda x: {self.pieces[1][i] for i in np.unique(x).tolist() if i}
        lab = self.pieces[0]

        def centre(c):
            """Pieces with a box in which the item may stand exactly at the centre of cell c."""
            v, o = lab[self.at[c]].copy(), sum(1 << x for x in B)
            for cell, s, need in self.spot:
                if cell == c and not need & ~o:
                    v[s] = 0
            return ids(v)
        start = centre(a)
        if not front:
            return bool(start) and bool(start & ids(lab[self.goal])) if b == 36 else bool(start & centre(b))
        out, end = ids(lab[self.goal]), set() if b == 36 else centre(b)
        return bool(start & (out if b == 36 else end)), bool(start & out), bool(end & out)

    def split(self, B):
        """Pieces of open boxes that hang together through faces: a number for every box, and the piece that each number belongs to."""
        from scipy.ndimage import label
        s = sum(1 << c for c in B)
        free = self.open.copy()
        shut = self.box[(self.cells & ~np.uint64(s)) == 0]
        free.reshape(-1)[shut] = False
        for c in B:
            if c not in self.hits:
                self.hits[c] = self.cell(c)
            free &= ~self.hits[c]
        lab, n = label(free)
        up = list(range(n + 1))                                                # joint 7 is a ring: join the first and the last step

        def find(i):
            while up[i] != i:
                i = up[i]
            return i
        for p, q in set(zip(lab[:, :, 0].ravel().tolist(), lab[:, :, -1].ravel().tolist())):
            if p and q:
                up[find(p)] = find(q)
        return lab, [find(i) for i in range(n + 1)]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("proof")
    ap.add_argument("--folder", default="data/fine")
    ap.add_argument("--step", type=float, default=3.75)
    ap.add_argument("--steps", type=int, default=128)
    ap.add_argument("--extra", type=int, default=2)
    ap.add_argument("--depth", type=int, default=9)
    ap.add_argument("--margin", type=float, default=0.006)
    ap.add_argument("--clear", type=float, default=0.005)
    ap.add_argument("--part", default="0/1", help="i/n: every n-th grasp, starting with the i-th")
    ap.add_argument("--front", action="store_true", help="a relocated item may also leave the shelf with one grasp and come back with another. Needs all grasps in one run")
    ap.add_argument("--hand", choices=boxes.WIDTH, default="planner", help="as in sim.certify")
    ap.add_argument("--most", type=int, help="only this many blocks, evenly spread")
    a = ap.parse_args()
    os.nice(15)
    from .fine import Fine
    from .proof import read
    B, blocks = boxes.bodies(a.hand), read(a.proof)["blocks"]
    blocks = blocks[::max(1, len(blocks) // a.most)] if a.most else blocks
    blocks = sorted(blocks, key=lambda x: x[2])
    i, n = map(int, a.part.split("/"))
    bad, t0 = 0, time.time()
    a.front |= a.hand == "empty"
    for k in range(i, len(B["grasps"]), n):
        T = Table(Fine(B, a.step / 1000, a.steps, a.margin, a.folder, a.extra, [k], depth=a.depth, clear=a.clear), B, k, a.margin)
        if a.front:
            got = np.array([T.joined(*x, front=True) for x in blocks])
            far = got if k == i else far | got                                  # joined within a grasp; leaves with some grasp; comes in with some grasp
            ways = [x for x, g in zip(blocks, got) if g[0] and (x[1] == 36 or a.hand != "empty")]      # empty hand: only ways to the outside count
        else:
            ways = [x for x in blocks if T.joined(*x)]
        bad += len(ways)
        print("grasp", k, "blocks", len(blocks), "with a way", len(ways), ways[:3], round(time.time() - t0), "s", flush=True)
    if a.front:
        assert n == 1, "leaving and coming back can use two grasps: check all of them in one run"
        turned = int((far[:, 1] & far[:, 2] & np.array([x[1] != 36 for x in blocks])).sum())
        print("blocks with a way over the outside", turned)
        bad += turned
    print("PASS" if not bad else "FAIL")
    sys.exit(bool(bad))
