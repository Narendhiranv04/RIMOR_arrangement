"""Second check of the blocks in a proof for continuous motion, with other code than the search: NumPy and SciPy instead of native/fine.cc.

  python -m sim.recheck out/cont_0_16.json.gz --folder data/fine --step 3.75 --steps 128 --extra 2 --depth 9 --margin 0.006 --clear 0.005 [--part 0/2] [--front]

For each block (a, b, B) and each of the 32 grasps: the boxes that are stored as shut (by the shelf, or while cells of B are occupied) are taken as shut, those that an item in B
certainly shuts by the hand, link 7, the carried item or link 6 are computed here again, and no chain of the remaining boxes may join a to b, with the item exactly at the cell centre at both ends. What this trusts are the stored
statements about single boxes; checks/test_fine.py tests those against the planner's own collision checks.
"""
import argparse
import ctypes as C
import hashlib
import os
import subprocess
import sys
import time
from pathlib import Path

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
        self.hits = {}
        hands = [hull2((v @ R7.T + p7)[:, :2]) for f, v in B["parts"] if f > 6]
        wrist = []
        for f, v in B["parts"]:
            if f == 6:
                w = np.hypot(v[:, 0] - A6, v[:, 2]).max()
                for n in range(F.nf):
                    R6 = R7 @ rz(np.pi - 2 * np.pi * n / F.nf) @ RXP
                    wrist.append((n, hull2((v @ R6.T + p7 + R6 @ [-A6, -D6, 0])[:, :2]), R0 + margin - flat - 2 * w * np.sin(np.pi / F.nf / 2)))

        # An item is hit or not by where it stands as seen from the hand. Cell centres are grid points, so this is worked out once and shifted.
        m = int(np.ceil(0.36 / F.step))
        off = F.step * np.arange(-m, m + 1)
        rel = np.stack([v.ravel() for v in np.meshgrid(off, off, indexing="ij")], 1)
        near, hit = np.flatnonzero(np.hypot(*rel.T) < 0.36), np.zeros((len(rel), F.nf), bool)
        if B["hand"] != "empty":
            hit[np.hypot(*rel.T) < 2 * R0 + margin - flat - 1e-6] = True
        for h in hands:
            hit[near[distance(h, rel[near]) < R0 + margin - flat]] = True
        for n, h, lim in wrist:
            hit[near[distance(h, rel[near]) < lim], n] = True
        hit = hit.reshape(len(off), len(off), F.nf)

        def cell(c):
            i, j = (np.round((XY[c][d] - v) / F.step).astype(int) + m for d, v in ((0, F.X), (1, F.Y)))
            assert abs(XY[c][0] - F.X - off[np.clip(i, 0, 2 * m)])[(i >= 0) & (i <= 2 * m)].max() < 1e-9
            out, a, b = np.zeros(self.shape, bool), np.flatnonzero((i >= 0) & (i <= 2 * m)), np.flatnonzero((j >= 0) & (j <= 2 * m))
            out[np.ix_(a, b)] = hit[np.ix_(i[a], j[b])]
            return out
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


class Merged:
    """Table, for ways to the front only, much faster. Boxes that hang together and are shut by the same items are one node, found once per grasp. A block
    then asks which nodes hang together with the start; that region is small, because the block shuts it in."""
    def __init__(self, T):
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        self.T, n = T, int(np.prod(T.shape))
        near = np.zeros(T.shape, np.uint64)
        for c in range(36):
            near[T.cell(c)] |= np.uint64(1) << np.uint64(c)
        near = near.ravel()
        o = np.argsort(T.box, kind="stable")
        box, cells = T.box[o], T.cells[o]
        mix = lambda x: (x * np.uint64(0x9E3779B97F4A7C15)) ^ (x * np.uint64(0xC2B2AE3D27D4EB4F) >> np.uint64(29))
        cuts = np.zeros(n, np.uint64)                                           # one number for the set of statements about a box
        np.add.at(cuts, box, mix(cells + np.uint64(1)))
        name = np.unique(np.stack([near, cuts], 1), axis=0, return_inverse=True)[1].ravel()
        free = T.open.ravel()
        idx = np.arange(n).reshape(T.shape)
        pairs = [(idx[:-1].ravel(), idx[1:].ravel()), (idx[:, :-1].ravel(), idx[:, 1:].ravel()), (idx.ravel(), np.roll(idx, -1, 2).ravel())]      # joint 7 is a ring
        pairs = [(p[k], q[k]) for p, q in pairs for k in [free[p] & free[q]]]
        p, q = (np.concatenate(x) for x in zip(*pairs))
        same = name[p] == name[q]
        lab = connected_components(coo_matrix((np.ones(same.sum(), bool), (p[same], q[same])), shape=(n, n)), directed=False)[1]
        used, lab = np.unique(np.where(free, lab, -1), return_inverse=True)
        lab = lab.ravel() - (used[0] == -1)                                     # -1: shut by the shelf
        m = len(used) - (used[0] == -1)
        self.near = np.zeros(m, np.uint64)
        self.near[lab[free]] = near[free]
        first = np.full(m, -1)
        first[lab[free][::-1]] = np.flatnonzero(free)[::-1]                      # one box of every node: its statements hold for the node
        lo, hi = np.searchsorted(box, first), np.searchsorted(box, first, side="right")
        self.cuts = [sorted({int(x) for x in cells[a:b]}) for a, b in zip(lo, hi)]
        for a, b, k in zip(lo[::97], hi[::97], range(0, m, 97)):                # the numbers above stand for sets: look at some in full
            v = np.flatnonzero(lab == k)
            for i in (v[0], v[-1]):
                assert {int(x) for x in cells[np.searchsorted(box, i):np.searchsorted(box, i, side="right")]} == set(self.cuts[k]) and near[i] == self.near[k]
        e = np.unique(np.sort(np.stack([lab[p[~same]], lab[q[~same]]], 1), axis=1), axis=0)
        e = np.concatenate([e, e[:, ::-1]])
        e = e[np.argsort(e[:, 0], kind="stable")]
        self.to, self.at = e[:, 1].astype(np.int32), np.searchsorted(e[:, 0], np.arange(m + 1)).astype(np.int64)
        self.first = np.r_[0, np.cumsum([len(c) for c in self.cuts])].astype(np.int64)
        self.flat = np.array([x for c in self.cuts for x in c], np.uint64)
        self.goal = np.zeros(m, np.uint8)
        g = np.unique(lab.reshape(T.shape)[T.goal])
        self.goal[g[g >= 0]] = 1
        self.todo, self.seen, self.L = np.zeros(m, np.int32), np.zeros(m, np.uint8), kernel()
        self.start = []
        for c in range(36):                                                     # nodes at each cell centre, with what forbids a stand exactly there
            if T.F.ball:                                                        # every box that touches the disc around the centre
                m = int(T.F.ball / T.F.step + 1.5)
                gap = np.maximum(0, abs(np.arange(-m, m + 1)) * T.F.step - T.F.step / 2)
                ij = [(T.at[c][0] + i - m, T.at[c][1] + j - m) for i in range(2 * m + 1) for j in range(2 * m + 1) if np.hypot(gap[i], gap[j]) <= T.F.ball + 1e-9]
                self.start.append([(int(k), []) for i, j in ij if 0 <= i < T.shape[0] and 0 <= j < T.shape[1] for k in np.unique(lab.reshape(T.shape)[i, j]) if k >= 0])
                continue
            row = lab.reshape(T.shape)[T.at[c]]
            self.start.append([(int(k), [int(need) for cell, st, need in T.spot if cell == c and st == s]) for s, k in enumerate(row) if k >= 0])
        self.size = m, len(e) // 2

    def way(self, a, B):
        """Is there a way from cell a to the front with the cells B occupied?"""
        o, p = sum(1 << c for c in B), lambda x: x.ctypes.data_as(C.c_void_p)
        s = np.array([k for k, needs in self.start[a] if not any(not c & ~o for c in needs)], np.int32)
        return bool(self.L.within(len(self.near), p(self.near), p(self.first), p(self.flat), p(self.at), p(self.to), p(self.goal), C.c_uint64(o), p(s), len(s), p(self.todo), p(self.seen)))


def kernel():
    """sim/native/within.c, compiled once."""
    here = Path(__file__).parent / "native"
    text = (here / "within.c").read_bytes()
    so = Path(os.environ.get("ARM_BUILD", here)) / f"within-{hashlib.sha256(text).hexdigest()[:12]}.so"
    if not so.exists():
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["gcc", "-O2", "-shared", "-fPIC", str(here / "within.c"), "-o", str(tmp)], check=True)
        tmp.replace(so)
    return C.CDLL(str(so))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("proof", nargs="+")
    ap.add_argument("--folder", default="data/fine")
    ap.add_argument("--step", type=float, default=3.75)
    ap.add_argument("--steps", type=int, default=128)
    ap.add_argument("--extra", type=int, default=2)
    ap.add_argument("--depth", type=int, default=9)
    ap.add_argument("--ends", type=int, default=0, help="as for sim.certify")
    ap.add_argument("--margin", type=float, help="m; what a proof says about its conditions is used, and another value here is refused")
    ap.add_argument("--clear", type=float)
    ap.add_argument("--part", default="0/1", help="i/n: every n-th grasp, starting with the i-th")
    ap.add_argument("--front", action="store_true", help="a relocated item may also leave the shelf with one grasp and come back with another. Needs all grasps in one run")
    ap.add_argument("--hand", choices=boxes.WIDTH)
    ap.add_argument("--most", type=int, help="only this many blocks, evenly spread")
    ap.add_argument("--skip", type=int)
    ap.add_argument("--gap", type=float)
    ap.add_argument("--off", type=float, help="needs --merged")
    ap.add_argument("--stop", type=float, help="needs --merged")
    ap.add_argument("--merged", action="store_true", help="the faster check: ways to the front, and under rule I blocks between two cells as well")
    ap.add_argument("--compare", type=int, default=0, help="with --merged: this many blocks of each grasp, half of them with a cell taken out, by both checks")
    a = ap.parse_args()
    os.nice(15)
    from .fine import Fine
    from .proof import claims, read
    said = [claims(read(f)["rule"]) for f in a.proof]
    if any(x != said[0] for x in said):
        raise SystemExit("REFUSED: these proofs speak about different conditions")
    for name, v in said[0].items():
        v = v / 1000 if name in ("margin", "clear") else v
        if name == "turn":
            if v and not a.front:
                raise SystemExit("REFUSED: this proof allows turning outside, which needs --front")
        elif getattr(a, name) not in (None, v):
            raise SystemExit(f"REFUSED: the proof speaks about {name} = {v}, not {getattr(a, name)}")
        else:
            setattr(a, name, v)
    assert not (a.off or a.stop) or a.merged and not a.compare
    a.margin -= a.off / 1000
    B, blocks = boxes.bodies(a.hand, a.gap and a.gap / 1000), sorted({(x, y, tuple(sorted(S))) for f in a.proof for x, y, S in read(f)["blocks"]})
    blocks = blocks[::max(1, len(blocks) // a.most)] if a.most else blocks
    blocks = sorted(blocks, key=lambda x: x[2])
    i, n = map(int, a.part.split("/"))
    bad, t0 = 0, time.time()
    a.front |= a.hand == "empty" and not a.merged
    for k in range(i, len(B["grasps"]), n):
        T = Table(Fine(B, a.step / 1000, a.steps, a.margin, a.folder, a.extra, [k], depth=a.depth, clear=a.clear, skip=a.skip, ball=a.off / 1000, stop=a.stop / 1000, ends=a.ends), B, k, a.margin)
        if a.merged:
            assert a.hand == "empty" or all(b == 36 for _, b, _ in blocks)
            G = Merged(T)
            ways = [x for x in blocks if x[1] == 36 and G.way(x[0], x[2])]
            got = np.array([b < 36 and G.way(x, S) for x, b, S in blocks]), np.array([b < 36 and G.way(b, S) for x, b, S in blocks])      # rule I: to a with some grasp, away from b with some grasp
            pair = got if k == i else tuple(p | q for p, q in zip(pair, got))
            if a.compare:
                pick = [blocks[j] for j in np.random.default_rng(k).choice(len(blocks), a.compare)]
                pick = [(x, y, B if j % 2 else B[:j % len(B)] + B[j % len(B) + 1:]) for j, (x, y, B) in enumerate(pick) if B]
                same = [(G.way(x, B), bool(T.joined(x, y, B))) for x, y, B in pick if y == 36]
                assert all(p == q for p, q in same), "the two checks differ"
                print("grasp", k, "nodes and edges", G.size, "both checks agree on", len(same), "questions,", sum(p for p, _ in same), "with a way", flush=True)
        elif a.front:
            got = np.array([T.joined(*x, front=True) for x in blocks])
            far = got if k == i else far | got                                  # joined within a grasp; leaves with some grasp; comes in with some grasp
            ways = [x for x, g in zip(blocks, got) if g[0] and (x[1] == 36 or a.hand != "empty")]      # empty hand: only ways to the outside count
        else:
            ways = [x for x in blocks if T.joined(*x)]
        bad += len(ways)
        print("grasp", k, "blocks", len(blocks), "with a way", len(ways), ways[:3], round(time.time() - t0), "s", flush=True)
    if a.merged:
        both = int((pair[0] & pair[1]).sum())
        print("blocks", len(blocks), "of these between two cells", sum(x[1] < 36 for x in blocks), "with a way over the outside", both)
        assert not both or n == 1
        bad += both
        if any(x[1] < 36 for x in blocks) and n > 1:
            print("only a part of the grasps: blocks between two cells are not settled")
    if a.front:
        assert n == 1, "leaving and coming back can use two grasps: check all of them in one run"
        turned = int((far[:, 1] & far[:, 2] & np.array([x[1] != 36 for x in blocks])).sum())
        print("blocks with a way over the outside", turned)
        bad += turned
    print("PASS" if not bad else "FAIL")
    sys.exit(bool(bad))
