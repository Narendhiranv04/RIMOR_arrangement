"""Superseded by sim/fine.py. Route lists that no continuous motion can beat, if the hand keeps its yaw until the item is almost outside.

Correction of 29 December 2026: the planner may turn the item from x = 0.21 m on (extract.STRIP), and this file ends the fixed yaw only at 0.13 m. So its limits hold for a
narrower rule than the planner's.

  GRID_MM=1 python -m sim.outer --out outer5.json                    (then: python -m sim.bound --routes outer5.json --moves 1 --out o1.json)

At a fixed yaw the hand and the item in it only slide, so their configuration space is the plane. Links 6 and 7 at the grasp depend on joint 7 alone.
This model keeps: hand and item against other items and the sides and back of the shelf along the whole way, the arm's length along the whole way, and
links 6 and 7 against other items where an item is gripped and where it is set down. Every distance is lowered by the largest error of the grid (footprint.SLACK),
every joint-7 angle by half a step (Shelf.wrist_gaps), so a motion that exists is never missed. It leaves out: links 1 to 5, links 6 and 7 on the way, joint
limits, the shelf against the arm, the empty hand's way in and out, and what a relocation needs besides an empty cell (its ways are too many to list; see
LIMIT). All of these can only forbid more.
Rules kept from the planner: 16 yaws, two grasp heights, a fixed yaw while an item is carried, level hand, clearance to items, no reaching over items, cell centres.
"""
import argparse
import ctypes as C
import json
import os
import time
from multiprocessing import get_context

import numpy as np

from .capacity import CELLS, Planar
from .footprint import SLACK, STEP, X, Y
from .routes import ALL, BIT, OUT, P, library, smallest, routes

M, Y16, LIMIT = None, None, 0                            # ways listed per move between two cells before the move is allowed always. 0: moves are not modelled


def start(size, height, margin):
    global M
    M = Planar(size, height, "open", margin, True)


def antichain(masks, room=23):
    """Joint-7 angles that block least. More than `room` of them are merged by keeping only what they share, which can only allow more."""
    masks = smallest({int(m) for m in masks})
    while len(masks) > room:
        a, b = min(((a, b) for i, a in enumerate(masks) for b in masks[:i]), key=lambda x: (x[0] ^ x[1]).bit_count())
        masks = smallest([m for m in masks if m not in (a, b)] + [a & b])
    return masks


class Plane:
    """One yaw as a table for sim/native/ways.cc: one node per place, and at each cell one node per joint-7 angle that matters for a grasp there."""

    def __init__(self, k):
        nx, ny = len(X), len(Y)
        block = np.zeros(nx * ny, np.uint64)
        for c in ALL:
            block |= np.where(M.block[k][c].ravel(), np.uint64(BIT[c]), np.uint64(0))
        cell = [i * ny + j for i, j in M.at]
        extra = {}
        for t in ALL:
            ok = M.wrist[k][t]                                                   # rows: height and joint 7; columns: cells that may be occupied
            extra[cell[t]] = antichain(sum(BIT[c] for c in ALL if c != t and not r[c]) for r in np.unique(ok, axis=0))
        n = np.ones(nx * ny, np.int64)
        for x, ms in extra.items():
            n[x] = len(ms) + 1                                                 # and one node without them, for an item that only passes here
        first = np.r_[0, np.cumsum(n)].astype(np.int32)
        key, mask = np.zeros(first[-1], np.int32), np.zeros(first[-1], np.uint64)
        for x, ms in extra.items():
            for i, m in enumerate(ms):                                         # three steps of joint 7 and eight branches: all neighbours of each other
                key[first[x] + i], mask[first[x] + i] = i, m
            key[first[x] + len(ms)] = len(ms)
        s = [np.arange(first[x], first[x + 1] - 1, dtype=np.int32) for x in cell]                     # grasps: the node for passing is none
        L = self.L = library()
        u8, i32, u64 = (lambda a: P(a, C.c_uint8)), (lambda a: P(a, C.c_int32)), (lambda a: P(a, C.c_uint64))
        self.keep = K = dict(first=first, key=key, mask=mask, q=np.zeros((first[-1], 7), np.float32), block=block, opened=M.open[k].ravel().astype(np.uint8), node=np.array(cell, np.int32),
                             goal=np.repeat(M.outside, ny).astype(np.uint8), at=np.r_[0, np.cumsum([len(x) for x in s])].astype(np.int32), start=np.concatenate(s))
        self.g = C.c_void_p(L.graph(nx, ny, 3, i32(first), i32(key), P(K["q"], C.c_float), u64(mask), C.c_float(0.35), 0))
        self.y = C.c_void_p(L.yaw(self.g, None, nx * ny, 1, u64(block), u8(K["opened"]), u8(K["goal"]), None, u64(block), None, None, u8(K["opened"]), i32(K["node"]), i32(K["at"]), i32(K["start"]), i32(K["start"])))

    def can(self, t, c, others):
        return bool(self.L.can(self.y, t, c, C.c_uint64(others)))


def ready():
    global Y16
    if Y16 is None:
        Y16 = [Plane(k) for k in range(len(M.az))]
        rng = np.random.default_rng(0)
        for _ in range(300):                                                   # the same question to the original planar code
            k, t = int(rng.integers(len(M.az))), int(rng.integers(36))
            o = frozenset(int(c) for c in rng.choice([c for c in ALL if c != t], int(rng.integers(0, 14)), replace=False))
            assert M.leaves(t, o, k) == Y16[k].can(t, OUT, sum(BIT[c] for c in o)), (k, t, sorted(o))


def job(t):
    """All smallest ways of the item at cell t, over all yaws together."""
    ready()
    t0, out, n, free = time.time(), [], 0, 0
    for c in [OUT, *ALL]:
        if c == t:
            continue
        order = list(Y16)

        def works(o):
            for i, y in enumerate(order):
                if y.can(t, c, o):
                    order.insert(0, order.pop(i))
                    return True
            return False
        if c != OUT and not LIMIT:
            out, free = out + [(t, c, BIT[c])], free + 1
            continue
        r, m = routes(works, (1 << 36) - 1 & ~BIT[t] & ~(BIT[c] if c < 36 else 0), None if c == OUT else LIMIT)
        n += m
        if r is None:                                                          # too many ways to list: allow the move whatever stands around
            r, free = [0], free + 1
        out += [(t, c, u | (BIT[c] if c < 36 else 0)) for u in r]
    return t, out, n, round(time.time() - t0), free


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--size", type=float, default=0.018)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    library()
    got, t0, queries, freed = {}, time.time(), 0, 0
    with get_context("spawn").Pool(a.workers, start, (a.size, 0.15, a.margin)) as pool:
        for k, r, n, s, f in pool.imap_unordered(job, ALL):
            queries, freed = queries + n, freed + f
            for t, c, u in r:
                got.setdefault((t, c), []).append(u)
            print("cell", k, "routes", len(r), "queries", n, "s", s, "moves always allowed", f, flush=True)
    rows = [(t, c, smallest(v)) for (t, c), v in sorted(got.items())]
    json.dump(dict(model="outer", margin=a.margin, size=a.size, grid_mm=STEP * 1000, slack_mm=SLACK * 1000, queries=queries, always_allowed=freed, seconds=round(time.time() - t0), routes=rows), open(a.out, "w"))
    print(sum(len(v) for t, c, v in rows if c == OUT), "smallest ways out,", sum(len(v) for t, c, v in rows if c != OUT), "between cells;", queries, "queries", round(time.time() - t0), "s")
