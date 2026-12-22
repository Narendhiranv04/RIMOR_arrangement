"""Look for a layout by swapping cells at random: every item served within K relocations, all parking cells reachable.

  python -m sim.swap --tables tab8 --margin 0.008 --moves 3 --seed 86 --out out/three.json

A failed run proves nothing. Limits come from the exact search in sim.onemove.
"""
import argparse
import json
import math
import os
import random
import time

from .onemove import Judge, cells_of
from .reach import BIT, CELLS, bits


def search(judge, items, moves, seed, seconds, climb=None, start=None, log=print):
    rnd, t0 = random.Random(seed), time.time()

    def failing(s, k, cap=99):
        """Items not served within k relocations. The test without parking goes first because it is much faster."""
        judge.moves, bad = k, [t for t in cells_of(s) if not judge.ok(t, s, k)]
        for t in cells_of(s):
            if len(bad) > cap:
                break
            if t not in bad and judge.least(t, s, 250) is None:
                bad.append(t)
        return bad
    s = bits(start or rnd.sample(range(36), items))
    low = max(moves - 1, 0) if climb is None else climb                        # climb on the easier count, then test K
    bad, tried, best = failing(s, low), set(), 99
    while time.time() - t0 < seconds:
        if len(bad) <= 4 and s not in tried and not judge.stuck(s)[0]:
            tried.add(s)
            if not failing(s, moves, 0):
                least = {f"{r},{c}": judge.least(CELLS.index((r, c)), s) for r, c in (CELLS[t] for t in cells_of(s))}
                return dict(moves=max(least.values()), layout=[CELLS[t] for t in cells_of(s)], least=least,
                            mean=sum(least.values()) / items, unload=[CELLS[t] for t in judge.stuck(s)[1]])
        z = s
        for _ in range(1 if rnd.random() < 0.75 else 2):
            a = rnd.choice(bad if bad and rnd.random() < 0.35 else cells_of(z))
            z = z & ~BIT[a] | BIT[rnd.choice([k for k in range(36) if not z >> k & 1])]
        new = failing(z, low, len(bad) + 2)
        if len(new) <= len(bad) or rnd.random() < math.exp((len(bad) - len(new)) / 0.5):
            s, bad = z, new
        if len(bad) < best:
            best = len(bad)
            log(round(time.time() - t0), "s: items not served within", low, "moves:", best, flush=True)
    return None


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.008)
    ap.add_argument("--moves", type=int, default=3)
    ap.add_argument("--items", type=int, default=20)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=3000)
    ap.add_argument("--climb", type=int, help="count items not served within this many moves while searching (default: K - 1)")
    ap.add_argument("--start", help="a layout file to start from")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    r = search(Judge(a.tables, a.margin, a.moves, joined=True), a.items, a.moves, a.seed, a.seconds, a.climb,
               a.start and [CELLS.index(tuple(c)) for c in json.load(open(a.start))["layout"]])
    print(r)
    if r:
        json.dump(r, open(a.out, "w"), indent=1)
