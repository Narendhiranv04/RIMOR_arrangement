"""Layout and retrieval solver for front-extraction-v1. Python 3.10+, no packages.

Does not import checks/corridor.py. Items in this abstraction are interchangeable,
so an inventory is only its size n, and a search state is a set of occupied cells.

  python solver/front_extraction.py solve --items 20 --out runs/toy20.json
  python solver/front_extraction.py ablate --items 20

Zero-relocation bound. Let front[c] be the first occupied row of column c (w if empty).
Every lane test asks only whether a lane is clear down to some depth, so front[] alone
decides which cells are directly reachable. A layout with K=0 therefore has at most
|reachable cells of its profile| items. The maximum over all (w+1)^w profiles is exact.
"""
import argparse
import json
import random
import time
from itertools import product


class Shelf:
    """lane = number of adjacent columns that must be clear. lane=1 is the scored task.

    overhang (lane>1 only): a lane may extend past the shelf side if it covers a real column.
    """

    def __init__(self, w=6, lane=1, overhang=False):
        self.w, self.lane = w, lane
        self.model = "front-extraction-v1" if lane == 1 else f"ablation-lane{lane}-overhang{int(overhang)}"
        starts = range(1 - lane, w) if overhang else range(w - lane + 1)
        bands = [[c for c in range(s, s + lane) if 0 <= c < w] for s in starts]
        self.routes = []                       # per column: (columns, extra depth)
        for c in range(w):
            straight = [(b, 0) for b in bands if c in b]
            side = [(b, 1) for b in bands if c not in b and (c + 1 in b or c - 1 in b)]
            self.routes.append(straight + side)

    def profile(self, occ):
        front = [self.w] * self.w
        for cell in occ:
            r, c = divmod(cell, self.w)
            front[c] = min(front[c], r)
        return front

    def direct(self, front, cell):
        r, c = divmod(cell, self.w)
        return any(all(front[x] >= r + extra for x in cols) for cols, extra in self.routes[c])

    def split(self, front):
        """Cells usable under this profile, as (directly reachable, hidden)."""
        out = [], []
        for c, f in enumerate(front):
            for r in range(f, self.w):
                cell = r * self.w + c
                out[not self.direct(front, cell)].append(cell)
        return out

    def loading(self, cells):
        """Reverse of greedy removal. Removal never blocks anything, so greedy is complete.

        With lane=1 every layout is loadable: each column's first item has a clear straight lane.
        """
        left, out = set(cells), []
        while left:
            front = self.profile(left)
            free = sorted(c for c in left if self.direct(front, c))
            if not free:
                return None
            out += free
            left -= set(free)
        return out[::-1]

    def moves(self, occ, target):
        front = self.profile(occ)
        for src in sorted(occ - {target}):
            if self.direct(front, src):
                rest = occ - {src}
                lifted = self.profile(rest)
                for dst in range(self.w ** 2):
                    if dst not in occ and self.direct(lifted, dst):
                        yield src, dst, rest | {dst}

    def retrieve(self, cells, target, limit=None):
        """Shortest relocation list. (None, True) proves none exists; (None, False) hit limit."""
        start = frozenset(cells)
        seen, layer, depth = {start}, [(start, ())], 0
        while layer:
            for occ, path in layer:
                if self.direct(self.profile(occ), target):
                    return list(path), True
            if depth == limit:
                return None, False
            nxt = []
            for occ, path in layer:
                for src, dst, child in self.moves(occ, target):
                    if child not in seen:
                        seen.add(child)
                        nxt.append((child, path + ((src, dst),)))
            layer, depth = nxt, depth + 1
        return None, True


def zero_capacity(shelf):
    """Exact largest n with a K=0 layout, plus one maximizing profile."""
    best = 0, None
    for front in product(range(shelf.w + 1), repeat=shelf.w):
        direct, _ = shelf.split(front)
        heads = {f * shelf.w + c for c, f in enumerate(front) if f < shelf.w}
        if heads <= set(direct) and len(direct) > best[0]:
            best = len(direct), front
    return best


def aisle(n, w=6):
    """Baseline: empty columns 1, 4, ... ; fill storage back to front, spill to aisle backs."""
    lanes = list(range(1, w, 3))
    if w % 3 == 1:
        lanes.append(w - 1)
    store = [r * w + c for r in reversed(range(w)) for c in range(w) if c not in lanes]
    spill = [r * w + c for r in reversed(range(w)) for c in lanes]
    return (store + spill)[:n]


def candidates(shelf, n, seed=0, fills=20):
    """Layouts ordered by the fewest items that cannot leave directly."""
    ranked = []
    for front in product(range(shelf.w + 1), repeat=shelf.w):
        direct, hidden = shelf.split(front)
        if len(direct) + len(hidden) >= n:
            ranked.append((max(0, n - len(direct)), front, direct, hidden))
    ranked.sort(key=lambda x: x[:2])
    rng = random.Random(seed)
    for blocked, front, direct, hidden in ranked:
        if len(direct) >= n:
            # Deleting items keeps the rest reachable, so any subset works. Keep the deepest.
            yield sorted(direct, reverse=True)[:n]
            continue
        tried = set()
        for _ in range(fills):
            pick = tuple(sorted(rng.sample(hidden, blocked)))
            if pick not in tried:
                tried.add(pick)
                yield sorted(direct + list(pick))


def evaluate(shelf, cells, limit=None):
    """Labelled result in the scorer's format, or None if unloadable or a target is unresolved."""
    order = shelf.loading(cells)
    if order is None:
        return None
    ident = {c: i for i, c in enumerate(cells)}
    front = shelf.profile(cells)
    paths = {}
    for target in sorted(cells, key=lambda c: (shelf.direct(front, c), -c)):   # likely failures first
        paths[target], _ = shelf.retrieve(cells, target, limit)
        if paths[target] is None:
            return None
    plans = []
    for target in cells:
        path = paths[target]
        where, plan = dict(ident), []
        for src, dst in path:
            where[dst] = where.pop(src)
            plan.append([where[dst], dst])
        plans.append(plan)
    return {"model": shelf.model, "cells": list(cells),
            "load": [ident[c] for c in order], "plans": plans}


def cost(result):
    k = [len(p) for p in result["plans"]]
    return max(k), sum(k) / len(k)


def solve(shelf, n, max_k=3, max_layouts=2000):
    """(L, result). L is proved but is only ever 0 or 1, so it is loose once K* exceeds 1.

    U comes from a budgeted search. No result means the budget ran out, not infeasibility.
    """
    cap, _ = zero_capacity(shelf)
    low = int(n > cap)
    for k in range(low, max_k + 1):
        for i, cells in enumerate(candidates(shelf, n)):
            if i == max_layouts:
                break
            result = evaluate(shelf, cells, k)
            if result:
                return low, result
    return low, None


def picture(shelf, cells):
    return "\n".join("  " + " ".join("#" if r * shelf.w + c in cells else "." for c in range(shelf.w))
                     for r in reversed(range(shelf.w))) + "\n  " + "-" * (2 * shelf.w - 1) + " front"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=["solve", "ablate"])
    ap.add_argument("--items", type=int, default=20)
    ap.add_argument("--out")
    a = ap.parse_args()
    if not 1 <= a.items <= 36:
        ap.error("--items must be between 1 and 36")
    if a.mode == "solve":
        shelf = Shelf()
        t = time.perf_counter()
        base = evaluate(shelf, aisle(a.items))
        tb = time.perf_counter() - t
        print("aisle baseline: " + ("no plan" if base is None else "U=%d mean=%.4f" % cost(base))
              + f"  {tb:.3f}s")
        t = time.perf_counter()
        low, best = solve(shelf, a.items)
        ts = time.perf_counter() - t
        if best is None:
            print(f"solver: L={low}, no finite U found  {ts:.3f}s")
            return
        print("solver: L=%d U=%d mean=%.4f  %.3fs" % (low, *cost(best), ts))
        print(picture(shelf, best["cells"]))
        hard = max(range(a.items), key=lambda i: len(best["plans"][i]))
        print(f"hardest target: item {hard} at cell {best['cells'][hard]}, plan {best['plans'][hard]}")
        if a.out:
            with open(a.out, "w", encoding="utf-8") as f:
                json.dump(best, f)
    else:
        for lane, over in ((1, False), (2, True), (2, False), (3, True), (3, False)):
            shelf = Shelf(6, lane, over)
            t = time.perf_counter()
            cap, front = zero_capacity(shelf)
            print(f"lane={lane} overhang={over}: K=0 capacity {cap} at fronts {front}", flush=True)
            low, best = solve(shelf, a.items, max_k=2, max_layouts=300)
            up = "none found" if best is None else "%d mean=%.3f" % cost(best)
            print(f"  n={a.items}: L={low} U={up} (search limit k<=2, 300 layouts)  {time.perf_counter() - t:.1f}s", flush=True)
            if best:
                print(picture(shelf, best["cells"]))


if __name__ == "__main__":
    main()
