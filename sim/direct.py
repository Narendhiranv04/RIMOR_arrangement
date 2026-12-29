"""Layouts in which boxes are taken out the way they were put in.

Loading leaves an item off its cell along one line, the direction the hand came from, and leaves a box with its sides square to that
direction. A later grip from the same side has that error along the fingers, where it does little harm. A grip at a right angle has it across
the fingers, and one at 45 degrees meets the corners of a box. Both are set by the arrangement: by the cell, by what stands around it when the
item is loaded, and by what stands around it when it is needed.

So every box gets a loading direction (one of 16 yaws), and the relocation model of sim.mixed is asked again with two restrictions:

    loading     the box enters in exactly that direction, in some loading order
    handling    every request handles the box, as a target or on the way, within `NEAR` yaw steps (22.5 degrees each) of it

Both are the same exact route lists, filtered by yaw, so the relocation bound is that of the model without restrictions. An item for which no
direction works is free: it is handled as before. `--who all` gives cylinders a direction as well, which leaves their error along the fingers.
The search minimises, in this order: items that cannot be loaded; items not served within K; free items; the expected failures, a sum over items
that grows with the relocations each needs (`LOAD`); the reserve, which is the number of items not served within K when every item is one width
class (2 to 4 mm in radius) larger; items that left their cell.
Combinations of item, cell and direction for which no loading path was found or which failed when executed can be excluded (`banned`). That is
experience with one planner, not a proof.

  python -m sim.direct --routes routes.parts.jsonl --inventory mixed0 --layout L.json --moves 3 --what fixed|assign|cells --out new.json
"""
import argparse
import json
import random
import time
from pathlib import Path

import numpy as np

from .mixed import CELLS, LEVELS, OUT, Moves, kind, smallest

LOAD = 0, 1, 4, 6                                     # weight of an item that needs 0 to 3 relocations: how requests failed in development, relative to none
STAY = 0.25                                           # what it costs, in the same unit, that an item leaves a cell where the planner has served it
YAWS, NEAR, FREE = 16, 1, 16                          # yaw k: the hand stands at 22.5 k degrees as seen from the item; FREE: no direction


def yaw_of(approach):
    """The yaw of a hand that approaches at this angle (deg)."""
    return round((approach + 180) / 22.5) % YAWS


def approach_of(yaw):
    return (22.5 * yaw + 360) % 360 - 180


def risk(box, turn):
    """An order, not a probability: the share of the landing error that lies across the fingers when an item is gripped `turn` yaw steps away
    from its loading direction, and 2 more if the fingers meet the corners of a box."""
    a = np.radians(22.5 * turn)
    return round(abs(float(np.sin(a))) + (2 if box and abs(np.sin(2 * a)) > 0.99 else 0), 6)


class Directed:
    """Relocation counts with a direction for some items. Class k + 6 (d + 1) is class k restricted to direction d."""
    banned, wanted, weights = frozenset(), (), LOAD

    def __init__(self, parts, near=NEAR):
        by = {}
        for g, w, y, rows, *_ in parts:
            for t, c, u in rows:
                by.setdefault((3 * LEVELS[g][0] + w, t, c), {}).setdefault(y, []).append(u)
        free = [(k, t, c, smallest([u for us in v.values() for u in us])) for (k, t, c), v in by.items()]

        def close(n):
            out = []
            for (k, t, c), v in by.items():
                for d in range(YAWS):
                    us = [u for i in range(-n, n + 1) for u in v.get((d + i) % YAWS, [])]
                    if us:
                        out.append((k + 6 * (d + 1), t, c, smallest(us)))
            return out
        self.use, self.load = Moves(free + close(near)), Moves(free + close(0))

    @staticmethod
    def at(kinds, cells, ways):
        at = [-1] * 36
        for k, c, d in zip(kinds, cells, ways):
            at[c] = k + (0 if d == FREE else 6 * (d + 1))
        return at

    def score(self, kinds, cells, ways, k, start=None):
        at = self.at(kinds, cells, ways)
        need = self.use.all(at, k)[0]
        _, stuck, order = self.load.all(at, 0)
        n = need[need >= 0]
        away, late, reserve = 0 if start is None else sum(a != b for a, b in zip(cells, start)), int((n > k).sum()), 99
        if not stuck and not late:
            n2 = self.use.all(self.at([q + (q % 3 < 2) for q in kinds], cells, ways), k)[0]
            reserve = int((n2 > k).sum())
        bad = sum((i, c, d) in self.banned for i, (c, d) in enumerate(zip(cells, ways)))
        return (stuck + bad, late, sum(d == FREE for d, w in zip(ways, self.wanted) if w), sum(self.weights[min(x, 3)] for x in n.tolist()), reserve, away), need, order


def search(M, kinds, wanted, cells, ways, k, evals, seed, what):
    """Local search from a layout. what: fixed (directions only), assign (and swaps of two items), cells (and moves to empty cells)."""
    M.wanted, rnd, start = wanted, random.Random(seed), list(cells)
    boxes, cells, ways = [i for i, w in enumerate(wanted) if w], list(cells), list(ways)
    now = best = M.score(kinds, cells, ways, k, start)[0]
    keep, trace = (cells, ways), [(0, now)]
    for n in range(1, evals):
        c, d, r = list(cells), list(ways), rnd.random()
        if r < 0.4 or what == "fixed":
            i = rnd.choice(boxes)
            d[i] = rnd.choice([FREE, *range(YAWS)])
        else:
            i = rnd.randrange(len(c))
            if what == "cells" and r < 0.7:
                c[i] = rnd.choice([x for x in range(36) if x not in c])
            else:
                j = rnd.choice([j for j in range(len(c)) if j != i])
                c[i], c[j] = c[j], c[i]
            for x in (i, *([j] if c[i] in cells and c[i] != cells[i] else [])):    # a box in a new cell needs another direction as often as not
                if wanted[x] and rnd.random() < 0.7:
                    d[x] = rnd.choice([FREE, *range(YAWS)])
        v = M.score(kinds, c, d, k, start)[0]
        if v <= now:
            cells, ways, now = c, d, v
            if v < best:
                best, keep = v, (c, d)
                trace.append((n, v))
    return best, *keep, trace


def anneal(M, kinds, cells, k, evals, seed, hot=3.0, cold=0.1, stay=STAY):
    """Cells with few expected failures (`LOAD`), without directions, by simulated annealing: swaps of two items of different classes and moves to
    empty cells. An item that is not served within K counts 20, one that cannot be loaded 100. stay: what it costs that an item leaves the cell it
    starts in. The planner has served it there; in a new cell it may not, although the model says so. Returns (energy, cells) of the best layout seen."""
    rnd, cells, cost = random.Random(seed), list(cells), (*M.weights[:k + 1], *[20] * 4)
    start = list(cells)

    def energy(c):
        at = [-1] * 36
        for q, x in zip(kinds, c):
            at[x] = q
        need, stuck, _ = M.use.all(at, k)
        out = sum((i, x, FREE) in M.banned for i, x in enumerate(c))           # given up for this item in every direction
        return 100 * (stuck + out) + sum(cost[min(n, k + 1)] for n in need.tolist() if n >= 0) + stay * sum(x != y for x, y in zip(c, start))
    now = energy(cells)
    best = now, list(cells)
    for n in range(evals):
        c, i = list(cells), rnd.randrange(len(cells))
        if rnd.random() < 0.5:
            c[i] = rnd.choice([x for x in range(36) if x not in c])
        else:
            j = rnd.choice([j for j in range(len(c)) if j != i])
            c[i], c[j] = c[j], c[i]
        v = energy(c)
        if v <= now or rnd.random() < np.exp((now - v) / (hot * (cold / hot) ** (n / evals))):
            cells, now = c, v
            if v < best[0]:
                best = v, list(c)
    return best


def record(M, objs, kinds, cells, ways, k):
    """The layout file that sim.mixed and sim.trials read, with the directions beside it."""
    v, need, order = M.score(kinds, cells, ways, k)
    return dict(layout=[list(CELLS[c]) for c in cells], unload=[list(CELLS[c]) for c in order], least={"%d,%d" % CELLS[c]: int(need[c]) for c in cells},
                directions={"%d,%d" % CELLS[c]: approach_of(d) for c, d in zip(cells, ways) if d != FREE}, score=v)


if __name__ == "__main__":
    from .scenes import inventory
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True, help="the .parts.jsonl file of sim.mixed compile: routes by yaw")
    ap.add_argument("--inventory", required=True)
    ap.add_argument("--layout", required=True)
    ap.add_argument("--moves", type=int, default=3)
    ap.add_argument("--what", choices=("fixed", "assign", "cells"), default="cells")
    ap.add_argument("--who", choices=("box", "all"), default="all")
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--evals", type=int, default=20000)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    t0, objs = time.process_time(), inventory(a.inventory, 20)
    M = Directed([r for r in map(json.loads, open(a.routes)) if isinstance(r, list)])            # the first line of newer files says what they were made from
    cells, kinds = [CELLS.index(tuple(c)) for c in json.load(open(a.layout))["layout"]], [kind(o) for o in objs]
    wanted, got = [a.who == "all" or o["shape"] == "box" for o in objs], []
    for seed in range(a.seeds):
        got.append(search(M, kinds, wanted, cells, [FREE] * len(objs), a.moves, a.evals, seed, a.what))
        print(seed, got[-1][0], got[-1][3][-3:], round(time.process_time() - t0, 1), "CPU s", flush=True)
    b = min(got, key=lambda g: g[0])
    a.out.write_text(json.dumps(dict(record(M, objs, kinds, b[1], b[2], a.moves), inventory=a.inventory, what=a.what, scores=[g[0] for g in got], cpu_s=round(time.process_time() - t0, 1)), indent=1))
