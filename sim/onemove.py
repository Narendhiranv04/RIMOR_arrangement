"""Layouts of identical cylinders whose worst item needs at most K relocations, over all arm configurations.

  python -m sim.onemove --tables tables --moves 0 --out out/zero.json            (most items with K = 0)
  python -m sim.onemove --tables tables --moves 1 --items 20 --out out/one.json  (a 20-item layout with K <= 1)

A constraint solver (OR-Tools CP-SAT) proposes a layout. Each item is checked against the arm tables. Every item that needs more than K moves
yields a cut: a smallest set of items that already causes the failure, so no layout may contain all of them. Removing items
never closes a route, which makes the cuts valid. A moved item must itself be reachable, and it is then treated as
gone; where it is put down is settled afterwards (sim.witness). A layout must also be loadable: some order empties it.
"""
import argparse
import json
import os
import time
from multiprocessing import get_context

import numpy as np

from .reach import BIT, CELLS, bits, load

ALL = range(36)
cells_of = lambda s: [k for k in ALL if s >> k & 1]


class ParkingLimit(Exception):
    """A finite search stopped before exhausting the requested depth."""


class Judge:
    def __init__(self, tables, margin, moves, shift=False, joined=False, real=False, relaxed=False):
        """shift: a moved item needs an empty cell to go to, not the front (the exact need, for lower bounds).
        real: every moved item must be set down in a reachable cell and stays there (exact at grid resolution).
        relaxed: for limits. A moved item only has to be gripped and lifted, and is then gone. See Reach."""
        self.R, self.moves, self.shift, self.memo = load(tables, margin=margin, joined=joined, relaxed=relaxed), moves, shift, {}
        self.real = real

    def ok(self, t, s, k=None):
        """Can the item at t be served within k moves when the cells in s (t included) are occupied?"""
        k, d = self.moves if k is None else k, self.R.direct
        if d(t, s)[0]:
            return True
        if not k:
            return False
        key = t, s, k
        if key not in self.memo:
            if len(self.memo) > 2_000_000:
                self.memo.clear()
            # the last move must take away an item that blocks t; an earlier one may only open the way to it
            near = d(t, s)[1] if k == 1 else s
            self.memo[key] = any(self.movable(o, s) and self.ok(t, s & ~BIT[o], k - 1) for o in cells_of(near & s & ~BIT[t]))
        return self.memo[key]

    def good(self, t, s):
        """The test the search uses. With `real`, ok() is a cheap necessary condition tried first."""
        return self.ok(t, s) and (not self.real or self.least(t, s) is not None)

    def movable(self, o, s):
        """shift: some empty cell can take the item, with the hand getting out again. Otherwise a test that is faster and
        never stricter: the item can leave or reach another empty cell. "Can leave" alone would lose valid plans."""
        if self.R.relaxed:
            if (key := ("held", o, s)) not in self.memo:
                self.memo[key] = self.R.held(o, s)
            return self.memo[key]
        if not self.shift:
            return self.R.direct(o, s, True)[0]
        return any(self.R.parks(o, c, s & ~BIT[o]) for c in ALL if not s >> c & 1)

    def sequences(self, s, t, k, spend=None):
        """Relocation lists [(cell, new cell), ...] of length <= k after which the item at t can leave, with every
        moved item set down on the shelf by a hand that can get out again."""
        d = self.R.direct
        if d(t, s)[0]:
            yield []
            return
        if not k:
            return
        for o in cells_of(s & ~BIT[t]):
            rest = s & ~BIT[o]
            if not d(o, s, True)[0] or not self.ok(t, rest, k - 1):
                continue
            for c in [c for c in ALL if not s >> c & 1]:
                if spend is not None:
                    spend()
                if self.ok(t, rest | BIT[c], k - 1) and self.R.parks(o, c, rest):
                    for more in self.sequences(rest | BIT[c], t, k - 1, spend):
                        yield [(CELLS[o], CELLS[c])] + more

    def least(self, t, s, budget=float("inf")):
        """Return a depth or None within this search model. Raise ParkingLimit on truncation."""
        def spend():
            nonlocal budget
            if budget <= 0:
                raise ParkingLimit
            budget -= 1

        key = "least", t, s, self.moves
        if key not in self.memo:
            # An interrupted search unwinds before either a miss or a depth is cached.
            for k in range(self.moves + 1):
                if next(self.sequences(s, t, k, spend), None) is not None:
                    self.memo[key] = k
                    break
            else:
                self.memo[key] = None
        return self.memo[key]

    def cut(self, t, s, rng):
        """A smallest set containing t (no member can be dropped) that still fails."""
        keep, test = s, self.good if self.ok(t, s) else self.ok
        if not self.moves:
            keep = self.R.direct(t, s)[1] | BIT[t]
        for o in rng.permutation(cells_of(keep & ~BIT[t])):
            if not test(t, keep & ~BIT[int(o)]):
                keep &= ~BIT[int(o)]
        return keep

    def stuck(self, s):
        """What remains after removing every item that can leave, in any order. 0 if the layout can be loaded."""
        order = []
        while True:
            out = next((k for k in cells_of(s) if self.R.direct(k, s)[0]), None)
            if out is None:
                return s, order
            order.append(out)
            s &= ~BIT[out]


J = None


def start(*args):
    global J
    J = Judge(*args)


def work(job):
    t, s, seed, routes, blocks = job
    R = J.R
    for mine, new in ((R.routes, routes), (R.blocks, blocks)):
        for k, us in new:
            mine[k] += [u for u in us if u not in mine[k]]
    n = [(len(R.routes[k]), len(R.blocks[k])) for k in range(72)]
    fail = not J.good(t, s)
    cuts = {J.cut(t, s, np.random.default_rng((seed, t, k))) for k in range(3)} if fail else set()
    return t, fail, cuts, [(k, R.routes[k][n[k][0]:]) for k in range(72) if len(R.routes[k]) > n[k][0]], \
        [(k, R.blocks[k][n[k][1]:]) for k in range(72) if len(R.blocks[k]) > n[k][1]]


def propose(cuts, items, bound, rng, it):
    """A layout that respects every cut: with `items` items, or with as many as possible. (chosen, bound, status)."""
    from ortools.sat.python import cp_model
    m = cp_model.CpModel()
    x = [m.new_bool_var(str(k)) for k in ALL]
    for c in cuts:
        m.add_bool_or([x[k].negated() for k in cells_of(c)])
    if items:
        m.add(sum(x) == items)
    else:
        m.add(sum(x) <= bound)
        m.maximize(sum(x))
    v = cp_model.CpSolver()
    v.parameters.num_workers, v.parameters.random_seed, v.parameters.max_time_in_seconds = 7, it, 1800
    r = v.solve(m)
    if r == cp_model.INFEASIBLE:
        return None, bound, "none"
    if r not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        return None, bound, "limit"
    if not items:
        bound = min(bound, int(np.floor(v.best_objective_bound + 1e-6)))
    return np.array([v.value(y) for y in x]) > 0.5, bound, "ok"


def solve(tables, margin, moves, items, workers, seconds, save=None, shift=False, joined=False, real=False, relaxed=False, log=print):
    setup = tables, margin, moves, shift, joined, real, relaxed
    judge = Judge(*setup)
    cuts, t0, rng, bound, it = [], time.time(), np.random.default_rng(0), 36, 0
    news = [], []
    if save and os.path.exists(save):
        cuts = json.load(open(save))
    with get_context("spawn").Pool(workers, start, setup) as pool:
        while time.time() - t0 < seconds:
            it += 1
            x, bound, status = propose(cuts, items, bound, rng, it)
            if x is None:
                return dict(status=status, bound=bound, cuts=len(cuts), rounds=it, seconds=round(time.time() - t0))
            s = bits(np.flatnonzero(x))
            sends = news
            news = [], []
            fails = 0
            for t, fail, cs, r, b in pool.imap_unordered(work, [(t, s, it, *sends) for t in cells_of(s)]):
                fails += fail
                cuts += [c for c in cs if c not in cuts]
                news[0].extend(r); news[1].extend(b)
                for mine, new in ((judge.R.routes, r), (judge.R.blocks, b)):
                    for k, us in new:
                        mine[k] += [u for u in us if u not in mine[k]]
            left = 0
            if not fails:
                left, order = judge.stuck(s)
                if left:
                    cuts.append(left)
            if save:
                json.dump(cuts, open(save, "w"))
            if it % 10 == 1 or not (fails or left):
                log(it, "items", bin(s).count("1"), "failing", fails, "cuts", len(cuts), "bound", bound, "s", round(time.time() - t0), flush=True)
            if not fails and not left:
                direct = [t for t in cells_of(s) if judge.R.direct(t, s)[0]]
                return dict(status="found", items=bin(s).count("1"), bound=bound, layout=[CELLS[k] for k in cells_of(s)],
                            direct=[CELLS[k] for k in direct], unload=[CELLS[k] for k in order], cuts=len(cuts), rounds=it,
                            seconds=round(time.time() - t0))
    return dict(status="limit", bound=bound, cuts=len(cuts), rounds=it, seconds=round(time.time() - t0))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--moves", type=int, choices=(0, 1, 2, 3), required=True)
    ap.add_argument("--items", type=int)
    ap.add_argument("--workers", type=int, default=7)
    ap.add_argument("--seconds", type=float, default=3600)
    ap.add_argument("--shift", action="store_true", help="a moved item needs a reachable empty cell, not the front (for lower bounds)")
    ap.add_argument("--real", action="store_true", help="moved items need a real parking cell and stay there")
    ap.add_argument("--relaxed", action="store_true", help="the weakest rules, for limits: no way in needed, moved items only gripped and lifted")
    ap.add_argument("--joined", action="store_true", help="only front poses joined to the ready pose (a stronger rule, for witnesses)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    r = solve(a.tables, a.margin, a.moves, a.items, min(a.workers, 7), a.seconds, a.out + ".cuts", a.shift, a.joined, a.real, a.relaxed)
    print(r)
    json.dump(dict(r, moves=a.moves, shift=a.shift, joined=a.joined, real=a.real, relaxed=a.relaxed, tables=a.tables, margin=a.margin), open(a.out, "w"), indent=1)
