"""Layouts of identical cylinders whose worst item needs at most K relocations, over all arm configurations.

  python -m sim.onemove --tables tables --moves 0 --no-flat --out out/zero.json            (most items with K = 0)
  python -m sim.onemove --tables tables --moves 1 --items 20 --no-flat --out out/one.json  (a 20-item layout with K <= 1)

A constraint solver (OR-Tools CP-SAT) proposes a layout. Each item is checked against the arm tables. Every item that needs more than K moves
yields a cut: a smallest set of items that already causes the failure, so no layout may contain all of them. Removing items
never closes a route, which makes the cuts valid. A moved item must itself be reachable, and it is then treated as
gone; where it is put down is settled afterwards (sim.witness). A layout must also be loadable: some order empties it.

--out gets status found, none (no layout under these rules at grid resolution) or UNKNOWN (time ran out; exit code 3). The cuts are
kept next to it and used again only by a run with the same identity. --seconds is checked between table queries. Guard against
a hang from outside, and read exit code 124 or 137 as UNKNOWN too:
  timeout -k 30 $((S + 300)) python -m sim.onemove --seconds $S ...
"""
import argparse
import json
import math
import os
import random
import sys
import time
from multiprocessing import TimeoutError, get_context

import numpy as np

from . import identity
from .reach import BIT, CELLS, bits, load

ALL = range(36)
cells_of = lambda s: [k for k in ALL if s >> k & 1]


class ParkingLimit(Exception):
    """A finite search stopped before exhausting the requested depth."""


class OutOfTime(Exception):
    """The deadline passed. The question is UNKNOWN: nothing is cached and no cut may follow."""


def actions(moves, target):
    """Everything a request does, the delivery included: a delivery that fails says nothing about relocating first."""
    return (*moves, (target, None))


def known_bad(moves, target, dead):
    return any(actions(moves, target)[:len(x)] == x for x in dead)


def spread(seqs, target):
    """Items near the target first, a different item each time, places in a fixed random order."""
    rnd, by = random.Random(str(target)), {}
    for q in seqs:
        by.setdefault(tuple(m[0] for m in q), []).append(q)
    far = lambda items: sum(math.dist(c, target) for c in items)
    rows = [rnd.sample(by[i], len(by[i])) for i in sorted(by, key=far)]
    return [r[n] for n in range(max(map(len, rows), default=0)) for r in rows if n < len(r)]


class Judge:
    deadline = float("inf")                                                    # on time.monotonic(), which all processes here share

    def __init__(self, tables, margin, moves, shift=False, joined=False, real=False, relaxed=False, flat=None):
        """shift: a moved item needs an empty cell to go to, not the front (the exact need, for lower bounds).
        real: every moved item must be set down in a reachable cell and stays there (exact at grid resolution).
        relaxed: for limits. A moved item only has to be gripped and lifted, and is then gone. See Reach.
        joined, flat: which files must be there. See Reach."""
        self.R, self.moves, self.shift, self.memo = load(tables, margin=margin, joined=joined, relaxed=relaxed, flat=flat), moves, shift, {}
        self.real = real

    def identity(self, **more):
        return dict(self.R.identity, code=identity.source("cuts"), moves=self.moves, shift=self.shift, real=self.real, **more)

    def tick(self):
        if time.monotonic() > self.deadline:
            raise OutOfTime

    def ok(self, t, s, k=None):
        """Can the item at t be served within k moves when the cells in s (t included) are occupied?"""
        self.tick()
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
        return any(self.tick() or self.R.parks(o, c, s & ~BIT[o]) for c in ALL if not s >> c & 1)

    def sequences(self, s, t, k, spend=None, exact=False):
        """Relocation lists [(cell, new cell), ...] of length <= k after which the item at t can leave, with every
        moved item set down on the shelf by a hand that can get out again. No list is longer than it has to be, unless
        exact: then all lists of length k, for a request whose shorter plans failed when they were executed."""
        d = self.R.direct
        if (not exact or not k) and d(t, s)[0]:
            yield []
            return
        if not k:
            return
        near = (lambda c: math.dist(CELLS[c], CELLS[t])) if exact else None
        for o in sorted(cells_of(s & ~BIT[t]), key=near):
            self.tick()
            rest = s & ~BIT[o]
            if not d(o, s, True)[0] or not self.ok(t, rest, k - 1):
                continue
            for c in [c for c in ALL if not s >> c & 1]:
                self.tick()
                if spend is not None:
                    spend()
                if self.ok(t, rest | BIT[c], k - 1) and self.R.parks(o, c, rest):
                    for more in self.sequences(rest | BIT[c], t, k - 1, spend, exact):
                        yield [(CELLS[o], CELLS[c])] + more

    def least(self, t, s, budget=float("inf")):
        """Return a depth or None within this search model. Raise ParkingLimit or OutOfTime on truncation."""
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
            out = next((k for k in cells_of(s) if self.tick() or self.R.direct(k, s)[0]), None)
            if out is None:
                return s, order
            order.append(out)
            s &= ~BIT[out]


J = None


def start(deadline, *args):
    global J
    J = Judge(*args)
    J.deadline = deadline


def work(job):
    """(t, fails, cuts, new routes, new blocks); fails is None if time ran out first. A cut counts only once it is complete."""
    t, s, seed, routes, blocks = job
    R = J.R
    for mine, new in ((R.routes, routes), (R.blocks, blocks)):
        for k, us in new:
            mine[k] += [u for u in us if u not in mine[k]]
    n = [(len(R.routes[k]), len(R.blocks[k])) for k in range(72)]
    fail, cuts = None, set()
    try:
        fail = not J.good(t, s)
        for k in range(3 * fail):
            cuts.add(J.cut(t, s, np.random.default_rng((seed, t, k))))
    except OutOfTime:
        pass
    return t, fail, cuts, [(k, R.routes[k][n[k][0]:]) for k in range(72) if len(R.routes[k]) > n[k][0]], \
        [(k, R.blocks[k][n[k][1]:]) for k in range(72) if len(R.blocks[k]) > n[k][1]]


def propose(cuts, items, bound, it, threads, seconds):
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
    v.parameters.num_workers, v.parameters.random_seed, v.parameters.max_time_in_seconds = threads, it, min(max(seconds, 0.01), 1800)
    r = v.solve(m)
    if r == cp_model.INFEASIBLE:
        return None, bound, "none"
    if r not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        return None, bound, "UNKNOWN"
    if not items:
        bound = min(bound, int(np.floor(v.best_objective_bound + 1e-6)))
    return np.array([v.value(y) for y in x]) > 0.5, bound, "ok"


def resume(save, me):
    """The cuts of an earlier run with the same identity."""
    with open(save) as f:
        old = json.load(f)
    if not isinstance(old, dict) or "identity" not in old:
        raise identity.Mismatch(f"{save} does not say which model its cuts belong to; use a new --out")
    identity.compare(old["identity"], json.loads(json.dumps(me)), save)
    return old["cuts"]


def solve(tables, margin, moves, items, workers, seconds, save=None, shift=False, joined=False, real=False, relaxed=False, log=print, flat=None, cp=7, grace=60):
    """cp: threads for CP-SAT, which runs while the workers wait. grace: seconds after the deadline to wait for a worker."""
    setup = tables, margin, moves, shift, joined, real, relaxed, flat
    t0 = time.monotonic()
    judge = Judge(*setup)
    judge.deadline = t0 + seconds
    cuts, bound, it, me = [], 36, 0, judge.identity(items=items)
    news = [], []
    if save and os.path.exists(save):
        cuts = resume(save, me)
    end = lambda status, **k: dict(k, status=status, bound=bound, cuts=len(cuts), rounds=it, seconds=round(time.monotonic() - t0), identity=me)
    with get_context("spawn").Pool(workers, start, (judge.deadline, *setup)) as pool:
        while time.monotonic() < judge.deadline:
            it += 1
            x, bound, status = propose(cuts, items, bound, it, cp, judge.deadline - time.monotonic())
            if x is None:
                return end(status, **dict(reason="CP-SAT stopped at its time limit") if status == "UNKNOWN" else {})
            s = bits(np.flatnonzero(x))
            sends = news
            news = [], []
            fails = late = 0
            done = pool.imap_unordered(work, [(t, s, it, *sends) for t in cells_of(s)])
            for _ in cells_of(s):
                try:
                    t, fail, cs, r, b = done.next(max(judge.deadline - time.monotonic(), 0) + grace)
                except TimeoutError:
                    return end("UNKNOWN", reason=f"a worker did not answer within {grace} s after the deadline")
                fails += bool(fail)
                late += fail is None
                cuts += [c for c in cs if c not in cuts]
                news[0].extend(r); news[1].extend(b)
                for mine, new in ((judge.R.routes, r), (judge.R.blocks, b)):
                    for k, us in new:
                        mine[k] += [u for u in us if u not in mine[k]]
            left = 0
            if not fails and not late:
                try:
                    left, order = judge.stuck(s)
                except OutOfTime:
                    late = 1
                if left:
                    cuts.append(left)
            if save:
                identity.write(save, dict(identity=me, cuts=cuts))
            if late:
                break
            if it % 10 == 1 or not (fails or left):
                log(it, "items", bin(s).count("1"), "failing", fails, "cuts", len(cuts), "bound", bound, "s", round(time.monotonic() - t0), flush=True)
            if not fails and not left:
                direct = [t for t in cells_of(s) if judge.R.direct(t, s)[0]]
                return end("found", items=bin(s).count("1"), layout=[CELLS[k] for k in cells_of(s)],
                           direct=[CELLS[k] for k in direct], unload=[CELLS[k] for k in order])
    return end("UNKNOWN", reason="deadline")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--moves", type=int, choices=(0, 1, 2, 3), required=True)
    ap.add_argument("--items", type=int)
    ap.add_argument("--threads", type=int, default=min(8, identity.CORES), help="total budget; the workers and CP-SAT take turns")
    ap.add_argument("--workers", type=int, help="processes that check items (default: one less than --threads)")
    ap.add_argument("--cp-threads", type=int, help="threads of CP-SAT (default: one less than --threads)")
    ap.add_argument("--seconds", type=float, default=3600)
    ap.add_argument("--shift", action="store_true", help="a moved item needs a reachable empty cell, not the front (for lower bounds)")
    ap.add_argument("--real", action="store_true", help="moved items need a real parking cell and stay there")
    ap.add_argument("--relaxed", action="store_true", help="the weakest rules, for limits: no way in needed, moved items only gripped and lifted")
    ap.add_argument("--joined", action="store_true", help="only front poses joined to the ready pose (a stronger rule, for witnesses)")
    ap.add_argument("--flat", action=argparse.BooleanOptionalAction, help="use the tables at grasp height, or do without; say which unless --relaxed")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    if a.flat is None and not a.relaxed:
        ap.error("say --flat or --no-flat")
    spare = max(a.threads - 1, 1)
    workers, cp = a.workers if a.workers is not None else spare, a.cp_threads if a.cp_threads is not None else spare
    identity.threads(a.threads, workers=workers, cp_threads=cp)
    os.nice(15)
    about = dict(vars(a), workers=workers, cp_threads=cp)
    identity.begin(a.out, about)
    r = solve(a.tables, a.margin, a.moves, a.items, workers, a.seconds, a.out + ".cuts", a.shift, a.joined, a.real, a.relaxed, flat=a.flat, cp=cp)
    print(r)
    identity.write(a.out, dict(about, **r))
    sys.exit(3 if r["status"] == "UNKNOWN" else 0)
