"""Ways of choosing an arrangement, compared at the optimum that sim.joint proves, with the same number of layouts scored by the same retrieval test.

  python -m sim.compete --routes routes.json --cases mixed0:20 mixed0:17 --solved solved.json --out c.json

  python -m sim.compete --routes routes.json --stairs st.json --out c.json

For each case (inventory and size) the question is: does the method reach the proven K*? Every method may score `--evals` layouts, with several seeds.

  random     independent random arrangements
  aisles     the two aisle designs, widest items in the cells that others need least (no search, two layouts)
  greedy     one item after the other, widest first, each to the cell that leaves the partial shelf best
  climb      hill climbing on cells and assignment, equal scores accepted, unserved items first (the moves and rule of the optimiser of the earlier phases,
             sim.mixed, which also had starts from known arrangements and 100,000 evaluations)
  cells      annealing over cells with envelope items, then the items in random order; what choosing cells alone is worth
  assign     random cells, annealing over the assignment only
  stages     annealing over cells with envelope items, then over the assignment on those cells (the upper half of sim.joint)
  joint      annealing over cells and assignment together
  warm       hill climbing as in climb, but from the cell patterns of `library`, widest items in the cells that others need least; the budget is shared between the patterns
  library    a few fixed cell patterns per K (sim/patterns.json, chosen on development inventories), cells dropped if there are fewer items, and an exact search for
             the assignment on each (at most two seconds for each set of cells); no search over cells at all
  default    library with at most 0.2 s for each set of cells and ten sets, then stages and joint in turn until the time is used up (needs --seconds)
"""
import argparse
import itertools
import json
import math
import os
import random
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .joint import ANY, Joint, kinds_of, load
from .mixed import CELLS
from .scenes import two_aisle, wide_aisle

METHODS = "random", "aisles", "greedy", "climb", "cells", "assign", "stages", "joint", "warm", "library", "default"
PATTERNS = Path(__file__).with_name("patterns.json")
J = None


def items(name, n):
    """Item classes. same: identical items, for route lists of one class."""
    return [0] * n if name == "same" else kinds_of(name, n)


def value(kinds, cells, k):
    need, stuck, _ = J.least(kinds, cells, k)
    n = need[need >= 0]
    return stuck, int((n > k).sum()), int(n.sum())


def widest(kinds, cells):
    """Widest items to the cells that the fewest ways out need empty."""
    need = {c: sum(u >> c & 1 for a, b, us in J.env if b == 36 for u in us) for c in cells}
    order, room, out = sorted(range(len(kinds)), key=lambda i: -(kinds[i] % 3)), sorted(cells, key=lambda c: (need[c], c)), {}
    for i, c in zip(order, room):
        out[i] = c
    return [out[i] for i in range(len(kinds))]


def greedy(kinds, k):
    """(cells, layouts scored)"""
    order, out, n = sorted(range(len(kinds)), key=lambda i: -(kinds[i] % 3)), {}, 0
    for i in order:
        best = None
        for c in range(36):
            if c not in out.values():
                now = {**out, i: c}
                v, n = value([kinds[j] for j in now], list(now.values()), k), n + 1
                if best is None or (v, c) < best:
                    best = v, c
        out[i] = best[1]
    return [out[i] for i in range(len(kinds))], n


def patterns(k, n, r, most=40):
    """Sets of n cells from the stored patterns for k: the patterns in order, each with cells dropped in all ways or `most` random ones."""
    rows = [sorted(6 * a + b for a, b in p) for p in json.loads(PATTERNS.read_text())["patterns"][str(k)]]
    out = []
    for p in rows:
        if len(p) < n:
            continue
        ways = list(itertools.combinations(p, n)) if math.comb(len(p), n) <= 5000 else [tuple(sorted(r.sample(p, n))) for _ in range(most)]
        out.append(ways if len(ways) <= most else r.sample(ways, most))
    return [x[i] for i in range(most) for x in out if i < len(x)]             # one of each pattern in turn


def run(job, seconds=3600.0):
    if job[3] == "default":                                                    # the first round tries the patterns, later ones search
        name, n, k, _, seed, evals = job
        i = int(str(seed).split(".")[1]) if "." in str(seed) else 0
        return dict(single((name, n, k, ("library", "stages", "joint")[0 if not i else 1 + (i - 1) % 2], seed, evals), seconds, (0.2, 10) if not i else None), method="default")
    return single(job, seconds)


def single(job, seconds, few=None):
    """One method on one case: did it reach k, how many layouts it scored, and CPU time."""
    name, n, k, method, seed, evals = job
    own = random.Random(f"{name} {n} {k} {method in ('stages', 'cells')} {seed}")          # other draws for every inventory, size and K; stages and cells share theirs
    kinds, r, t0, seed1 = items(name, n), random.Random(own.random()), time.process_time(), own.randrange(1 << 30)
    start_ = r.sample(range(36), n)
    go = lambda ks, cells, count, free, hot=3.0, cold=0.15: J.climb(ks, cells, k, count, seed1, free=free, enough=True, hot=hot, cold=cold)
    if method == "random":
        cells, v, used = go(kinds, start_, evals, 3)
    elif method == "aisles":
        cells = min((widest(kinds, [6 * a + b for a, b in f(n)]) for f in (two_aisle, wide_aisle)), key=lambda c: value(kinds, c, k)) if n <= 24 else start_
        v, used = value(kinds, cells, k), 2
    elif method == "greedy":
        cells, used = greedy(kinds, k)
        v = value(kinds, cells, k)
    elif method == "climb":
        cells, v, used = go(kinds, start_, evals, 1, 1e-9, 1e-9)
    elif method == "assign":
        cells, v, used = go(kinds, start_, evals, 0)
    elif method == "joint":
        cells, v, used = go(kinds, start_, evals, 1)
    elif method == "stages":
        cells, v, used = J.stages(kinds, k, evals, seed1)
    elif method == "library":
        cells, used, stats = None, 0, {}
        for p in patterns(k, n, r)[:few and few[1]]:
            _, cells, stats = J.assign(kinds, [sum(1 << c for c in p)], k, threads=1, seconds=max(0.01, min(few[0] if few else 2, t0 + seconds - time.process_time())))
            used += stats["tests"]
            if cells or time.process_time() - t0 > seconds:
                break
        cells = cells or start_
        v = value(kinds, cells, k)
    elif method == "warm":
        starts, best, used = patterns(k, n, r, 4)[:4] or [start_], None, 0
        for i, p in enumerate(starts):
            cells, v, m = J.climb(kinds, widest(kinds, p), k, evals // len(starts), seed1 + i, free=1, enough=True, hot=1e-9, cold=1e-9)
            used += m
            if best is None or v < best[0]:
                best = v, cells
            if not v[0] and not v[1]:
                break
        v, cells = best
    else:                                                                      # cells: chosen as in stages, then the items in random order
        cells, v, used = go([ANY] * n, start_, evals, 2)
        r.shuffle(cells)
        v, used = value(kinds, cells, k), used + 1
    need = J.least(kinds, cells, k)[0]
    return dict(case=f"{name}:{n}", moves=k, method=method, seed=seed, reached=not v[0] and not v[1], stuck=v[0], over=v[1], mean=round(v[2] / n, 3), used=used,
                worst=int(need.max()), layout=[CELLS[c] for c in cells], cpu_s=round(time.process_time() - t0, 3))


def timed(job, seconds):
    """run() again and again with other draws until it reaches k or the CPU time is used up. The best attempt counts."""
    name, n, k, method, seed, evals = job
    t0, best, used, i = time.process_time(), None, 0, 0
    while best is None or not best["reached"] and time.process_time() - t0 < seconds:
        r = run((name, n, k, method, f"{seed}.{i}" if i else seed, evals), max(0.05, seconds - (time.process_time() - t0)))
        used, i = used + r["used"], i + 1
        if best is None or (r["stuck"], r["over"], r["mean"]) < (best["stuck"], best["over"], best["mean"]):
            best = r
        if method in ("aisles", "greedy"):
            break
    return dict(best, seed=seed, used=used, rounds=i, cpu_s=round(time.process_time() - t0, 3))


def attain(job):
    """The most items a method serves within k: tries the proven capacity first, then fewer items. short: how many items it falls short."""
    name, best, k, method, seed, evals, deep, seconds = job
    rows = []
    for n in range(best, max(best - deep, 1) - 1, -1):
        rows.append(timed((name, n, k, method, seed, evals), seconds) if seconds else run((name, n, k, method, seed, evals)))
        if rows[-1]["reached"]:
            break
    r = rows[-1]
    return dict(inventory=name, moves=k, method=method, seed=seed, capacity=best, attained=best - len(rows) + 1 if r["reached"] else None, short=len(rows) - 1 if r["reached"] else deep + 1,
                first=rows[0]["reached"], first_s=rows[0]["cpu_s"], used=rows[0]["used"], cpu_s=round(sum(x["cpu_s"] for x in rows), 3))


def begin(file):
    global J
    J = Joint(load(file))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--solved", help="output of sim.joint, or name:items=K pairs separated by commas")
    ap.add_argument("--stairs", help="instead: output of sim.joint --stairs. How many of the proven most items does each method serve?")
    ap.add_argument("--deep", type=int, default=4, help="with --stairs: how many items fewer are tried")
    ap.add_argument("--methods", nargs="+", default=METHODS)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--evals", type=int, default=30_000)
    ap.add_argument("--seconds", type=float, default=0, help="with --stairs: CPU time for each size, the same for all methods; a method starts again with other draws until it is used up")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    once = "aisles", "greedy"
    if a.stairs:
        cases = [(r["inventory"], s["least"], s["moves"]) for r in json.load(open(a.stairs)) for s in r["stairs"] if s["least"] == s["most"]]
        jobs = [(i, n, k, m, s, a.evals, a.deep, a.seconds) for i, n, k in cases for m in a.methods for s in range(1 if m in once else a.seeds)]
        with get_context("spawn").Pool(a.workers, begin, (a.routes,)) as pool:
            out = list(pool.imap(attain, jobs))
        Path(a.out).write_text(json.dumps(out))
        for m in a.methods:
            for k in sorted({c[2] for c in cases}):
                rs = [r for r in out if r["method"] == m and r["moves"] == k]
                print(f"{m:8s} K={k}: reached the capacity in {sum(r['first'] for r in rs)} of {len(rs)}; short by {np.mean([r['short'] for r in rs]):.2f} items; CPU s {sum(r['cpu_s'] for r in rs):.0f}", flush=True)
        raise SystemExit
    if "=" in a.solved:
        cases = [(*c.split("=")[0].split(":"), int(c.split("=")[1])) for c in a.solved.split(",")]
    else:
        cases = [(r["inventory"], r["items"], r["upper"]) for r in json.load(open(a.solved)) if r["upper"] == r["lower"]]
    jobs = [(i, int(n), k, m, s, a.evals) for i, n, k in cases for m in a.methods for s in range(1 if m in once else a.seeds)]
    with get_context("spawn").Pool(a.workers, begin, (a.routes,)) as pool:
        out = list(pool.imap(run, jobs))
    Path(a.out).write_text(json.dumps(out))
    for m in a.methods:
        rs = [r for r in out if r["method"] == m]
        print(f"{m:8s} reached {sum(r['reached'] for r in rs)} of {len(rs)}; layouts to get there {int(np.median([r['used'] for r in rs if r['reached']] or [0]))}; items over K otherwise "
              f"{np.mean([r['over'] + r['stuck'] for r in rs if not r['reached']] or [0]):.1f}; CPU s {sum(r['cpu_s'] for r in rs):.0f}", flush=True)
