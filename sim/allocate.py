"""Where to spend geometry: ways of proving that N items do not work within K, with the same planner model and the same box tables.

  conflicts   the method: a candidate layout without known conflicts is proposed, all its failing targets are cut down to smallest conflicts, coarse boxes first
  one         the same, but only one conflict per candidate, the failing target that is farthest back
  frequent    one conflict per candidate, the failing target whose cell already has the most conflicts
  random      conflicts of random layouts of N cells instead of proposed ones; the master is asked after every round
  robin       every question (from, to) in turn: one more of its smallest blocks from a random layout; the master is asked after every full turn
  static      all smallest blocks of every question first (what route lists do), then the search
  fine        as conflicts, but every question goes to the finest boxes at once
  coarse      as conflicts, coarse boxes only

Each returns when it has a proof, a candidate that nothing refutes, or no time left.

  python -m sim.allocate --shelves data/grid/base data/grid/near --moves 0 1 --how conflicts one frequent random static --seconds 120 1200 --out out/allocate.json

runs whole ladders: no layout of `top` items, of one less, and so on, down to the first size that works. The interval for the capacity is written after every step, with the CPU
time and the number of questions to the geometry, so runs can be compared at equal time and at equal numbers of questions."""
import argparse
import json
import os
import random
import time

from .cover import ALL, OUT, cells_of

HOW = "conflicts", "one", "frequent", "random", "robin", "static", "fine", "coarse"


def master(M, known, n, rnd, left):
    x = M.master([s for _, s in known], n, seed=rnd.randrange(1 << 30), seconds=max(1, left))
    while x and x.bit_count() > n:
        x &= ~(1 << rnd.choice(cells_of(x)))
    return x


def prove(M, how, k, n, seconds, seed=0, most=None, known=None):
    """(status, facts). known: conflicts found before, extended in place. M: a Cover, its outer model set to the resolutions that `how` may use. most: limit on questions to the geometry instead of time."""
    known = {} if known is None else known
    rnd, t0, turns = random.Random(seed), time.process_time(), 0
    cpu = lambda: time.process_time() - t0
    left = lambda: seconds - cpu() if most is None or M.stats()["asked"] < most else 0
    order = lambda: rnd.sample(range(36), 36)
    fact = lambda s, x=0: (s, dict(cpu_s=round(cpu(), 1), turns=turns, conflicts=len(known), layout=cells_of(x), **M.stats()))

    def refute(x, targets):
        got = 0
        for t in targets:
            s = M.conflict(t, x, k, order())
            if s:
                known[t, s] = turns
                got += 1
        return got
    if how == "static":
        for a in range(36):
            for b in [OUT] + [c for c in range(36) if c != a] * (k > 0):
                blocks_all(M, a, b, left)
                if left() <= 0:
                    return fact("stopped")
    if how == "robin":
        pairs = [(a, b) for a in range(36) for b in [OUT] + [c for c in range(36) if c != a] * (k > 0)]
        rnd.shuffle(pairs)
    while left() > 0:
        turns += 1
        if how in ("random", "robin"):
            if how == "robin":
                for a, b in pairs:
                    M.can(a, b, sum(1 << c for c in rnd.sample([c for c in range(36) if c not in (a, b)], n - 1)))
                    if left() <= 0:
                        return fact("stopped")
            for _ in range(10):
                x = sum(1 << c for c in rnd.sample(range(36), n))
                refute(x, cells_of(x) + [-1])
                if left() <= 0:
                    return fact("stopped")
            x = master(M, known, n, rnd, left())
            if x == 0:
                return fact("none")
            if x is None:
                return fact("stopped")
            if not any(M.conflict(t, x, k, range(36)) for t in cells_of(x) + [-1]):
                return fact("found", x)
            continue
        x = master(M, known, n, rnd, left())
        if x == 0:
            return fact("none")
        if x is None:
            return fact("stopped")
        targets = rnd.sample(cells_of(x), n) + [-1]
        if how in ("one", "frequent"):
            seen = lambda t: -sum(t == u for u, _ in known)
            targets.sort(key=(lambda t: (t < 0, -t)) if how == "one" else (lambda t: (t < 0, seen(t))))
            if not any(refute(x, [t]) for t in targets):
                return fact("found", x)
        elif not refute(x, targets):
            return fact("found", x)
    return fact("stopped")


def blocks_all(M, a, b, left):
    """Every smallest block and way of one question (dualisation: each new smallest set of cells that meets all blocks is a way, or leads to another block)."""
    world = ALL & ~(1 << a) & ~(1 << b if b < 36 else 0)
    while left() > 0:
        lists = M.lists_of(a, b)
        new = next(transversals([y for y in lists[0]], lists[1]), None)
        if new is None:
            return True
        M.can(a, b, world & ~new)
    return False


def transversals(no, yes):
    """Smallest sets that meet every block and are not known ways."""
    def go(s, out):
        rest = [b for b in no if not b & s]
        if not rest:
            if not any(y & s == y for y in yes):
                yield s
            return
        b = min(rest, key=lambda b: (b & ~out).bit_count())
        for c in cells_of(b & ~out):
            yield from go(s | 1 << c, out)
            out |= 1 << c
    yield from go(0, 0)


def ladder(M, how, k, top, seconds, seed=0):
    """Capacity between two numbers, with the steps that led there: [items, answer, CPU s, questions to the geometry so far]."""
    t0, known, steps, low, high = time.process_time(), {}, [], None, None
    for n in range(top, 0, -1):
        s, f = prove(M, how, k, n, seconds - (time.process_time() - t0), seed + 1000 * n, known=known)
        steps.append([n, s, round(time.process_time() - t0, 2), f["asked"]])
        if s == "none":
            high = n - 1
            continue
        low = n if s == "found" else None
        break
    return dict(least=low, most=high, layout=f["layout"] if low else None, cpu_s=steps[-1][2], asked=f["asked"], conflicts=len(known), geometry_s=f["geometry_s"], steps=steps)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--shelves", nargs="+", required=True, help="folders of sim.moved")
    ap.add_argument("--moves", type=int, nargs="+", default=[0, 1])
    ap.add_argument("--top", type=int, nargs="+", default=[18, 21], help="first size for each number of relocations")
    ap.add_argument("--seconds", type=float, nargs="+", default=[120, 1200], help="CPU for each number of relocations")
    ap.add_argument("--how", nargs="+", default=["conflicts", "one", "frequent", "random", "robin", "static"], choices=HOW)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    import resource
    import zlib
    from pathlib import Path

    import numpy as np

    from .moved import cover
    done = json.load(open(a.out)) if os.path.exists(a.out) else {}
    for f in a.shelves:
        margin = float(np.load(sorted(Path(f).glob("t??.npz"))[0])["margin"])
        for k, top, sec in zip(a.moves, a.top, a.seconds):
            for seed in a.seeds:
                draw = zlib.crc32(f"{Path(f).name}:{k}:{seed}".encode())
                hows = random.Random(draw).sample(a.how, len(a.how))                          # paired runs in random order
                for how in hows:
                    name = f"{Path(f).name}:{k}:{seed}:{how}"
                    if name in done:
                        continue
                    t = time.process_time()
                    M = cover(f, margin)
                    load = round(time.process_time() - t, 1)
                    done[name] = dict(ladder(M, how, k, top, sec, draw), load_s=load, peak_mb=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024)
                    with open(a.out + ".tmp", "w") as g:
                        json.dump(done, g)
                    os.replace(a.out + ".tmp", a.out)
                    print(name, done[name]["least"], done[name]["most"], done[name]["steps"], flush=True)
