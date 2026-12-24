"""Look for a layout by swapping cells at random: every item served within K relocations, all parking cells reachable.

  python -m sim.swap --tables tab8 --margin 0.008 --no-flat --moves 3 --seed 86 --out out/three.json

A failed run proves nothing. Limits come from the exact search in sim.onemove. --out gets status found, or UNKNOWN (exit code 3) with the
best layout seen and the number of searches cut short. --seconds is checked between table queries. Guard against a hang from
outside, and read exit code 124 or 137 as UNKNOWN too:
  timeout -k 30 $((S + 300)) python -m sim.swap --seconds $S ...
"""
import argparse
import json
import math
import os
import random
import sys
import time

from . import identity
from .onemove import Judge, OutOfTime, ParkingLimit, cells_of
from .reach import BIT, CELLS, bits


def search(judge, items, moves, seed, seconds, climb=None, start=None, log=print, stats=None):
    """A layout, or None if none was found in time. stats: a dict that receives the counts in either case."""
    rnd, t0, stats = random.Random(seed), time.monotonic(), {} if stats is None else stats
    stats.update(status="UNKNOWN", reason="deadline", proposals=0, truncated=0, finalists=0)

    def check(s):
        if s < 0 or s >> 36 or s.bit_count() != items:
            raise ValueError("layout must have the requested count of distinct cells")

    def failing(s, k, cap=99, budget=250):
        """Heuristic score counts unresolved targets too. Final checks use no placement cap."""
        check(s)
        judge.moves = k
        bad = [t for t in cells_of(s) if not judge.ok(t, s, k)]
        for t in cells_of(s):
            if len(bad) > cap:
                break
            if t in bad:
                continue
            try:
                if judge.least(t, s, budget) is None:
                    bad.append(t)
            except ParkingLimit:
                stats["truncated"] += 1
                if budget == float("inf"):
                    raise
                bad.append(t)
        return bad

    if not 1 <= items <= 36:
        raise ValueError("expected 1 to 36 items")
    initial = list(start) if start is not None else rnd.sample(range(36), items)
    if len(initial) != items or len(set(initial)) != items or any(k not in range(36) for k in initial):
        raise ValueError("invalid initial layout")
    s = bits(initial)
    low = max(moves - 1, 0) if climb is None else climb                        # climb on the easier count, then test K
    judge.deadline, tried, best, final = t0 + seconds, set(), 99, False
    try:
        bad = failing(s, low)
        while time.monotonic() < judge.deadline:
            if len(bad) < best:
                best = len(bad)
                stats.update(best=best, best_layout=[CELLS[t] for t in cells_of(s)], best_unserved=[CELLS[t] for t in bad])
                log(round(time.monotonic() - t0), "s: items not served within", low, "moves:", best, flush=True)
            if len(bad) <= 4 and s not in tried:
                left, order = judge.stuck(s)
                if not left:
                    tried.add(s)
                    stats["finalists"], final = len(tried), True
                    if not failing(s, moves, 0, budget=float("inf")):
                        check(s)
                        least = {f"{r},{c}": judge.least(CELLS.index((r, c)), s) for r, c in (CELLS[t] for t in cells_of(s))}
                        stats.update(status="found", reason=None)
                        return dict(moves=max(least.values()), layout=[CELLS[t] for t in cells_of(s)], least=least,
                                    mean=sum(least.values()) / items, unload=[CELLS[t] for t in order])
                    final = False
            if items == 36:
                stats["reason"] = "a full shelf has no other layout to try"
                break
            z = s
            for _ in range(1 if rnd.random() < 0.75 else 2):
                active = [t for t in bad if z & BIT[t]]
                a = rnd.choice(active if active and rnd.random() < 0.35 else cells_of(z))
                z = z & ~BIT[a] | BIT[rnd.choice([k for k in range(36) if not z >> k & 1])]
            stats["proposals"] += 1
            new = failing(z, low, len(bad) + 2)
            if len(new) <= len(bad) or rnd.random() < math.exp((len(bad) - len(new)) / 0.5):
                s, bad = z, new
    except OutOfTime:
        if final:
            stats["unfinished_finalist"] = [CELLS[t] for t in cells_of(s)]
    finally:
        judge.deadline = float("inf")
        stats["seconds"] = round(time.monotonic() - t0, 1)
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
    ap.add_argument("--joined", action=argparse.BooleanOptionalAction, default=True, help="only front poses joined to the ready pose (needs sim.front)")
    ap.add_argument("--flat", action=argparse.BooleanOptionalAction, required=True, help="use the tables at grasp height, or do without")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    judge, stats = Judge(a.tables, a.margin, a.moves, joined=a.joined, flat=a.flat), {}
    about = dict(max_moves=a.moves, **{k: v for k, v in vars(a).items() if k != "moves"}, identity=judge.identity(items=a.items))
    identity.begin(a.out, about)
    r = search(judge, a.items, a.moves, a.seed, a.seconds, a.climb,
               a.start and [CELLS.index(tuple(c)) for c in json.load(open(a.start))["layout"]], stats=stats)
    r = dict(about, **stats, **(r or {}))
    print({k: v for k, v in r.items() if k != "identity"})
    identity.write(a.out, r)
    sys.exit(3 if r["status"] == "UNKNOWN" else 0)
