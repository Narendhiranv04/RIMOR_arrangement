"""Find an arrangement at the proven limit that also works in simulation: optimal arrangements are tried one after the other.

  python -m sim.realise --routes strict8.json --cells cap.json --moves 3 --items 22 --tables tab8 --margin 0.008 --out r/22                        (identical items)
  python -m sim.realise --routes mixed.json --inventory mixed0 --cells sets.json --moves 2 --items 20 --tables tabm --out r/m0_20                      (mixed items)

--cells: output of sim.bound (identical items) or the --sets file of sim.joint (cell sets of the envelope; the items are assigned to them here).
Order: fewest relocations in total first. In a layout the hardest requests come first and the first one without an executed plan ends it; the loading
order is checked last. Every stored request is executed a second time by the separate code of sim.replay, and counts only if that works too. Every attempt is
written down.

A layout is passed over if some item has only plans that failed before: the same moves, with no way open that was not open then. This is experience with one
planner, used to order the attempts. It is no proof, and such layouts are counted as passed over, not as impossible.
"""
import argparse
import gc
import json
import os
import pickle
import random
import sys
import time
from pathlib import Path

import numpy as np

from .bound import Bound, cells_of
from .mixed import CELLS

OUT = 36


class Plans:
    """What the model allows, step by step: used to recognise plans that failed before."""

    def __init__(self, rows, kinds=None):
        """rows: (class, cell, to, [bits that must be clear]). at: {cell: class}."""
        self.ways, self.failed = {(k, a, b): us for k, a, b, us in rows}, {}

    @staticmethod
    def word(at, but):
        return sum(1 << c + 36 * j for c, k in at.items() if c != but for j in range(k % 3 + 1))

    def open(self, at, a, b):
        o = self.word(at, a)
        return frozenset(i for i, u in enumerate(self.ways.get((at[a], a, b), ())) if not u & o)

    def steps(self, at, t, seq):
        """The open ways of every step of a plan, the delivery last."""
        out, at = [], dict(at)
        for a, b in seq:
            out.append(self.open(at, a, b))
            at[b] = at.pop(a)
        return (*out, self.open(at, t, OUT))

    def fail(self, at, t, seq):
        self.failed.setdefault((at[t], t, tuple(seq)), []).append(self.steps(at, t, seq))

    def known(self, at, t, seq):
        old = self.failed.get((at[t], t, tuple(seq)), ())
        return bool(old) and any(all(x <= y for x, y in zip(self.steps(at, t, seq), o)) for o in old)

    def all(self, at, t, k, most=13):
        """Plans with exactly k relocations, at most `most` of them."""
        out = []

        def go(at, seq):
            if len(out) >= most:
                return
            if len(seq) == k:
                if self.open(at, t, OUT):
                    out.append(tuple(seq))
                return
            for a in at:
                if a == t:
                    continue
                for b in range(36):
                    if b not in at and self.open(at, a, b):
                        new = dict(at)
                        new[b] = new.pop(a)
                        go(new, [*seq, (a, b)])
        go(dict(at), [])
        return out


def main():
    from . import witness
    from .replay import run as replay
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--cells", required=True)
    ap.add_argument("--inventory", default="nominal")
    ap.add_argument("--moves", type=int, required=True)
    ap.add_argument("--items", type=int, required=True)
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--limit", type=float, default=300, help="CPU seconds per request")
    ap.add_argument("--budget", type=float, default=7200, help="CPU seconds in all")
    ap.add_argument("--layouts", type=int, default=100, help="most layouts tried")
    ap.add_argument("--again", type=int, default=3, help="new plans for a request whose stored path fails when it is executed a second time")
    ap.add_argument("--orders", type=int, default=4, help="mixed items: assignments searched per cell set")
    ap.add_argument("--most", type=int, default=200, help="mixed items: cell sets drawn")
    ap.add_argument("--exit", type=float, nargs="+", default=[0.03], help="how far (m) the item's centre goes out before the final swing: the first of these that works")
    ap.add_argument("--clean", action="store_true", help="the open hand must not touch the item it comes for either")
    ap.add_argument("--turn", action="store_true", help="identical items: a relocated item may also be taken out, turned and put back (lists from sim.turned)")
    ap.add_argument("--skip", nargs="+", default=[], metavar="R,C", help="leave out layouts that use these cells")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "witness_traces").mkdir(exist_ok=True)
    rows, d, rnd, K, n = json.load(open(a.routes))["routes"], json.load(open(a.cells)), random.Random(0), a.moves, a.items
    same = a.inventory == "nominal"
    todo = []                                                                  # (relocations in total, cells in the order of the items)
    if same:
        M = Bound(rows)
        for r in d["runs"]:
            if (r["moves"], r["items"]) == (K, n):
                for s in r["layouts"]:
                    todo.append((int(M.least(s, K)[0][cells_of(s)].sum()), rnd.random(), cells_of(s)))
        P, kinds = Plans([(0, x, y, [u for u in us]) for x, y, us in rows]), [0] * n
        judge = lambda cells: M.least(sum(1 << c for c in cells), K)[0]
        unload = lambda cells: order_of(P, dict(zip(cells, kinds)))
    else:
        from .joint import Joint, kinds_of, load
        rows = load(a.routes)
        J, kinds = Joint(rows), kinds_of(a.inventory, n)
        S = d["sets"][f"{K},{n}"]["layouts"]
        for s in rnd.sample(S, min(len(S), a.most)):
            for x in range(a.orders):
                cells = cells_of(s)
                rnd.shuffle(cells)
                cells, v, _ = J.climb(kinds, cells, K, 3000, rnd.randrange(1 << 30), free=0)
                if not v[0] and not v[1]:
                    todo.append((v[2], rnd.random(), cells))
        P = Plans(rows)
        judge = lambda cells: J.least(kinds, cells, K)[0]
        unload = lambda cells: J.least(kinds, cells, K)[2]
    drop = {CELLS.index(tuple(map(int, c.split(",")))) for c in a.skip}
    todo = sorted(x for x in todo if not drop & set(x[2]))
    todo = list({tuple(x[2]): x for x in todo}.values())
    print(len(todo), "arrangements within", K, "for", n, "items; relocations in total", todo[0][0], "to", todo[-1][0], flush=True)
    old = [json.loads(x) for x in (a.out / "layouts.jsonl").read_text().splitlines()] if (a.out / "layouts.jsonl").exists() else []
    seen = {tuple(map(tuple, x["layout"])) for x in old}                       # a repeated command goes on with the layouts that were not tried
    log, t0, passed, tried, done = (a.out / "attempts.jsonl").open("a"), time.process_time(), 0, 0, None
    tried, state = len(old), a.out / "state.pkl"
    if os.environ.pop("GO_ON", None):                                          # the same process, started afresh by leave() below: CPU time runs on
        P.failed, t0 = pickle.loads(state.read_bytes())

    def leave():
        """Memory grows from one layout to the next. Past 12 GB the process starts itself afresh and goes on, with what it knows about failed plans."""
        if int(open("/proc/self/statm").read().split()[1]) * os.sysconf("SC_PAGE_SIZE") > 12e9:
            state.write_bytes(pickle.dumps((P.failed, t0)))
            os.execve(sys.executable, sys.orig_argv, dict(os.environ, GO_ON="1"))
    witness.Bench.clean = a.clean
    if same:
        witness.init(a.tables, a.margin, K, None, "nominal", a.limit)
        if a.turn:
            from .turned import Turning
            witness.B = Turning(a.tables, a.margin, K, None, "nominal", a.limit)
        witness.B.exit = a.exit
    for total, _, cells in todo:
        if tried >= a.layouts or time.process_time() - t0 > a.budget:
            break
        need, at, xy = judge(cells), dict(zip(cells, kinds)), [CELLS[c] for c in cells]
        if tuple(xy) in seen:
            continue
        hard = sorted(cells, key=lambda c: -need[c])
        doubt = None
        for t in cells:
            if need[t] in (0, K):                                              # in between, longer plans may exist that were never tried
                seqs = P.all(at, t, int(need[t]))
                if len(seqs) < 13 and all(P.known(at, t, q) for q in seqs) and (need[t] == K or K == 0):
                    doubt = t
        if doubt is not None:
            passed += 1
            continue
        if not same:
            from .mixed import bench
            witness.B = None
            gc.collect()                                                       # the tables of the layout before: up to 2 GB
            witness.B = bench(a.tables, a.routes, a.margin, a.inventory, a.limit, xy)
            witness.B.exit = a.exit
        tag, order, bad = f"L{tried:03d}/", unload(cells), None
        tried += 1
        jobs = [(f"{tag}r{CELLS[c][0]}c{CELLS[c][1]}", xy, CELLS[c], K, None) for c in hard] + [(f"{tag}unload{m:02d}", xy, None, m, [CELLS[c] for c in order]) for m in range(n)]
        # a target that defeated earlier layouts is looked at before the others
        worst = {}
        for (_, t, _), old in P.failed.items():
            worst[t] = worst.get(t, 0) + len(old)
        jobs[:n] = sorted(jobs[:n], key=lambda j: -(10 * need[CELLS.index(j[2])] + min(9, worst.get(CELLS.index(j[2]), 0))))
        for i, j in enumerate(jobs):
            for again in range(1 + a.again):                                   # a stored path that fails when it is executed again is planned anew in another order
                t1 = time.process_time()
                witness.B.mix = np.random.default_rng([again, i]) if again else None
                r, steps = witness.job(j)
                witness.B.mix, r = None, json.loads(json.dumps(r))
                if steps:
                    file = a.out / "witness_traces" / (r["key"].replace("/", "_") + ".npz")
                    np.savez_compressed(file, **{f"{x}_{y:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float32) for x, plan in enumerate(steps) for y, (ph, v) in enumerate(plan)})
                    if j[2] is not None:
                        x = replay((xy, j[2], file, None, a.inventory), moves=K)
                        r.update(replayed=bool(x["ok"]), why_replay=x["reasons"][:3] if not x["ok"] else [], ok=bool(x["ok"]))
                log.write(json.dumps(dict(r, layout=tried - 1, total=total, again=again, cpu_s=round(time.process_time() - t1, 1))) + "\n"); log.flush()
                if r["ok"] or "replayed" not in r:
                    break
            if not r["ok"]:
                bad = i
                if j[2] is not None:
                    t = CELLS.index(j[2])
                    for q in [] if "replayed" in r else r.get("tried", []):
                        P.fail(at, t, [(CELLS.index(tuple(x)), CELLS.index(tuple(y))) for x, y in q[0]])
                break
        what = "works" if bad is None else f"stopped at {jobs[bad][0]}" + (" (time limit)" if r.get("time_limit") else "") + (" (error)" if r.get("error") else "")
        print(tried, "relocations in total", total, what, "after", bad if bad is not None else len(jobs), "of", len(jobs), "checks;", passed, "passed over; CPU s", round(time.process_time() - t0), flush=True)
        lay = dict(layout=xy, unload=[CELLS[c] for c in order], least={"%d,%d" % CELLS[c]: int(need[c]) for c in cells}, moves=K, items=n, inventory=a.inventory, tag=tag,
                   served=min(bad if bad is not None else n, n), works=bad is None)
        with (a.out / "layouts.jsonl").open("a") as f:
            f.write(json.dumps(lay) + "\n")
        if bad is None:
            done = lay
            (a.out / "layout.json").write_text(json.dumps(lay))
            break
        leave()
    print("found" if done else "none found", "| arrangements", len(todo), "tried", tried, "passed over", passed, "CPU s", round(time.process_time() - t0), flush=True)


def order_of(P, at):
    at, out = dict(at), []
    while at:
        t = next(c for c in sorted(at) if P.open(at, c, OUT))
        out.append(t)
        del at[t]
    return out


if __name__ == "__main__":
    main()
