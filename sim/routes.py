"""Every way an item can move, reduced to the cells that must be empty for it. Complete on the grid of the arm tables.

  python -m sim.routes --tables tab5 --out routes5.json              (the planner's rules, used for plans)
  python -m sim.routes --tables tab5 --relaxed --out routes5r.json   (generous rules, used for limits)

For one arm table (one yaw and grasp height) and one move (cell t to cell c, or out), "can it be done with these cells
occupied" is a yes or no that never turns from no to yes when an item is added. Such a question is fully described by
its smallest sets of cells that must be empty. They are found one by one: take a smallest set of occupied cells that
spoils every known route; if the move still works, there is another route, which is then widened until no more cells can
be filled; if all such sets block the move, the list is complete. A layout can then be judged with bit operations only.

Relaxed rules: the item is gripped by any clear grasp and lifted, and carried at a fixed yaw to the front or above an empty cell.
The hand needs no way in or out. On the grid this allows everything sim.witness may plan. It is no bound on continuous motion:
half a grid diagonal is about as long as the clearance, so a real path can pass between grid poses that are all blocked.
"""
import argparse
import ctypes as C
import json
import os
import random
import subprocess
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .arm import AX, AY, NPHI
from .reach import BIT, GX, NODE, TAU, load

ALL, OUT = range(36), 36
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))


def smallest(sets):
    """The sets that contain no other one."""
    keep = []
    for s in sorted(set(sets), key=lambda s: s.bit_count()):
        if not any(k & s == k for k in keep):
            keep.append(s)
    return keep


def routes(works, universe, limit=None):
    """All smallest sets of cells that must be empty for a yes. works(occupied) must be monotone. Returns (sets, queries). limit: give up and return
    None instead of the sets when there are more than this many."""
    found, spoil, blocked, n = [], [0], set(), 0
    while True:
        o = next((s for s in spoil if s not in blocked), None)
        if o is None:
            return found, n
        if limit is not None and len(found) >= limit:
            return None, n
        n += 1
        if not works(o):
            blocked.add(o)
            continue
        todo = [[c for c in ALL if universe >> c & 1 and not o >> c & 1]]
        while todo:                                                            # fill as many cells as possible, in halves
            part = todo.pop()
            more = sum(BIT[c] for c in part)
            n += 1
            if part and works(o | more):
                o |= more
            elif len(part) > 1:
                todo += [part[len(part) // 2:], part[:len(part) // 2]]
        u = universe & ~o
        found.append(u)
        spoil = smallest([s for s in spoil if s & u] + [s | BIT[c] for s in spoil if not s & u for c in ALL if u >> c & 1])


class Yaw:
    """One arm table with its neighbour graph built once (sim/native/ways.cc). can(t, c, others): cell t to cell c, or out."""

    def __init__(self, R, d):
        self.L = L = library()
        n, cells = d["starts"], GX.size
        first = np.r_[0, np.cumsum([len(s) for s in n])].astype(np.int32)
        f = d["flat"]
        same = np.concatenate([[f["same"][q].get(int(x), -1) for x in s] for q, s in enumerate(n)]).astype(np.int32) if f else np.zeros(first[-1], np.int32)
        self.keep = [first, same, np.concatenate(n).astype(np.int32), np.concatenate(d["entry"]), np.array(NODE, np.int32), d["carry"].astype(np.uint64)]
        graph = lambda t: C.c_void_p(L.graph(len(AX), len(AY), NPHI, P(t["first"], C.c_int32), P(t["key"], C.c_int32), P(t["q"], C.c_float), P(t["mask"], C.c_uint64),
                                             C.c_float(TAU), int(t["hardware"])))
        opt = lambda a, t: None if a is None else P(a, t)
        self.y = C.c_void_p(L.yaw(graph(d), graph(f) if f else None, cells, int(R.relaxed), P(self.keep[5], C.c_uint64), P(R.carry_open, C.c_uint8), P(R.goal, C.c_uint8),
                                  opt(d["out"], C.c_uint8), P(d["hand"], C.c_uint64), opt(d["in"], C.c_uint8), f and P(f["hand"], C.c_uint64), P(self.keep[3], C.c_uint8),
                                  P(self.keep[4], C.c_int32), P(first, C.c_int32), P(self.keep[2], C.c_int32), P(same, C.c_int32)))
        assert self.keep[3].size == 36 * cells

    def can(self, t, c, others):
        return bool(self.L.can(self.y, t, c, C.c_uint64(others)))


def library():
    """sim/native/ways.cc, with moves between two cells searched from both ends (as in sim.mixed): a no is known as soon as the smaller side is exhausted."""
    from .mixed import MEET, compiled
    text = (Path(__file__).parent / "native" / "ways.cc").read_text()
    for old, new in (('extern "C" int can(', MEET + 'extern "C" int can('),
                     ("  if (y.relaxed) return joined(", """  if (y.relaxed && c < 36) {
    const Graph& g = *y.carry.g; std::vector<int32_t> v(s, s + n), w;
    for (int64_t k = 0; k < g.n; k++) if (g.cell[k] == y.node[c]) w.push_back(k);
    return meet(y.carry, v, w, others, y.open_carry);
  }
  if (y.relaxed) return joined("""),
                     ("  std::vector<uint8_t> want(y.carry.g->n, 0); std::vector<int32_t> v(n);\n  for (int i = 0; i < nz; i++) if (y.b[i]) want[z[i]] = 1;\n",
                      "  std::vector<int32_t> v(n), w;\n  for (int i = 0; i < nz; i++) if (y.b[i]) w.push_back(z[i]);\n"),
                     ("return joined(y, y.carry, v.data(), n, others, 0, y.open_carry, y.node[c], want.data(), true, nullptr);\n}", "return meet(y.carry, v, w, others, y.open_carry);\n}")):
        assert text.count(old) == 1, "ways.cc has changed"
        text = text.replace(old, new)
    L = compiled("ways1", text, "")
    L.graph.restype = L.yaw.restype = C.c_void_p
    return L


def plain():
    """sim/native/ways.cc as it is."""
    here = Path(__file__).parent / "native"
    so = Path(os.environ.get("ARM_BUILD", here)) / "ways.so"
    if not so.exists() or so.stat().st_mtime < (here / "ways.cc").stat().st_mtime:
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-shared", "-fPIC", str(here / "ways.cc"), "-o", str(tmp)], check=True)
        tmp.replace(so)
    L = C.CDLL(str(so))
    L.graph.restype = L.yaw.restype = C.c_void_p
    return L


def slow(R, d, t, c, others):
    """The same question to the original reachability code."""
    s = d["starts"][t]
    if c == OUT:
        return R.leaves(t, others, d)[0]
    if not R.relaxed:
        return R.park(t, c, others, d)[0] is not None
    if not len(s) or not len(d["starts"][c]):
        return False
    place = np.zeros(GX.size, np.uint8)
    place[NODE[c]] = 1
    return bool(R.flood(d, s, others, d["carry"], R.carry_open, place)[0].any())


ARGS = None


def start(*args):
    global ARGS
    ARGS = args


def job(k):
    folder, margin, relaxed = ARGS
    t0, R = time.time(), load(folder, margin=margin, joined=not relaxed, relaxed=relaxed, only=[k])
    y, out, n = Yaw(R, R.t[0]), [], 0
    for t in ALL:
        for c in [OUT, *ALL]:
            if c == t:
                continue
            everything = (1 << 36) - 1 & ~BIT[t] & ~(BIT[c] if c < 36 else 0)
            r, m = routes(lambda o: y.can(t, c, o), everything)
            n += m
            out += [(t, c, u | (BIT[c] if c < 36 else 0)) for u in r]
    return k, out, n, round(time.time() - t0)


def check(folder, margin, relaxed, got, tries, seed=0):
    """Random layouts: the lists against the original reachability code over all tables."""
    R, rnd, yes = load(folder, margin=margin, joined=not relaxed, relaxed=relaxed), random.Random(seed), 0
    for _ in range(tries):
        t = rnd.randrange(36)
        c = rnd.choice([k for k in [OUT, OUT, OUT, *ALL] if k != t])
        o = sum(BIT[k] for k in rnd.sample([k for k in ALL if k not in (t, c)], rnd.choice((4, 8, 12, 19))))
        want = any(slow(R, d, t, c, o) for d in R.t)
        have = any(not u & o for u in got.get((t, c), []))
        assert want == have, (t, c, bin(o), want, have)
        yes += want
    return yes


def read(file):
    """{(cell, new cell or 36): [bit sets that must be empty]}"""
    return {(t, c): us for t, c, us in json.load(open(file))["routes"]}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--relaxed", action="store_true")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--tries", type=int, default=2000)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    got, t0, queries = {}, time.time(), 0
    with get_context("spawn").Pool(a.workers, start, (a.tables, a.margin, a.relaxed)) as pool:
        for k, r, n, s in pool.imap_unordered(job, range(32)):
            queries += n
            for t, c, u in r:
                got.setdefault((t, c), []).append(u)
            print("table", k, "routes", len(r), "queries", n, "s", s, flush=True)
    got = {k: smallest(v) for k, v in sorted(got.items())}
    yes = check(a.tables, a.margin, a.relaxed, got, a.tries)
    n = {k: sum(len(v) for (t, c), v in got.items() if (c == OUT) == k) for k in (True, False)}
    json.dump(dict(tables=a.tables, margin=a.margin, relaxed=a.relaxed, queries=queries, checked=a.tries, seconds=round(time.time() - t0),
                   routes=[(t, c, v) for (t, c), v in got.items()]), open(a.out, "w"))
    print(f"{n[True]} smallest ways out, {n[False]} between cells; {a.tries} random layouts agree ({yes} yes); {queries} queries, {time.time() - t0:.0f} s")
