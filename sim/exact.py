"""Exhaustive search over layouts on the complete route lists of sim.routes.

  python -m sim.exact --routes routes5r.json --moves 2 --items 20 --out exact.json          (every layout, or proof there is none)
  python -m sim.exact --routes routes5.json --moves 2 --items 20 --keep 1 --out one.json     (stop at the first)

"none" means that no layout of that many identical items exists under the rules of the route lists, on their grid.
"stopped" means undecided;
the same command goes on where it stopped. Moved items are set down in empty cells and stay there; vacated cells can be used again and an item
can move twice. The search checks single layouts against a plain reference in checks/test_exact.py.
"""
import argparse
import ctypes as C
import hashlib
import json
import os
import subprocess
import time
from pathlib import Path

import numpy as np

CELLS = [(r, c) for r in range(6) for c in range(6)]
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))
cells_of = lambda s: [k for k in range(36) if s >> k & 1]
bits = lambda cells: sum(1 << k for k in cells)


def library():
    here = Path(__file__).parent / "native"
    so = Path(os.environ.get("ARM_BUILD", here)) / "moves.so"
    if not so.exists() or so.stat().st_mtime < (here / "moves.cc").stat().st_mtime:
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-shared", "-fPIC", str(here / "moves.cc"), "-o", str(tmp), "-lpthread"], check=True)
        tmp.replace(so)
    L = C.CDLL(str(so))
    L.model.restype, L.stuck_set.restype = C.c_void_p, C.c_uint64
    return L


def two(moves):
    if moves not in (0, 1, 2):
        raise ValueError(f"native/moves.cc plans at most two relocations, not {moves}: use sim.bound")


class Moves:
    def __init__(self, routes):
        """routes: (cell, new cell or 36 for out, [bit sets that must be empty]) as written by sim.routes."""
        rows = [(t, c, u) for t, c, us in routes for u in us]
        a, b = (np.array([r[i] for r in rows], np.int32) for i in (0, 1))
        u = np.array([r[2] for r in rows], np.uint64)
        self.L, self.rows = library(), rows
        self.m = C.c_void_p(self.L.model(P(a, C.c_int32), P(b, C.c_int32), P(u, C.c_uint64), len(rows)))

    def least(self, t, s, moves):
        """Fewest relocations (up to `moves`) before the item at t can leave with the cells in s occupied, or None."""
        two(moves)
        r = self.L.least(self.m, t, C.c_uint64(s), moves, C.byref(C.c_uint64()))
        return None if r < 0 else r

    def stuck(self, s):
        return self.L.stuck_set(self.m, C.c_uint64(s))

    def order(self):
        """Cells that need the most empty cells come first."""
        need = [min([u.bit_count() for t, c, u in self.rows if t == k and c == 36], default=99) for k in range(36)]
        return sorted(range(36), key=lambda k: -need[k])

    def search(self, moves, items, load=True, threads=8, keep=1000, seconds=3600, depth=3, skip=None, order=None):
        two(moves)
        if keep < 1:
            raise ValueError("keep at least one layout")
        order = np.array(self.order() if order is None else order, np.int32)
        done, stats, out = np.zeros(200000, np.uint8), np.zeros(6, np.int64), np.zeros(max(keep, 1), np.uint64)
        t0 = time.time()
        depth = min(depth, items - 1)
        whole = self.L.search(self.m, moves, items, P(order, C.c_int32), int(load), threads, keep, C.c_double(seconds), depth, len(done),
                              None if skip is None else P(skip, C.c_uint8), P(done, C.c_uint8), P(stats, C.c_int64), P(out, C.c_uint64))
        if whole < 0:
            raise ValueError("no items to place" if whole == -1 else "too many pieces; use a smaller depth")
        r = dict(zip(("nodes", "tests", "found", "largest", "pieces_done", "pieces"), map(int, stats)))
        r["status"] = "stopped" if not whole else "all" if r["found"] else "none"
        return dict(r, seconds=round(time.time() - t0, 1), layouts=[int(x) for x in out[:min(keep, r["found"])]]), done[:r["pieces"]]


def joint(r, before):
    """A run together with the stopped run it continued. A layout is only ever dropped in a piece that is then done again."""
    if not before:
        return r
    r = dict(r, layouts=sorted({*r["layouts"], *before["layouts"]}), largest=max(r["largest"], before["largest"]))
    for k in ("nodes", "tests", "seconds"):
        r[k] += before[k]
    r["found"] = len(r["layouts"])
    if r["status"] != "stopped":
        r["status"] = "all" if r["layouts"] else "none"
    return r


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--moves", type=int, choices=(0, 1, 2), required=True)
    ap.add_argument("--items", type=int, required=True)
    ap.add_argument("--any", action="store_true", help="also layouts that cannot be loaded")
    ap.add_argument("--threads", type=int, default=8)
    ap.add_argument("--keep", type=int, default=1000, help="stop after this many layouts")
    ap.add_argument("--seconds", type=float, default=3600)
    ap.add_argument("--depth", type=int, default=3)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    text = Path(a.routes).read_text()
    d, sha = json.loads(text), lambda b: hashlib.sha256(b).hexdigest()[:16]
    here = Path(__file__).parent
    setup = dict(routes=sha(text.encode()), rules={k: d[k] for k in ("tables", "margin", "relaxed")}, moves=a.moves, items=a.items, loadable=not a.any, depth=a.depth,
                 source=sha((here / "native" / "moves.cc").read_bytes() + (here / "exact.py").read_bytes()))
    M, out, skip, before = Moves(d["routes"]), Path(a.out), None, None
    if out.exists():                                                           # go on with the unfinished pieces of a stopped run
        before = json.loads(out.read_text())
        if before["setup"] != setup:
            raise SystemExit("the saved run has another setup: " + str({k: (before["setup"].get(k), v) for k, v in setup.items() if before["setup"].get(k) != v}))
        if before["status"] != "stopped":
            raise SystemExit(f"{out} holds a finished result; choose another --out")
        skip = np.zeros(before["pieces"], np.uint8)
        skip[before["finished"]] = 1
    r, done = M.search(a.moves, a.items, not a.any, a.threads, a.keep, a.seconds, a.depth, skip)
    r = dict(joint(r, before), finished=np.flatnonzero(done).tolist(), setup=setup)
    tmp = out.with_suffix(f".{os.getpid()}.tmp")                               # results and progress in one file, complete or not at all
    tmp.write_text(json.dumps(r))
    tmp.replace(out)
    print({k: v for k, v in r.items() if k not in ("layouts", "finished", "setup")})
    for s in r["layouts"][:5]:
        n = [M.least(t, s, a.moves) for t in cells_of(s)]
        print([CELLS[t] for t in cells_of(s)], "relocations", [n.count(k) for k in range(a.moves + 1)], "mean", sum(n) / len(n))
