"""Storage capacity for a relocation limit: the most cells that can be stocked so that every item leaves within K relocations. Exact on the route lists.

  python -m sim.bound --routes strict5.json --moves 0 1 2 3 --out cap.json            (the most items for each limit, all layouts of that size)
  python -m sim.bound --routes strict5.json --moves 2 --items 22 --ablate --threads 1 --out a.json      (what each part of the search is worth)

Definitions and proofs: docs/minimax_formulation.md.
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
CERT, LEARN, LOAD = 1, 2, 4
OUT = 36
MOST = 4                                                # most relocations the native code supports (KMAX in bound.cc)
STATS = "nodes", "candidates", "planned", "cut_by_conflict", "cut_by_bound", "found", "largest", "pieces", "pieces_done", "states"


def supported(k):
    if not isinstance(k, (int, np.integer)) or not 0 <= k <= MOST:
        raise ValueError(f"{k!r} relocations: supported are 0 to {MOST}")
    return int(k)


def smallest(sets):
    """The sets that contain no other one."""
    keep = []
    for s in sorted(set(sets), key=lambda s: s.bit_count()):
        if not any(k & s == k for k in keep):
            keep.append(s)
    return keep


def turned(rows):
    """Lists of one class in which an item may also go from a to b over the outside: out of a, and into b as if out of b backwards (sim/turned.py)."""
    W = {(a, b): us for a, b, us in rows}
    way = lambda a, b: W.get((a, b), [])
    return [[a, b, smallest([*way(a, b), *(() if b == OUT else {u & ~(1 << b) | v & ~(1 << a) for u in way(a, OUT) for v in way(b, OUT)})])] for a in range(36) for b in range(37) if a != b]


def library(name="bound"):
    here = Path(__file__).parent / "native"
    text = (here / f"{name}.cc").read_text()
    so = Path(os.environ.get("ARM_BUILD", here)) / f"{name}-{hashlib.sha256(text.encode()).hexdigest()[:12]}.so"
    if not so.exists():
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-shared", "-fPIC", str(here / f"{name}.cc"), "-o", str(tmp), "-lpthread"], check=True)
        tmp.replace(so)
    return C.CDLL(str(so))


class Bound:
    def __init__(self, routes):
        """routes: (cell, new cell or 36 for out, [bit sets that must be empty]) as written by sim.routes."""
        self.rows = rows = [(t, c, u) for t, c, us in routes for u in us]
        a, b = (np.array([r[i] for r in rows], np.int32) for i in (0, 1))
        u = np.array([r[2] for r in rows], np.uint64)
        self.L = L = library()
        L.bound_model.restype = L.bound_store.restype = C.c_void_p
        L.bound_all.restype, L.bound_conflicts.restype = C.c_uint64, C.c_int64
        self.store = None                                                      # of learned conflicts, made when first needed
        self.m = C.c_void_p(L.bound_model(P(a, C.c_int32), P(b, C.c_int32), P(u, C.c_uint64), len(rows)))

    def close(self):
        """Give the native memory back. Also done when the object goes."""
        self.fresh()
        if getattr(self, "m", None):
            self.L.bound_drop(self.m)
            self.m = None

    def __del__(self):
        if getattr(self, "L", None):
            self.close()

    def fresh(self):
        """Forget the learned conflicts. They depend on the number of relocations."""
        if getattr(self, "store", None):
            self.L.bound_store_drop(self.store)
        self.store = None

    def least(self, s, k):
        """(fewest relocations by cell, -1 for empty and k + 1 for more; the set that cannot be unloaded)."""
        need = np.zeros(36, np.int32)
        left = self.L.bound_all(self.m, C.c_uint64(s), supported(k), P(need, C.c_int32))
        return need, left

    def conflicts(self):
        if not self.store:
            return []
        n = self.L.bound_conflicts(self.store)
        out = np.zeros(max(n, 1), np.uint64)
        return [int(x) for x in out[:self.L.bound_list(self.store, P(out, C.c_uint64), len(out))]]

    def order(self, hard=True):
        """Cells whose way out needs the most empty cells first, or last."""
        need = [min([u.bit_count() for t, c, u in self.rows if t == k and c == 36], default=99) for k in range(36)]
        return sorted(range(36), key=lambda k: -need[k] if hard else need[k])

    def search(self, k, n, order=None, flags=CERT | LEARN | LOAD, tail=None, first=False, threads=3, keep=1, seconds=3600, most=200_000):
        order = np.array(self.order() if order is None else order, np.int32)
        supported(k)
        self.store = self.store or C.c_void_p(self.L.bound_store())
        stats, out = np.zeros(10, np.int64), np.zeros(max(keep, 1), np.uint64)
        t0 = time.time()
        c0 = time.process_time()
        full = np.zeros(37, np.int32)
        if tail is not None:
            full[:len(tail)] = tail
        whole = self.L.bound_search(self.m, self.store, k, n, P(order, C.c_int32), len(order), flags, None if tail is None else P(full, C.c_int32), int(first), threads, keep,
                                    C.c_double(seconds), C.c_int64(most), P(stats, C.c_int64), P(out, C.c_uint64))
        r = dict(zip(STATS, map(int, stats)))
        r["status"] = "all" if whole and r["found"] else "none" if whole else "found" if r["found"] else "stopped"
        return dict(r, conflicts=int(self.L.bound_conflicts(self.store)), seconds=round(time.time() - t0, 2), cpu_s=round(time.process_time() - c0, 2),
                    layouts=[int(x) for x in out[:min(keep, r["found"])]])

    def cores(self, k, n, among=(1 << 36) - 1, given=0, hand=True, pack=True, load=True, tries=1, memory=0, threads=3, keep=1, seconds=3600):
        """Every feasible set of n cells inside `among` that contains `given`, by conflicts (see bound.cc)."""
        supported(k)
        stats, out, t0, c0 = np.zeros(8, np.int64), np.zeros(max(keep, 1), np.uint64), time.time(), time.process_time()
        whole = self.L.bound_cores(self.m, k, n, C.c_uint64(given), C.c_uint64(among), 4 * load + 8 * hand + 16 * pack, tries, memory, threads, keep, C.c_double(seconds), P(stats, C.c_int64), P(out, C.c_uint64))
        r = dict(zip(("nodes", "cores", "cut_by_bound", "found", "pieces", "pieces_done", "states", "recalled"), map(int, stats)))
        r["status"] = "all" if whole and r["found"] else "none" if whole else "found" if r["found"] else "stopped"
        return dict(r, seconds=round(time.time() - t0, 2), cpu_s=round(time.process_time() - c0, 2), layouts=[int(x) for x in out[:min(keep, r["found"])]])

    def climb(self, k, start, evals, seed, hot=3.0, cold=0.15, enough=False, seconds=3600):
        """Local search from the cell set `start`. Returns (cell set, (not unloaded, over k, total), layouts scored)."""
        supported(k)
        s, used, score = C.c_uint64(start), C.c_int64(), (C.c_int * 3)()
        self.L.bound_climb(self.m, C.byref(s), k, C.c_int64(evals), C.c_uint64(seed), C.c_double(hot), C.c_double(cold), int(enough), C.c_double(seconds), C.byref(used), score)
        return s.value, tuple(score), used.value

    def capacity(self, k, order=None, flags=CERT | LEARN | LOAD, threads=3, seconds=3600, most=200_000, log=print):
        """Nested subproblems from the back of the cell order: best(i) is the most items in order[i:]. It is best(i + 1) or one more, and one more
        only with an item at order[i]. Returns the whole list; best(0) is the capacity."""
        order = list(self.order() if order is None else order)
        L, rows, t0 = len(order), [], time.time()
        tail = [0] * (L + 1)
        layout = 0
        for i in range(L - 1, -1, -1):
            left = seconds - (time.time() - t0)
            r = self.search(k, tail[i + 1] + 1, order[i:], flags, tail[i:], True, threads, 1, max(left, 0.01), most)
            if r["status"] == "stopped":
                return dict(status="stopped", at=i, upper=tail[i + 1] + 1 + i, lower=tail[i + 1], layout=layout, tail=tail[i + 1:L], steps=rows)
            tail[i] = tail[i + 1] + (r["found"] > 0)
            if r["found"]:
                layout = r["layouts"][0]
            rows.append({x: r[x] for x in (*STATS, "conflicts", "seconds", "cpu_s")} | dict(cells=L - i, best=tail[i]))
            if log:
                log(L - i, "cells: at most", tail[i], "items;", r["nodes"], "nodes", r["conflicts"], "conflicts", r["cpu_s"], "CPU s", flush=True)
        return dict(status="exact", capacity=tail[0], layout=layout, tail=tail[:L], order=order, steps=rows)


# the search with one part changed at a time. The first is the one that is used
ABLATION = dict(used={}, no_memory=dict(memory=0), short_memory=dict(memory=200), long_memory=dict(memory=20000), no_packing=dict(pack=False), parts_not_handed_down=dict(hand=False),
                best_of_four_conflicts=dict(tries=4))


def staircase(M, k, threads=3, seconds=3600, top=30, keep=100_000, log=print):
    """The most identical items within k, with all layouts of that size: sizes from the top down until one works. S1: none at n rules out every larger size."""
    rows = []
    for n in range(top, 0, -1):
        r = M.cores(k, n, memory=4000, threads=threads, keep=keep, seconds=seconds)
        rows.append(dict(r, items=n))
        log(k, "relocations,", n, "items:", {x: r[x] for x in ("status", "found", "nodes", "cpu_s")}, flush=True)
        if r["status"] != "none":
            break
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--moves", type=int, nargs="+", required=True)
    ap.add_argument("--items", type=int, help="every layout of this many items. Without it: the capacity")
    ap.add_argument("--top", type=int, default=30, help="capacity: the first size that is tried")
    ap.add_argument("--keep", type=int, default=100_000)
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=3600)
    ap.add_argument("--ablate", action="store_true", help="with --items: the same question with one part of the search changed at a time, and with enumeration cell by cell")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    d = json.load(open(a.routes))
    here = Path(__file__).parent
    M, out = Bound(d["routes"]), dict(rules={k: v for k, v in d.items() if k != "routes"}, routes=hashlib.sha256(Path(a.routes).read_bytes()).hexdigest()[:16],
                                      code=hashlib.sha256(Path(__file__).read_bytes() + (here / "native" / "bound.cc").read_bytes()).hexdigest()[:16], runs=[])
    for k in a.moves:
        M.fresh()
        if a.ablate:
            runs = [(name, lambda kw=kw: M.cores(k, a.items, **{**dict(memory=4000, threads=a.threads, keep=a.keep, seconds=a.seconds), **kw})) for name, kw in ABLATION.items()]
            runs += [(name, lambda f=f: M.search(k, a.items, flags=f, threads=a.threads, keep=a.keep, seconds=a.seconds)) for name, f in
                     (("cell_by_cell", LOAD), ("cell_by_cell_certificates", LOAD | CERT), ("cell_by_cell_certificates_learning", LOAD | CERT | LEARN))]
            for name, f in runs:
                M.fresh()
                r = f()
                out["runs"].append(dict({x: v for x, v in r.items() if x != "layouts"}, moves=k, items=a.items, how=name))
                print(k, a.items, name, {x: r.get(x) for x in ("status", "found", "nodes", "states", "cpu_s")}, flush=True)
        elif a.items:
            r = M.cores(k, a.items, memory=4000, threads=a.threads, keep=a.keep, seconds=a.seconds)
            out["runs"].append(dict(r, moves=k, items=a.items))
            print({x: v for x, v in r.items() if x != "layouts"})
        else:
            out["runs"] += [dict(r, moves=k) for r in staircase(M, k, a.threads, a.seconds, a.top, a.keep)]
    Path(a.out).write_text(json.dumps(out))
