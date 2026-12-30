"""Fewest relocations with geometry on demand (sim/native/cover.cc)."""
import ctypes as C
import hashlib
import os
import random
import subprocess
import time
from pathlib import Path

import numpy as np

OUT, ALL = 36, (1 << 36) - 1
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))
U = C.c_uint64
cells_of = lambda s: [k for k in range(36) if s >> k & 1]


def library():
    here = Path(__file__).parent / "native"
    text = (here / "cover.cc").read_text()
    so = Path(os.environ.get("ARM_BUILD", here)) / f"cover-{hashlib.sha256(text.encode()).hexdigest()[:12]}.so"
    if not so.exists():
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-shared", "-fPIC", str(here / "cover.cc"), "-o", str(tmp)], check=True)
        tmp.replace(so)
    L = C.CDLL(str(so))
    L.cover_model.restype = C.c_void_p
    L.cover_stuck.restype = L.cover_conflict.restype = L.cover_master.restype = U
    L.cover_tree.restype = C.c_int64
    return L


class Cover:
    def __init__(self):
        self.L = library()
        self.m = C.c_void_p(self.L.cover_model())

    def __del__(self):
        if getattr(self, "m", None):
            self.L.cover_drop(self.m)
            self.m = None

    def table(self, nx, ny, nf, first, step, mask, place, goal, at):
        a = [np.ascontiguousarray(x, t) for x, t in ((first, np.int32), (step, np.uint8), (mask, np.uint64), (place, np.uint64), (goal, np.uint8), (at, np.int32))]
        self.L.cover_table(self.m, nx, ny, nf, P(a[0], C.c_int32), P(a[1], C.c_uint8), P(a[2], U), P(a[3], U), P(a[4], C.c_uint8), P(a[5], C.c_int32))

    def spot(self, cells):
        """For the last table: cells whose item stops a start exactly at each cell centre."""
        self.L.cover_spot(self.m, P(np.ascontiguousarray(cells, np.uint64), U))

    def ways(self, routes):
        """Answer from complete lists (sim.routes) instead of tables."""
        for a, b, us in routes:
            u = np.array(us, np.uint64)
            self.L.cover_ways(self.m, a, b, P(u, U), len(u))

    def outer(self, layers):
        """Believe a "no" only if sim.fine.Layers finds no way either. Then every "no" holds for continuous motion."""
        self.beyond = layers
        self.L.cover_outer(self.m, C.cast(layers.L.fine_layers_ask, C.c_void_p), layers.l)

    def gone(self, on=True):
        """The removal relaxation (docs/removal.md): a relocated item disappears as soon as the hand can get to it. Weaker than any rule about where it goes."""
        self.L.cover_gone(self.m, int(on))

    def can(self, a, b, o):
        return bool(self.L.cover_can(self.m, a, b, U(o)))

    def within(self, t, s, k):
        return bool(self.L.cover_within(self.m, t, U(s), k))

    def stuck(self, s):
        return self.L.cover_stuck(self.m, U(s))

    def learn(self, a, b, c, yes=False):
        self.L.cover_learn(self.m, a, b, U(c), int(yes))

    def lists(self, yes=False):
        out, buf = {}, np.zeros(1 << 16, np.uint64)
        for a in range(36):
            for b in range(37):
                n = self.L.cover_list(self.m, a, b, int(yes), P(buf, U), len(buf))
                if n:
                    out[a, b] = [int(x) for x in buf[:n]]
        return out

    def lists_of(self, a, b):
        """(blocks, ways) known for one question."""
        buf = np.zeros(1 << 16, np.uint64)
        return tuple([int(x) for x in buf[:self.L.cover_list(self.m, a, b, yes, P(buf, U), len(buf))]] for yes in (0, 1))

    def stats(self):
        s, t = np.zeros(3, np.int64), C.c_double()
        self.L.cover_stats(self.m, P(s, C.c_int64), C.byref(t))
        return dict(asked=int(s[0]), floods=int(s[1]), known=int(s[2]), geometry_s=round(t.value, 1))

    def conflict(self, t, s, k, order):
        """A smallest part of s (with t) for which t fails; t = -1: that cannot be unloaded. 0: s is fine."""
        return self.L.cover_conflict(self.m, t, U(s), k, P(np.array(order, np.int32), C.c_int32))

    def master(self, conflicts, n, seed=0, seconds=3600, most=0, among=ALL):
        """A set of at least n cells without any of the conflicts, 0 if there is none, None if stopped."""
        c, nodes = np.array(conflicts or [0], np.uint64), C.c_int64()
        r = self.L.cover_master(P(c, U), len(conflicts), n, U(among), U(seed + 1), C.c_double(seconds), C.c_int64(most), C.byref(nodes))
        return None if nodes.value < 0 and not r else r

    def tree(self, conflicts, n, seed=0, seconds=3600, room=1 << 26):
        """A finished search that no set of n cells avoids all conflicts, as numbers (sim/proof.py says how to read them), or None."""
        c, out = np.array(conflicts, np.uint64), np.zeros(room, np.int32)
        m = self.L.cover_tree(P(c, U), len(c), n, U(seed + 1), C.c_double(seconds), P(out, C.c_int32), C.c_int64(room))
        return out[:m].copy() if m >= 0 else None


def decide(M, k, n, conflicts=None, seconds=3600, load=True, seed=0, log=None, every=50, first=True):
    """Is there a layout of n items within k relocations? conflicts: {(target or -1, cells)}, extended in place. Returns (status, layout, facts).
    first: only the failing item farthest back gives a conflict, then a new layout is proposed. False: every failing item of the layout gives one, about 1.2 times
    faster (docs/final_review.md); the published proofs were found that way."""
    conflicts = {} if conflicts is None else conflicts
    rnd, t0, turns, tm = random.Random(seed), time.time(), 0, 0
    while time.time() - t0 < seconds:
        t1 = time.time()
        x = M.master([s for t, s in conflicts], n, seed=turns + 1000 * seed, seconds=max(1, seconds - (time.time() - t0)))
        tm += time.time() - t1
        if not x:
            return "none" if x == 0 else "stopped", 0, dict(turns=turns, master_s=round(tm, 1), conflicts=len(conflicts), seconds=round(time.time() - t0, 1), **M.stats())
        while x.bit_count() > n:
            x &= ~(1 << rnd.choice(cells_of(x)))
        turns, bad = turns + 1, 0
        for t in (cells_of(x)[::-1] if first else rnd.sample(cells_of(x), n)) + [-1] * load:
            order = list(range(36))
            rnd.shuffle(order)
            s = M.conflict(t, x, k, order)
            if s:
                bad += 1
                conflicts[t, s] = turns
                if first:
                    break
        if not bad:
            return "found", x, dict(turns=turns, master_s=round(tm, 1), conflicts=len(conflicts), seconds=round(time.time() - t0, 1), **M.stats())
        if log and turns % every == 0:
            log(turns, len(conflicts), round(time.time() - t0), M.stats(), flush=True)
    return "stopped", 0, dict(turns=turns, conflicts=len(conflicts), **M.stats())


def blocks_for(no, conflicts, k, gone=False):
    """A small set of the known blocks from which all conflicts follow: for every question that a conflict asks, one block that answers it, those already taken first."""
    taken, table = {}, {}
    for (a, b), Bs in no.items():
        table[a, b] = sorted(Bs, key=lambda B: B.bit_count())

    def why(a, b, o):
        for B in taken.get((a, b), ()):
            if B & o == B:
                return True
        for B in table.get((a, b), ()):
            if B & o == B:
                taken.setdefault((a, b), []).append(B)
                return True
        return False

    def fails(t, s, k):
        o = s & ~(1 << t)
        if not why(t, OUT, o):
            return False
        if not k:
            return True
        for x in cells_of(o):
            if k == 1 and why(t, OUT, o & ~(1 << x)):
                continue
            if gone:
                if why(x, OUT, s & ~(1 << x)) or k > 1 and fails(t, s & ~(1 << x), k - 1):
                    continue
                return False
            for c in cells_of(ALL & ~s):
                n = o & ~(1 << x) | 1 << c
                if why(x, c, s & ~(1 << x)) or k == 1 and why(t, OUT, n):
                    continue
                if k == 1 or not fails(t, n | 1 << t, k - 1):
                    return False
        return True
    for t, s in conflicts:
        ok = fails(t, s, k) if t >= 0 else all(why(x, OUT, s & ~(1 << x)) for x in cells_of(s))
        assert ok, (t, cells_of(s))
    return [[a, b, cells_of(B)] for (a, b), Bs in sorted(taken.items()) for B in Bs]


def write_proof(M, k, n, conflicts, file, rounds=6, about=None, seconds=600, gone=False):
    """Search again with only the conflicts that the last search used, a few times, and write the smallest proof (sim/proof.py)."""
    import gzip
    import json

    from .proof import check_tree, digest
    keep, best = list(conflicts), None
    for i in range(rounds):
        tree = M.tree([s for t, s in keep], n, seed=i, seconds=seconds)
        if tree is None:
            break
        nodes, used = check_tree(tree, [(t, cells_of(s)) for t, s in keep], n)
        number = {j: m for m, j in enumerate(sorted(used))}
        if best is None or len(used) < len(best[0]):
            best = [keep[j] for j in sorted(used)], nodes
        keep = [keep[j] for j in sorted(used)]
    keep = best[0]
    tree = min((t for t in (M.tree([s for t, s in keep], n, seed=i) for i in range(3)) if t is not None), key=len)
    p = dict(items=n, moves=k, blocks=blocks_for(M.lists(), keep, k, gone), conflicts=[[t, cells_of(s)] for t, s in keep], tree=tree.tolist(), **(dict(removal=True) if gone else {}), **(about or {}))
    p["digest"] = digest(p)
    with gzip.open(file, "wt") as f:
        json.dump(p, f)
    return p
