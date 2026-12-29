"""Fixed inventories of different items: the fewest relocations K for which some arrangement serves every item, with a proof below and a layout above.

  python -m sim.joint --routes routes.json --inventory mixed0 --items 20 --out j.json
  python -m sim.joint --routes routes.json --inventory mixed0,mixed1 --stairs 0 1 2 3 --out st.json

Below: every item is replaced by an envelope item, which blocks as little as the thinnest class and may use the ways of all classes. If even that has no
arrangement for K, no inventory of this size has one (sim.bound). If it has some, all of its cell sets are listed and the classes are assigned to them
exactly. Above: local search over cells with envelope items, then over the assignment, with the same retrieval test. Items are rounded up to the classes of sim.mixed.
"""
import argparse
import ctypes as C
import hashlib
import json
import os
import random
import time
from pathlib import Path

import numpy as np

from .bound import Bound, P, cells_of, smallest
from .mixed import CELLS, HERE, SHORT, SPAN, compiled, kind, supported

FULL, ANY, NK = (1 << 36) - 1, 90, 15


def build():
    """The code that decides what a stored result says."""
    return hashlib.sha256(b"".join((HERE / f).read_bytes() for f in ("bound.py", "joint.py", "native/bound.cc", "native/mixed.cc", "native/joint.cc"))).hexdigest()[:16]


def whole(file, data):
    """Complete or not at all."""
    tmp = Path(f"{file}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(data))
    tmp.replace(file)


def load(file):
    """Route lists of sim.mixed, or of sim.routes as one class. Refused if they were made with another number of height ranges than this process uses."""
    rows = json.loads(Path(file).read_text())["routes"]
    if len(rows[0]) == 3:
        return [(0, *r) for r in rows]
    if max(r[0] for r in rows) // 3 + 1 != len(SPAN):
        raise ValueError(f"{file} has {max(r[0] for r in rows) // 3 + 1} height ranges, this process {len(SPAN)}: set MIXED_BINS")
    return rows


def envelope(routes):
    """The envelope item as one class for sim.bound: (cell, new cell or 36, [cells that must be empty])."""
    got = {}
    for k, a, b, us in routes:
        got.setdefault((a, b), []).extend(u & FULL & ~(1 << a) for u in us)
    return [(a, b, smallest(v)) for (a, b), v in sorted(got.items())]


def only(routes, classes):
    """The lists for inventories made of these classes alone. All of them are at least as wide as the narrowest one, so what is in its way is in the way of
    all: the envelope item gets wider and the limit from it tighter."""
    w = min(k % 3 for k in classes)
    wide = lambda u: u | (u >> 36 & FULL if w > 0 else 0) | (u >> 72 & FULL if w > 1 else 0)
    return [(k, a, b, [wide(u) & ~(1 << a) for u in us]) for k, a, b, us in routes if k in classes]


def kinds_of(name, n):
    """Item classes of the first n items: an inventory of sim.scenes, or made up for studies of the mix.
    mix-S-F-seed: a share S (%) of the items is short, a share F fat, the rest thin or middle, heights within short and tall at random."""
    if not name.startswith("mix-"):
        from .scenes import inventory
        return [kind(o) for o in inventory(name, n)]
    short, fat, seed = map(int, name.split("-")[1:])
    r, bins = random.Random(f"{short} {fat} {seed}"), len(SPAN)
    low = [h for h in range(bins) if SPAN[h][1] <= SHORT + 1e-9]
    tall = [h for h in range(bins) if h not in low]
    out = [3 * r.choice(low if i < round(25 * short / 100) else tall) for i in range(25)]
    r.shuffle(out)
    wide = [2] * round(25 * fat / 100)
    wide += [r.choice((0, 1)) for _ in range(25 - len(wide))]
    r.shuffle(wide)
    return [h + w for h, w in zip(out, wide)][:n]


class Joint:
    def __init__(self, routes):
        text = (HERE / "native" / "joint.cc").read_text()
        self.L = L = compiled("joint", text.replace('#include "mixed.cc"', (HERE / "native" / "mixed.cc").read_text()), "", ("-lpthread",))
        L.mixed_model.restype = C.c_void_p
        self.env = envelope(routes)
        rows = [(k, a, b, u) for k, a, b, us in routes for u in us] + [(ANY, a, b, u) for a, b, us in self.env for u in us]
        k, a, b = (np.array([r[i] for r in rows], np.int32) for i in range(3))
        need = np.array([(r[3] & (1 << 64) - 1, r[3] >> 64) for r in rows], np.uint64).reshape(-1, 2)
        self.m = C.c_void_p(L.mixed_model(P(k, C.c_int), P(a, C.c_int), P(b, C.c_int), P(need, C.c_uint64), len(rows)))
        self.B, self.sets = Bound(self.env), {}                                # sets: (K, items) -> cell sets that the envelope allows. The same for all inventories

    def keep(self, file):
        """Store the cell sets with the hash of the lists they came from, or take them back."""
        sha, code = hashlib.sha256(json.dumps(self.env).encode()).hexdigest()[:16], build()
        if Path(file).exists():
            old = json.loads(Path(file).read_text())
            if old["ways"] != sha:
                raise ValueError(f"{file} belongs to other route lists")
            if old.get("code", code) != code:
                raise ValueError(f"{file} was made with other code")
            self.sets.update({tuple(map(int, k.split(","))): r for k, r in old["sets"].items()})
        whole(file, dict(ways=sha, code=code, sets={"%d,%d" % k: r for k, r in self.sets.items()}))

    def climb(self, kinds, cells, k, evals, seed, free=1, enough=False, seconds=3600, hot=3.0, cold=0.15):
        """(cells in the order of the items, (not unloaded, over k, total), layouts scored). Items of one class are interchangeable."""
        supported(k)
        at = np.full(36, -1, np.int32)
        at[list(cells)] = kinds
        used, score = C.c_int64(), (C.c_int * 3)()
        self.L.joint_climb(self.m, P(at, C.c_int), k, C.c_int64(evals), C.c_uint64(seed), C.c_double(hot), C.c_double(cold), free, int(enough), C.c_double(seconds), C.byref(used), score)
        return self.place(kinds, at), tuple(score), used.value

    def stages(self, kinds, k, evals, seed, seconds=3600):
        """The relaxation as a guide: anneal over cells with envelope items, then over the assignment on those cells. Same returns as climb.
        Half of the layouts scored at most go to the cells."""
        n, r = len(kinds), random.Random(seed)
        cells, v, used = self.climb([ANY] * n, r.sample(range(36), n), k, evals // 2, seed, free=2, enough=True, seconds=seconds)
        r.shuffle(cells)
        cells, v, more = self.climb(kinds, cells, k, evals - used, seed, free=0, enough=True, seconds=seconds)
        return cells, v, used + more

    @staticmethod
    def place(kinds, at):
        room = {k: [c for c in range(36) if at[c] == k] for k in set(kinds)}
        return [room[k].pop(0) for k in kinds]

    def least(self, kinds, cells, k):
        """(fewest relocations by cell, items that cannot be unloaded, an unloading order)."""
        supported(k)
        at, need, order, tests = np.full(36, -1, np.int32), np.zeros(36, np.int32), np.zeros(36, np.int32), C.c_int64()
        at[list(cells)] = kinds
        stuck = self.L.mixed_all(self.m, P(at, C.c_int), k, P(need, C.c_int), P(order, C.c_int), C.byref(tests))
        return need, stuck, order[:len(kinds) - stuck].tolist()

    def assign(self, kinds, sets, k, threads=3, seconds=3600, stop=True):
        """Which of the cell sets can hold these items within k. Returns (verdicts, a layout or None, counts)."""
        supported(k)
        S, count = np.array(sets, np.uint64), np.bincount(kinds, minlength=NK).astype(np.int32)
        v, at, stats = np.full(len(S), -1, np.int8), np.full(36, -1, np.int32), np.zeros(5, np.int64)
        t0 = time.process_time()
        n = self.L.joint_assign(self.m, P(S, C.c_uint64), len(S), P(count, C.c_int), k, threads, C.c_double(seconds), int(stop), P(v, C.c_int8), P(at, C.c_int), P(stats, C.c_int64))
        return v, self.place(kinds, at) if n else None, dict(zip(("sets", "nodes", "tests", "recalled", "conflicts"), map(int, stats)), cpu_s=round(time.process_time() - t0, 2))

    def decide(self, kinds, k, threads=3, seconds=3600, keep=200_000):
        """Is there an arrangement of these items within k? ('none' with a proof, 'found' with a layout, or 'open'), and how it was settled."""
        n = len(kinds)
        r = self.sets.get((k, n))
        if r is None or r["status"] in ("stopped", "found"):
            r = self.sets[k, n] = self.B.cores(k, n, memory=4000, threads=threads, keep=keep, seconds=seconds)
        how = dict(envelope={x: r[x] for x in ("status", "found", "nodes", "cores", "recalled", "cpu_s")})
        if r["status"] == "none":
            return "none", None, dict(how, by="envelope")
        if r["status"] == "stopped" and not r["layouts"]:
            return "open", None, how
        v, cells, stats = self.assign(kinds, r["layouts"], k, threads, seconds)
        how["assignment"] = stats
        if cells:
            return "found", cells, dict(how, by="assignment")
        whole = r["status"] == "all" and r["found"] <= keep and (v == 0).all()
        return ("none" if whole else "open"), None, dict(how, by="assignment")


def solve(J, kinds, evals=60_000, seeds=3, top=4, threads=3, seconds=1800, log=print):
    """[lower, upper] on K for these items, with the layout behind the upper value."""
    n, best, rows = len(kinds), None, []
    k = top
    while k >= 0:                                                              # from above: keep lowering K while local search succeeds
        for s in range(seeds):
            cells, v, used = J.stages(kinds, k, evals, s, seconds)
            if not v[0] and not v[1]:
                break
        if v[0] or v[1]:
            break
        need = J.least(kinds, cells, k)[0]
        k = int(need.max())
        best = k, cells
        k -= 1
    low = 0
    for k in range(best[0] if best else top + 1):                              # from below: a K without any arrangement
        status, cells, how = J.decide(kinds, k, threads, seconds)
        rows.append(dict(moves=k, status=status, **how))
        log(n, "items, K =", k, status, how, flush=True)
        if status == "found":
            best = k, cells
            break
        if status == "open":
            break
        low = k + 1
    return dict(items=n, lower=low, upper=best and best[0], layout=best and [CELLS[c] for c in best[1]], steps=rows)


def stairs(J, kinds, ks=(0, 1, 2, 3), top=25, evals=60_000, seeds=3, threads=3, seconds=1800, log=print):
    """For each K the most items of this list, taken from its start, that some arrangement serves: [at least, at most] and the arrangement.
    Going down in size, the first size that works ends the search: K* does not fall as items are added (S2)."""
    rows = []
    for k in ks:
        most, how, t0 = None, {}, time.process_time()
        for n in range(min(top, len(kinds)), 0, -1):
            sub = kinds[:n]
            r = J.sets.get((k, n)) or J.B.cores(k, n, memory=4000, threads=threads, keep=200_000, seconds=seconds)
            J.sets[k, n] = r
            if r["status"] == "none":
                how[n] = dict(by="envelope", cpu_s=r["cpu_s"])
                continue
            v, used = (1,), 0
            for s in range(seeds):
                cells, v, m = J.stages(sub, k, evals, s, seconds)
                used += m
                if not v[0] and not v[1]:
                    break
            by = "local search"
            if v[0] or v[1]:
                status, cells, info = J.decide(sub, k, threads, seconds)
                by = dict(found="assignment", none="assignment", open="open")[status]
                how[n] = dict(by=by, status=status, sets=r["found"], cut=info.get("assignment"))
                if status != "found":
                    most = n if status == "open" and most is None else most
                    continue
            how[n] = dict(how.get(n, {}), by=by, status="found", scored=used)
            need, stuck, order = J.least(sub, cells, k)
            assert not stuck and need.max() <= k and len(set(cells)) == n
            rows.append(dict(moves=k, least=n, most=most or n, layout=[CELLS[c] for c in cells], unload=[CELLS[c] for c in order], counts=[int((need == j).sum()) for j in range(k + 1)],
                             how=how, cpu_s=round(time.process_time() - t0, 2)))
            log({x: v for x, v in rows[-1].items() if x not in ("layout", "unload")}, flush=True)
            break
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--inventory", required=True)
    ap.add_argument("--items", type=int, nargs="+", default=[20])
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=1800)
    ap.add_argument("--own", action="store_true", help="--stairs: an envelope for the classes of each inventory instead of one for all")
    ap.add_argument("--sets", help="file with the envelope's cell sets, shared by all inventories")
    ap.add_argument("--stairs", type=int, nargs="+", help="instead: for these K the most items that can be served")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.nice(15)
    rows, out = load(a.routes), []
    J = Joint(rows)
    if a.sets:
        J.keep(a.sets)
    if a.stairs is not None:                                                   # a repeated command goes on after the last inventory that is complete
        made = dict(routes=hashlib.sha256(Path(a.routes).read_bytes()).hexdigest()[:16], code=build(), bins=len(SPAN), moves=a.stairs, own=a.own, seconds=a.seconds)
        out = json.loads(Path(a.out).read_text()) if Path(a.out).exists() else []
        if any(r.get("made") != made for r in out):
            raise SystemExit(f"{a.out} was made from other lists, code or settings, or does not say from which: use another --out")
        for name in a.inventory.split(","):
            if any(r["inventory"] == name for r in out):
                continue
            if a.own:
                J = Joint(only(rows, set(kinds_of(name, 25))))
            out.append(dict(inventory=name, made=made, classes=kinds_of(name, 25), stairs=stairs(J, kinds_of(name, 25), a.stairs, threads=a.threads, seconds=a.seconds)))
            whole(a.out, out)
            if a.sets:
                J.keep(a.sets)
        raise SystemExit
    for n in a.items:
        out.append(dict(solve(J, kinds_of(a.inventory, n), threads=a.threads, seconds=a.seconds), inventory=a.inventory))
        whole(a.out, out)
        if a.sets:
            J.keep(a.sets)
        print({k: v for k, v in out[-1].items() if k != "steps"}, flush=True)
