"""How far the discrete configuration-space model can be trusted, tested where the layout search leans on it.

  python -m sim.audit edges     --tables tab5 --out edges.json                      (between neighbouring arm configurations: is the motion clear?)
  python -m sim.audit yes       --tables tab5 --routes strict5.json --out yes.jsonl    (every smallest way out, all other cells full: does it work in simulation?)
  python -m sim.audit no        --routes strict5.json --out no.jsonl                  (smallest sets that block an item: does another planner get it out?)
  python -m sim.audit certified --routes strict5.json --out cert.json                (which of these blocks also hold for continuous motion?)

yes and no use different code from the tables: yes executes in MuJoCo after a check every 2.5 mm; no plans with numeric IK from many starts along
planar routes (sim.extract), which shares neither grid, nor branches, nor neighbours with the tables.
"""
import argparse
import json
import os
import random
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

CELLS = [(r, c) for r in range(6) for c in range(6)]
FULL = (1 << 36) - 1
cells_of = lambda s: [k for k in range(36) if s >> k & 1]


def edges(job):
    """Random edges of one table: at a quarter, half and three quarters of the way, which cells the arm meets that neither end meets."""
    from . import arm
    folder, k, count, margins = job
    d, A, rng = np.load(Path(folder) / f"t{k:02d}.npz"), arm.Arm(), np.random.default_rng(k)
    first, key, q, mask, hand = (d[n] for n in ("first", "key", "q", "mask", "hand"))
    g, ny, nf = A.grasps[k], len(arm.AY), int(d["nphi"])
    z, zi = g["position"][2] + A.s.TS.CARRY_LIFT, A.e.obj_pos("i00")[2] + A.s.TS.CARRY_LIFT
    where, out = np.repeat(np.arange(len(first) - 1), np.diff(first)), []
    while len(out) < count:
        v = int(rng.integers(len(key)))
        c = where[v]
        i, j = c // ny + rng.integers(-1, 2), c % ny + rng.integers(-1, 2)
        if not (0 <= i < len(arm.AX) and 0 <= j < ny):
            continue
        f, a = (key[v] >> 3) + rng.integers(-1, 2), i * ny + j
        near = [u for u in range(first[a], first[a + 1]) if u != v and key[u] >> 3 == f % nf and np.abs(q[u] - q[v]).max() < 0.35]
        if not near:
            continue
        u = near[int(rng.integers(len(near)))]
        ends = int(mask[v] | mask[u] | hand[c] | hand[a])
        p0, p1 = (np.array([arm.AX[x // ny], arm.AY[x % ny]]) for x in (c, a))
        worst, lost, jump = None, False, float(np.abs(q[u] - q[v]).max())
        for t in (1, 2, 3):
            p, ph = p0 + (p1 - p0) * t / 4, 4 * int(key[v] >> 3) + t * (f - int(key[v] >> 3))
            for m in margins:                                                  # the largest margin at which nothing new is met
                K, Q, M, H = A.pose(np.array([*p, z]), g["R"], nphi=4 * nf, margin=m, item=(*p, zi))
                here = np.flatnonzero(K >> 3 == ph % (4 * nf))
                if not len(here):
                    lost = True                                                # no configuration clear of shelf and arm itself
                    break
                far = np.abs(Q[here] - (q[v] + (q[u] - q[v]) * t / 4)).max(1)
                n = here[np.argmin(far)]
                if far.min() > 0.2:
                    lost = True
                    break
                if not (int(M[n]) | H) & ~ends:
                    worst = m if worst is None else min(worst, m)
                    break
            else:
                worst = -1.0                                                   # touches an item that neither end comes near
        out.append((lost, worst, jump, int(key[u] & 7 != key[v] & 7)))
    return k, out


def blocks(routes, moves=0, seed=0):
    """Smallest blocking sets (target, others) that the capacity proof for `moves` relocations meets."""
    from .bound import Bound
    M, rnd, got = Bound(routes), random.Random(seed), set()
    while len(got) < 4000:
        s = sum(1 << k for k in rnd.sample(range(36), rnd.randrange(6, 26)))
        need, _ = M.least(s, moves)
        for t in [t for t in cells_of(s) if need[t] > moves][:2]:
            keep = s
            for o in rnd.sample(cells_of(s & ~(1 << t)), s.bit_count() - 1):
                if M.least(keep & ~(1 << o), moves)[0][t] > moves:
                    keep &= ~(1 << o)
            got.add((t, keep & ~(1 << t)))
    return sorted(got)


def shelf_of(t, others):
    """An item at cell t and one at each of the others, as cells in one list."""
    return [CELLS[t]] + [CELLS[k] for k in cells_of(others)]


BENCH = None


def start(*a):
    global BENCH
    if a:
        from .witness import Bench
        BENCH = Bench(*a)


def yes(job):
    """Execute one delivery with every cell full that the way out does not need."""
    from . import witness
    t, way = job
    witness.B, t0 = BENCH, time.process_time()
    r, _ = witness.job((f"{t}:{way}", shelf_of(t, FULL & ~way & ~(1 << t)), CELLS[t], 0, None))
    runs = [x for tr in r.get("tried", []) for x in tr[2]]
    return dict(target=t, way=way, items=36 - (way | 1 << t).bit_count(), ok=bool(r["ok"]), trials=len(runs) + bool(r["ok"]), time_limit=r.get("time_limit"), why=str(r.get("tried") or r.get("error") or "")[:300],
                cpu_s=round(time.process_time() - t0, 1))


def no(job):
    """Try to get an item out past a blocking set with the planner that does not use the tables. ok means the block is wrong."""
    from .extract import Shelf, records
    t, others = job
    t0, cells = time.process_time(), shelf_of(t, others)
    objs = records("nominal", len(cells))
    s, stages = Shelf(objs, {o["id"]: c for o, c in zip(objs, cells)}, carry="mesh"), {}
    name = objs[0]["id"]
    for tier in (0, 1):
        for g in s.grasps(name):
            r = s.attempt(name, g, tier=tier)
            stages[r["stage"]] = stages.get(r["stage"], 0) + 1
            if r["ok"]:
                x = s.execute(name, r)
                return dict(target=t, others=others, planned=True, ok=bool(x["verified"]), az=r["az"], tier=tier, stages=stages, cpu_s=round(time.process_time() - t0, 1))
            if time.process_time() - t0 > 240:
                return dict(target=t, others=others, planned=False, ok=False, limit=True, stages=stages, cpu_s=round(time.process_time() - t0, 1))
    return dict(target=t, others=others, planned=False, ok=False, stages=stages, cpu_s=round(time.process_time() - t0, 1))


def rows(file, f, jobs, key, workers, *setup):
    """Run and append one line per job. A repeated command goes on where it stopped."""
    out = Path(file)
    done = {tuple(json.loads(x)[k] for k in key) for x in out.read_text().splitlines()} if out.exists() else set()
    with get_context("spawn").Pool(workers, start, setup) as pool, out.open("a") as h:
        for r in pool.imap_unordered(f, [j for j in jobs if tuple(j) not in done]):
            h.write(json.dumps(r) + "\n"); h.flush()
            print(r, flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("edges", "yes", "no", "certified"))
    ap.add_argument("--tables"), ap.add_argument("--routes"), ap.add_argument("--out", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--count", type=int, default=60, help="edges: per table. yes, no, certified: cases")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--workers", type=int, default=3)
    a = ap.parse_args()
    os.nice(15)
    if a.do == "edges":
        with get_context("spawn").Pool(a.workers) as pool:
            got = dict(pool.imap_unordered(edges, [(a.tables, k, a.count, (0.005, 0.004, 0.003, 0.002, 0.001, 0.0)) for k in range(32)]))
        e = [x for k in sorted(got) for x in got[k]]
        res = dict(edges=len(e), lost=sum(x[0] for x in e), other_branch=sum(x[3] for x in e), largest_joint_step=max(x[2] for x in e),
                   kept_margin_mm={str(m): sum(not x[0] and x[1] is not None and abs(x[1] * 1000 - m) < 1e-6 for x in e) for m in (5, 4, 3, 2, 1, 0, -1000)})
        Path(a.out).write_text(json.dumps(res))
        print(res)
        raise SystemExit
    routes, rnd = json.load(open(a.routes))["routes"], random.Random(a.seed)
    if a.do == "yes":
        ways = [(t, u) for t, c, us in routes if c == 36 for u in us]
        rows(a.out, yes, rnd.sample(ways, min(a.count, len(ways))), ("target", "way"), a.workers, a.tables, a.margin, 0, None, "nominal", 150)
    else:
        B = blocks(routes)
        if a.do == "no":
            rows(a.out, no, rnd.sample(B, min(a.count, len(B))), ("target", "others"), a.workers)
        else:
            from .capacity import Planar
            P = Planar(0.018, 0.15, "open", 0.005, True)
            sure = [not P.direct(t, frozenset(cells_of(o))) for t, o in rnd.sample(B, min(a.count, len(B)))]
            print("blocked for continuous motion too:", sum(sure), "of", len(sure))
            Path(a.out).write_text(json.dumps(dict(blocks=len(sure), certified=sum(sure))))
