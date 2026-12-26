"""One way of improving a stocked shelf, from the starting layout to frozen paths, within a budget of CPU seconds.

  python -m sim.arrange --base S.json --arm A|B|D|C --budget 9000 --out arms/mixed2_D

    A   layout and loading as they are. Paths planned, repaired and chosen one item at a time, as in the last phase
    B   the same, and the motions know what goes wrong: fingers opened wider, items gripped from near the direction they were loaded in
    D   the same cells. New loading directions and order (sim.direct), then the same repair
    C   items may also change their cells: swaps and moves to empty cells, then the same repair

B, D and C share everything after the loading: the same recipes, the same practice seeds (`SCALE` times the assumed pose errors), the same
stopping rule and the same independent choice of one path per item. A differs in the recipes only. When every item has a path that serves all
practice shelves and budget is left, more shelves are stocked (`STAGES`). Everything is charged to the budget: search, loading paths that
failed, stocking, planning, replays. A stage starts only if budget is left, and jobs are given out in small groups, so the overrun is at most one
group. K never changes: a path with more relocations is not planned and would be scored as a failure.
"""
import argparse
import json
import os
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .robust import key_of
from .trials import OUT, CELL, Wrong, freeze, index, library, limit_ways, make, mend, perfect, ready, replay_all, rows_of, setup_of, store, wider

SCALE, STAGES, SEEDS = 2.0, (12, 24, 36), 40             # practice shelves of the arms: pose errors, how many, first seed
WIDE = 0.006                                            # m further open on each side than the source, in every arm: a box that landed aside is not hit on the way in
FIRST = 4                                               # shelves every new loading plan is tried on before the others
RECIPES = (("t0", dict(state="mean", exit=OUT, creep=0.004, grip=1, wide=WIDE, way="all")), ("t1", dict(state="mean", mix=1, exit=OUT, creep=0.004, grip=0.5, wide=WIDE, way="all")),
           ("u0", dict(state="mean", exit=OUT, creep=0.004, grip=1, wide=WIDE, way="box")), ("v0", dict(state="mean", exit=OUT, creep=0.004, grip=1, wide=WIDE, way="soft")),
           ("v1", dict(state="mean", mix=1, exit=OUT, creep=0.004, grip=0.5, wide=WIDE, way="soft")),
           ("w0", dict(state="mean", exit=OUT, creep=0.004, grip=1, wide=WIDE)))
OLD = tuple((n, dict(state="mean", mix=m, exit=OUT, creep=0.004, grip=g)) for n, m, g in (("b0", None, 1), ("b1", None, 0), ("b2", 1, 0.5), ("b3", 2, 1)))      # arm A: the recipes of the last phase


class Purse:
    """What has been spent, kept in a file so that a stopped run goes on with the same sum."""

    def __init__(self, file, limit):
        self.file, self.limit = file, limit
        self.log = json.loads(file.read_text()) if file.exists() else []

    def pay(self, what, seconds):
        self.log.append([what, round(seconds, 1)])
        self.file.write_text(json.dumps(self.log))

    @property
    def spent(self):
        return sum(s for _, s in self.log)

    @property
    def left(self):
        return self.limit - self.spent


def hand(setup, scale):
    """A worker that can plan, stock and replay for one layout. Each part is made when it is first needed."""
    from . import trials
    trials.W.clear()
    trials.W.update(setup=setup, states={}, shelves={}, scale=scale)


def do(job):
    """(result, process, CPU seconds of that process so far). more: what the workers must know for this job: states to plan on, a stocked shelf."""
    from . import shelves, trials
    f, x, more = job
    W = trials.W
    if f in (load_path, make) and "bench" not in W:
        ready(W["setup"], {})
        W["bench"] = True
    if f in (shelves.work, trials.replay) and "rig" not in W:
        W["rig"] = shelves.RIG = shelves.Rig(W["setup"]["layout"], W["setup"]["inventory"], W["scale"])
    for k, v in more.items():
        W[k].update(v)
    return f(x), os.getpid(), time.process_time()


class Crew:
    """The workers of one layout. Their whole CPU time is paid, with starting up and loading tables."""

    def __init__(self, setup, purse, workers):
        self.pool, self.purse, self.seen, self.setup = get_context("spawn").Pool(workers, hand, (setup, SCALE)), purse, {}, setup

    def run(self, f, jobs, more=lambda job: {}):
        for r, pid, t in self.pool.imap_unordered(do, [(f, j, more(j)) for j in jobs]):
            self.purse.pay(f.__name__, t - self.seen.get(pid, 0))
            self.seen[pid] = t
            yield r

    def close(self):
        self.pool.terminate()
        self.pool.join()


def load_path(job):
    """(cell, steps or None, record) for one step of the loading order, coming in the direction the setup names for that item."""
    from . import witness
    from .direct import yaw_of
    cells, order, n, mix, only = job
    B, t0 = witness.B, time.process_time()
    B.direct()
    B.full, B.creep, B.counts, B.grip, B.exit = None, 0.0, None, 1.0, 0.03
    B.mix = np.random.default_rng((mix, n)) if mix else None
    c = tuple(order[n])
    if only is not None:
        B.toward = {f"i{cells.index(c):02d}": [22.5 * yaw_of(only)]}
    r, plans = witness.job(("", cells, None, n, order))
    return c, plans, dict(ok=bool(plans), az=r["trials"][-1]["az"] if plans else None, trials=len(r.get("trials", [])), why=str(r.get("error") or r.get("why"))[-200:], cpu_s=time.process_time() - t0)


def loading(crew, cells, order, ways, folder, known=None, mixes=(0, 1)):
    """cell -> steps for every item, and the cells for which none was found."""
    got = dict(known or {})
    folder.mkdir(parents=True, exist_ok=True)
    for mix in mixes:
        jobs = [(cells, order, n, mix, ways.get(key_of(c))) for n, c in enumerate(order) if tuple(c) not in got]
        if not jobs or crew.purse.left <= 0:
            break
        for c, plans, rec in crew.run(load_path, jobs):
            print("loading path", c, rec, flush=True)
            if plans:
                got[c] = plans[0]
                store(folder / f"r{c[0]}c{c[1]}_{mix}.npz", plans, dict(rec, target=c, name="load"))
    return got, [tuple(c) for c in order if tuple(c) not in got]


def on_trial(crew, cells, order, ways, folder):
    """(paths, cells that could not be loaded, number of the round): loading paths, tried on a few practice shelves. An item that is not set down
    properly gets another path, twice at most."""
    from .shelves import SPLITS, fill
    paths, none = loading(crew, cells, order, ways, folder / "loading")
    bad = list(none)
    for r in range(3):
        if none or crew.purse.left <= 0:
            break
        fill(cells, crew.setup["inventory"], order, paths, SPLITS["practice"][SEEDS:SEEDS + FIRST], folder / f"shelves{r}", 0, square=True, scale=SCALE, run=crew.run)
        bad = sorted({tuple(x["failed"][0]) for f in sorted((folder / f"shelves{r}").glob("s*.json")) if not (x := json.loads(f.read_text()))["ok"]})
        print("stocked on trial", r, "failed at", bad, flush=True)
        if not bad:
            break
        if r < 2:
            paths, none = loading(crew, cells, order, ways, folder / "loading", {c: p for c, p in paths.items() if c not in bad}, mixes=(2 + r,))
            bad = none or bad
    return paths, bad, r


def found(a, base, purse):
    """Arm 0: the starting setup of an inventory. The layouts of sim.mixed search are tried from the best score on, the seed deciding between
    equals; the first that can be stocked is taken. base: a setup with the tables and route lists. Loading directions are those the paths happen to have."""
    from .direct import approach_of
    for n, w in enumerate(sorted(json.loads(a.search.read_text()), key=lambda w: (w["score"], w["seed"]))):
        folder = a.out / f"try{n}"
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "L.json").write_text(json.dumps({k: w[k] for k in ("layout", "unload", "least", "score", "seed", "inventory")}))
        keep = {k: base[k] for k in ("moves", "margin", "tables", "routes", "parts", "limit")}
        (folder / "S.json").write_text(json.dumps(dict(keep, name=w["inventory"], inventory=w["inventory"], layout_file=str(folder / "L.json"))))
        S = setup_of(folder / "S.json")
        cells, crew = [tuple(c) for c in S["layout"]], Crew(S, purse, a.workers)
        paths, bad, _ = on_trial(crew, cells, [tuple(c) for c in S["unload"]], {}, folder)
        crew.close()
        print("layout", n, "seed", w["seed"], w["score"], "not loaded:", bad, "spent", round(purse.spent), flush=True)
        if not bad and purse.left > 0:
            (a.out / "loading").mkdir(exist_ok=True)
            for c, p in paths.items():
                store(a.out / "loading" / f"r{c[0]}c{c[1]}.npz", [p], dict(target=c, name="load"))
            az = {tuple(c): v for f in sorted((folder / "loading").glob("*.json"), key=lambda f: f.stem[-1]) if (c := json.loads(f.read_text())["target"]) and (v := json.loads(f.read_text())["az"]) is not None}
            (a.out / "S.json").write_text(json.dumps(dict(keep, name=w["inventory"], inventory=w["inventory"], layout_file=str(folder / "L.json"), loading=str(a.out / "loading"),
                                                          directions={key_of(c): approach_of(round(v / 22.5) % 16) for c, v in az.items()})))
            return
    raise SystemExit("no layout of the search can be stocked")


def arrange(a, base, purse):
    """The setup of arms D and C with its workers: search, find loading paths, stock a few practice shelves, exclude what failed, search again."""
    from .direct import FREE, Directed, record, search, yaw_of
    from .mixed import CELLS, kind
    from .scenes import inventory
    objs = inventory(base["inventory"], len(base["layout"]))
    M, kinds, start = Directed([json.loads(x) for x in open(base["parts"])]), [kind(o) for o in objs], [CELL(key_of(c)) for c in base["layout"]]
    state = a.out / "arrange.json"
    log = json.loads(state.read_text()) if state.exists() else []
    banned, tries = {tuple(b) for r in log for b in r["banned"]}, len(log)
    while purse.left > 0:
        t0 = time.process_time()
        M.banned = banned
        best = min((search(M, kinds, [True] * len(objs), start, [FREE] * len(objs), base["moves"], a.evals, s, "fixed" if a.arm == "D" else "cells") for s in range(a.searches)), key=lambda g: g[0])
        purse.pay("search", time.process_time() - t0)
        L = dict(record(M, objs, kinds, best[1], best[2], base["moves"]), inventory=base["inventory"], predicted=None)
        away = [[key_of(o), key_of(n)] for o, n in zip(base["layout"], L["layout"]) if tuple(o) != tuple(n)]
        print("layout", tries, best[0], "moved:", away, flush=True)
        if best[0][0] or best[0][1]:
            raise SystemExit("the model finds no layout that can be loaded and served within K")
        folder = a.out / f"try{tries}"
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "L.json").write_text(json.dumps(L))
        S = dict({k: base[k] for k in ("inventory", "moves", "margin", "tables", "routes", "parts", "limit") if k in base}, name=f"{base['name']}_{a.arm}", layout_file=str(folder / "L.json"),
                 directions=L["directions"], loading=str(folder / "loading"))
        (folder / "S.json").write_text(json.dumps(S))
        S, order = setup_of(folder / "S.json"), [tuple(c) for c in L["unload"]]
        cells = [tuple(c) for c in L["layout"]]
        item = {c: i for i, c in enumerate(cells)}
        crew = Crew(S, purse, a.workers)
        paths, bad, r = on_trial(crew, cells, order, L["directions"], folder)
        log.append(dict(score=best[0], moved=away, banned=[[item[c], CELLS.index(c), yaw_of(L["directions"][key_of(c)])] for c in bad if key_of(c) in L["directions"]], round=r))
        state.write_text(json.dumps(log))
        if not bad:
            return S, paths, folder / f"shelves{r}", crew
        crew.close()
        if not log[-1]["banned"]:
            raise SystemExit(f"no loading path for {bad}")
        banned |= {tuple(b) for b in log[-1]["banned"]}
        tries += 1
    raise SystemExit("budget spent before a layout could be stocked")


def improve(S, lib, shelves, rows_file, purse, crew, recipes, first, group=12):
    """Candidates by recipe, then repair, scored on the practice shelves. The budget ends it, or a perfect path for every
    item. first: number of the first repair round. True if every item has such a path."""
    good = [s for s in sorted(shelves) if shelves[s]["ok"]]
    states = {s: shelves[s]["full"] for s in good}
    from .shelves import Rig
    from .trials import mean_state
    states["mean"] = mean_state([shelves[s]["full"] for s in good], Rig(S["layout"], S["inventory"]).s.e)
    targets = [tuple(c) for c in S["layout"]]
    file = lambda t, n: lib / f"r{t[0]}c{t[1]}" / f"{n}.npz"

    def score():
        """Every candidate without rows, on a few shelves first. One that is already beaten by the best is not finished."""
        while purse.left > 0:
            L, rows, jobs = library(lib), index(rows_of([rows_file])), []
            for t, cs in L.items():
                if perfect(cs, t, shelves, good, rows) is not None:
                    continue
                lost = {c["path"]: [sum(not r["ok"] for s in good if (r := rows.get((shelves[s]["stand"], t, c["path"])))), sum((shelves[s]["stand"], t, c["path"]) in rows for s in good)] for c in cs}
                done = [v[0] for v in lost.values() if v[1] == len(good)]
                open_ = sorted((c for c in cs if lost[c["path"]][1] < len(good) and lost[c["path"]][0] < min(done, default=99)), key=lambda c: (lost[c["path"]][0], -lost[c["path"]][1]))
                for c in open_[:1]:
                    todo = [s for s in good if (shelves[s]["stand"], t, c["path"]) not in rows]
                    jobs += [(s, t, c["path"], c["file"], S["moves"]) for s in todo[:4]]
            if not jobs:
                return
            replay_all(jobs, S, shelves, rows_file, 0, run=lambda f, todo: crew.run(f, todo, lambda j: dict(shelves={j[0]: shelves[j[0]]})))

    def open_targets():
        L, rows = library(lib), index(rows_of([rows_file]))
        return [t for t in targets if perfect(L.get(t, []), t, shelves, good, rows) is None], L, rows

    def planned(jobs):
        jobs = [j for j in jobs if not j[3].with_suffix(".json").exists()]
        for k in range(0, len(jobs), group):
            if purse.left <= 0:
                return
            for r in crew.run(make, jobs[k:k + group], lambda j: dict(states={j[2]["state"]: states[j[2]["state"]]})):
                print("path", r["target"], r["name"], r["path"], r.get("transfers"), (r["why"] or "")[-150:], r["cpu_s"], "s", flush=True)
    score()
    for name, how in recipes:
        planned([(t, name, how, file(t, name)) for t in open_targets()[0]])
        score()
        print(name, "without a perfect path:", open_targets()[0], "spent", round(purse.spent), flush=True)
    for k in range(first, first + 10):
        left, L, rows = open_targets()
        if not left or purse.left <= 0:
            break
        jobs = []
        for t in left:
            cs = [c for c in L.get(t, []) if all((shelves[s]["stand"], t, c["path"]) in rows for s in good)]
            if cs:
                for i, (name, how) in enumerate(mend(t, cs, rows, shelves, good, S["least"][key_of(t)], S["moves"], k).items()):
                    jobs.append((t, name, how if recipes is OLD else dict(how, wide=(WIDE, WIDE, WIDE / 2, WIDE)[(i + k) % 4], way=(("all", "soft", None), ("soft", "box", None))[k % 2][i % 3]), file(t, name)))
            else:
                jobs += [(t, f"g{k}{i}", dict(state=good[(k + i) % len(good)], mix=200 + 10 * k + i, exit=OUT, creep=0.004, grip=0.5, **({} if recipes is OLD else dict(wide=WIDE, way=w))), file(t, f"g{k}{i}")) for i, w in enumerate(("soft", None))]
        planned(jobs)
        score()
        print("repair", k, "without a perfect path:", open_targets()[0], "spent", round(purse.spent), flush=True)
    return not open_targets()[0]


def choose(S, lib, shelves, rows_file):
    """One path per item: the one that serves most practice shelves among those with all rows, fewer relocations and then the name first. If the
    budget ended before any path had seen all shelves, those of the last complete stage count. An item without any such path has none, and its
    requests count as failures."""
    rows, out, served = index(rows_of([rows_file]), S["id"]), {}, []
    L = library(lib)
    for t in map(tuple, S["layout"]):
        for n in sorted(STAGES, reverse=True):
            good = [s for s in sorted(shelves)[:n] if shelves[s]["ok"]]
            cs = [(sum(r["ok"] and r["transfers"] <= S["moves"] for r in got), -c["transfers"], c) for c in L.get(t, []) if len(shelves) >= n and all(got := [rows.get((shelves[s]["stand"], t, c["path"])) for s in good])]
            best = max(cs, key=lambda x: x[:2], default=None)
            if best:
                break
        served.append([best[0] if best else 0, len(good)])
        out[key_of(t)] = dict({k: best[2][k] for k in ("name", "path", "file", "transfers")}, practice=best[0]) if best else None
    return out, served


if __name__ == "__main__":
    from .replay import steps_of
    from .shelves import SPLITS, fill, read
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True, help="the setup of the starting layout. `loading`: folder with one loading path per cell")
    ap.add_argument("--arm", choices="0ABCD", required=True)
    ap.add_argument("--budget", type=float, required=True, help="CPU seconds")
    ap.add_argument("--search", type=Path, help="0: the output of sim.mixed search")
    ap.add_argument("--known", type=Path, help="A, B: policy file with paths of the starting layout that may be used as well")
    ap.add_argument("--evals", type=int, default=25000)
    ap.add_argument("--searches", type=int, default=3)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    a.out.mkdir(parents=True, exist_ok=True)
    S, purse, crew = setup_of(a.base), Purse(a.out / "purse.json", a.budget), None
    if a.arm == "0":
        found(a, S, purse)
        raise SystemExit
    if a.arm in "AB":
        cells, order, trial = [tuple(c) for c in S["layout"]], [tuple(c) for c in S["unload"]], a.out / "shelves"
        paths = {c: steps_of(Path(S["loading"]) / f"r{c[0]}c{c[1]}.npz")[-1] for c in cells}
        lib = a.out / "lib"
        if a.known and not lib.exists():
            for t, c in next(iter(json.loads(a.known.read_text())["policies"].values())).items():
                r, q = t.split(",")
                (lib / f"r{r}c{q}").mkdir(parents=True)
                for name, more in (("a_known", 0), ("a_wide", WIDE)):
                    store(lib / f"r{r}c{q}" / f"{name}.npz", wider(steps_of(c["file"]), more), dict(target=(int(r), int(q)), name=name, cpu_s=0))
    elif (a.out / "S.json").exists():                                           # a stopped run
        S = setup_of(a.out / "S.json")
        paths, trial = {tuple(c): steps_of(a.out / "loading" / f"r{c[0]}c{c[1]}.npz")[-1] for c in S["layout"]}, Path(S["trial"])
        lib, cells, order = a.out / "lib", [tuple(c) for c in S["layout"]], [tuple(c) for c in S["unload"]]
    else:
        S, paths, trial, crew = arrange(a, S, purse)
        lib, cells, order = a.out / "lib", [tuple(c) for c in S["layout"]], [tuple(c) for c in S["unload"]]
        (a.out / "loading").mkdir(exist_ok=True)
        for c, p in paths.items():
            store(a.out / "loading" / f"r{c[0]}c{c[1]}.npz", [p], dict(target=c, name="load"))
        keep = {k: v for k, v in S.items() if k not in ("layout", "unload", "least", "id")}
        (a.out / "S.json").write_text(json.dumps(dict(keep, loading=str(a.out / "loading"), trial=str(trial))))
        S = setup_of(a.out / "S.json")
    if crew is None or crew.setup["id"] != S["id"]:
        crew = Crew(S, purse, a.workers)
    for k, n in enumerate(STAGES):
        if k and purse.left <= 0:
            break
        fill(cells, S["inventory"], order, paths, SPLITS["practice"][SEEDS:SEEDS + n], trial, a.workers, square=True, scale=SCALE, run=crew.run)
        shelves = read(trial, "practice")
        print("stocked", sum(x["ok"] for x in shelves.values()), "of", len(shelves), "spent", round(purse.spent), flush=True)
        if not improve(S, lib, shelves, a.out / "rows.jsonl", purse, crew, OLD if a.arm == "A" else RECIPES, 10 * k):
            break
    crew.close()
    purse.pay("main process", time.process_time() - sum(t for w, t in purse.log if w == "search"))
    policy, served = choose(S, lib, shelves, a.out / "rows.jsonl")
    (a.out / "policy.json").write_text(json.dumps(dict(policies={a.arm: policy}, setup=S["id"], practice=served, loaded=[sum(x["ok"] for x in shelves.values()), len(shelves)], spent=round(purse.spent), budget=a.budget), indent=1))
    print("frozen", a.arm, "served on practice", served, "spent", round(purse.spent), "of", a.budget, flush=True)
