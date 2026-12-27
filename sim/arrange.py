"""One way of improving a stocked shelf, from the starting layout to frozen paths, within a budget of CPU seconds.

  python -m sim.arrange --base S.json --arm A|B|R|D|C --budget 9000 --out arms/mixed2_D

    A   layout and loading as they are. Paths planned, repaired and chosen one item at a time, as in the last phase
    B   the same, and the motions know what goes wrong: fingers opened wider, items gripped from near the direction they were loaded in
    R   as B, for another starting layout: one that keeps to K but was not improved any further (sim.mixed search --enough K)
    D   the same cells. New loading directions and order (sim.direct), then the same repair
    C   items may stand in other cells: the layout with the fewest expected failures by relocation count, then as D

B, D and C share everything after the loading: the same recipes, the same practice seeds (`SCALE` times the assumed pose errors), the same
stopping rule and the same independent choice of one path per item. A differs in the recipes only. When every item has a path that serves all
practice shelves and budget is left, more shelves are stocked (`STAGES`). Everything is charged to the budget: search, loading paths that
failed, stocking, planning, replays. A stage starts only if budget is left, and jobs are given out in small groups, so the overrun is at most one
group. K never changes: a path with more relocations is not planned and would be scored as a failure.
"""
import argparse
import json
import os
import shutil
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .robust import key_of
from .trials import OUT, CELL, Wrong, freeze, index, library, limit_ways, make, mend, perfect, ready, replay_all, rows_of, setup_of, store, wider

SCALE, STAGES, SEEDS = 2.0, (12, 24, 36), 40             # practice shelves of the arms: pose errors, how many, first seed
WIDE = 0.006                                            # m further open on each side than the source, in every arm: a box that landed aside is not hit on the way in
FIRST = 4                                               # shelves every new loading plan is tried on before the others
PLAN = dict(state="mean", exit=OUT, creep=0.004, grip=1)
# the first for every item, the others only while an item has no path at all. Then come repairs on the shelves that defeat the best path (sim.trials.mend)
RECIPES = tuple((n, dict(PLAN, wide=WIDE, **how)) for n, how in (("t0", dict(way="all")), ("t1", dict(way="box", mix=1)), ("t2", dict(way="soft", mix=2)), ("t3", dict(limit=600))))
OLD = tuple((n, dict(PLAN, **how)) for n, how in (("b0", {}), ("b1", dict(grip=0)), ("b2", dict(mix=1, grip=0.5)), ("b3", dict(limit=600))))                  # arm A: as in the last phase
SEARCHING = 0.4                                         # share of the budget after which arm C stops looking for new cells and keeps the old ones
ROUNDS = 2                                              # of repair, before more practice shelves are stocked


class Purse:
    """What has been spent, kept in a file so that a stopped run goes on with the same sum."""

    def __init__(self, file, limit):
        self.file, self.limit, self.mine = file, limit, 0.0             # mine: paid by this process for itself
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
    equals. If that search stopped at the first layout within K, the median of its seeds by expected failures comes first; the first that can be stocked and for which every item gets a path is taken. base: a setup with the tables and route lists. Loading directions are those the paths happen to have."""
    from .direct import approach_of
    from .direct import LOAD
    from .shelves import read
    ones = json.loads(a.search.read_text())
    if ones[0].get("enough") is None:
        ones.sort(key=lambda w: (w["score"], w["seed"]))
    else:                                                                       # a typical one: the median, then towards the better ones
        ones.sort(key=lambda w: (sum(LOAD[min(x, 3)] for x in w["least"].values()), w["seed"]))
        ones = ones[len(ones) // 2::-1] + ones[len(ones) // 2 + 1:]
    for n, w in enumerate(ones):
        folder = a.out / f"try{n}"
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "L.json").write_text(json.dumps({k: w[k] for k in ("layout", "unload", "least", "score", "seed", "inventory")}))
        keep = {k: base[k] for k in ("moves", "margin", "tables", "routes", "parts", "limit")}
        (folder / "S.json").write_text(json.dumps(dict(keep, name=w["inventory"], inventory=w["inventory"], layout_file=str(folder / "L.json"))))
        S = setup_of(folder / "S.json")
        cells, crew = [tuple(c) for c in S["layout"]], Crew(S, purse, a.workers)
        paths, bad, k = on_trial(crew, cells, [tuple(c) for c in S["unload"]], {}, folder)
        none, shelves = [], {}
        if not bad:
            shelves = read(folder / f"shelves{k}", "practice")
            none = improve(S, folder / "lib", shelves, folder / "rows.jsonl", purse, crew, OLD, 0, 0)
        crew.close()
        print("layout", n, "seed", w["seed"], w["score"], "not loaded:", bad, "no path:", none, "spent", round(purse.spent), flush=True)
        if not bad and not none and purse.left > 0:
            policy, served = choose(S, folder / "lib", shelves, folder / "rows.jsonl", (FIRST,))
            (a.out / "A.json").write_text(json.dumps(dict(policies=dict(known=policy), practice=served)))
            (a.out / "loading").mkdir(exist_ok=True)
            for c, p in paths.items():
                store(a.out / "loading" / f"r{c[0]}c{c[1]}.npz", [p], dict(target=c, name="load"))
            az = {tuple(c): v for f in sorted((folder / "loading").glob("*.json"), key=lambda f: f.stem[-1]) if (c := json.loads(f.read_text())["target"]) and (v := json.loads(f.read_text())["az"]) is not None}
            (a.out / "S.json").write_text(json.dumps(dict(keep, name=w["inventory"], inventory=w["inventory"], layout_file=str(folder / "L.json"), loading=str(a.out / "loading"),
                                                          directions={key_of(c): approach_of(round(v / 22.5) % 16) for c, v in az.items()})))
            return
    raise SystemExit("no layout of the search can be stocked and served")


def first_look(crew, folder, moved):
    """Arm C, before any loading path: can the planner serve the items in new cells, from exact cell centres? The hardest first, stop at a miss. Returns the
    cells it failed for. A miss is experience with this planner, not a proof. The paths stay in the library as candidates."""
    S, how = crew.setup, dict(PLAN, state=None, wide=WIDE, limit=150)
    todo = sorted(moved, key=lambda c: (-S["least"][key_of(c)], -c[0], c))
    for k in range(0, len(todo), 3):
        bad = []
        for r in crew.run(make, [(c, "n0", how, folder / "lib" / f"r{c[0]}c{c[1]}" / "n0.npz") for c in todo[k:k + 3]]):
            print("first look", r["target"], r["path"], r.get("transfers"), r["why"], r["cpu_s"], "s", flush=True)
            bad += [] if r["path"] else [tuple(r["target"])]
        if bad:
            return bad
    return []


def blame(cells, old, kinds, none):
    """What to exclude after the planner found no path for the items in the cells `none`: every item of the same class in that cell, if the item is new
    there. An item that kept its cell was served before, so then all moves are given up together. Nothing if nothing had moved."""
    from .direct import FREE
    moved = {i: CELL(key_of(c)) for i, (c, o) in enumerate(zip(cells, old)) if tuple(c) != tuple(o)}
    item = {tuple(c): i for i, c in enumerate(cells)}
    out = {(j, moved[item[c]]) for c in none if item[c] in moved for j in range(len(kinds)) if kinds[j] == kinds[item[c]] and CELL(key_of(old[j])) != moved[item[c]]}
    if any(item[c] not in moved for c in none):
        out |= set(moved.items())
    return [[i, c, d] for i, c in sorted(out) for d in range(FREE + 1)]


def arrange(a, base, purse):
    """The setup of arms D and C with its workers: search, find loading paths, stock a few practice shelves, exclude what failed, search again."""
    from .direct import FREE, STAY, Directed, anneal, record, search, yaw_of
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
        M.wanted, homes = [True] * len(objs), [start]
        seen = log[-1].get("looked") if log else None                           # the last layout: every moved item had a path, but loading failed
        if seen and log[-1]["banned"] and not any(b[2] == FREE for b in log[-1]["banned"]):
            homes = [[CELL(key_of(c)) for c in seen]]                           # the same cells, other directions
        elif a.arm == "C" and purse.spent < SEARCHING * purse.limit:            # cells first, by expected failures; then directions for the best few
            tried = sorted([(e, tuple(c)) for e, c in (anneal(M, kinds, start, base["moves"], a.steps, s) for s in range(a.anneals))])
            homes = list(dict.fromkeys([c for _, c in tried]))[:a.searches]
            print("annealed", [e for e, _ in tried], flush=True)
        best = min((search(M, kinds, M.wanted, list(c), [FREE] * len(objs), base["moves"], a.evals, s, "fixed") for s, c in enumerate(homes if len(homes) > 1 else homes * a.searches)), key=lambda g: (*g[0][:3], g[0][3] + STAY * g[0][5], g[0][4]))
        purse.pay("search", time.process_time() - t0)
        purse.mine += time.process_time() - t0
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
        if seen and [list(c) for c in cells] == seen:
            shutil.copytree(a.out / f"try{tries - 1}" / "lib", folder / "lib", ignore=lambda d, names: [n for n in names if n.endswith((".npz", ".json")) and not n.startswith("n0")])
        elif a.arm == "C" and (none := first_look(crew, folder, {tuple(n) for o, n in zip(base["layout"], L["layout"]) if tuple(o) != tuple(n)})):
            crew.close()
            log.append(dict(score=best[0], moved=away, no_path=[key_of(c) for c in none], banned=blame(cells, base["layout"], kinds, none)))
            state.write_text(json.dumps(log))
            banned |= {tuple(b) for b in log[-1]["banned"]}
            tries += 1
            continue
        paths, bad, r = on_trial(crew, cells, order, L["directions"], folder)
        log.append(dict(score=best[0], moved=away, banned=[[item[c], CELLS.index(c), yaw_of(L["directions"][key_of(c)])] for c in bad if key_of(c) in L["directions"]], round=r, looked=[list(c) for c in cells] if away else None))
        state.write_text(json.dumps(log))
        if not bad:
            return S, paths, folder / f"shelves{r}", crew
        crew.close()
        same = sum(r.get("looked") == log[-1]["looked"] for r in log)
        if away and (same >= 3 or not log[-1]["banned"]):                       # three sets of directions were not enough: other cells
            log[-1].update(banned=log[-1]["banned"] + blame(cells, base["layout"], kinds, bad))
            state.write_text(json.dumps(log))
        if not log[-1]["banned"]:
            raise SystemExit(f"no loading path for {bad}")
        banned |= {tuple(b) for b in log[-1]["banned"]}
        tries += 1
    raise SystemExit("budget spent before a layout could be stocked")


def improve(S, lib, shelves, rows_file, purse, crew, recipes, first, rounds, group=6):
    """Candidates by recipe, then repair, scored on the practice shelves. The budget ends it, or a perfect path for every item. first: number of the
    first repair round. rounds: how many, at most. Returns the items without any path after the recipes."""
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
    for n, (name, how) in enumerate(recipes):
        planned([(t, name, how, file(t, name)) for t in (open_targets()[0] if n == 0 else [t for t in targets if t not in library(lib)])])
        score()
        print(name, "without a path:", [t for t in targets if t not in library(lib)], "without a perfect path:", open_targets()[0], "spent", round(purse.spent), flush=True)
    none = [t for t in targets if t not in library(lib)]
    if none and rounds == 0:
        return none
    for k in range(first, first + rounds):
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
    return none


def choose(S, lib, shelves, rows_file, stages=STAGES):
    """One path per item: the one that serves most practice shelves among those with all rows, fewer relocations and then the name first. If the
    budget ended before any path had seen all shelves, those of the last complete stage count. An item without any such path has none, and its
    requests count as failures."""
    rows, out, served = index(rows_of([rows_file]), S["id"]), {}, []
    L = library(lib)
    for t in map(tuple, S["layout"]):
        for n in sorted(stages, reverse=True):
            good = [s for s in sorted(shelves)[:n] if shelves[s]["ok"]]
            cs = [(sum(r["ok"] and r["transfers"] <= S["moves"] for r in got), -c["transfers"], c) for c in L.get(t, []) if len(shelves) >= n and all(got := [rows.get((shelves[s]["stand"], t, c["path"])) for s in good])]
            best = max(cs, key=lambda x: x[:2], default=None)
            if best:
                break
        served.append([best[0] if best else 0, len(good)])
        out[key_of(t)] = dict({k: best[2][k] for k in ("name", "path", "file", "transfers")}, practice=best[0]) if best else None
    return out, served


def seed(S, lib, known, old, arm):
    """Paths that the starting layout has, for the items that still stand where they did. Whether they still work, the practice shelves say."""
    from .replay import steps_of
    for k, c in enumerate(S["layout"]):
        p = known.get(key_of(c)) if tuple(c) == tuple(old[k]) else None
        for name, more in (("a_known", 0), ("a_wide", WIDE))[:1 if arm == "A" else 2]:
            f = lib / f"r{c[0]}c{c[1]}" / f"{name}.npz"
            if p and not f.with_suffix(".json").exists():
                f.parent.mkdir(parents=True, exist_ok=True)
                store(f, wider(steps_of(p["file"]), more), dict(target=c, name=name, cpu_s=0))


def take(a, S, purse):
    """Arms D and C: a layout that can be stocked. Its setup goes to S.json, so that a stopped run finds it again."""
    from .replay import steps_of
    if not (a.out / "S.json").exists():
        new, paths, trial, crew = arrange(a, S, purse)
        home = trial.parent / "used"
        home.mkdir(exist_ok=True)
        for c, p in paths.items():
            store(home / f"r{c[0]}c{c[1]}.npz", [p], dict(target=c, name="load"))
        keep = {k: v for k, v in new.items() if k not in ("layout", "unload", "least", "id")}
        (a.out / "S.json").write_text(json.dumps(dict(keep, loading=str(home), trial=str(trial))))
    else:
        crew = None
    new = setup_of(a.out / "S.json")
    return new, {tuple(c): steps_of(Path(new["loading"]) / f"r{c[0]}c{c[1]}.npz")[-1] for c in new["layout"]}, Path(new["trial"]), crew


def improved(a, S, purse, known):
    """The whole of an arm after the starting layout is known. Returns what was frozen."""
    from .direct import yaw_of
    from .mixed import CELLS, kind
    from .scenes import inventory
    from .replay import steps_of
    from .shelves import SPLITS, fill, read
    start, recipes = S["layout"], OLD if a.arm == "A" else RECIPES
    while True:
        if a.arm in "ABR":
            paths, trial, crew, home = {tuple(c): steps_of(Path(S["loading"]) / f"r{c[0]}c{c[1]}.npz")[-1] for c in S["layout"]}, a.out / "shelves", None, a.out
        else:
            S, paths, trial, crew = take(a, S, purse)
            home = trial.parent
        cells, order = [tuple(c) for c in S["layout"]], [tuple(c) for c in S["unload"]]
        crew, lib, rows = crew or Crew(S, purse, a.workers), home / "lib", home / "rows.jsonl"
        seed(S, lib, known, start, a.arm)
        again = False
        for k, n in enumerate(STAGES):
            if k and purse.left <= 0:
                break
            fill(cells, S["inventory"], order, paths, SPLITS["practice"][SEEDS:SEEDS + n], trial, 0, square=True, scale=SCALE, run=crew.run)
            shelves = read(trial, "practice")
            print("stocked", sum(x["ok"] for x in shelves.values()), "of", len(shelves), "spent", round(purse.spent), flush=True)
            if k == 0 and a.arm in "DC":
                none = improve(S, lib, shelves, rows, purse, crew, recipes, 0, 0)
                out = [[cells.index(c), CELLS.index(c), yaw_of(S["directions"][key_of(c)])] for c in none] if a.arm == "D" else blame(cells, start, [kind(o) for o in inventory(S["inventory"], len(cells))], none)
                if out and purse.left > purse.limit / 2:                        # no path for an item: not a proof, but this layout is given up while there is time for another
                    log = json.loads((a.out / "arrange.json").read_text())
                    log[-1]["banned"] += out
                    log[-1]["no_path"] = [key_of(c) for c in none]
                    (a.out / "arrange.json").write_text(json.dumps(log))
                    (a.out / "S.json").unlink()
                    print("given up: no path for", none, flush=True)
                    again = True
                    break
            improve(S, lib, shelves, rows, purse, crew, recipes, 10 * k, ROUNDS if k < len(STAGES) - 1 else 10)
        crew.close()
        if not again:
            break
        S = setup_of(a.base)
    policy, served = choose(S, lib, shelves, rows)
    return dict(policies={a.arm: policy}, setup=S["id"], practice=served, loaded=[sum(x["ok"] for x in shelves.values()), len(shelves)])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True, help="the setup of the starting layout. `loading`: folder with one loading path per cell")
    ap.add_argument("--arm", choices="0ABRCD", required=True)
    ap.add_argument("--budget", type=float, required=True, help="CPU seconds")
    ap.add_argument("--search", type=Path, help="0: the output of sim.mixed search")
    ap.add_argument("--known", type=Path, help="policy file with paths of the starting layout. An arm may use them for the items that stay in their cells")
    ap.add_argument("--evals", type=int, default=25000)
    ap.add_argument("--searches", type=int, default=3, help="D: searches over directions. C: layouts that get one")
    ap.add_argument("--anneals", type=int, default=8)
    ap.add_argument("--steps", type=int, default=100_000)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    a.out.mkdir(parents=True, exist_ok=True)
    S, purse = setup_of(a.base), Purse(a.out / "purse.json", a.budget)
    if a.arm == "0":
        found(a, S, purse)
        raise SystemExit
    P = improved(a, S, purse, next(iter(json.loads(a.known.read_text())["policies"].values())) if a.known else {})
    purse.pay("main process", time.process_time() - purse.mine)
    (a.out / "policy.json").write_text(json.dumps(dict(P, base=str(a.base), spent=round(purse.spent), budget=a.budget), indent=1))
    print("frozen", a.arm, "served on practice", P["practice"], "spent", round(purse.spent), "of", a.budget, flush=True)
