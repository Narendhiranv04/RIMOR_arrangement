"""Candidate paths per target, their results on stocked shelves, frozen policies, and complete-shelf scores.

  python -m sim.trials make   --setup S.json --recipes nominal,loaded --out lib/nominal            (plan candidates; practice shelves only)
  python -m sim.trials score  --setup S.json --lib lib/nominal --shelves shelves/nominal --split practice --n 16 --out rows/nominal.jsonl
  python -m sim.trials repair --setup S.json --lib lib/nominal --shelves shelves/nominal --n 16 --out rows/nominal.jsonl            (plan again on the shelves that defeat the best path)
  python -m sim.trials freeze --setup S.json --lib lib/nominal --shelves shelves/nominal --n 16 --rows rows/nominal.jsonl --out policy/nominal.json
  python -m sim.trials test   --setup S.json --lib lib/nominal --shelves shelves/nominal --split test --n 40 --policies policy/nominal.json --out rows/nominal.jsonl
  python -m sim.trials online --setup S.json --lib online/nominal --shelves shelves/nominal --split test --n 8 --out policy/online.json  (plan every request from the observed poses)
  python -m sim.trials report --setup S.json --shelves shelves/nominal --split test --n 40 --policies policy/nominal.json --rows rows/nominal.jsonl --out r.json

A setup names the layout, the inventory, K, the tables and the archived first paths. A path is known by the hash of its joint values and a
shelf by the hash of its state, so a row says what was run and two policies that share a path share its result. Results are looked
up against the full list of what should exist: a row that is missing is UNKNOWN, never dropped, and scores are given with it as failure and as
success. Relocations are counted in the replay. A shelf whose loading failed counts as not served.
"""
import argparse
import hashlib
import json
import os
import time
from contextlib import nullcontext
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from . import choice
from .robust import boot, clopper, key_of

FORMAT = 2                                               # of the rows. 1 (until ad218fa) knew neither the friction nor the rules it was scored with
LIMIT = 200                                             # CPU seconds of planning per candidate
OUT = 0.06, 0.045, 0.03                                  # how far out the item's centre is carried before the final swing: the first that the arm can do


class Wrong(ValueError):
    """Results that do not belong to the question asked."""


# ---- scores (no simulator)
def expected(targets, shelves, n, first):
    """[(seed, target)] for shelves first ... first + n - 1. A shelf that was never loaded is an error, not a smaller sample."""
    gone = [s for s in range(first, first + n) if s not in shelves]
    if gone:
        raise Wrong(f"shelves without any record: {gone}")
    return [(s, t) for s in range(first, first + n) for t in targets]


def index(rows, setup=None):
    """(shelf, target, path) -> row. The shelf is known by its state, its exact friction and the disturbance policy (sim.shelves.stand). The same
    question answered twice in different ways is an error, and so are rows of another format or, if one is named, of another setup."""
    out = {}
    for r in rows:
        if r.get("format") != FORMAT:
            raise Wrong("rows of another format; read them with the code they were made with (commit ad218fa)")
        if setup and r["setup"] != setup:
            raise Wrong(f"row of another setup, or of another version of the simulator, the replay or its rules: {r['key']}")
        k = r["stand"], tuple(r["target"]), r["path"]
        if k in out and any(out[k].get(x) != r.get(x) for x in ("ok", "transfers", "item", "setup")):
            raise Wrong(f"two different results for {k}")
        out[k] = r
    return out


def table(policy, moves, shelves, n, first, rows, items, setup=None):
    """seeds x targets: 1 served, 0 not, nan unknown. policy: target -> path hash, or seed -> such a table where None says that planning
    ended without a path (a failure within its time limit). items: target -> object that stands there."""
    each = policy if all(isinstance(v, dict) for v in policy.values()) else {s: policy for s in range(first, first + n)}
    targets = sorted(next(iter(each.values())))
    if any(sorted(p) != targets for p in each.values()):
        raise Wrong("the policy does not cover the same targets on every shelf")
    if sorted(items) != targets:
        raise Wrong(f"the policy covers {len(targets)} targets, the layout has {len(items)}")
    rows, out = rows if isinstance(rows, dict) else index(rows), np.full((n, len(targets)), np.nan)
    for s, t in expected(targets, shelves, n, first):
        i, j = s - first, targets.index(t)
        if not shelves[s]["ok"]:
            out[i, j] = 0
            continue
        if s in each and each[s][t] is None:
            out[i, j] = 0
            continue
        r = rows.get((shelves[s]["stand"], t, each[s][t])) if s in each else None
        if r is None:
            continue
        if r["item"] != items[t] or setup and r["setup"] != setup:
            raise Wrong(f"row of another item or setup: {r['key']}")
        out[i, j] = bool(r["ok"]) and r["transfers"] <= moves                  # the count of the replay, whatever a record of another path says
    return targets, out


def summary(targets, x, loaded):
    """Complete shelves are the unit. loaded: which shelves were stocked without a failure."""
    n, low, high, loaded = len(x), np.nan_to_num(x, nan=0).all(1), np.nan_to_num(x, nan=1).all(1), np.array(loaded, bool)
    v, known = x[loaded], int((~np.isnan(x)).sum())
    each = {key_of(t): [int(np.nansum(v[:, j])), int(loaded.sum())] for j, t in enumerate(targets)}
    out = dict(shelves=n, loaded=int(loaded.sum()), rows_known=known, rows_expected=int(x.size), complete=int(low.sum()), complete_if_unknown_work=int(high.sum()),
               complete_ci=clopper(int(low.sum()), n), complete_of_loaded=[int(low.sum()), int(loaded.sum())],
               worst_target=min(each.items(), key=lambda kv: kv[1][0]) if each else None, per_target=each,
               requests=[int(np.nansum(v)), int(v.size)], served_per_shelf=np.nansum(x, 1).astype(int).tolist())
    if loaded.any():
        out.update(request_rate=round(float(np.nanmean(v)), 4), request_ci=boot(np.nan_to_num(v, nan=0).mean(1)))
    return out


def detail(policy, targets, x, shelves, first, rows):
    """Beside the score: why requests failed (first reason of the replay, by relocations or the delivery), the stricter tests, and what the
    replays did. strict_complete: shelves on which every request also passes that stricter test."""
    each = policy if all(isinstance(v, dict) for v in policy.values()) else {first + i: policy for i in range(len(x))}
    why, strict, whole, moves, cpu, worst = {}, {}, {}, 0, 0.0, 0
    for i in range(len(x)):
        s, got = first + i, []
        if not shelves[s]["ok"] or s not in each:
            continue
        for t in targets:
            r = rows.get((shelves[s]["stand"], t, each[s][t])) if each[s][t] else None
            if r is None:
                k = "no plan in the time limit" if each[s][t] is None else "unknown"
                why[k] = why.get(k, 0) + 1
                continue
            got.append(r)
            moves, cpu, worst = moves + r["planned"], cpu + r["cpu_s"], max(worst, r["transfers"])
            if not r["ok"]:
                k = f"{r['reasons'][0]['why']} ({'delivery' if r['step'] == r['planned'] else 'relocation'})" if r["reasons"] else "relocations not finished"
                why[k] = why.get(k, 0) + 1
        for k in ("contact", "drift", "one_way", "all"):
            hit = [bool(r["ok"] and (r["strict"] or {}).get(k)) for r in got]
            strict[k] = strict.get(k, 0) + sum(hit)
            whole[k] = whole.get(k, 0) + (len(hit) == len(targets) and all(hit))
    return dict(failures=dict(sorted(why.items(), key=lambda kv: -kv[1])), strict_requests=strict, strict_complete=whole, relocations_planned=moves, most_relocations=worst, replay_cpu_s=round(cpu))


def paired(a, b):
    """Complete shelves of b against a on the same shelves: gain, bootstrap interval over shelves and the exact two-sided sign test."""
    from math import comb
    if np.isnan(a).any() or np.isnan(b).any():
        raise Wrong("a paired comparison needs every row of both")
    d = b.all(1).astype(int) - a.all(1).astype(int)
    up, down = int((d > 0).sum()), int((d < 0).sum())
    m = up + down
    p = min(1.0, 2 * sum(comb(m, k) for k in range(min(up, down) + 1)) / 2 ** m) if m else 1.0
    return dict(shelves=len(d), gain=round(float(d.mean()), 3), ci=boot(d), only_new=up, only_old=down, sign_test=round(p, 5))


# ---- paths
def path_hash(steps):
    h = hashlib.sha256()
    for plan in steps:
        for phase, v in plan:
            h.update(phase.encode())
            h.update(np.asarray(-1.0 if v is None else v, np.float32).tobytes())
    return h.hexdigest()[:16]


def arrays(steps):
    return {f"{i}_{n:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float32) for i, plan in enumerate(steps) for n, (ph, v) in enumerate(plan)}


def store(file, steps, about):
    """Write one candidate; its hash is that of the values as they will be read."""
    from .replay import steps_of
    tmp = file.with_suffix(".tmp.npz")
    np.savez_compressed(tmp, **arrays(steps))
    about = dict(about, path=path_hash(steps_of(tmp)), transfers=len(steps) - 1)
    tmp.replace(file)
    file.with_suffix(".json").write_text(json.dumps(about))
    return about


def library(folder):
    """target -> [candidate records], in the order of their names. A record that says no plan was found is skipped here."""
    out = {}
    for f in sorted(Path(folder).glob("r*/*.json")):
        r = json.loads(f.read_text())
        if r.get("path"):
            out.setdefault(tuple(r["target"]), []).append(dict(r, file=str(f.with_suffix(".npz"))))
    return out


def recipes(names, least, moves):
    """name -> settings. nominal: exact cell centres, as sim.robust choose. loaded: the mean practice shelf and single ones, with the
    slide of the item in the hand and a longer way out. extra: one relocation more than needed, within the limit."""
    out = {}
    if "nominal" in names:
        for v in range(6):
            out[f"a{v}"] = dict(mix=v or None, exit=None if v else 0.03)        # None: drawn from the three lengths used before
    if "loaded" in names:
        for v, (state, mix, grip) in enumerate((("mean", None, 1), ("mean", None, 0), ("mean", 1, 0.5), ("mean", 2, 1))):
            out[f"b{v}"] = dict(state=state, mix=mix, exit=OUT, creep=0.004, grip=grip)
    if "extra" in names and least < moves:
        for v in range(3):
            out[f"c{v}"] = dict(state="mean", mix=10 + v, exit=OUT, creep=0.004, counts=[least + 1])
    if "swap" in names:                                                        # single changes to the nominal recipe, to tell the parts of `loaded` apart
        for v in range(3):
            out[f"d{v}"] = dict(mix=v or None, exit=OUT, creep=0.004)
            out[f"e{v}"] = dict(mix=v or None, exit=0.03, state="mean")
    return out


def mean_state(states, e):
    """One of the states with every item at its mean pose."""
    import mujoco
    from .replay import capture, restore
    q = []
    for x in states:
        restore(e, x)
        q.append(e.data.qpos.copy())
    restore(e, states[0])
    e.data.qvel[:] = 0
    q = np.array(q)
    for a in e.obj_qadr:
        e.data.qpos[a:a + 3] = q[:, a:a + 3].mean(0)
        yaw = np.arctan2(2 * (q[:, a + 3] * q[:, a + 6] + q[:, a + 4] * q[:, a + 5]), 1 - 2 * (q[:, a + 5] ** 2 + q[:, a + 6] ** 2)).mean()
        e.data.qpos[a + 3:a + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    mujoco.mj_forward(e.model, e.data)
    return capture(e)


def first_paths(setup, out):
    """The archived first paths as candidates named `first`: the fallback for every target."""
    from .replay import steps_of
    for t in map(tuple, setup["layout"]):
        f = Path(out) / f"r{t[0]}c{t[1]}" / "first.npz"
        if not f.exists():
            f.parent.mkdir(parents=True, exist_ok=True)
            store(f, steps_of(setup["first"].format(r=t[0], c=t[1])), dict(target=t, name="first", recipe=None, cpu_s=0))


# which candidates each frozen policy may use, and how it chooses
KINDS = dict(first=("first",), a=("first", "a"), b=("first", "b"), ab=("first", "a", "b"), bg=("first", "b", "g"), all=("first", "a", "b", "g"))


def mend(t, cs, rows, shelves, good, least, moves, k):
    """Recipes for round k of repair, for a target that no path serves on every practice shelf: plan on the shelves that defeat the
    best path, the least served shelf first. One of them takes a relocation more than needed, if K allows it."""
    ran = [c for c in cs if all((shelves[s]["stand"], t, c["path"]) in rows for s in good)]
    won = lambda c, s: rows[shelves[s]["stand"], t, c["path"]]["ok"]
    best = max(ran, key=lambda c: (sum(won(c, s) for s in good), -c["transfers"]))
    lost = sorted((s for s in good if not won(best, s)), key=lambda s: (sum(won(c, s) for c in ran), s))
    if not lost:
        return {}
    pick, out = [lost[(k + i) % len(lost)] for i in range(4)], {}
    for i, (s, grip) in enumerate(zip(pick, ((1, 0, 0.5), (0, 0.5, 1), (0.5, 1, 0))[k % 3])):
        out[f"g{k}{i}"] = dict(state=s, mix=100 + 10 * k + i, exit=OUT, creep=0.004, grip=grip)
    if least < moves:
        out[f"g{k}3"] = dict(state=pick[3], mix=103 + 10 * k, exit=OUT, creep=0.004, grip=0.5, counts=[least + 1])
    return out


def freeze(lib, shelves, seeds, rows, sets=("a", "all"), setup=None, moves=None):
    """name -> target -> candidate. Only practice results go in. one-x0: the first candidate of recipe x, without any choice, or the
    archived path where that recipe gave none. They tell what planning alone brings: a0 cell centres, d0 with the longer way out and the
    slide, e0 with the mean practice shelf, b0 with both."""
    out, about = {}, {}
    out["first"] = {t: next(c for c in cs if c["name"] == "first") for t, cs in lib.items()}
    for x in sorted({c["name"] for cs in lib.values() for c in cs} & {"a0", "b0", "d0", "e0"}):
        out[f"one-{x}"] = {t: next((c for c in cs if c["name"] == x), out["first"][t]) for t, cs in lib.items()}
    for k in sets:
        A, C, good = matrix(lib, shelves, seeds, rows, lambda n: n == "first" or n[0] in KINDS[k][1:], setup, moves)
        n = len(good)
        for how, pick in (("alone", choice.alone(A)), ("joint", choice.joint(A, n))):
            out[f"{how}-{k}"] = {t: C[t][p] for t, p in pick.items()}
            about[f"{how}-{k}"] = dict(practice_complete=choice.served(A, pick, n).bit_count(), of=n, ceiling=choice.ceiling(A, n).bit_count(),
                                       worst=min(A[t][p][0].bit_count() for t, p in pick.items()), transfers=sum(A[t][p][1] for t, p in pick.items()))
    return dict(policies={n: {key_of(t): dict(name=c["name"], path=c["path"], file=c["file"], transfers=c["transfers"]) for t, c in sorted(p.items())} for n, p in out.items()}, practice=about)


W = {}


def ready(setup, states):
    """Planner processes. states: name -> captured state."""
    from . import witness
    W.update(setup=setup, states=states)
    cells = [tuple(c) for c in setup["layout"]]
    if setup["inventory"] == "nominal":
        witness.init(setup["tables"], setup["margin"], setup["moves"], None, "nominal", setup.get("limit", LIMIT))
    else:
        from . import mixed
        mixed.start(setup["tables"], setup["routes"], setup["margin"], setup["inventory"], setup.get("limit", LIMIT), cells)
        if setup.get("directions"):
            from .direct import Directed
            W["model"] = Directed([json.loads(x) for x in open(setup["parts"])])


def limit_ways(way):
    """How the hand may come. None: as before. all, box: every item, or every box, is only ever handled from within 22.5 degrees of the direction it
    was loaded in. soft: from any side but the corners of a box, those with the least landing error across the fingers first."""
    from . import witness
    from .direct import risk, yaw_of
    B, setup, box = witness.B, W["setup"], {}
    ways = {CELL(k): yaw_of(v) for k, v in setup.get("directions", {}).items()}
    for k, c in enumerate(setup["layout"]):
        box[CELL(key_of(c))] = B.judge.shapes[k] == "box" if hasattr(B.judge, "shapes") else False
    B.direct()
    if way in ("all", "box"):
        B.direct(W["model"], {c: d for c, d in ways.items() if way == "all" or box[c]})
    elif way == "soft":
        B.toward = {f"i{k:02d}": [22.5 * y for y in sorted(range(16), key=lambda y: risk(box[c], y - ways[c])) if risk(box[c], y - ways[c]) < 2]
                    for k, q in enumerate(setup["layout"]) if (c := CELL(key_of(q))) in ways}


def CELL(key):
    r, c = map(int, key.split(","))
    return 6 * r + c


def plan(target, full, mix=None, exit=0.03, creep=0.0, counts=None, grip=1.0, way=None, limit=None):
    """(steps or None, record) from sim.witness with these settings. An item that stands deeper than its cell may be out of reach at
    its centre; then the hand closes nearer to the centre of the cell."""
    from . import witness
    B, setup, cells = witness.B, W["setup"], [tuple(c) for c in W["setup"]["layout"]]
    B.full, B.creep, B.counts, B.limit = full, creep, counts, limit or setup.get("limit", LIMIT)
    if way or B.toward:
        limit_ways(way)
    B.mix = np.random.default_rng((mix, *target)) if mix else None
    B.exit = exit if exit is not None else float(B.mix.choice([0.03, 0.045, 0.06]))
    for B.grip in [grip] + [x for x in (0.5, 0, 1) if x != grip and full is not None]:
        rec, steps = witness.job(("", cells, tuple(target), setup["moves"], None))
        if steps or rec.get("time_limit") or "error" in rec:
            break
    why = None if steps else rec.get("error") or ("time_limit" if rec.get("time_limit") else "no_plan_found")
    return steps, dict(exit=B.exit, grip=B.grip, why=why, moves=rec.get("moves"), discarded=len(rec.get("tried", [])) + sum(not r["ok"] for r in rec.get("runs", [])))


def paths_in(policy):
    """[(seed or None, target, record)] of a frozen policy, and the table() form of it."""
    cell = lambda p: {tuple(map(int, t.split(","))): c for t, c in p.items()}
    if "shelves" in policy:
        each = {int(s): cell(p) for s, p in policy["shelves"].items()}
        return [(s, t, c) for s, p in each.items() for t, c in p.items() if c["path"]], {s: {t: c["path"] for t, c in p.items()} for s, p in each.items()}
    return [(None, t, c) for t, c in cell(policy).items() if c], {t: c["path"] if c else None for t, c in cell(policy).items()}       # an item without a path: its requests fail


def wider(steps, more):
    """The same paths with the fingers opened further before every grip (m on each side). It is not checked against the neighbours here: contact on the
    practice shelves decides."""
    return [[(ph, v + 2 * more if ph == "open" else v) for ph, v in p] for p in steps]


def make(job):
    target, name, how, file = job
    t0, how = time.process_time(), dict(how)
    state, wide = how.pop("state", None), how.pop("wide", 0)
    steps, rec = plan(target, None if state is None else W["states"][state], **how)
    steps, how = steps and wider(steps, wide), dict(how, wide=wide)
    about = dict(target=target, name=name, recipe=dict(how, state=state), **rec, cpu_s=round(time.process_time() - t0, 1))
    file.parent.mkdir(parents=True, exist_ok=True)
    if steps:
        return store(file, steps, about)
    file.with_suffix(".json").write_text(json.dumps(dict(about, path=None)))
    return dict(about, path=None)


# ---- results
def brief(setup, seed, rec, target, path, r):
    """What is kept of a replayed request."""
    last = r["steps"][-1]
    return dict(key=f"{setup['name']}/{seed}/{key_of(target)}/{path}", setup=setup["id"], format=FORMAT, seed=seed, stand=rec["stand"], state=rec["state"], friction=rec["friction"], target=target, item=r["item"], path=path,
                ok=bool(r["ok"]), transfers=r["transfers"], planned=r["relocations"], allowed=r["allowed"], strict=r["strict"], reasons=r["reasons"][:2],
                step=len(r["steps"]) - 1, contact_mm=max(s["dense"]["contact_mm"] for s in r["steps"]), contact_with=[s["dense"]["contact_with"] for s in r["steps"] if s["dense"]["contact_with"]][:1],
                drift_mm=max(s["dense"]["drift_mm"] for s in r["steps"]), tilt=max(s["tilt_until_out"] for s in r["steps"]), slip_mm=max(s["slip_mm"] for s in r["steps"]),
                back_in_mm=last["back_in_mm"], swing_mm=last["dense"]["swing_mm"], swing_contact_mm=last["dense"]["swing_contact_mm"],
                handled=[s["dense"].get("name") for s in r["steps"]], events=[s["dense"]["events"] for s in r["steps"]], cpu_s=r["cpu_s"])


def rows_of(files):
    out = []
    for f in files:
        if Path(f).exists():
            for x in Path(f).read_text().splitlines():
                try:
                    out.append(json.loads(x))
                except json.JSONDecodeError:                                   # a line cut off when a run was stopped; it is run again
                    pass
    return out


def replayer(setup, shelves):
    from .shelves import Rig
    W.update(setup=setup, shelves=shelves, rig=Rig(setup["layout"], setup["inventory"]))


def replay(job):
    from .replay import steps_of
    seed, target, path, file, moves = job
    rec, steps = W["shelves"][seed], steps_of(file)
    assert path_hash(steps) == path, f"{file} has changed"
    r = W["rig"].run(target, steps, rec["full"], rec["friction"], moves, stop=True)
    assert r["state"] == rec["state"], "the request did not start from the recorded state"
    return brief(W["setup"], seed, rec, target, path, r)


def replay_all(jobs, setup, shelves, out, workers, seconds=None, run=None):
    """Run what is not in `out` yet. Returns the number of rows added. run: as in sim.shelves.fill."""
    t0, out = time.time(), Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    have = index(rows_of([out]), setup["id"])                                # stops on rows that were made with something else
    if out.exists() and (text := out.read_bytes()) and not text.endswith(b"\n"):
        out.write_bytes(text[:text.rfind(b"\n") + 1])
    todo = {(shelves[j[0]]["stand"], tuple(j[1]), j[2]): j for j in jobs if shelves[j[0]]["ok"]}
    todo = [j for k, j in todo.items() if k not in have]
    if todo:
        with nullcontext() if run else get_context("spawn").Pool(min(workers, len(todo)), replayer, (setup, shelves)) as pool, out.open("a") as f:
            for n, r in enumerate((run or pool.imap_unordered)(replay, todo), 1):
                f.write(json.dumps(r) + "\n"); f.flush()
                if n % 100 == 0:
                    print(n, "of", len(todo), round(time.time() - t0), "s", flush=True)
                if seconds and time.time() - t0 > seconds:
                    print("stopped at the time limit; the same command continues", flush=True)
                    return n
    return len(todo)


def perfect(cs, t, shelves, good, rows):
    """Fewest relocations of a candidate that has served every stocked shelf, or None. Another candidate with as many or more
    can then be left out: neither way of choosing gains from it."""
    got = [c["transfers"] for c in cs if all((r := rows.get((shelves[s]["stand"], t, c["path"]))) and r["ok"] for s in good)]
    return min(got, default=None)


def matrix(lib, shelves, seeds, rows, names=None, setup=None, moves=None):
    """target -> [(bits of shelves served, relocations)], and the records, for the shelves that were stocked. Unknown rows raise, and so
    do rows of another setup. A row with more than `moves` relocations is a failure."""
    rows, A, C, good = index(rows), {}, {}, [s for s in seeds if shelves[s]["ok"]]
    if setup and any(r["setup"] != setup for r in rows.values()):
        raise Wrong("rows of another setup")
    if moves is not None:
        rows = {k: dict(r, ok=bool(r["ok"]) and r["transfers"] <= moves) for k, r in rows.items()}
    for t, cs in lib.items():
        cs = [c for c in cs if not names or names(c["name"])]
        full = perfect(cs, t, shelves, good, rows)
        for c in cs:
            got = [rows.get((shelves[s]["stand"], t, c["path"])) for s in good]
            if any(r is None for r in got):
                if full is None or full > c["transfers"]:
                    raise Wrong(f"no result yet for {t} {c['name']}")
                continue
            A.setdefault(t, []).append((sum(1 << k for k, r in enumerate(got) if r["ok"]), max(r["planned"] for r in got)))
            C.setdefault(t, []).append(c)
    return A, C, good


def splits(lib, shelves, n, rows, sizes=(4, 8, 16), times=2000):
    """Joint against independent choice without new replays: choose on some practice shelves, judge on the others, many times. Only
    candidates with a result on all n shelves take part. The splits overlap, so this shows a tendency, not an interval."""
    import random
    rows, M, out = index(rows), {}, {}
    for t, cs in lib.items():
        for c in cs:
            got = [rows.get((shelves[s]["stand"], t, c["path"])) for s in range(n)]
            if all(got):
                M.setdefault(t, {}).setdefault(c["path"], (sum(1 << i for i, r in enumerate(got) if r["ok"]), c["transfers"]))
    M = {t: list(v.values()) for t, v in M.items()}
    for m in sizes:
        rnd, gain, base = random.Random(0), [], []
        for _ in range(times):
            S = rnd.sample(range(n), m)
            rest = [i for i in range(n) if i not in S]
            A = {t: [(sum(1 << j for j, i in enumerate(S) if b >> i & 1), k) for b, k in v] for t, v in M.items()}
            held = [sum(choice.served(M, pick, n) >> i & 1 for i in rest) / len(rest) for pick in (choice.alone(A), choice.joint(A, m))]
            base.append(held[0])
            gain.append(held[1] - held[0])
        out[m] = dict(independent=round(float(np.mean(base)), 4), joint_minus_independent=round(float(np.mean(gain)), 4))
    return out


def setup_of(file):
    """The setup with its layout, and an identity that changes with anything a result depends on."""
    s = json.loads(Path(file).read_text())
    lay = json.loads(Path(s["layout_file"]).read_text())
    s.update(layout=lay["layout"], unload=lay["unload"], least=lay.get("executed") or lay["least"])
    from .extract import records
    s["id"] = setup_id(s["layout"], records(s["inventory"], len(s["layout"])), s["moves"], versions())
    return s


def versions():
    """What decides the outcome of a replay besides the shelf and the path: our code with its rules, the planner export, the simulator."""
    from . import identity
    from importlib.metadata import version
    return dict(code=identity.source("replay"), packages={k: version(k) for k in ("mujoco", "numpy")})


def setup_id(layout, records, moves, made):
    return hashlib.sha256(json.dumps([FORMAT, [list(c) for c in layout], records, moves, made], sort_keys=True).encode()).hexdigest()[:12]


def film(setup, rec, target, file, to):
    """Eight frames of one request from a recorded shelf, evenly spread over the motion, in two rows. Returns the replayed row."""
    import mujoco
    from PIL import Image
    from .replay import steps_of
    from .shelves import Rig
    rig, seen = Rig(setup["layout"], setup["inventory"]), []
    e = rig.s.e
    row = rig.run(target, steps_of(file), rec["full"], rec["friction"], setup["moves"], stop=True,
                  frames=lambda s: seen.append(e.data.qpos.copy()) if not seen or np.max(np.abs(seen[-1] - e.data.qpos)) > 0.04 else None)
    view, cam, d, tiles = mujoco.Renderer(e.model, 720, 960), mujoco.MjvCamera(), mujoco.MjData(e.model), []
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0.35, -0.05, 0.66], 1.25, 20, -48
    for k in np.linspace(0, len(seen) - 1, 9).astype(int)[1:]:
        d.qpos[:] = seen[k]
        mujoco.mj_forward(e.model, d)
        view.update_scene(d, cam)
        tiles.append(view.render())
    Image.fromarray(np.vstack([np.hstack(tiles[:4]), np.hstack(tiles[4:])])).resize((1600, 600)).save(to)
    return row


if __name__ == "__main__":
    from .shelves import SPLITS, read
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("make", "score", "repair", "freeze", "online", "test", "report", "film", "clear", "splits"))
    ap.add_argument("--request", help="film: seed,row,column; --only names the policy")
    ap.add_argument("--setup", required=True)
    ap.add_argument("--recipes", default="nominal,loaded")
    ap.add_argument("--lib", type=Path)
    ap.add_argument("--shelves", type=Path)
    ap.add_argument("--split", choices=SPLITS, default="practice")
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--together", action="store_true", help="score: stop a target at any perfect path, not at one per family")
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--first", type=int, default=0, help="repair: number of the first round; one that was used names files that exist")
    ap.add_argument("--policies", type=Path)
    ap.add_argument("--only", help="names of policies, or of candidates to make")
    ap.add_argument("--rows", type=Path, nargs="+")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--seconds", type=float)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    S, first = setup_of(a.setup), SPLITS[a.split][0]
    targets = [tuple(c) for c in S["layout"]]
    if a.do == "make":
        from .shelves import Rig
        seen = [r["full"] for s, r in sorted(read(a.shelves, "practice").items())[:a.n] if r["ok"]]
        states = dict(enumerate(seen), mean=mean_state(seen, Rig(targets, S["inventory"]).s.e))
        first_paths(S, a.out)
        jobs = []
        for t in sorted(targets, key=lambda t: -S["least"][key_of(t)]):
            for name, how in recipes(a.recipes.split(","), S["least"][key_of(t)], S["moves"]).items():
                f = a.out / f"r{t[0]}c{t[1]}" / f"{name}.npz"
                if not f.with_suffix(".json").exists() and (not a.only or name in a.only.split(",")):
                    jobs.append((t, name, how, f))
        with get_context("spawn").Pool(a.workers, ready, (S, states)) as pool:
            for r in pool.imap_unordered(make, jobs):
                print(r["target"], r["name"], r["path"], r.get("transfers"), r["exit"], (r["why"] or "")[-300:], r["discarded"], r["cpu_s"], "s", flush=True)
        raise SystemExit
    shelves = read(a.shelves, a.split)
    seeds = range(first, first + a.n)
    if a.do == "repair":
        good = [s for s in seeds if shelves[s]["ok"]]
        states = {s: shelves[s]["full"] for s in good}
        for k in range(a.first, a.first + a.rounds):
            lib, rows, jobs = library(a.lib), index(rows_of([a.out])), []
            for t, cs in lib.items():
                if perfect(cs, t, shelves, good, rows) is None:
                    for name, how in mend(t, cs, rows, shelves, good, S["least"][key_of(t)], S["moves"], k).items():
                        f = a.lib / f"r{t[0]}c{t[1]}" / f"{name}.npz"
                        if not f.with_suffix(".json").exists():
                            jobs.append((t, name, how, f))
            print("round", k, "targets", sorted({j[0] for j in jobs}), "candidates", len(jobs), flush=True)
            if jobs:
                with get_context("spawn").Pool(min(a.workers, len(jobs)), ready, (S, states)) as pool:
                    for r in pool.imap_unordered(make, jobs, chunksize=1):
                        print(r["target"], r["name"], r["path"], r.get("transfers"), (r["why"] or "")[-200:], r["cpu_s"], "s", flush=True)
            lib = library(a.lib)
            print(replay_all([(s, t, c["path"], c["file"], S["moves"]) for t, cs in lib.items() for c in cs if c["name"].startswith(f"g{k}") for s in seeds], S, shelves, a.out, a.workers), "rows", flush=True)
    elif a.do == "score":
        lib = library(a.lib)
        expected(targets, shelves, a.n, first)
        good, n, skipped = [s for s in seeds if shelves[s]["ok"]], 0, 0
        groups = [(t, [c for c in cs if c["name"] == "first" or c["name"][0] == g]) for t, cs in lib.items() for g in sorted({c["name"][0] for c in cs} - {"f", "g"}) or "f"]
        if a.together:                                                         # more shelves: one family, best on the shelves so far first, a target ends with a perfect path
            known = index(rows_of([a.out]))
            wins = lambda t, c: sum(bool((r := known.get((shelves[s]["stand"], t, c["path"]))) and r["ok"]) for s in good)
            groups = [(t, sorted(cs, key=lambda c: (-wins(t, c), c["transfers"], c["name"]))) for t, cs in lib.items()]
        for k in range(max(len(cs) for _, cs in groups)):                      # one more candidate of each family at a time
            rows, jobs = index(rows_of([a.out])), []
            for t, cs in groups:
                cs = cs if a.together else sorted(cs, key=lambda c: (c["name"] != "first", c["name"]))
                if k < len(cs):
                    full = perfect(cs, t, shelves, good, rows)
                    if full is not None and full <= cs[k]["transfers"]:
                        skipped += 1
                    else:
                        jobs += [(s, t, cs[k]["path"], cs[k]["file"], S["moves"]) for s in seeds]
            n += replay_all(jobs, S, shelves, a.out, a.workers, a.seconds)
            print("round", k, "rows", n, "skipped", skipped, flush=True)
    elif a.do == "online":                                                     # plan every request again from the poses on the shelf, with nominal friction
        jobs = [(t, "online", dict(state=s, exit=OUT, creep=0.004), a.lib / f"s{s:04d}" / f"r{t[0]}c{t[1]}.npz") for s in seeds if shelves[s]["ok"] for t in targets]
        with get_context("spawn").Pool(a.workers, ready, (S, {s: shelves[s]["full"] for s in seeds if shelves[s]["ok"]})) as pool:
            for r in pool.imap_unordered(make, [j for j in jobs if not j[3].with_suffix(".json").exists()]):
                print(r["recipe"]["state"], r["target"], r["path"], r.get("transfers"), (r["why"] or "")[-300:], r["cpu_s"], "s", flush=True)
        got = {}
        for t, _, how, f in jobs:
            got.setdefault(how["state"], {})[key_of(t)] = dict(json.loads(f.with_suffix(".json").read_text()), file=str(f))
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(dict(policies=dict(replan=dict(shelves=got)), setup=S["id"], split=a.split, n=a.n), indent=1))
    elif a.do == "freeze":
        P = freeze(library(a.lib), shelves, seeds, rows_of(a.rows), a.recipes.split(","), S["id"], S["moves"])
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(dict(P, setup=S["id"], split=a.split, n=a.n), indent=1))
        for k, v in P["practice"].items():
            print(k, v)
    elif a.do == "splits":
        a.out.write_text(json.dumps(splits(library(a.lib), shelves, a.n, rows_of(a.rows)), indent=1))
        print(a.out.read_text())
    elif a.do == "clear":                                                      # least sampled clearance of every request of a policy, on the first n shelves
        from .replay import steps_of
        from .shelves import Rig
        rig, out = Rig(targets, S["inventory"]), []
        for s in seeds:
            for q, t, c in paths_in(json.loads(a.policies.read_text())["policies"][a.only])[0]:
                if q in (None, s) and shelves[s]["ok"]:
                    r = rig.run(t, steps_of(c["file"]), shelves[s]["full"], shelves[s]["friction"], S["moves"], stop=True, gaps=True)
                    near = lambda what: min((g[0] for x in r["steps"] for k, g in x["dense"]["gap_mm"].items() if g and k.endswith(what)), default=None)
                    out.append(dict(seed=s, target=t, ok=r["ok"], bystander_mm=near("bystander"), shelf_mm=near("shelf")))
        a.out.write_text(json.dumps(out))
        for k in ("bystander_mm", "shelf_mm"):
            v = [20.0 if x[k] is None else x[k] for x in out if x["ok"]]
            print(k, "least", min(v), "median", float(np.median(v)), "below 0:", sum(x < 0 for x in v), "below 1 mm:", sum(x < 1 for x in v), "of", len(v), "(20 stands for 20 or more)")
    elif a.do == "film":
        s, *t = map(int, a.request.split(","))
        c = paths_in(json.loads(a.policies.read_text())["policies"][a.only])[0]
        r = film(S, shelves[s], tuple(t), next(c for q, u, c in c if q in (None, s) and u == tuple(t))["file"], a.out)
        print(a.request, "ok" if r["ok"] else "FAIL", r["transfers"], "relocations", r["reasons"])
    elif a.do == "test":
        P = json.loads(a.policies.read_text())
        jobs = [(s, t, c["path"], c["file"], S["moves"]) for s in seeds for n, p in P["policies"].items() if not a.only or n in a.only.split(",")
                for q, t, c in paths_in(p)[0] if q in (None, s)]
        expected(targets, shelves, a.n, first)
        print(replay_all(jobs, S, shelves, a.out, a.workers, a.seconds), "rows added")
    else:
        P, rows, out, X = json.loads(a.policies.read_text()), index(rows_of(a.rows)), {}, {}
        items = {t: f"i{k:02d}" for k, t in enumerate(targets)}
        for name, p in P["policies"].items():
            if a.only and name not in a.only.split(","):
                continue
            order, X[name] = table(paths_in(p)[1], S["moves"], shelves, a.n, first, rows, items, S["id"])
            out[name] = dict(summary(order, X[name], [shelves[s]["ok"] for s in seeds]), **detail(paths_in(p)[1], order, X[name], shelves, first, rows))
        a.out.write_text(json.dumps(dict(setup=S["id"], name=S["name"], split=a.split, policies=out, tables={k: np.nan_to_num(x, nan=-1).astype(int).tolist() for k, x in X.items()},
                                         targets=order), indent=1))
        for k, v in out.items():
            print(f"{k:16s} complete {v['complete']}/{v['shelves']} {v['complete_ci']} loaded {v['loaded']} worst {v['worst_target']} requests {v['requests']} known {v['rows_known']}/{v['rows_expected']} {v['failures']}")
