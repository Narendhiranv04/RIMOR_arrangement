"""How placement error at the start changes which requests succeed: saved joint paths against replanning, on the same draws.

  python -m sim.robust draw --layout L.json --loads out/load.jsonl --n 5 --seed 1 --out draws.json      (resample seen errors)
  python -m sim.robust draw --layout L.json --disc 2,4,6,8,10 --n 5 --seed 2 --out disc.json            (uniform in a disc, mm)
  python -m sim.robust frozen --layout L.json --draws draws.json --traces T --tag up/ --out rows.jsonl
  python -m sim.robust replan --layout L.json --draws draws.json --tables tab8 --margin 0.008 --moves 3 --limit 300 --out rows.jsonl
  python -m sim.robust choose --layout L.json --draws train.json --tables tab8 --margin 0.008 --moves 2 --tries 6 --tag up/ --out chosen.jsonl
  python -m sim.robust report --layout L.json --out report.json --rows rows.jsonl [more.jsonl]
  python -m sim.robust index --root FOLDER --out manifest.json

A draw is one stocked shelf: every item gets its own offset. All requests of a draw start from that shelf, so draws, not
requests, are the independent unit in every interval. In the disc sweep one draw uses the same directions at every scale.
Replanning sees the true item positions before every action and tries its plans in simulation before it keeps one, so
`first_try` counts requests where nothing was discarded. `choose` keeps, of several plans per request, the one that serves most
training shelves; judge the result with `frozen` on other seeds. All paths are then scored by sim.replay.
"No plan" is a miss of this planner within its limits, never a proof. The top of this file needs only NumPy.
"""
import argparse
import hashlib
import json
import math
import os
import shutil
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

NOTE = "Contacts are sampled at every simulation step and gaps more sparsely. Samples do not certify separation between them."
CONTACT, DRIFT = 0.5, 4.0                                                      # mm: limits of the historic score
key_of = lambda c: f"{c[0]},{c[1]}"
centre = lambda c: np.array([0.42 + (c[0] - 2.5) * 0.075, (c[1] - 2.5) * 0.075])  # checked against the simulator before any run


# ---- scoring one replayed request
def strict(row):
    """Stricter tests of a sim.replay row, each on its own. They are samples at every simulation step, not certificates."""
    d, sent = [s["dense"] for s in row["steps"]], bool(row["steps"]) and row["steps"][-1]["to"] is None
    out = dict(contact=all(x["contact_mm"] == 0 and x["support_mm"] <= CONTACT for x in d),
               drift=all(x["drift_mm"] <= DRIFT for x in d),
               one_way=sent and d[-1]["back_in_mm"] == 0)
    return dict(out, all=bool(row["ok"]) and all(out.values()))


def reasons(row):
    """Why the historic score failed the request: one record per failed test, empty if it passed."""
    out = []
    if row.get("allowed") is not None and row["relocations"] > row["allowed"]:
        out.append(dict(step=None, item=list(row["target"]), why="over_budget", value=[row["relocations"], row["allowed"]]))
    for n, s in enumerate(row["steps"]):
        if s["ok"]:
            continue
        last, touch = s["to"] is None, max(s["touch"].items(), key=lambda x: x[1], default=("", 0))
        tests = [("moved_others", s["max_moved_mm"] > 4, s["max_moved_mm"]), ("contact", touch[1] > CONTACT, list(touch)),
                 ("aperture", s["aperture_violations"] > 0, s["aperture_violations"])]
        if last:
            tests += [("wrong_item", tuple(s["item"]) != tuple(row["target"]), list(s["item"])), ("not_outside", not s["outside"], None),
                      ("dropped", not s["held"], s["slip_mm"]), ("not_at_handoff", not s["at_handoff"], s["lag"]),
                      ("tilt_until_out", s["tilt_until_out"] >= 10, s["tilt_until_out"])]
        else:
            tests += [("not_upright_in_an_empty_cell", True, dict(to=list(s["to"]), tilt=s["tilt"], off_mm=s["off_mm"]))] if not any(t[1] for t in tests) else []
        out += [dict(step=n, item=list(s["item"]), why=w, value=v) for w, hit, v in tests if hit]
    return out


# ---- placement errors
def offsets(rows):
    """Offsets (m) from the cell centres seen in one or more loading runs."""
    return np.array([np.array(r["xy"]) - centre(r["cell"]) for r in rows])


def clear(xy, radii, gap=0.0):
    """No two footprints overlap (circles around the items, so a box counts with its corners)."""
    xy, r = np.asarray(xy), np.asarray(radii)
    far = np.linalg.norm(xy[:, None] - xy[None], axis=2) - r[:, None] - r[None]
    return bool((far[np.triu_indices(len(xy), 1)] >= gap).all())


def draw(cells, radii, n, seed, seen=None, disc=None, most=10000):
    """n stocked shelves with independent offsets per item: resampled from `seen` vectors, or uniform in a disc (m).
    A whole shelf is drawn again if two items overlap. Draw k depends on (seed, k) alone, so more draws extend fewer."""
    assert (seen is None) != (disc is None)
    base, out, tried = np.array([centre(c) for c in cells]), [], 0
    for k in range(n):
        rng = np.random.default_rng((seed, k))
        for _ in range(most):
            tried += 1
            if seen is not None:
                off = np.asarray(seen)[rng.integers(len(seen), size=len(cells))]
            else:
                a, r = rng.uniform(0, 2 * np.pi, len(cells)), disc * np.sqrt(rng.uniform(size=len(cells)))
                off = np.stack([r * np.cos(a), r * np.sin(a)], 1)
            if clear(base + off, radii):
                break
        else:
            raise RuntimeError("no shelf without overlap found")
        out.append({key_of(c): np.round(p, 6).tolist() for c, p in zip(cells, base + off)})
    return out, tried


# ---- intervals with draws as the unit
def clopper(k, n, level=0.95):
    """Exact binomial interval for k of n independent draws."""
    a, below = (1 - level) / 2, lambda j, p: sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(j + 1))

    def cross(f):                                                               # f falls with p
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) > 0 else (lo, mid)
        return (lo + hi) / 2
    return [0.0 if k == 0 else round(cross(lambda p: a - 1 + below(k - 1, p)), 3), 1.0 if k == n else round(cross(lambda p: below(k, p) - a), 3)]


def boot(values, seed=0, times=10000, level=0.95):
    """Percentile interval for the mean of one value per draw. It has no width when all draws agree, and is narrow for few draws."""
    v = np.asarray(values, float)
    m = v[np.random.default_rng(seed).integers(len(v), size=(times, len(v)))].mean(1)
    return [round(float(x), 3) for x in np.quantile(m, [(1 - level) / 2, (1 + level) / 2])]


def counts_of(lay):
    """cell key -> relocations of the archived plan: `executed` for mixed layouts, `least` for uniform ones. Every item needs one."""
    got = {",".join(k.strip("()").split(", ")): v for k, v in (lay.get("executed") or lay.get("least") or {}).items()}
    cells = [key_of(c) for c in lay["layout"]]
    if len(set(cells)) != len(cells) or sorted(got) != sorted(cells):
        raise ValueError("the layout names a cell twice, or its counts do not cover exactly its cells")
    return got


def chosen(only, cells):
    """The targets asked for, which must be in the layout."""
    if only is not None and only not in map(key_of, cells):
        raise ValueError(f"no item at {only} in this layout")
    return [c for c in cells if only in (None, key_of(c))]


def summary(rows, least, planned=None):
    """Counts per set and arm. least: cell key -> relocations in the saved plan; it names every target. A target or a draw that is
    missing makes the draw unfinished. planned: set -> number of draws that should exist."""
    out, seen = {}, set()
    for r in rows:
        k = r["set"], r["arm"], r["draw"], key_of(r["target"])
        if k in seen:
            raise ValueError(f"two rows for {k}")
        if k[3] not in least:
            raise ValueError(f"no item at {k[3]} in this layout")
        seen.add(k)
    for name in sorted({(r["set"], r["arm"]) for r in rows}):
        mine = [r for r in rows if (r["set"], r["arm"]) == name]
        draws, targets = sorted({r["draw"] for r in mine} | set(range((planned or {}).get(name[0], 0)))), sorted(least)
        ok = {(r["draw"], key_of(r["target"])): r for r in mine}
        whole = [d for d in draws if all((d, t) in ok for t in targets)]       # only complete draws are counted
        table = np.array([[ok[d, t]["ok"] for t in targets] for d in whole], float).reshape(len(whole), len(targets))
        rec = dict(draws=len(whole), unfinished_draws=len(draws) - len(whole), requests=len(targets), served_per_draw=table.sum(1).astype(int).tolist())
        if len(whole):
            full = int((table.sum(1) == len(targets)).sum())
            rec.update(mean=round(float(table.mean()), 3), mean_ci=boot(table.mean(1)), draws_all_served=full, draws_all_served_ci=clopper(full, len(whole)),
                       per_request={t: [int(table[:, k].sum()), len(whole), *clopper(int(table[:, k].sum()), len(whole))] for k, t in enumerate(targets)},
                       by_relocations={}, reasons={}, strict={})
            for m in sorted({least[t] for t in targets}):
                part = table[:, [least[t] == m for t in targets]]
                rec["by_relocations"][m] = dict(served=int(part.sum()), of=part.size, mean_ci=boot(part.mean(1)))
            used = [ok[d, t] for d in whole for t in targets]
            for w in (x["why"] for r in used for x in r["reasons"][:1]):
                rec["reasons"][w] = rec["reasons"].get(w, 0) + 1
            for r in used:
                for k, v in (r.get("strict") or {}).items():
                    rec["strict"][k] = rec["strict"].get(k, 0) + bool(v)
            if name[1] == "replan":
                rec["first_try"] = sum(r["ok"] and r["first_try"] for r in used)
                rec["relocations_used"] = {str(k): sum(r["ok"] and r["relocations"] == k for r in used) for k in range(4)}
        out["/".join(name)] = rec
    for s in sorted({r["set"] for r in rows}):                                  # paired: same draws, same requests
        a, b = ({(r["draw"], key_of(r["target"])): r["ok"] for r in rows if (r["set"], r["arm"]) == (s, x)} for x in ("frozen", "replan"))
        full = [{d for d, _ in x if all((d, t) in x for t in least)} for x in (a, b)]                              # complete draws of both only
        both = sorted(k for k in set(a) & set(b) if k[0] in full[0] & full[1])
        if both:
            d = [np.mean([float(b[k]) - float(a[k]) for k in both if k[0] == n]) for n in sorted({k[0] for k in both})]
            out[f"{s}/replan minus frozen"] = dict(pairs=len(both), draws=len(d), mean=round(float(np.mean(d)), 3), ci=boot(d),
                                                   only_replan=sum(b[k] and not a[k] for k in both), only_frozen=sum(a[k] and not b[k] for k in both))
    return out


# ---- running (simulator)
G = {}


def start(cells, tables, margin, moves, kind, limit, routes=None):
    from .arm import CELLS
    from .reach import XY
    assert np.allclose([centre(c) for c in CELLS], XY, atol=1e-9)
    G.update(cells=cells, kind=kind, moves=moves)
    if tables:
        if routes:                                                             # items of several classes need the tables and lists of sim.mixed
            from . import mixed
            mixed.start(tables, routes, margin, kind, limit, cells)
        else:
            from . import witness
            witness.init(tables, margin, moves, None, kind, limit)


def one(job):
    from .replay import run
    name, k, target, shelf, file, arm = job
    t0, cells = time.process_time(), G["cells"]
    placed = {tuple(map(int, c.split(","))): xy for c, xy in shelf.items()}
    row = dict(key=f"{name}/{k}/{arm}/{key_of(target)}", set=name, draw=k, arm=arm, target=target)
    try:
        if arm == "replan":
            from . import witness
            witness.B.placed = placed
            rec, steps = witness.job((row["key"], cells, target, G["moves"], None))
            row.update(tried=rec.get("tried"), moves=rec.get("moves"), trials=[dict(item=x["item"], to=x["to"], ok=x["ok"], tilt=x["tilt_until_out"], touch=x["touch"], slip_mm=x["slip_mm"]) for x in rec.get("runs", [])])
            row["first_try"] = bool(rec["ok"]) and not rec["tried"] and all(x["ok"] for x in rec["runs"])
            if not steps:
                why = "error" if "error" in rec else "time_limit" if rec.get("time_limit") else "no_plan_found"
                return dict(row, ok=False, strict=None, reasons=[dict(step=None, item=list(target), why=why, value=rec.get("error"))], cpu_s=round(time.process_time() - t0, 1))
            np.savez_compressed(file, **{f"{i}_{n:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float32) for i, plan in enumerate(steps) for n, (ph, v) in enumerate(plan)})
        r = run((cells, target, file, placed, G["kind"]), states=False, moves=G["moves"])
        return {**row, **r, "cpu_s": round(time.process_time() - t0, 1)}
    except Exception:
        import traceback
        return dict(row, ok=False, strict=None, first_try=False, reasons=[dict(step=None, item=list(target), why="error", value=traceback.format_exc()[-1200:])], cpu_s=round(time.process_time() - t0, 1))


def choose(job):
    """Several different plans for one request from exact centres, each replayed on the training shelves. The best is kept.
    Plan 0 is the one sim.witness gives. Later ones shuffle yaws, grasps and moves and may go further out before the final swing."""
    from . import witness
    from .replay import run
    key, target, shelves, file, tries = job
    t0, cells, B, rows, best = time.process_time(), G["cells"], witness.B, [], (-1, None)
    B.placed = {}
    for v in range(tries):
        B.mix = np.random.default_rng((v, *target)) if v else None
        B.exit = 0.03 if not v else float(B.mix.choice([0.03, 0.045, 0.06]))
        rec, steps = witness.job((key, cells, target, G["moves"], None))
        if not steps:
            rows.append(dict(plan=v, ok=False, why=rec.get("error", "time_limit" if rec.get("time_limit") else "no_plan_found")))
            continue
        tmp = file.with_suffix(f".try{v}.npz")
        np.savez_compressed(tmp, **{f"{i}_{n:02d}_{ph}": np.asarray(0.0 if x is None else x, np.float32) for i, plan in enumerate(steps) for n, (ph, x) in enumerate(plan)})
        exact, got = run((cells, target, tmp, {}, G["kind"]), gaps=False, states=False, moves=G["moves"]), []
        if exact["ok"]:
            for shelf in shelves:                                               # give up once it cannot beat the best
                if sum(got) + len(shelves) - len(got) <= best[0]:
                    break
                got.append(run((cells, target, tmp, {tuple(map(int, c.split(","))): xy for c, xy in shelf.items()}, G["kind"]), gaps=False, states=False, moves=G["moves"])["ok"])
        rows.append(dict(plan=v, ok=exact["ok"], exit=B.exit, moves=rec["moves"], served=sum(got), tried_on=len(got)))
        if exact["ok"] and sum(got) > best[0]:
            best = sum(got), v
            tmp.replace(file)
        tmp.unlink(missing_ok=True)
        if best[0] == len(shelves):
            break
    return dict(key=key, target=target, ok=best[1] is not None, plan=best[1], served=best[0], of=len(shelves), plans=rows, cpu_s=round(time.process_time() - t0, 1))


# ---- index of saved results
WANTED = """tab7_0.005 tab7_0.005/flat tab7_0.008 tabf_0.005 tabh_0.005 tab_0.0 tab_0.005 tab_0.008 tables_f tables_hw tables_m0 tables_m2
out/tr_final out/witness_traces out/traces out/w3.jsonl out/w4.jsonl out/w5.jsonl out/w6.jsonl out/w7.jsonl out/witness.jsonl out/final.jsonl
out/final_load1.jsonl out/final_load5.jsonl out/final_loadh.jsonl out/final_placed1.jsonl out/final_placed5.jsonl out/final_placedh.jsonl
out/load.jsonl out/replay.jsonl out/rel_5_0.json out/rel_5_0.json.cuts out/rel_5_1.json out/rel_5_1.json.cuts out/rel_h_0.json.cuts out/rel_h_1.json.cuts
out/rel_f_0.json.cuts out/rel_f_1.json.cuts out/rel_0_1.json out/rel_0_1.json.cuts out/real2.json out/real2.json.cuts out/two20.json out/two20.json.cuts
out/lb2.json out/lb2.json.cuts out/two.json out/swap1.json lsw1.log lsw2.log lsw11.log lsw12.log lr2.log lr2b.log lfin.log review""".split()


def index(root):
    """Size and SHA-256 of every table, trace, record, cut and log below root, and which expected ones are absent."""
    files = {}
    for p in sorted(root.rglob("*")):
        rel = p.relative_to(root)
        if p.is_file() and "__pycache__" not in rel.parts and (rel.parts[0] in ("out", "review") or rel.parts[0].startswith("tab") or len(rel.parts) == 1):
            h = hashlib.sha256()
            with p.open("rb") as f:
                while b := f.read(1 << 20):
                    h.update(b)
            files[str(rel)] = dict(bytes=p.stat().st_size, sha256=h.hexdigest())
    got = lambda w: w in files or any(f.startswith(w + "/") for f in files)
    return dict(count=len(files), present=[w for w in WANTED if got(w)], absent=[w for w in WANTED if not got(w)], files=files)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=["draw", "frozen", "replan", "choose", "report", "index"])
    ap.add_argument("--layout")
    ap.add_argument("--inventory", default="nominal")
    ap.add_argument("--loads", type=Path, nargs="+", help="output of sim.replay --load")
    ap.add_argument("--disc", help="radii in mm")
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--draws", type=Path)
    ap.add_argument("--sets", help="only these sets of the draws file")
    ap.add_argument("--first", type=int, help="only the first draws")
    ap.add_argument("--only", help="one target, as row,column")
    ap.add_argument("--traces", type=Path)
    ap.add_argument("--tag", default="")
    ap.add_argument("--keep", default="", help="choose: tag of the paths in --traces that stay where no plan could be chosen")
    ap.add_argument("--tables")
    ap.add_argument("--mixed-routes", help="route lists of sim.mixed, for planning with a mixed inventory")
    ap.add_argument("--margin", type=float, default=0.008)
    ap.add_argument("--moves", type=int, default=3)
    ap.add_argument("--tries", type=int, default=8, help="choose: plans per request")
    ap.add_argument("--limit", type=float, default=300, help="CPU seconds of planning per request")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--rows", type=Path, nargs="+")
    ap.add_argument("--root", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    if a.do == "index":
        r = index(a.root)
        a.out.write_text(json.dumps(r, indent=1))
        print(r["count"], "files; absent:", r["absent"])
        raise SystemExit
    lay = json.load(open(a.layout))
    cells = [tuple(c) for c in lay["layout"]]
    wanted = chosen(a.only, cells)
    if a.do in ("replan", "choose") and (a.inventory == "nominal") == bool(a.mixed_routes):
        ap.error("--mixed-routes belongs to mixed inventories, and they need it for planning")
    if a.do == "draw":
        from .extract import records
        radii = [o["size"] * (2 ** 0.5 if o["shape"] == "box" else 1) for o in records(a.inventory, len(cells))]
        sets = {}
        for f in a.loads or []:
            seen = offsets([json.loads(x) for x in f.read_text().splitlines()])
            got, tried = draw(cells, radii, a.n, a.seed, seen=seen)
            sets[f"seen_{f.stem}"] = dict(kind="resampled", vectors=len(seen), mean_mm=np.round(1000 * seen.mean(0), 2).tolist(), largest_mm=round(1000 * float(np.linalg.norm(seen, axis=1).max()), 2),
                                          seed=a.seed, tried=tried, rejected=tried - a.n, draws=got)
        for mm in map(float, a.disc.split(",") if a.disc else []):
            got, tried = draw(cells, radii, a.n, a.seed, disc=mm / 1000)
            sets[f"disc_{mm:g}mm"] = dict(kind="uniform in a disc", radius_mm=mm, seed=a.seed, tried=tried, rejected=tried - a.n, draws=got)
        a.out.write_text(json.dumps(sets))
        for k, v in sets.items():
            print(k, {x: y for x, y in v.items() if x != "draws"}, len(v["draws"]), "draws")
    elif a.do == "report":
        rows = [json.loads(x) for f in a.rows for x in f.read_text().splitlines()]
        r = summary(rows, counts_of(lay), a.draws and {s: len(v["draws"][:a.first]) for s, v in json.loads(a.draws.read_text()).items() if not a.sets or s in a.sets.split(",")})
        a.out.write_text(json.dumps(dict(r, note=NOTE), indent=1))
        for k, v in r.items():
            print(k, json.dumps({x: y for x, y in v.items() if x != "per_request"}))
        print(NOTE, "CPU hours", round(sum(x["cpu_s"] for x in rows) / 3600, 2))
    elif a.do == "choose":
        sets = json.loads(a.draws.read_text())
        shelves = [d for s, v in sets.items() if not a.sets or s in a.sets.split(",") for d in v["draws"][:a.first]]
        folder = a.out.parent / (a.out.stem + "_traces")
        folder.mkdir(exist_ok=True)
        done = {json.loads(x)["key"] for x in a.out.read_text().splitlines()} if a.out.exists() else set()
        jobs = [(key_of(t), t, shelves, folder / f"{a.tag.replace('/', '_')}r{t[0]}c{t[1]}.npz", a.tries) for t in reversed(wanted) if key_of(t) not in done]
        with get_context("spawn").Pool(min(a.workers, 8), start, (cells, a.tables, a.margin, a.moves, a.inventory, a.limit, a.mixed_routes)) as pool, a.out.open("a") as f:
            for r in pool.imap_unordered(choose, jobs):
                old = a.traces and a.traces / f"{a.keep.replace('/', '_')}r{r['target'][0]}c{r['target'][1]}.npz"
                if r["plan"] is None and old and old.exists():                 # nothing chosen: the path of sim.witness stays, and the record says so
                    shutil.copy(old, folder / f"{a.tag.replace('/', '_')}r{r['target'][0]}c{r['target'][1]}.npz")
                    r["kept"] = True
                f.write(json.dumps(r) + "\n"); f.flush()
                print(r["key"], "plan", r["plan"], "served", r["served"], "of", r["of"], [(x["plan"], x.get("served"), x.get("tried_on"), x.get("exit"), x.get("why")) for x in r["plans"]], r["cpu_s"], "s", flush=True)
    else:
        sets = json.loads(a.draws.read_text())
        done = {json.loads(x)["key"] for x in a.out.read_text().splitlines()} if a.out.exists() else set()
        folder = a.out.parent / (a.out.stem + "_traces")
        folder.mkdir(exist_ok=True)
        saved = lambda s, k, t: a.traces / f"{a.tag.replace('/', '_')}r{t[0]}c{t[1]}.npz" if a.do == "frozen" else folder / f"{s}_{k}_r{t[0]}c{t[1]}.npz"
        jobs = [(s, k, t, d, saved(s, k, t), a.do) for s, v in sets.items() if not a.sets or s in a.sets.split(",") for k, d in enumerate(v["draws"][:a.first]) for t in wanted]
        jobs = [j for j in jobs if f"{j[0]}/{j[1]}/{j[5]}/{key_of(j[2])}" not in done]
        with get_context("spawn").Pool(min(a.workers, 3), start, (cells, a.tables if a.do == "replan" else None, a.margin, a.moves, a.inventory, a.limit, a.mixed_routes)) as pool, a.out.open("a") as f:
            for r in pool.imap_unordered(one, jobs):
                f.write(json.dumps(r) + "\n"); f.flush()
                print(r["key"], "ok" if r["ok"] else "FAIL", r.get("relocations"), r["cpu_s"], "s", [(x["step"], x["item"], x["why"], x["value"]) for x in r["reasons"]], flush=True)
