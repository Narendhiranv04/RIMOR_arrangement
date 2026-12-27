"""Frozen arms of sim.arrange on new stockings, compared shelf by shelf.

  python -m sim.confirm run    --inventory mixed100 --arms arms/mixed100_{A,B,R,D,C} --first 1100 --n 30 --pose 2 --rub 1 --to test
  python -m sim.confirm report --to test --out confirm.json

The unit is one stocking: complete if every item of the inventory is served from it, each request from the same recorded state. All arms get the
same draws, by item: how item k sat in the hand, and the friction. R has another starting layout; A and B also share the shelves themselves, because they share the loading.
A stocking that failed counts as not served, and so does an item without a path. Missing rows stop the report. Arm W is the policy of A with the
fingers opened wider and nothing else.
"""
import argparse
import json
import os
from math import comb
from pathlib import Path

import numpy as np

from .robust import clopper, key_of
from .trials import FORMAT, Wrong, index, replay_all, rows_of, setup_of

ARMS = "RAWBDC"


def paired(d, times=10000):
    """d: one array of differences (-1, 0, 1) per inventory, over its stockings. Every inventory weighs the same. The interval resamples stockings
    within each inventory: it speaks about these inventories, not about others."""
    rng, d = np.random.default_rng(0), [np.asarray(x) for x in d]
    means = np.mean([x[rng.integers(0, len(x), (times, len(x)))].mean(1) for x in d], 0)
    up, down = sum(int((x > 0).sum()) for x in d), sum(int((x < 0).sum()) for x in d)
    m = up + down
    return dict(gain=round(float(np.mean([x.mean() for x in d])), 4), ci=[round(float(q), 4) for q in np.quantile(means, (0.025, 0.975))], better=up, worse=down,
                sign_test=min(1.0, 2 * sum(comb(m, k) for k in range(min(up, down) + 1)) / 2 ** m) if m else 1.0, by_inventory=[round(float(x.mean()), 4) for x in d], stockings=[len(x) for x in d])


def outcome(policy, S, shelves, rows, seeds):
    """seeds x items (1 served, 0 not) in the order of the inventory, the same for requests that also stay outside, and why requests failed."""
    x, one, why, moves = np.zeros((len(seeds), len(S["layout"])), int), np.zeros((len(seeds), len(S["layout"])), int), {}, 0
    for i, s in enumerate(seeds):
        if s not in shelves:
            raise Wrong(f"stocking {s} was never tried")
        for k, c in enumerate(S["layout"]):
            p, note = policy[key_of(c)], None
            if not shelves[s]["ok"]:
                note = "stocking failed"
            elif p is None:
                note = "no path"
            else:
                r = rows.get((shelves[s]["stand"], tuple(c), p["path"]))
                if r is None:
                    raise Wrong(f"no result for stocking {s}, cell {c}")
                if r["item"] != f"i{k:02d}" or r["setup"] != S["id"]:
                    raise Wrong(f"row of another item or setup: {r['key']}")
                x[i, k] = bool(r["ok"]) and r["transfers"] <= S["moves"]
                one[i, k], moves = x[i, k] and bool((r["strict"] or {}).get("one_way")), moves + r["planned"]
                if not x[i, k]:
                    note = f"{r['reasons'][0]['why']} ({'delivery' if r['step'] == r['planned'] else 'relocation'})" if r["reasons"] else "relocations not finished"
            if note:
                why[note] = why.get(note, 0) + 1
    return x, one, dict(sorted(why.items(), key=lambda v: -v[1])), moves


def run(a):
    from .arrange import WIDE
    from .replay import steps_of
    from .shelves import fill, read
    from .trials import paths_in, store, wider
    root, seeds, cond = a.to / a.inventory, range(a.first, a.first + a.n), f"pose{a.pose:g}_rub{a.rub:g}"
    for folder in a.arms:
        arm = folder.name[-1]
        P = json.loads((folder / "policy.json").read_text())
        S, P = setup_of(folder / "S.json" if arm in "DC" else P["base"]), P["policies"][arm]
        shared, out = root / ("AB" if arm in "AB" else arm) / cond, root / cond
        cells, order = [tuple(c) for c in S["layout"]], [tuple(c) for c in S["unload"]]
        paths = {c: steps_of(Path(S["loading"]) / f"r{c[0]}c{c[1]}.npz")[-1] for c in cells}
        fill(cells, S["inventory"], order, paths, seeds, shared, a.workers, square=True, scale=a.pose, rub=a.rub)
        shelves = read(shared)
        policies = {arm: P}
        if arm == "A":
            W = {}
            for t, c in P.items():
                f = root / "wide" / f"r{t.replace(',', 'c')}.npz"
                f.parent.mkdir(parents=True, exist_ok=True)
                W[t] = c and dict(store(f, wider(steps_of(c["file"]), WIDE), dict(target=tuple(map(int, t.split(","))), name="wide")), file=str(f))
            policies["W"] = W
        for name, p in policies.items():
            (root / f"{name}.json").write_text(json.dumps(dict(setup=S, policy=p)))
            replay_all([(s, t, c["path"], c["file"], S["moves"]) for s in seeds for _, t, c in paths_in(p)[0]], S, shelves, out / f"{name}.jsonl", a.workers)
            x, one, why, moves = outcome(p, S, shelves, index(rows_of([out / f"{name}.jsonl"])), seeds)
            (out / f"{name}.json").write_text(json.dumps(dict(inventory=a.inventory, arm=name, pose=a.pose, rub=a.rub, seeds=list(seeds), format=FORMAT, setup=S["id"], loaded=[bool(shelves[s]["ok"]) for s in seeds],
                                                              cells=S["layout"], least=sum(S["least"].values()), used=[p[key_of(c)]["transfers"] if p[key_of(c)] else S["least"][key_of(c)] for c in S["layout"]], served=x.tolist(), one_way=one.tolist(), failures=why, relocations=moves)))
            print(a.inventory, cond, name, "complete", int(x.all(1).sum()), "of", a.n, "stocked", sum(shelves[s]["ok"] for s in seeds), "requests", int(x.sum()), "of", x.size,
                  "outside after leaving", int(one.sum()), why, flush=True)


def report(files, pairs=("CB", "DB", "CD", "BR", "BW", "WA", "BA", "CA")):
    got = {}
    for f in files:
        r = json.loads(Path(f).read_text())
        got.setdefault((r["pose"], r["rub"]), {}).setdefault(r["arm"], {})[r["inventory"]] = r
    out = []
    for (pose, rub), arms in sorted(got.items()):
        invs = sorted(set.union(*(set(v) for v in arms.values())))
        cell, full = dict(pose=pose, rub=rub, inventories=invs, arms={}, contrasts={}), {}
        for n in sorted(arms, key=ARMS.index):
            x = {i: np.array(r["served"]) for i, r in arms[n].items()}
            full[n] = {i: (arms[n][i]["seeds"], v.all(1).astype(int), v) for i, v in x.items()}
            why = {}
            for r in arms[n].values():
                for k, v in r["failures"].items():
                    why[k] = why.get(k, 0) + v
            cell["arms"][n] = dict(
                complete={i: [int(v.all(1).sum()), len(v), clopper(int(v.all(1).sum()), len(v))] for i, v in x.items()}, stocked={i: [sum(r["loaded"]), len(r["loaded"])] for i, r in arms[n].items()},
                requests=[int(sum(v.sum() for v in x.values())), int(sum(v.size for v in x.values()))], worst_item={i: [f"i{int(v.sum(0).argmin()):02d}", int(v.sum(0).min()), len(v)] for i, v in x.items()},
                one_way_requests=int(sum(np.sum(r["one_way"]) for r in arms[n].values())), one_way_complete=int(sum(np.all(r["one_way"], 1).sum() for r in arms[n].values())),
                least_relocations={i: r["least"] for i, r in arms[n].items()}, failures=why)
        for b, c in pairs:
            both = [i for i in invs if b in full and c in full and i in full[b] and i in full[c]]
            if not both:
                continue
            pick = lambda n, i, k, common: full[n][i][k][[full[n][i][0].index(s) for s in common]]
            same = {i: [s for s in full[b][i][0] if s in full[c][i][0]] for i in both}      # an arm with fewer stockings has the first ones
            d = {i: pick(b, i, 1, same[i]) - pick(c, i, 1, same[i]) for i in both}
            cell["contrasts"][f"{b} against {c}"] = dict(paired(list(d.values())), complete=[int(sum(pick(n, i, 1, same[i]).sum() for i in both)) for n in (b, c)],
                                                         requests=paired_requests([(pick(b, i, 2, same[i]), pick(c, i, 2, same[i])) for i in both]),
                                                         without={i: {k: v for k, v in paired([x for j, x in d.items() if j != i]).items() if k in ("gain", "ci", "sign_test")} for i in both} if len(both) > 1 else {})
        both = [arms[n] for n in "BCR" if n in arms]
        if len(both) == 3 and all("used" in r for v in both for r in v.values()):
            cell["by_relocations"] = by_relocations([r for v in both for r in v.values()])
        out.append(cell)
    return out


def by_relocations(rows, times=10000):
    """Share of requests lost by the relocations of the frozen path, for some arms of some inventories, and the difference between 2 or 3 and 0 or 1.
    Whole stockings are resampled within each inventory, the same ones for all its arms, which share their draws. Every inventory weighs the same."""
    rng, by, each, diff = np.random.default_rng(0), {}, {}, []
    for r in rows:
        by.setdefault(r["inventory"], []).append(r)
    for i, rs in sorted(by.items()):
        used, x = np.concatenate([r["used"] for r in rs]), np.concatenate([np.array(r["served"]) for r in rs], 1)
        each[i] = {int(n): [int((1 - x[:, used == n]).sum()), int(x[:, used == n].size)] for n in np.unique(used)}
        if (used >= 2).any() and (used < 2).any():
            diff.append((1 - x[:, used >= 2]).mean(1) - (1 - x[:, used < 2]).mean(1))
    means = np.mean([d[rng.integers(0, len(d), (times, len(d)))].mean(1) for d in diff], 0)
    total = {n: [sum(e.get(n, [0, 0])[k] for e in each.values()) for k in (0, 1)] for n in sorted({n for e in each.values() for n in e})}
    return dict(lost=total, share={n: round(a / b, 4) for n, (a, b) in total.items()}, by_inventory=each, difference=round(float(np.mean([d.mean() for d in diff])), 4), ci=[round(float(q), 4) for q in np.quantile(means, (0.025, 0.975))])


def paired_requests(pairs, times=10000):
    """The same for the share of requests served. Whole stockings are resampled."""
    rng, d = np.random.default_rng(0), [(a - b).mean(1) for a, b in pairs]
    means = np.mean([x[rng.integers(0, len(x), (times, len(x)))].mean(1) for x in d], 0)
    return dict(gain=round(float(np.mean([x.mean() for x in d])), 4), ci=[round(float(q), 4) for q in np.quantile(means, (0.025, 0.975))])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("run", "report"))
    ap.add_argument("--inventory"), ap.add_argument("--arms", type=Path, nargs="+")
    ap.add_argument("--first", type=int), ap.add_argument("--n", type=int), ap.add_argument("--pose", type=float, default=2), ap.add_argument("--rub", type=float, default=1)
    ap.add_argument("--to", type=Path, required=True), ap.add_argument("--out", type=Path), ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    if a.do == "run":
        os.nice(15)
        run(a)
    else:
        R = report(sorted(a.to.glob("*/pose*/?.json")))
        a.out.write_text(json.dumps(R, indent=1))
        for c in R:
            print("pose errors x", c["pose"], "friction spread x", c["rub"], c["inventories"])
            for n, v in c["arms"].items():
                print("  ", n, "complete", {i: v[:2] for i, v in v["complete"].items()}, "requests", v["requests"], "one-way", v["one_way_requests"], v["one_way_complete"], "relocations", v["least_relocations"], v["failures"])
            print("   lost by relocations", c.get("by_relocations"))
            for n, v in c["contrasts"].items():
                print("  ", n, {k: v[k] for k in ("complete", "stockings", "gain", "ci", "better", "worse", "sign_test", "by_inventory")}, "requests", v["requests"])
