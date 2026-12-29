"""Results of the study on the fewest relocations: tables as JSON, statistics fixed in docs/minimax_protocol.md, and the figure.

  python -m sim.summary --identical cap.json fine.json --mixed conf_stairs.json --methods conf_c.json --mix mix.json --ablation a1.json a2.json --runs r/a r/b --out results/minimax.json --figure docs/figures/minimax.png
"""
import argparse
import collections
import json
from math import comb
from pathlib import Path

import numpy as np


def sign(d):
    """Exact two-sided sign test, ties dropped: (for, against, p)."""
    w, l = int((d > 1e-9).sum()), int((d < -1e-9).sum())
    n = w + l
    return w, l, min(1.0, 2 * sum(comb(n, i) for i in range(max(w, l), n + 1)) / 2 ** n) if n else 1.0


def compare(rows):
    """Items short of the proven capacity: by method and K, and by inventory (mean over K and seeds)."""
    g = collections.defaultdict(list)
    for r in rows:
        g[r["method"], r["inventory"], r["moves"]].append(r["short"])
    methods, inv, ks = (sorted({k[i] for k in g}) for i in range(3))
    by = {m: np.array([np.mean([np.mean(g[m, i, k]) for k in ks]) for i in inv]) for m in methods}
    out = dict(inventories=inv, short_by_inventory={m: by[m].round(4).tolist() for m in methods},
               short_by_moves={m: [round(float(np.mean([np.mean(g[m, i, k]) for i in inv])), 3) for k in ks] for m in methods},
               reached={m: [sum(r["first"] for r in rows if r["method"] == m and r["moves"] == k) for k in ks] for m in methods},
               of={m: [sum(r["method"] == m and r["moves"] == k for r in rows) for k in ks] for m in methods},
               cpu_s={m: round(sum(r["cpu_s"] for r in rows if r["method"] == m), 1) for m in methods}, versus_stages={})
    rng = np.random.default_rng(0)
    for m in methods:
        if m != "stages":
            d = by[m] - by["stages"]
            boot = np.percentile([rng.choice(d, len(d)).mean() for _ in range(10_000)], (2.5, 97.5))
            w, l, p = sign(d)
            out["versus_stages"][m] = dict(items=round(float(d.mean()), 3), interval=boot.round(3).tolist(), stages_better=w, worse=l, p=p)
    return out


def evidence(runs):
    """What a list of searches (sim.bound) says for each K. least: the most items some layout was found for. most: one less than the smallest size that a
    finished search excludes, or None if no size is excluded. status: exact if the two meet, else open. optima: how many layouts of that size there are, or None if not
    all were listed. Raises on histories that contradict themselves or lack their status."""
    out = {}
    for r in runs:
        missing = {"moves", "items", "status", "found"} - set(r)
        if missing or r["status"] not in ("all", "found", "none", "stopped"):
            raise ValueError(f"not a finished record: {r}")
        if (r["status"] in ("all", "found")) != (r["found"] > 0):
            raise ValueError(f"status and number of layouts disagree: {r}")
        e = out.setdefault(r["moves"], dict(least=0, most=None, optima=None))
        if r["status"] in ("all", "found"):
            if any(bin(x).count("1") != r["items"] for x in r.get("layouts", [])):
                raise ValueError(f"a layout does not have {r['items']} items")
            if r["items"] >= e["least"]:
                e.update(least=r["items"], optima=r["found"] if r["status"] == "all" else None)
        if r["status"] == "none":
            e["most"] = min(r["items"] - 1, 36 if e["most"] is None else e["most"])
    for a, b in zip(sorted(out), sorted(out)[1:]):                             # what fewer relocations serve, more serve as well
        if out[b]["least"] < out[a]["least"]:
            out[b].update(least=out[a]["least"], optima=None)
    for k, e in out.items():
        if e["most"] is not None and e["least"] > e["most"]:
            raise ValueError(f"K = {k}: a layout with {e['least']} items and a proof that there is none with {e['most'] + 1}")
        e["status"] = "exact" if e["least"] == e["most"] else "open"
    return out


def tried(folder):
    """One folder of sim.realise. Refuses histories in which the counts of a working layout do not belong together."""
    folder = Path(folder)
    lays = [json.loads(x) for x in (folder / "layouts.jsonl").read_text().splitlines()]
    rows = [json.loads(x) for x in (folder / "attempts.jsonl").read_text().splitlines()]
    out = dict(inventory=lays[0]["inventory"], items=lays[0]["items"], moves=lays[0]["moves"], layouts=len(lays), works=any(x["works"] for x in lays), checks=len(rows), cpu_s=round(sum(r["cpu_s"] for r in rows)))
    good = [x for x in lays if x["works"]]
    if good:
        out["layout"] = {k: good[-1][k] for k in ("layout", "unload", "least")}
        cells = {tuple(c) for c in good[-1]["layout"]}
        served = {tuple(r["target"]) for r in rows if r["ok"] and r["key"].startswith(good[-1]["tag"]) and r.get("target")}
        if len(cells) != out["items"] or served != cells:
            raise ValueError(f"{folder}: called working, but {len(served & cells)} of {len(cells)} different targets have an accepted request")
        made = {r["key"]: r["moves"] for r in rows if r["ok"] and r["key"].startswith(good[-1]["tag"]) and r.get("target")}
        out["relocations_executed"] = [len(m) if isinstance(m, list) else m for m in made.values()]
    for name in ("replay", "load", "placed"):
        f = folder / f"{name}.jsonl"
        if good and f.exists():
            r = [json.loads(x) for x in f.read_text().splitlines()]
            seen = [json.dumps(x.get("target", x.get("key", i))) for i, x in enumerate(r)]
            if len(set(seen)) != len(seen):
                raise ValueError(f"{f}: a target is counted twice")
            out[name] = [sum(x["ok"] for x in r), len(r)]
    return out


def whole(file):
    """One file of sim.witness without --stop: every request of one arrangement tried once."""
    rows = [json.loads(x) for x in Path(file).read_text().splitlines()]
    n = [r for r in rows if r.get("target")]
    return dict(name=Path(file).stem, requests=[sum(r["ok"] for r in n), len(n)], loading=[sum(r["ok"] for r in rows if not r.get("target")), len(rows) - len(n)], missed=[r["target"] for r in n if not r["ok"]])


def figure(res, file):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ink, soft, one, two = "#191919", "#666666", "#1f5fbf", "#d9622b"
    plt.rcParams.update({"font.size": 10, "font.family": "DejaVu Sans", "axes.edgecolor": "#bbbbbb", "text.color": ink, "axes.labelcolor": ink, "xtick.color": soft, "ytick.color": soft})
    fig, (a, b) = plt.subplots(1, 2, figsize=(12.5, 4.6), gridspec_kw=dict(width_ratios=(1, 1.15), wspace=0.58))
    ks = [0, 1, 2, 3, 4]
    same = {k: res["identical"][0]["capacity"][str(k)] for k in ks if str(k) in res["identical"][0]["capacity"]}
    mixed = {k: min(s["least"] for r in res["mixed"] for s in r["stairs"] if s["moves"] == k) for k in ks[:4]}
    done = [(r["moves"], r["items"], r["inventory"] == "nominal") for r in res["runs"] if r["works"]] + [(2, 20, True)]       # 20 cylinders: results/two_moves_20.json
    for cap, colour, dx, mark, other in ((same, one, -0.07, "o", mixed), (mixed, two, 0.07, "s", same)):
        a.plot([k + dx for k in cap], list(cap.values()), color=colour, lw=2, marker=mark, ms=8, zorder=3)
        for k, n in cap.items():
            low = n < other.get(k, 0)
            if n != other.get(k) or colour == one:
                a.annotate(str(n), (k + (0 if n == other.get(k) else dx), n), (0, -21 if low else 11), textcoords="offset points", ha="center")
        for k, n, plain in done:
            if plain == (colour == one):
                a.scatter(k + dx, n, s=190, marker="o", facecolors="none", edgecolors=colour, linewidths=1.6, zorder=4)
    a.set(xticks=ks, xlabel="Relocations allowed for the hardest item (K)", ylabel="Most items on the 36 cells", ylim=(11.5, 25.5), xlim=(-0.4, 4.4))
    a.text(0.98, 0.20, "● identical cylinders", color=one, transform=a.transAxes, ha="right")
    a.text(0.98, 0.13, "■ mixed items, all 19 inventories", color=two, transform=a.transAxes, ha="right")
    a.text(0.98, 0.06, "○ ring: executed in simulation", color=soft, transform=a.transAxes, ha="right")
    a.set_title("Proven capacity on the arm's grid", loc="left", fontsize=11, fontweight="bold")
    c = res["methods"]
    names = [("stages", "cells first, then items"), ("joint", "cells and items together"), ("climb", "plain hill climbing"), ("random", "random"), ("greedy", "greedy, widest first"), ("cells", "cells only"), ("assign", "items only"), ("aisles", "two aisles")]
    rng = np.random.default_rng(1)
    for i, (m, label) in enumerate(names):
        v = np.array(c["short_by_inventory"][m])
        b.scatter(v, i + rng.uniform(-0.16, 0.16, len(v)), s=26, color=one if m == "stages" else "#9a9a9a", alpha=0.75, linewidths=0, zorder=3)
        b.plot([v.mean()] * 2, [i - 0.32, i + 0.32], color=ink, lw=2, zorder=4)
        b.text(min(v.max(), 5) + 0.14, i, f"{v.mean():.2f}" if v.mean() < 4.99 else "5 or more", va="center", fontsize=9)
    b.set(yticks=range(len(names)), xlabel="Items short of the proven capacity (mean over K = 0 to 3)", xlim=(-0.15, 6.1))
    b.set_yticklabels([n[1] for n in names], color=ink)
    b.invert_yaxis()
    b.set_title("Same number of arrangements scored, 16 new inventories", loc="left", fontsize=11, fontweight="bold")
    for x, ax in ((a, "y"), (b, "x")):
        x.grid(axis=ax, color="#e6e6e6", lw=0.8)
        x.set_axisbelow(True)
        for s in ("top", "right"):
            x.spines[s].set_visible(False)
        x.tick_params(length=0)
    fig.savefig(file, dpi=170, bbox_inches="tight", pad_inches=0.15)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--identical", nargs="+", required=True, help="outputs of sim.bound. The first is shown")
    ap.add_argument("--mixed", nargs="+", required=True)
    ap.add_argument("--methods", required=True)
    ap.add_argument("--mix")
    ap.add_argument("--ablation", nargs="*", default=[])
    ap.add_argument("--runs", nargs="*", default=[])
    ap.add_argument("--first", help="the comparison as it was frozen, if --methods holds a corrected one")
    ap.add_argument("--whole", nargs="*", default=[], help="outputs of sim.witness")
    ap.add_argument("--audit", nargs="*", default=[], help="name=file pairs, copied")
    ap.add_argument("--out", required=True)
    ap.add_argument("--figure")
    a = ap.parse_args()
    read = lambda f: json.loads(Path(f).read_text())
    same = []
    for f in a.identical:
        d = read(f)
        rules = {k: v for k, v in d["rules"].items() if k in ("margin", "relaxed", "step", "nphi", "size", "model")}
        known = evidence(d["runs"])
        same.append(dict(name=Path(f).stem, rules=rules, capacity={k: e["least"] for k, e in known.items()}, evidence=known, steps=[{k: r[k] for k in ("moves", "items", "status", "found", "nodes", "states", "cpu_s")} for r in d["runs"]]))
    short = lambda r: dict(inventory=r["inventory"], stairs=[{k: s[k] for k in ("moves", "least", "most", "layout", "counts", "cpu_s")} | dict(proof={n: h["by"] for n, h in s["how"].items() if int(n) <= s["least"] + 1}) for s in r["stairs"]])
    res = dict(identical=json.loads(json.dumps(same)), mixed=[short(r) for f in a.mixed for r in read(f)], methods=compare(read(a.methods)), mix=[short(r) for r in read(a.mix)] if a.mix else [],
               ablation=[r for f in a.ablation for r in read(f)["runs"]], runs=[tried(f) for f in a.runs], whole=[whole(f) for f in a.whole], methods_as_frozen=compare(read(a.first)) if a.first else None, audit={x.split("=")[0]: read(x.split("=")[1]) for x in a.audit})
    Path(a.out).write_text(json.dumps(res, separators=(",", ":")))
    if a.figure:
        figure(res, a.figure)
    print({k: v for k, v in res["methods"].items() if k in ("reached", "versus_stages")})
    for r in res["runs"]:
        print({k: v for k, v in r.items() if k != "layout"})
