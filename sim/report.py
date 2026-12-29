"""Tables and figures of the final phase, from the run records (docs/final_protocol.md).

  python -m sim.report compete --runs compete.json stairs.json --out compete_summary.json                                   part A
  python -m sim.report allocate --runs al1.json al0.json --out allocate.json --figure docs/figures/final_allocate.png      part B
  python -m sim.report execute --runs realC --out execute.json                                                              part C
  python -m sim.report conflict --out docs/figures/final_conflict.png                                                         one step of the proof
  python -m sim.report capacity --out docs/figures/final_capacity.png --data results/final.json                             capacities by strength of evidence
"""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

INK, SOFT, GRID = "#191919", "#666666", "#e6e6e6"
LOOK = {"conflicts": ("#1f5fbf", "all failing items (proposed)"), "one": ("#d9622b", "back row first, one item"), "random": ("#6f6f6f", "random layouts"),
        "frequent": ("#0b8f6a", "most frequent conflict"), "robin": ("#a04fa0", "every question in turn"), "static": ("#b5a000", "all lists first")}


def sign(d):
    """Exact two-sided sign test, ties dropped."""
    n, k = sum(x != 0 for x in d), sum(x > 0 for x in d)
    return 1.0 if not n else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(k, n - k) + 1)) / 2 ** n)


def boot(x, f=np.mean, n=10000):
    x, r = np.asarray(x, float), np.random.default_rng(0)
    v = np.sort([f(x[r.integers(len(x), size=len(x))]) for _ in range(n)])
    return [round(float(v[int(q * n)]), 3) for q in (0.025, 0.975)]


def open_steps(r, cap, top, at, by):
    """Sizes still undecided after `at` (by = 2: seconds, 3: questions): from `top` down to the capacity, the layout there included."""
    return top - cap + 1 - sum(s[by] <= at and s[1] != "stopped" for s in r["steps"])


def allocate(files, limit={0: 120, 1: 1800}, top={0: 18, 1: 21}):
    runs = {k: v for f in files for k, v in json.load(open(f)).items()}
    data, out = defaultdict(dict), {}
    for name, r in runs.items():
        shelf, k, seed, how = name.split(":")
        data[int(k), shelf][how] = r
    for k in sorted({k for k, _ in data}):
        shelves = sorted((s for q, s in data if q == k), key=lambda s: int(s[1:]) if s[1:].isdigit() else s)
        hows, rec = [h for h in LOOK if any(h in data[k, s] for s in shelves)], {}
        caps = {s: next((r["least"] for r in data[k, s].values() if r["least"] and r["least"] == r["most"]), None) for s in shelves}
        for s in shelves:                                                       # methods that finish must agree
            assert len({r["least"] for r in data[k, s].values() if r["least"] and r["least"] == r["most"]}) <= 1, s
        time = {h: [data[k, s][h]["cpu_s"] if data[k, s][h]["least"] and data[k, s][h]["most"] else limit[k] for s in shelves] for h in hows}
        for h in hows:
            rec[h] = dict(closed=sum(bool(data[k, s][h]["least"] and data[k, s][h]["most"]) for s in shelves), mean_s=round(float(np.mean(time[h])), 1),
                          geometric_mean_s=round(float(np.exp(np.mean(np.log(time[h])))), 1), questions=round(float(np.mean([data[k, s][h]["asked"] for s in shelves]))),
                          peak_mb=max(data[k, s][h]["peak_mb"] for s in shelves))
        ratio = {h: np.log(np.array(time[h]) / np.array(time["conflicts"])) for h in hows if h != "conflicts"}
        out[k] = dict(shelves=len(shelves), capacity=caps, limit_s=limit[k], methods=rec,
                      against={h: dict(wins=int((v > 0).sum()), losses=int((v < 0).sum()), p=round(sign(v), 5), times_shorter=round(float(np.exp(v.mean())), 2),
                                       ci=boot(v, lambda x: math.exp(x.mean()))) for h, v in ratio.items()})
    return out, data


def compete(rows, stairs, limit=5.0):
    """Part A: time until an arrangement at the capacity is found, averaged over K and seeds within each inventory."""
    ways, names = sorted({r["method"] for r in rows}, key=["default", "stages", "library", "warm", "joint"].index), [s["inventory"] for s in stairs]
    cost = lambda r: r["first_s"] if r["first"] else limit
    t = {m: np.array([np.mean([cost(r) for r in rows if r["method"] == m and r["inventory"] == i]) for i in names]) for m in ways}
    hard = np.array([i.startswith("hard") for i in names])
    out = dict(capacity={s["inventory"]: [[x["least"], x["most"]] for x in s["stairs"]] for s in stairs}, methods={}, against={})
    for m in ways:
        mine = [r for r in rows if r["method"] == m]
        out["methods"][m] = dict(mean_s=round(float(t[m].mean()), 3), ordinary_s=round(float(t[m][~hard].mean()), 3), difficult_s=round(float(t[m][hard].mean()), 3), reached=sum(r["first"] for r in mine), of=len(mine),
                                 by_moves=[round(float(np.mean([cost(r) for r in mine if r["moves"] == k])), 2) for k in range(4)])
        if m != "default":
            d = t[m] - t["default"]
            out["against"][m] = dict(seconds_saved=round(float(d.mean()), 3), ci=boot(d), wins=int((d > 0).sum()), losses=int((d < 0).sum()), p=float(f"{sign(d):.2g}"))
    return out


def frame(ax, axis="y"):
    ax.grid(axis=axis, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(length=0)


def begin():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10, "font.family": "DejaVu Sans", "axes.edgecolor": "#bbbbbb", "text.color": INK, "axes.labelcolor": INK, "xtick.color": SOFT, "ytick.color": SOFT})
    return plt


def draw_allocate(res, data, file, top={0: 18, 1: 21}):
    plt = begin()
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.4), gridspec_kw=dict(wspace=0.22))
    for ax, by, label in zip(axes, (2, 3), ("CPU seconds (log scale)", "Questions to the geometry (log scale)")):
        k = 1
        cap = {s: c for s, c in res[k]["capacity"].items() if c}
        end = res[k]["limit_s"] if by == 2 else max(r["asked"] for (q, _), d in data.items() if q == k for r in d.values())
        x = np.geomspace(end / 60, end, 300)
        for h in res[k]["methods"]:
            y = [np.mean([open_steps(data[k, s][h], c, top[k], t, by) for s, c in cap.items()]) for t in x]
            ax.step(x, y, where="post", color=LOOK[h][0], lw=2, label=LOOK[h][1])
        ax.set(xscale="log", xlabel=label, ylim=(0, None), xlim=(x[0], x[-1]))
        frame(ax)
    axes[0].set_ylabel("Sizes still undecided (mean over shelves)")
    axes[0].legend(frameon=False, loc="lower left")
    axes[0].set_title(f"One relocation, {len(cap)} new shelves: equal time", loc="left", fontsize=11, fontweight="bold")
    axes[1].set_title("Equal number of questions", loc="left", fontsize=11, fontweight="bold")
    fig.savefig(file, dpi=170, bbox_inches="tight", pad_inches=0.15)


def execute(folder):
    rows = []
    for d in sorted(Path(folder).iterdir()):
        if not (d / "layouts.jsonl").exists():
            continue
        lays = [json.loads(x) for x in (d / "layouts.jsonl").read_text().splitlines()]
        tries = [json.loads(x) for x in (d / "attempts.jsonl").read_text().splitlines()]
        r = dict(inventory=d.name, arrangements_tried=len(lays), works=lays[-1]["works"], cpu_s=round(sum(t["cpu_s"] for t in tries)),
                 stopped_at=[t["key"].split("/")[1] for t in tries if not t["ok"] and t["again"] == max(u["again"] for u in tries if u["key"] == t["key"])],
                 time_limits=sum(bool(t.get("time_limit")) for t in tries))
        f = d / "settled" / "requests.json"
        if (d / "settled" / "load.json").exists():
            load = json.loads((d / "settled" / "load.json").read_text())
            r.update(loaded=sum(x["ok"] for x in load), largest_offset_mm=max(x["off_mm"] for x in load))
        if f.exists():
            q = json.loads(f.read_text())
            last = [x["plans"][-1] if x["plans"] and x["plans"][-1].get("planned") else x["stored"] for x in q]
            r.update(requests=len(q), stored=sum(x["stored"]["ok"] for x in q), served=sum(x["ok"] for x in q), strict=sum(x["strict"] for x in q), stored_strict=sum(x["stored"]["ok"] and x["stored"]["strict"]["all"] for x in q),
                     most_relocations=max(x["relocations"] for x, y in zip(last, q) if y["ok"]), missed=[x["target"] for x in q if not x["ok"]],
                     drift_mm=max(x["drift_mm"] for x, y in zip(last, q) if y["ok"]), contact_mm=max(x["contact_mm"] for x, y in zip(last, q) if y["ok"]),
                     back_in=sum((x["back_in_mm"] or 0) > 0 for x, y in zip(last, q) if y["ok"]))
        rows.append(r)
    out = dict(inventories=len(rows), works=sum(r["works"] for r in rows), rows=rows)
    full = [r for r in rows if r.get("requests")]
    if full:
        for k in ("stored", "served", "strict"):
            v = [r[k] / r["requests"] for r in full]
            out[k] = dict(share=round(float(np.mean(v)), 3), ci=boot(v), complete=sum(r[k] == r["requests"] for r in full), of=len(full))
    return out


def board(ax, title):
    ax.set(xlim=(-.45, 6), ylim=(-.75, 6.05), aspect="equal")
    ax.axis("off")
    ax.set_title(title, fontsize=10, color=INK, loc="left", pad=8)
    ax.text(3, -.25, "front opening", ha="center", va="top", fontsize=8, color=SOFT)
    for k in range(6):
        ax.text(-.1, k + .5, str(k), ha="right", va="center", fontsize=7, color=SOFT)
        ax.text(k + .5, -.03, str(k), ha="center", va="top", fontsize=7, color=SOFT)


def draw_conflict(file):
    """The conflict (5,2) with (3,3), (4,1), (4,2) from the proof for 20 cylinders and one relocation, in two steps."""
    from matplotlib.patches import FancyBboxPatch
    plt = begin()
    fig, axes = plt.subplots(1, 3, figsize=(12.5, 4.5))
    blue, pale, orange = "#184f95", "#86b6ef", "#d9622b"

    def cells(ax, look):
        for r in range(6):
            for c in range(6):
                face, text, ink = look.get((r, c), ("#f1f1f1", "", INK))
                ax.add_patch(FancyBboxPatch((c + .05, r + .05), .9, .9, boxstyle="round,pad=0,rounding_size=.1", fc=face, ec="none"))
                ax.text(c + .5, r + .5, text, ha="center", va="center", color=ink, fontsize=9)
    T, B, W = (blue, "wanted", "white"), (orange, "blocks", INK), (pale, "", INK)
    board(axes[0], "1. The item at (4,2) blocks the wanted item.\nSo the one relocation must move (4,2).")
    cells(axes[0], {(5, 2): T, (4, 2): B, (3, 3): W, (4, 1): W})
    board(axes[1], "2. Past (3,3) and (4,1) it reaches at most the last\ncolumn. From there it still blocks, with the other two.")
    cells(axes[1], {(5, 2): T, (4, 2): (blue, "to move", "white"), (3, 3): B, (4, 1): B, **{(r, 5): ("#f7cdb6", "blocks", INK) for r in (1, 2, 3, 4)}})
    board(axes[2], "3. So these four cells are never full together\nin a layout that needs at most 1.")
    cells(axes[2], {(5, 2): W, (4, 2): W, (3, 3): W, (4, 1): W})
    fig.savefig(file, dpi=170, bbox_inches="tight", pad_inches=0.15)


def draw_capacity(d, file):
    """d["evidence"]: rows with label, colour index and {K: (value or [low, high])}."""
    plt = begin()
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.6), sharey=True, gridspec_kw=dict(wspace=0.08))
    tone = ["#184f95", "#3987e5", "#d9622b", "#6f6f6f"]
    for ax, part in zip(axes, d["evidence"]):
        n = len(part["rows"])
        for i, r in enumerate(part["rows"]):
            for k, v in r["values"].items():
                x = int(k) + (i - (n - 1) / 2) * 0.17
                if r["kind"] == "limit":
                    ax.plot([x - .075, x + .075], [v, v], color=tone[i], lw=3, solid_capstyle="butt")
                    ax.annotate("", (x, v - 0.75), (x, v), arrowprops=dict(arrowstyle="-|>", color=tone[i], lw=1.4))
                else:
                    ax.scatter(x, v, s=70, color=tone[i] if r["kind"] == "exact" else "white", edgecolors=tone[i], linewidths=2, zorder=3, marker="s" if r["kind"] == "exact" else "o")
                ax.annotate(str(v), (x, v), (0, 8), textcoords="offset points", ha="center", fontsize=9)
            ax.text(0.98, 0.04 + 0.068 * (n - 1 - i), {"limit": "▬ ", "exact": "■ ", "run": "○ "}[r["kind"]] + r["label"], color=tone[i], transform=ax.transAxes, ha="right", fontsize=9.5)
        ax.set(xticks=[0, 1, 2, 3], xlabel="Relocations allowed for the hardest item (K)", xlim=(-0.5, 3.5), ylim=(9, 24.5))
        ax.set_title(part["title"], loc="left", fontsize=11, fontweight="bold")
        frame(ax)
    axes[0].set_ylabel("Most items on the 36 cells")
    fig.savefig(file, dpi=170, bbox_inches="tight", pad_inches=0.15)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("compete", "allocate", "execute", "capacity", "conflict"))
    ap.add_argument("--runs", nargs="+")
    ap.add_argument("--data")
    ap.add_argument("--out", required=True)
    ap.add_argument("--figure")
    a = ap.parse_args()
    if a.do == "compete":
        res = compete(*[json.load(open(f)) for f in a.runs])
        Path(a.out).write_text(json.dumps(res, indent=1))
        print(json.dumps({k: v for k, v in res.items() if k != "capacity"}))
    elif a.do == "allocate":
        res, data = allocate(a.runs)
        Path(a.out).write_text(json.dumps(res, indent=1))
        print(json.dumps(res, indent=1))
        if a.figure:
            draw_allocate(res, data, a.figure)
    elif a.do == "execute":
        res = execute(a.runs[0])
        Path(a.out).write_text(json.dumps(res, indent=1))
        print(json.dumps({k: v for k, v in res.items() if k != "rows"}), *res["rows"], sep="\n")
    elif a.do == "conflict":
        draw_conflict(a.out)
    else:
        draw_capacity(json.load(open(a.data)), a.out)
