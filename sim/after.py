"""What explains the result of the frozen test: practice per path against loss on new stockings, and items that arm C moved against those it kept.
Everything here was written after the frozen results were seen. Reads finished runs only, simulates nothing.

  python -m sim.after --arms arms --test test --longer longer --test2 test2 --out results/robust_layouts.json --figure docs/figures/robust_layouts.png
"""
import argparse
import json
from pathlib import Path

import numpy as np

from .confirm import paired, report
from .robust import clopper
from .direct import LOAD

COND = "pose2_rub1"


def policy(folder, arm):
    p = json.loads((folder / "policy.json").read_text())
    return p, p["policies"][arm]


def practice(pairs):
    """[(k, n, loss on the test stockings that were loaded)] for every stored path: no miss on n practice stockings, or k < n served."""
    out = []
    for folder, arm, test in pairs:
        p, _ = policy(folder, arm)
        x, ok = np.array(test["served"]), np.array(test["loaded"])
        out += [(int(k), int(n), float(v)) for (k, n), v in zip(p["practice"], 1 - x[ok].mean(0))]
    return out


def by_practice(rows, groups=((9, 10), (11, 12), (19, 20), (23, 24))):
    """Loss of paths without a miss, by the number of practice stockings, beside 1/(n + 2): what a uniform prior expects after n successes."""
    return [dict(practice=list(g), paths=len(v := [l for k, n, l in rows if k == n and g[0] <= n <= g[1]]), loss=round(float(np.mean(v)), 4),
                 expected=round(float(np.mean([1 / (n + 2) for k, n, _ in rows if k == n and g[0] <= n <= g[1]])), 4)) for g in groups if any(k == n and g[0] <= n <= g[1] for k, n, _ in rows)]


def moved(b, c):
    """Loss of the same items in B and in C, for one inventory, on the stockings that both loaded."""
    both = np.array(b["loaded"]) & np.array(c["loaded"])
    lb, lc = [1 - np.array(r["served"])[both].mean(0) for r in (b, c)]
    return [dict(item=k, moved=p != q, b=float(lb[k]), c=float(lc[k]), change=c["used"][k] - b["used"][k]) for k, (p, q) in enumerate(zip(b["cells"], c["cells"]))]


def summary(rows):
    mean = lambda v: dict(items=len(v), loss_in_B=round(float(np.mean([r["b"] for r in v])), 4), loss_in_C=round(float(np.mean([r["c"] for r in v])), 4)) if v else None
    away = [r for r in rows if r["moved"]]
    return dict(kept=mean([r for r in rows if not r["moved"]]), moved=mean(away), moved_to_fewer_relocations=mean([r for r in away if r["change"] < 0]),
                moved_to_the_same=mean([r for r in away if r["change"] == 0]), moved_to_more=mean([r for r in away if r["change"] > 0]))


def work(tests, folders):
    """Relocations and expected failures (weights of sim.direct) per arm, summed over inventories: what the model needs and what the stored paths make;
    and the summed loss of items whose path had no miss in practice, and of those whose path had one."""
    out = {}
    for n, rs in tests.items():
        d = dict(relocations_needed=sum(r["least"] for r in rs.values()), relocations_stored=sum(sum(r["used"]) for r in rs.values()), score_stored=sum(LOAD[min(u, 3)] for r in rs.values() for u in r["used"]))
        split = practice([(folders / f"{i}_{n}", n, r) for i, r in rs.items()])
        for name, v in (("no_miss_in_practice", [x for k, m, x in split if k == m]), ("missed_in_practice", [x for k, m, x in split if k < m])):
            d[name] = dict(paths=len(v), summed_loss=round(sum(v), 2))
        out[n] = d
    return out


def offsets(longer, test):
    """Mean landing offset in mm: practice stockings 40-51, 52-63, and the test stockings, for every layout."""
    out = {}
    for f in sorted(longer.glob("*_?")):
        i, n = f.name.split("_")
        got = lambda d: [(r["seed"], np.mean([o["off_mm"] for o in r["items"]])) for g in sorted(d.glob("s*.json")) if (r := json.loads(g.read_text()))["ok"]]
        mine, new = got(f / "shelves"), got(test / i / ("AB" if n == "B" else n) / COND)
        out[f.name] = [round(float(np.mean(v)), 2) for v in ([x for s, x in mine if s < 52], [x for s, x in mine if s >= 52], [x for _, x in new])]
    return out


def by_item(tests, times=10000):
    """The loss with 2 or 3 stored relocations against 0 or 1, when items are resampled within each inventory and arm instead of stockings."""
    rng, inv = np.random.default_rng(0), sorted(tests["B"])
    cells = {i: [(np.array(tests[n][i]["used"]) >= 2, 1 - np.array(tests[n][i]["served"]).mean(0)) for n in "BCR"] for i in inv}
    means = []
    for _ in range(times):
        d = []
        for i in inv:
            hi, lo = [], []
            for u, l in cells[i]:
                k = rng.integers(0, len(u), len(u))
                hi.append(l[k][u[k]]), lo.append(l[k][~u[k]])
            d.append(np.concatenate(hi).mean() - np.concatenate(lo).mean())
        means.append(np.mean(d))
    return [round(float(q), 4) for q in np.quantile(means, (0.025, 0.975))]


def extra(rows, times=10000):
    """Mean extra loss in C of moved and of kept items, with intervals over items, and how many moved items got worse and better."""
    rng, out = np.random.default_rng(0), {}
    v = {k: np.array([r["c"] - r["b"] for r in rows if r["moved"] == k]) for k in (True, False)}
    b = {k: x[rng.integers(0, len(x), (times, len(x)))].mean(1) for k, x in v.items()}
    q = lambda x: [round(float(y), 4) for y in np.quantile(x, (0.025, 0.975))]
    return dict(moved=[round(float(v[True].mean()), 4), q(b[True])], kept=[round(float(v[False].mean()), 4), q(b[False])], difference=[round(float(v[True].mean() - v[False].mean()), 4), q(b[True] - b[False])],
                moved_worse=int((v[True] > 0).sum()), moved_better=int((v[True] < 0).sum()), without_the_four_worst=round(float(np.sort(v[True])[:-4].mean()), 4))


def draw(tests, rows, file):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ink, soft, one, two = "#191919", "#666666", "#1f5fbf", "#d9622b"
    plt.rcParams.update({"font.size": 9, "text.color": ink, "axes.labelcolor": soft, "xtick.color": soft, "ytick.color": ink})
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.3), width_ratios=(1, 1, 1))
    for a, (title, test) in zip(ax, tests):
        for y, i in enumerate(sorted(test["B"])):
            for arm, c, d in (("B", one, -0.13), ("C", two, 0.13)):
                x = np.array(test[arm][i]["served"]).all(1)
                lo, hi = clopper(int(x.sum()), len(x))
                a.plot([100 * lo, 100 * hi], [y + d] * 2, color=c, lw=2, solid_capstyle="round")
                a.plot(100 * x.mean(), y + d, "o", ms=8, color=c, mec="white", mew=1.5, label=("B: layout kept", "C: layout optimised")[arm == "C"] if y == 0 else None)
                a.text(100 * hi + 2, y + d, f"{int(x.sum())}", va="center", fontsize=8.5)
        a.set(xlim=(-2, 85), ylim=(3.6, -0.6), xlabel="complete stockings of 48, % (95% exact interval)")
        a.set_yticks(range(4), sorted(test["B"]))
        a.set_title(title, fontsize=10, loc="left")
    ax[0].legend(frameon=False, fontsize=8.5, loc="upper right")
    a, g = ax[2], by_practice(rows)
    n = np.linspace(8, 26, 60)
    a.plot(n, 100 / (n + 2), color="#8a8a8a", lw=2)
    a.text(16.3, 6.1, "1/(n + 2)", color=soft, fontsize=8.5)
    for v in g:
        a.plot(np.mean(v["practice"]), 100 * v["loss"], "o", ms=8, color=ink, mec="white", mew=1.5)
        a.text(np.mean(v["practice"]) + 0.5, 100 * v["loss"] + 0.5, f"{v['paths']} paths", fontsize=8.5)
    a.set(xlim=(8, 27), ylim=(0, 16), xlabel="practice stockings n, all of them served", ylabel="new stockings lost per item, %")
    a.set_title("What practice without a miss is worth", fontsize=10, loc="left")
    for a in ax:
        a.tick_params(length=0)
        a.grid(axis="x" if a is not ax[2] else "y", color="#e6e6e6", lw=0.8)
        a.set_axisbelow(True)
        for s in a.spines.values():
            s.set_visible(False)
    fig.tight_layout()
    fig.savefig(file, dpi=170)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for n in ("arms", "test", "longer", "test2", "out", "figure"):
        ap.add_argument("--" + n, type=Path, required=True)
    a = ap.parse_args()
    read = lambda root, arm: {f.parent.parent.name: json.loads(f.read_text()) for f in sorted(root.glob(f"*/{COND}/{arm}.json"))}
    first, more = {n: read(a.test, n) for n in "RAWBC"}, {n: read(a.test2, n) for n in "BC"}
    rows = practice([(a.arms / f"{i}_{n}", n, first[n][i]) for n in "ABCR" for i in first[n]])
    rows2 = practice([(a.longer / f"{i}_{n}", n, more[n][i]) for n in "BC" for i in more[n]])
    W = {i: r for i, r in first["W"].items()}
    same = [np.array(more["B"][i]["served"])[:24].all(1).astype(int) - np.array(W[i]["served"]).all(1) for i in W]
    names = {n: {i: sum(p["name"] == "a_known" for p in policy(a.arms / f"{i}_{n}", n)[1].values() if p) for i in first[n]} for n in "BCR"}
    out = dict(
        about="Simulation only. Disturbances are assumed, not measured. Frozen: the preregistered test. Added: written after the frozen results were seen.",
        frozen=report(sorted(a.test.glob("*/pose*/?.json"))),
        frozen_C_against_R=report(sorted(a.test.glob(f"*/{COND}/[CR].json")), ("CR",))[0]["contrasts"],       # promised in the protocol, missing in sim.confirm
        added=dict(equal_practice=report(sorted(a.test2.glob("*/pose*/?.json"))), corrected_B_against_W=dict(paired(same), complete=[int(sum(np.array(more["B"][i]["served"])[:24].all(1).sum() for i in W)), int(sum(np.array(W[i]["served"]).all(1).sum() for i in W))]),
                   paths_never_widened=names, practice_and_loss=dict(frozen_arms=by_practice(rows), equal_practice=by_practice(rows2)),
                   moved_items=dict(frozen=summary([r for i in first["B"] for r in moved(first["B"][i], first["C"][i])]), equal_practice=summary([r for i in more["B"] for r in moved(more["B"][i], more["C"][i])])),
                   work_and_loss=dict(frozen=work({n: first[n] for n in "BCR"}, a.arms), equal_practice=work(more, a.longer)), landing_offsets_mm=offsets(a.longer, a.test),
                   relocations_by_item_ci=by_item(first), extra_loss_in_C=extra([r for i in more["B"] for r in moved(more["B"][i], more["C"][i])]),
                   cpu_seconds_frozen={f.parent.name: json.loads(f.read_text())["spent"] for f in sorted(a.arms.glob("mixed1*/policy.json"))}, cpu_seconds={f.parent.name: json.loads(f.read_text())["more"] for f in sorted(a.longer.glob("*/policy.json"))}))
    a.out.write_text(json.dumps(out, indent=1))
    draw([("Frozen test", first), ("Added: equal practice, wider opening", more)], rows, a.figure)
    print(json.dumps(out["added"], indent=1)[:6000])
