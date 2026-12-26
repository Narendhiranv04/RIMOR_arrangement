"""Complete-shelf comparison from the reports of sim.trials: paired contrasts, what sample sizes can show, and the figures.

  python -m sim.reliability --reports r/*.json --contrasts contrasts.json --out checks/loaded_shelves.json --to docs/figures

A report is named by its file. Contrasts are [[label, report, policy, report, policy], ...]: second against first, on shelves with the
same seeds. Across two loadings the same seed means the same disturbance and friction, so those are paired as well.
"""
import argparse
import json
from math import comb
from pathlib import Path

import numpy as np

from .robust import boot, clopper
from .trials import paired


def grid(rep, policy):
    x = np.array(rep["tables"][policy], float)
    x[x < 0] = np.nan
    return x


def contrast(a, b):
    """Complete shelves and requests of b against a, shelf by shelf."""
    out = paired(a, b)
    d = b.mean(1) - a.mean(1)
    return dict(out, complete=[int(a.all(1).sum()), int(b.all(1).sum())], request_gain=round(float(d.mean()), 4), request_ci=boot(d))


def exact_gain(up, down, n, level=0.95):
    """An interval for the paired difference that stays honest when few or no shelves disagree: Bonferroni over two exact ones."""
    side = 1 - (1 - level) / 2
    (ul, uh), (dl, dh) = clopper(up, n, side), clopper(down, n, side)
    return [round(ul - dh, 3), round(uh - dl, 3)]


def needed(p, q, power=0.8, alpha=0.05, most=20000):
    """Shelves for the exact two-sided sign test to find a paired difference, when the two disagree on shares p (new only) and q (old only)."""
    from math import log, exp, lgamma
    lb = lambda n, k: lgamma(n + 1) - lgamma(k + 1) - lgamma(n - k + 1)
    r = p / (p + q)

    def works(m):                                                               # chance that m disagreements are significant
        c = -1
        while 2 * sum(comb(m, j) for j in range(c + 2)) / 2 ** m <= alpha:
            c += 1
        return 0.0 if c < 0 else sum(comb(m, k) * r ** k * (1 - r) ** (m - k) for k in range(m - c, m + 1))
    m = next(m for m in range(1, 2000) if works(m) >= power)
    return min(most, int(np.ceil(m / (p + q))))


def figures(reports, shown, to, names):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    ink, soft = "#191919", "#666666"
    plt.rcParams.update({"font.size": 9, "text.color": ink, "axes.labelcolor": soft, "xtick.color": soft, "ytick.color": ink})
    fig, ax = plt.subplots(1, len(shown), figsize=(3.1 * len(shown), 3.1), sharey=True)
    for a, (title, rows) in zip(np.atleast_1d(ax), shown):
        for y, (label, rep, policy) in enumerate(rows):
            r = reports[rep]["policies"][policy]
            n, k, (lo, hi) = r["shelves"], r["complete"], r["complete_ci"]
            c = "#1f5fbf" if y == len(rows) - 1 else "#8a8a8a"
            a.plot([100 * lo, 100 * hi], [y, y], color=c, lw=2, solid_capstyle="round")
            a.plot(100 * k / n, y, "o", ms=8, color=c, mec="white", mew=1.5)
            left = k / n > 0.5
            a.text(100 * lo - 4 if left else 100 * hi + 4, y, f"{k} of {n}", va="center", ha="right" if left else "left", fontsize=8.5, color=ink)
        a.set(xlim=(-3, 103), ylim=(len(rows) - 0.5, -0.5), xticks=[0, 50, 100])
        a.set_title(title, fontsize=10, loc="left")
        a.set_yticks(range(len(rows)), [r[0] for r in rows])
        a.tick_params(length=0)
        a.grid(axis="x", color="#e6e6e6", lw=0.8)
        a.set_axisbelow(True)
        for s in a.spines.values():
            s.set_visible(False)
    np.atleast_1d(ax)[0].figure.supxlabel("shelves on which all 20 requests succeed, % (95% exact interval)", fontsize=9, color=soft)
    fig.tight_layout()
    fig.savefig(to / "loaded_shelves.png", dpi=170)

    ramp = LinearSegmentedColormap.from_list("r", ["#ffffff", "#f6c6b0", "#e0693c", "#8f2d0c"])
    cols = names
    fig, ax = plt.subplots(len(shown), len(cols), figsize=(2.6 * len(cols) + 0.4, 2.65 * len(shown)), squeeze=False)
    for i, (title, rows) in enumerate(shown):
        for j, (head, pick) in enumerate(cols):
            a, (_, rep, policy) = ax[i][j], rows[pick]
            r = reports[rep]["policies"][policy]
            a.set(xlim=(-0.05, 6.05), ylim=(-0.75, 6.05), aspect="equal")
            a.axis("off")
            for row in range(6):
                for col in range(6):
                    got = r["per_target"].get(f"{row},{col}")
                    f = None if got is None or not got[1] else 1 - got[0] / got[1]
                    a.add_patch(plt.Rectangle((col + .04, row + .04), .92, .92, fc="#f1f1f1" if f is None else ramp(f), ec="none" if f is None else "#c9c9c9", lw=0.6))
                    if f is not None:
                        a.text(col + .5, row + .5, f"{got[1] - got[0]}", ha="center", va="center", fontsize=8.5, color="white" if f > 0.55 else ink)
            n = r["loaded"]
            a.set_title(f"{title}: {head}" if j == 0 else head, fontsize=9.5, loc="left")
            a.text(0, -0.35, f"failures of {n} stocked shelves; front is below", fontsize=7, color=soft, va="center")
    fig.tight_layout()
    fig.savefig(to / "loaded_failures.png", dpi=170)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--reports", type=Path, nargs="+", required=True)
    ap.add_argument("--contrasts", type=Path)
    ap.add_argument("--shown", type=Path, help="JSON for the figures: {rows: [[title, [[label, report, policy], ...]], ...], columns: [[heading, row], ...]}")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--to", type=Path)
    a = ap.parse_args()
    R = {f.stem: json.loads(f.read_text()) for f in a.reports}
    out = dict(reports={k: {x: r[x] for x in ("name", "split", "setup", "policies")} for k, r in R.items()}, contrasts={})
    for label, ra, pa, rb, pb in json.loads(a.contrasts.read_text()) if a.contrasts else []:
        c = contrast(grid(R[ra], pa), grid(R[rb], pb))
        out["contrasts"][label] = dict(c, exact_ci=exact_gain(c["only_new"], c["only_old"], c["shelves"]))
        print(f"{label:60s} {c['complete'][0]:3d} -> {c['complete'][1]:3d} of {c['shelves']}  gain {c['gain']:+.3f} exact {out['contrasts'][label]['exact_ci']}  requests {c['request_gain']:+.3f} {c['request_ci']}")
    out["shelves_needed"] = {f"{p:.2f} against {q:.2f}": needed(p, q) for p, q in ((0.25, 0.05), (0.15, 0.05), (0.10, 0.05), (0.05, 0.01), (0.03, 0.01))}
    a.out.write_text(json.dumps(out, indent=1))
    if a.to:
        S = json.loads(a.shown.read_text())
        figures(R, S["rows"], a.to, S["columns"])
