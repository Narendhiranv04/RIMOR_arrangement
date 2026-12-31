"""Figure of docs/certified_review.md from results/certified.json: proved limits against what was reached.

  python -m sim.limits results/certified.json docs/figures/certified_capacity.png"""
import json
import sys


def draw(d, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ink, soft, blue, orange, aqua = "#191919", "#666666", "#2a78d6", "#eb6834", "#1baf7a"
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10.5, "text.color": ink, "axes.labelcolor": ink, "xtick.color": soft, "ytick.color": soft})
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 5.8), width_ratios=(1.15, 1), layout="constrained")
    top, low = d["proved_limit"], d["executed_exactly"]                         # K -> items
    for k, n in top.items():
        k = int(k)
        a.plot([k - 0.32, k + 0.32], [n, n], color=ink, lw=2.4, solid_capstyle="round")
        a.annotate(f"{n}", (k + 0.38, n), va="center", color=ink, fontsize=11)
        m = low.get(str(k))
        if m and m < n:
            a.plot([k, k], [m, n], color="#c8c8c8", lw=7, zorder=0, solid_capstyle="butt")
        if m:
            a.scatter(k, m, s=95, color=blue, zorder=3, edgecolors="white", linewidths=2)
            if m != n:
                a.annotate(f"{m}", (k + 0.13, m - 0.05), va="center", color=ink, fontsize=11)
    for k, n in d["simulated"].items():
        a.scatter(int(k) - 0.2, n, s=60, marker="D", facecolors="white", edgecolors=orange, linewidths=2, zorder=3)
    a.set(xlim=(-0.6, 4.8), ylim=(13.5, 30), xticks=range(5), xlabel="Relocations allowed for the hardest item, K", ylabel="Identical cylinders on 36 cells")
    a.set_title("Whole arm: what is excluded and what is reached", loc="left", fontsize=12, fontweight="bold")
    h = [plt.Line2D([], [], color=ink, lw=2.4), plt.Line2D([], [], color="#c8c8c8", lw=7), plt.Line2D([], [], color=blue, marker="o", ls="", ms=9),
         plt.Line2D([], [], marker="D", ls="", markerfacecolor="white", markeredgecolor=orange, markeredgewidth=2, ms=7)]
    a.legend(h, ["Proved: no layout with more, any carry, any parking place", "Unknown", "Reached: every path checked as continuous motion", "Executed in simulation with contact (K = 3 and 4 not tried)"],
             frameon=False, loc="upper center", bbox_to_anchor=(0.45, -0.13), fontsize=9.5)
    rows = d["what_costs_capacity"]
    for i, r in enumerate(rows):
        for k, c in (("0", blue), ("1", aqua)):
            y = i + (-0.16 if k == "0" else 0.16)
            b.plot([12, r[k]], [y, y], color="#dddddd", lw=1.5, zorder=1)
            b.scatter(r[k], y, s=80, color=c, zorder=3, edgecolors="white", linewidths=1.5)
            b.annotate(f"{'' if r['exact'] else '≤ '}{r[k]}", (r[k] + 0.35, y), va="center", fontsize=10.5)
    b.set_yticks(range(len(rows)), [r["label"] for r in rows], color=ink)
    b.invert_yaxis()
    b.set(xlim=(12, 28.5), xlabel="Limit on the number of cylinders")
    b.set_title("What the limit is made of", loc="left", fontsize=12, fontweight="bold")
    b.legend([plt.Line2D([], [], color=c, marker="o", ls="", ms=9) for c in (blue, aqua)], ["K = 0", "K = 1"], frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.13), ncols=2)
    for x in (a, b):
        x.spines[["top", "right"]].set_visible(False)
        x.spines[["left", "bottom"]].set_color("#bbbbbb")
        x.set_axisbelow(True)
    a.grid(axis="y", color="#ececec")
    b.grid(axis="x", color="#ececec")
    fig.savefig(out, dpi=170, metadata={"Software": None})


if __name__ == "__main__":
    draw(json.load(open(sys.argv[1]))["figure"], sys.argv[2])
