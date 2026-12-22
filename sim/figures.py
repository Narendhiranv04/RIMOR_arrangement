"""Figures and summary tables from the run records.

  python -m sim.figures --runs out --to figures            maps and the clearance drawing
  python -m sim.figures --runs out --to figures --render   simulator frames as well
"""
import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

BLUE, ORANGE, AQUA, INK, SOFT = "#257de0", "#f47230", "#00b894", "#191919", "#666666"
LOOK = {"VERIFIED": (BLUE, "out", "white"), "GEOM_BLOCKED": (ORANGE, "hand", INK),
        "REACH_BLOCKED": (ORANGE, "reach", INK), "WRIST_BLOCKED": (ORANGE, "wrist", INK), "NO_PLAN": (AQUA, "?", INK), "EXEC_FAIL": (AQUA, "exec", INK)}
NAMES = {"nominal": "Identical cylinders", "mixed0": "Mixed set 0", "mixed1": "Mixed set 1", "mixed2": "Mixed set 2"}


def load(runs):
    """Layout records with the final planar verdicts.

    geometry.jsonl replaces the verdicts stored with the first runs. fine.jsonl and retry_*.jsonl were run on the
    1 mm grid, carry their own verdicts and replace earlier records of the same target.
    Keys: (kind, n) for two aisles, (tag, carry, kind) for the other layouts."""
    lines = lambda f: [json.loads(x) for x in f.read_text().splitlines()]
    geo, out = {r["key"]: r["geometry"] for r in lines(runs / "geometry.jsonl")}, defaultdict(dict)
    rows = [dict(r, geometry=geo[r["key"]]) for f in ("layouts", "wide") for r in lines(runs / f"{f}.jsonl") if r["key"] in geo]
    for f in [runs / "fine.jsonl", *sorted(runs.glob("retry_*.jsonl"))]:
        rows += lines(f)
    for r in rows:
        g = r["geometry"]
        if r["cls"] not in ("VERIFIED", "EXEC_FAIL"):
            r["cls"] = ("GEOM_BLOCKED" if not g["rule_proof"] else "REACH_BLOCKED" if not g["reach_proof"] else
                        "WRIST_BLOCKED" if not g["wrist_proof"] else "NO_PLAN")
        k = (r["kind"], r["n"]) if r["key"].count("/") == 2 else tuple(r["key"].split("/")[:3])
        out[k][tuple(r["cell"])] = r
    return out


def least(d):
    return max(r["geometry"].get("removals", {}).get("count", 0) for r in d.values())


def grid(ax, d, title):
    from matplotlib.patches import FancyBboxPatch
    for r in range(6):
        for c in range(6):
            rec = d.get((r, c))
            face, text, ink = LOOK[rec["cls"]] if rec else ("#efefef", "", INK)
            ax.add_patch(FancyBboxPatch((c + .05, r + .05), .9, .9, boxstyle="round,pad=0,rounding_size=.1", fc=face, ec="none"))
            if rec:
                low = rec["geometry"].get("removals", {}).get("count") if rec["cls"].endswith("BLOCKED") else None
                ax.text(c + .5, r + (.62 if low else .5), text, ha="center", va="center", color=ink, fontsize=8)
                if low:
                    ax.text(c + .5, r + .3, f"≥{low}", ha="center", va="center", color=ink, fontsize=9, weight="bold")
    ok = sum(r["cls"] == "VERIFIED" for r in d.values())
    ax.set_title(f"{title}\n{ok} of {len(d)} come out directly" + (f"; hardest needs ≥{least(d)}" if least(d) else ""), fontsize=9, color=INK)
    ax.set(xlim=(0, 6), ylim=(-.12, 6), aspect="equal")
    ax.axis("off")
    ax.text(3, -.3, "front opening", ha="center", va="top", fontsize=8, color=SOFT)


def legend(fig):
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color=BLUE, label="out: extracted in simulation"),
                        Patch(color=ORANGE, label="hand / reach / wrist: proved blocked, with the fewest moves needed"),
                        Patch(color=AQUA, label="?: no plan found, not proved"), Patch(color="#efefef", label="empty cell")],
               loc="lower center", ncol=2, frameon=False, fontsize=9)


def maps(data, to):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(4, 3, figsize=(10.5, 13.8))
    for i, k in enumerate(NAMES):
        for j, n in enumerate((20, 24, 25)):
            grid(axes[i][j], data[k, n], f"{NAMES[k]}, {n} items")
    legend(fig)
    fig.suptitle("Two-aisle layouts: the corridor model predicts every item at 20 and 24 comes out directly", fontsize=11,
                 color=INK, y=.995)
    fig.tight_layout(rect=(0, .05, 1, .985))
    fig.savefig(to / "access_map.png", dpi=150)
    fig, axes = plt.subplots(1, 3, figsize=(10.5, 5.0))
    for ax, k, t in zip(axes, (("wide20", "mesh", "nominal"), ("closed21", "mesh", "nominal"), ("open19", "mesh", "nominal")),
                        ("One two-column aisle", "Model optimum, fingers closed", "Model optimum, fingers open")):
        grid(ax, data[k], t)
    legend(fig)
    fig.suptitle("Identical cylinders, real hand outline: no other tested layout is shown to reach zero moves", fontsize=11, color=INK)
    fig.tight_layout(rect=(0, .12, 1, .97))
    fig.savefig(to / "other_layouts.png", dpi=150)


def wrist_hull(s, name, g):
    """Plan outline of link6 at the joint-7 angle that keeps it furthest from the other items."""
    import mujoco
    from scipy.spatial import ConvexHull
    e, m, d = s.e, s.e.model, s.e.ik_data
    d.qpos[:] = e.data.qpos
    mujoco.mj_kinematics(m, d)
    p, R, (ids, rel, _) = np.array(g["position"]), g["R"], s._wrist_sweep()
    gaps = s.wrist_gaps(p, R, [int(x[0]) for j, x in enumerate(e._obj_geoms) if j != e.obj_id(name)], cap=0.05).min(1)
    T, out = rel[int(gaps.argmax())], []
    for k, x in zip(ids, T):
        v = m.mesh_vert[m.mesh_vertadr[m.geom_dataid[k]]:][:m.mesh_vertnum[m.geom_dataid[k]]]
        w = (v @ x[3:].reshape(3, 3).T + x[:3]) @ R.T + p
        out.append(w[ConvexHull(w[:, :2]).vertices][:, :2])
    return out


def why(to):
    """The hand and wrist among the items, to scale, from the simulator's own collision geometry."""
    import matplotlib.pyplot as plt
    from .extract import Shelf
    from .scenes import scene
    views = [(None, (3, 2), 180.0, "One-column aisles, straight in:\nthe hand overlaps the items ahead"),
             (None, (3, 2), 225.0, "One-column aisles, turned:\nthe hand is too long for the aisle"),
             ("wide", (2, 1), 90.0, "Two-column aisle, sideways:\nthe hand fits, the wrist does not"),
             (None, (2, 0), 270.0, "Outer column, from the open side:\nfits (extracted in simulation)")]
    fig, axes = plt.subplots(1, 4, figsize=(15, 4.4))
    for ax, (layout, cell, az, title) in zip(axes, views):
        objs, cells = scene("nominal", 20, layout)
        s = Shelf(objs, cells, "mesh")
        p, t = s.e.cell_xy(cell), np.radians(az)
        name = next(k for k, c in cells.items() if c == cell)
        g = next(g for g in s.grasps(name) if g["azimuth_deg"] == az)
        for P in wrist_hull(s, name, g):
            ax.fill(P[:, 1], P[:, 0], fc=AQUA, alpha=.45, ec=AQUA, lw=.8, zorder=1)
        for n, c in cells.items():
            x, y = s.e.cell_xy(c)
            ax.add_patch(plt.Circle((y, x), .018, fc=BLUE if c == cell else "#8c8c8c", ec="white", lw=1, zorder=2))
        for P in s.outline(.036):
            ax.fill(p[1] + P[:, 0] * np.sin(t) + P[:, 1] * np.cos(t), p[0] + P[:, 0] * np.cos(t) - P[:, 1] * np.sin(t),
                    fc=ORANGE, alpha=.55, ec=ORANGE, lw=.8, zorder=3)
        ax.axhline(.155, color=SOFT, lw=1)
        ax.text(.30, .148, "front plane", ha="right", va="top", fontsize=8, color=SOFT)
        ax.set(xlim=(-.42, .31), ylim=(.06, .66), aspect="equal")
        ax.set_title(title, fontsize=10, color=INK)
        ax.axis("off")
        ax.plot([-.40, -.30], [.085, .085], color=INK, lw=2)
        ax.text(-.35, .092, "100 mm", ha="center", fontsize=8, color=INK)
    fig.suptitle("Target blue, hand orange, links 6 and 7 green at their best joint-7 angle. Seen from above, to scale",
                 fontsize=11, color=INK)
    fig.tight_layout()
    fig.savefig(to / "hand_clearance.png", dpi=150)


def render(to):
    """Frames of one verified extraction, and of the hand forced to the hardest item."""
    import mujoco
    from PIL import Image
    from .extract import Shelf
    from .scenes import scene
    objs, cells = scene("nominal", 20)
    s = Shelf(objs, cells)
    e = s.e
    view = mujoco.Renderer(e.model, 720, 960)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0.35, -0.05, 0.66], 1.25, 20, -38

    def shot(d):
        view.update_scene(d, cam)
        return view.render()
    name = next(k for k, c in cells.items() if c == (2, 0))
    for g in s.grasps(name):
        rec = s.attempt(name, g)
        if rec["ok"]:
            break
    seen = []
    s.execute(name, rec, frames=lambda sh: seen.append((sh.e.data.qpos.copy())) if len(seen) == 0 or
              np.max(np.abs(seen[-1] - sh.e.data.qpos)) > 0.05 else None)
    d = mujoco.MjData(e.model)
    out = [p for p in np.linspace(0, len(seen) - 1, 7).astype(int)[1:]]
    tiles = []
    for k in out:
        d.qpos[:] = seen[k]
        mujoco.mj_forward(e.model, d)
        tiles.append(shot(d))
    Image.fromarray(np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])])).resize((1440, 720)).save(to / "success_r2c0.png")
    e.reset()
    name = next(k for k, c in cells.items() if c == (5, 2))
    tiles = []
    for g in [g for g in s.grasps(name) if g["azimuth_deg"] in (180.0, 202.5) and g["grasp_level"] == "middle"]:
        sols, _, _ = s.ik(np.array(g["position"]), g["R"], 1)
        if sols:
            d.qpos[:] = e.data.qpos
            d.qpos[e.qadr] = sols[0]
            d.qpos[e.grip_qadr] = e._finger_q(g["open_width"])
            mujoco.mj_forward(e.model, d)
            e._focus(e.obj_id(name))
            print(cells[name], g["azimuth_deg"], "touches", s.who(sols[0]))
            tiles.append(shot(d))
    if tiles:
        Image.fromarray(np.hstack(tiles)).save(to / "blocked_r5c2.png")


def summary(data, runs):
    for k, d in sorted(data.items(), key=str):
        c = Counter(r["cls"] for r in d.values())
        low = {cell: r["geometry"]["removals"]["count"] for cell, r in d.items() if "removals" in r["geometry"]}
        hard = max(low, key=low.get, default=None)
        solid = sum(not r["geometry"]["solid_proof"] for r in d.values())
        turn = sum(r["geometry"].get("turning_proof") is False for r in d.values())
        over = sum(not r["geometry"]["over"] for r in d.values())
        assert all(r["geometry"]["wrist_proof"] and "removals" not in r["geometry"] for r in d.values() if r["cls"] == "VERIFIED")
        skipped = sum(r["cls"] == "NO_PLAN" and all(t["stage"] == "outline" for t in r["tried"]) for r in d.values())
        print(f"{'/'.join(map(str, k)):22}: {dict(c)}, of the undecided {skipped} never reached the arm | layout lower bound {least(d)} at {hard} | real hand, zero margin, "
              f"blocked {solid}, even turning {turn} | hand cannot fit even without virtual columns {over} | "
              f"narrow aperture opens none {sum(not r['geometry']['narrow'] for r in d.values())}")
    wrist = [max(r["geometry"]["wrist_real_mm"].values(), default=None) for d in data.values() for r in d.values()
             if r["cls"] == "WRIST_BLOCKED"]
    print("wrist-blocked: best gap to the items' real shapes, mm:", sorted(w for w in wrist if w is not None))
    for name in ("empty", "relocate"):
        for x in (runs / f"{name}.jsonl").read_text().splitlines():
            r = json.loads(x)
            if name == "empty":
                r["ok"] = sum(t["ok"] for t in r["tried"])
            print(r["key"], r["cls"], r.get("ok"), r.get("relocation"), r.get("how"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=Path, default=Path("out"))
    ap.add_argument("--to", type=Path, default=Path("figures"))
    ap.add_argument("--render", action="store_true")
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    a.to.mkdir(parents=True, exist_ok=True)
    data = load(a.runs)
    summary(data, a.runs)
    maps(data, a.to)
    why(a.to)
    if a.render:
        render(a.to)
