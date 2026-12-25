"""Replay the saved joint paths of sim.witness in a fresh simulator, one uninterrupted run per target, and check them again.

  python -m sim.replay --layout L.json --traces out/witness_traces --tag k3m8/ --out out/replay.jsonl
  python -m sim.replay --layout L.json --traces out/witness_traces --tag k3m8/ --film 4,3 --to docs/figures
  python -m sim.replay --layout L.json --out out/replay.jsonl --draw --to docs/figures

No planner is used. Each run starts from the stocked shelf and executes the relocations and the delivery without a reset. It passes if
every relocated item ends upright on the board in its new cell, no other item moves more than 4 mm during any step, nothing
presses more than 0.5 mm into the shelf or another item, and
the target is carried out upright (within 10 degrees until all of it is outside), crosses only inside the opening, and is
still held at the handoff pose. That pose is the source's: it holds the item level, just in front of the shelf, so the
joint move to it can swing the item back over the front strip. back_in_mm reports by how much.

That score is kept as it was. Beside it, each step has `dense`: what sim.extract.Monitor measured at every simulation step.
`strict` (sim.robust) asks for no contact, at most 4 mm of drift over the whole request, and an exit that never comes back.
`reasons` lists why a run failed. Separation is sampled, so nothing here certifies it between samples.

  --load --save state.npz    also keep the full settled state: poses, velocities, arm, gripper
  --state state.npz          start every request from a copy of that state, instead of --placed (positions only)
  --moves K                  fail a request that handles more than K other items, whatever the layout file says about it
"""
import argparse
import hashlib
import json
import os
import time
from functools import partial
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .arm import CELLS
from .reach import XY
from .robust import NOTE, reasons, strict

STATE = "qpos", "qvel", "act", "ctrl", "qacc_warmstart"


def steps_of(file):
    z, steps = np.load(file), {}
    for k in sorted(z.files):
        i, _, phase = k.split("_", 2)
        v = z[k]
        steps.setdefault(int(i), []).append((phase, None if phase == "close" else float(v) if v.ndim == 0 else v.astype(float)))
    return [steps[i] for i in sorted(steps)]


def capture(e):
    """The whole integrator state: poses, velocities, controls, arm, gripper, warm start and time."""
    import mujoco
    x = np.empty(mujoco.mj_stateSize(e.model, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(e.model, e.data, x, mujoco.mjtState.mjSTATE_INTEGRATION)
    return x


def restore(e, x):
    """Put a captured state back, together with what the source's environment keeps beside it."""
    import mujoco
    mujoco.mj_resetData(e.model, e.data)
    mujoco.mj_setState(e.model, e.data, x, mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(e.model, e.data)
    mujoco.mj_setState(e.model, e.data, x, mujoco.mjtState.mjSTATE_INTEGRATION)    # forward replaces the warm start
    e.q_cmd, e.held, e.current = e.data.ctrl[e.act_arm].copy(), None, None


def fingerprint(x):
    return hashlib.sha256(np.ascontiguousarray(x, float).tobytes()).hexdigest()[:16]


def make(cells, kind="nominal"):
    from .extract import Shelf, records
    objs = records(kind, len(cells))
    return Shelf(objs, {o["id"]: tuple(c) for o, c in zip(objs, cells)}, carry="mesh")


def run(job, frames=None, gaps=True, states=True, shelf=None, full=None, moves=None, stop=False):
    """job: (cells, target, trace file or its steps, placed positions or None[, inventory[, state file]]).
    shelf, full: a simulator from make() to use again, and the captured state it must start from.
    moves: most other items that may be handled. They are counted here, from what is executed.
    stop: end the request at the first failed step."""
    from .extract import FRONT, Monitor, extent_x
    import mujoco
    cells, target, file, placed, kind, state = (*job, *("nominal", None)[len(job) - 4:])
    t0, target = time.process_time(), tuple(target)
    assert target in [tuple(c) for c in cells], "the target is not in this layout"
    s = shelf or make(cells, kind)
    e, at, rows = s.e, {tuple(c): f"i{k:02d}" for k, c in enumerate(cells)}, []
    wanted = at[target]
    assert shelf is None or full is not None, "a simulator that is used again needs a full state"
    if full is not None:
        assert not placed and not state
        restore(e, full)
    for c, xy in (placed or {}).items():                                       # where loading really left the items
        a = e.obj_qadr[e.obj_id(at[c])]
        e.data.qpos[a:a + 2] = xy
    if full is None:
        mujoco.mj_forward(e.model, e.data)
    if state:
        z = np.load(state)
        e.data.time = float(z["time"])
        for k in STATE:
            getattr(e.data, k)[:] = z[k]
        mujoco.mj_forward(e.model, e.data)
        e.data.qacc_warmstart[:], e.q_cmd = z["qacc_warmstart"], e.data.ctrl[e.act_arm].copy()
    start = fingerprint(capture(e))
    home = {n: e.obj_pos(n) for n in e.obj_index}                              # drift is measured from here, over all steps
    plans = file if isinstance(file, list) else steps_of(file)
    for n, plan in enumerate(plans):
        last = n == len(plans) - 1
        near = plan[2][1][-1]                                                  # the item gripped is the one nearest the grasp pose
        d = mujoco.MjData(e.model)
        d.qpos[:] = e.data.qpos
        d.qpos[e.qadr] = near
        mujoco.mj_forward(e.model, d)
        grip = d.site_xpos[e.site_id][:2]
        src = min(at, key=lambda c: np.linalg.norm(e.obj_pos(at[c])[:2] - grip))
        name = at.pop(src)
        o, seen = s.objs[name], [[0, 0.0]]                                     # (mm inside the front plane, tilt) while it moves

        def watch(sh):
            b = e.data.body(name)
            R = b.xmat.reshape(3, 3)
            seen.append([1000 * (extent_x(o, b.xpos, R) - FRONT), float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))])
            if frames:
                frames(sh)
        mon = Monitor(s, name, home, gaps=gaps)
        r = s.execute(name, dict(plan=plan), frames=watch, monitor=mon)
        r["dense"] = mon.result()
        if states:
            r["states"] = mon.states
        home[name] = e.obj_pos(name)
        z = np.array(seen)
        gone = np.flatnonzero(z[1:, 0] <= -5)
        r["tilt_until_out"] = round(float(z[1:][:gone[0] + 1 if len(gone) else None, 1].max()), 1)
        r["back_in_mm"] = round(float(max(0, z[1:][gone[0]:, 0].max())), 1) if len(gone) else None    # later overlap with the shelf's front strip
        if last:
            rows.append(dict(item=src, to=None, ok=bool(r["verified"]) and name == wanted and src == target and r["tilt_until_out"] < 10, **r))
            break
        dst = tuple(int(x) for x in (e.cell_of(name) or (-1, -1))[:2])
        tilt = float(np.degrees(np.arccos(np.clip(e.data.body(name).xmat.reshape(3, 3)[2, 2], -1, 1))))
        flat = abs(float(e.obj_pos(name)[2]) - e.table_z - s.objs[name]["height"] / 2) < 0.003
        rows.append(dict(item=src, to=dst, tilt=round(tilt, 2), off_mm=round(1000 * float(np.linalg.norm(e.obj_pos(name)[:2] - e.cell_xy(dst))), 1),
                         ok=dst in CELLS and dst not in at and flat and tilt < 2 and r["max_moved_mm"] <= 4
                         and not r["aperture_violations"] and max(r["touch"].values(), default=0) <= 0.5, **r))
        at[dst] = name
        if stop and not rows[-1]["ok"]:
            break
    drift = {c: round(1000 * float(np.linalg.norm(e.obj_pos(n)[:2] - e.cell_xy(c))), 1) for c, n in at.items()}
    done = sum(r["to"] is not None for r in rows)                             # items other than the target that were handled
    out = dict(target=target, item=wanted, relocations=len(plans) - 1, transfers=done, allowed=moves, state=start,
               ok=len(rows) == len(plans) and all(r["ok"] for r in rows) and (moves is None or len(plans) - 1 <= moves), steps=rows,
               worst_offset_mm=max(drift.values(), default=0))
    return dict(out, strict=strict(out), reasons=reasons(out), cpu_s=round(time.process_time() - t0, 1))


def stock(cells, order, folder, tag, slip, front, kind="nominal", save=None, shelf=None, hand=None, paths=None):
    """Load an empty shelf with the unloading paths reversed: each item starts in the hand at the handoff pose, or
    (front) upright just outside the opening, where the carry path begins. The handoff pose points the hand down, so
    the item slides along the fingers there.
    slip: cell -> how far the item ended from its cell in an earlier pass. It is handed over shifted by that much.
    save: a file for the full state after another second of rest.
    shelf: a simulator from make() to use again. hand: cell -> how the item sits in the hand at the start: a shift (m) in the
    hand's own axes (up, across the fingers, along the approach) and a turn (rad) about the item's axis. paths: cell -> steps, instead of the files in folder."""
    import mujoco
    s = shelf or make(cells, kind)
    e, rows, m = s.e, [], s.e.model
    if shelf:
        e.reset()
    home = {c: e.obj_pos(f"i{k:02d}").copy() for k, c in enumerate(cells)}
    adr = {c: (e.obj_qadr[e.obj_id(f"i{k:02d}")], m.body(f"i{k:02d}").dofadr[0]) for k, c in enumerate(cells)}
    away = [c for c in cells]

    def hold_away():                                                           # items not loaded yet wait far from the shelf
        for n, c in enumerate(away):
            a, v = adr[c]
            e.data.qpos[a:a + 7] = [3 + 0.2 * n, 3, 0.1, 1, 0, 0, 0]
            e.data.qvel[v:v + 6] = 0
    step0 = e.step

    def step(n=1):
        for _ in range(n):
            hold_away()
            step0(1)
            d = e.data
            for c in d.contact[:d.ncon] if busy else ():
                a, b = int(c.geom1), int(c.geom2)
                ours, other = (a, b) if a in robot or a == busy[0] else (b, a)
                if (ours in robot or ours == busy[0]) and other not in robot and other != busy[0] and c.dist < 0:
                    if ours in robot or phase != "lift_carry" or m.geom_bodyid[other] in bodies:    # the item may rest on the board
                        busy[1] = max(busy[1], -1000 * float(c.dist))
    e.step, busy, phase, robot = step, [], "", set(map(int, e._robot_geoms))
    bodies = {m.body(f"i{k:02d}").id for k in range(len(cells))}
    for n in reversed(range(len(order))):
        c = tuple(order[n])
        plan = paths[c] if paths else steps_of(folder / f"{tag}unload{n:02d}.npz")[0]
        p, name = {k: v for k, v in plan}, f"i{cells.index(c):02d}"
        before = {q: e.obj_pos(f"i{cells.index(q):02d}").copy() for q in cells if q not in away}
        start = p["lift_carry"][-1] if front else p["carry_out"][-1]
        # the item sits in the hand as it did when it was gripped at its cell
        d = mujoco.MjData(m)
        d.qpos[:] = e.data.qpos
        d.qpos[e.qadr] = p["reach"][-1]
        mujoco.mj_forward(m, d)
        R0, x0 = d.site_xmat[e.site_id].reshape(3, 3).copy(), d.site_xpos[e.site_id].copy()
        e.data.qpos[e.qadr] = start
        e.data.qvel[:] = 0
        mujoco.mj_forward(m, e.data)
        R1, x1 = e.data.site_xmat[e.site_id].reshape(3, 3).copy(), e.data.site_xpos[e.site_id].copy()
        away.remove(c)
        a, v = adr[c]
        quat = np.zeros(4)
        turn, shift = (hand[c][3], np.array(hand[c][:3])) if hand else (0.0, np.zeros(3))
        mujoco.mju_mat2Quat(quat, (R1 @ R0.T @ [[np.cos(turn), -np.sin(turn), 0], [np.sin(turn), np.cos(turn), 0], [0, 0, 1]]).ravel())
        e.data.qpos[a:a + 3], e.data.qpos[a + 3:a + 7] = x1 + R1 @ (R0.T @ (home[c] - slip.get(c, 0) - x0) + shift), quat
        e.data.qpos[e.grip_qadr] = e._finger_q(p["open"])
        e.q_cmd = start.copy()
        e.data.ctrl[e.act_arm] = e.q_cmd
        e.set_gripper_width(p["open"])
        gravity, m.opt.gravity[:] = m.opt.gravity.copy(), 0                    # until the fingers have closed
        mujoco.mj_forward(m, e.data)
        e.set_gripper(False)
        e.wait(400)
        m.opt.gravity[:] = gravity
        e.wait(200)
        for phase in ("lift_carry",) if front else ("carry_out", "lift_carry"):
            q = p[phase][::-1]
            busy[:] = busy or [int(e._obj_geoms[e.obj_id(name)][0]), 0.0]
            e.execute(e.segment_traj(dict(kind="joint" if phase == "carry_out" else "cart", q=q)))
        e.set_gripper_width(p["open"])
        e.wait(300)
        e.execute(e.segment_traj(dict(kind="cart", q=p["reach"][::-1])))
        e.execute(e.segment_traj(dict(kind="joint", q=p["to_front"][::-1])))
        moved = max([1000 * float(np.linalg.norm(e.obj_pos(f"i{cells.index(q):02d}") - x)) for q, x in before.items()], default=0)
        off = 1000 * float(np.linalg.norm(e.obj_pos(name)[:2] - home[c][:2]))
        up = float(e.data.body(name).xmat.reshape(3, 3)[2, 2])
        ok = tuple((e.cell_of(name) or ())[:2]) == c and abs(e.obj_pos(name)[2] - home[c][2]) < 0.003 and up > 0.999 and moved <= 4 and busy[1] <= 0.5
        rows.append(dict(cell=c, ok=bool(ok), off_mm=round(off, 1), max_moved_mm=round(moved, 1), contact_mm=round(busy[1], 2)))
        busy.clear()
        if not ok:
            break
    del e.step
    for r in rows:
        r["xy"] = [round(float(v), 5) for v in e.obj_pos(f"i{cells.index(r['cell']):02d}")[:2]]
    if save and len(rows) == len(cells) and rows[-1]["ok"]:
        e.wait(500)
        np.savez(save, time=e.data.time, **{k: getattr(e.data, k) for k in STATE})
        d = e.data
        print("settled: fastest item", max(float(np.abs(d.qvel[v:v + 6]).max()) for _, v in adr.values()), "arm off q_ref by, rad", float(np.abs(e.q_now() - s.q_ref).max()),
              "largest tilt, deg", max(float(np.degrees(np.arccos(min(1, d.body(n).xmat[8])))) for n in s.objs), "moved since loading, mm",
              max(1000 * float(np.linalg.norm(e.obj_pos(f"i{cells.index(r['cell']):02d}")[:2] - r["xy"])) for r in rows))
    return rows


def film(job, to):
    """One frame when an item is gripped and one when it is set down or handed over, for each step."""
    import mujoco
    from PIL import Image
    seen = []
    run(job, lambda s: seen.append(s.e.data.qpos.copy()) if not seen or np.max(np.abs(seen[-1] - s.e.data.qpos)) > 0.04 else None)
    from .extract import Shelf, records
    objs = records(job[4] if len(job) > 4 else "nominal", len(job[0]))
    e = Shelf(objs, {o["id"]: c for o, c in zip(objs, job[0])}, carry="mesh").e
    view, cam, d = mujoco.Renderer(e.model, 720, 960), mujoco.MjvCamera(), mujoco.MjData(e.model)
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0.35, -0.05, 0.66], 1.25, 20, -48
    tiles = []
    for k in np.linspace(0, len(seen) - 1, 9).astype(int)[1:]:
        d.qpos[:] = seen[k]
        mujoco.mj_forward(e.model, d)
        view.update_scene(d, cam)
        tiles.append(view.render())
    Image.fromarray(np.vstack([np.hstack(tiles[:4]), np.hstack(tiles[4:])])).resize((1600, 600)).save(to / f"replay_r{job[1][0]}c{job[1][1]}.png")


def draw(cells, rows, to):
    """Left: relocations per item. Right: the steps of the hardest request."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyBboxPatch
    ink, soft = "#191919", "#666666"
    blues = ["#cde2fb", "#86b6ef", "#3987e5", "#184f95"]
    need = {tuple(r["target"]): r["relocations"] for r in rows if r["ok"]}
    hard = max(rows, key=lambda r: (r["ok"], r["relocations"], r["target"]))
    fig, ax = plt.subplots(1, 2, figsize=(9, 5))

    def board(a, title):
        a.set(xlim=(-.45, 6), ylim=(-.75, 6.05), aspect="equal")
        a.axis("off")
        a.set_title(title, fontsize=10, color=ink, loc="left", pad=10)
        a.text(3, -.25, "front opening", ha="center", va="top", fontsize=8, color=soft)
        for k in range(6):
            a.text(-.1, k + .5, str(k), ha="right", va="center", fontsize=7, color=soft)
            a.text(k + .5, -.03, str(k), ha="center", va="top", fontsize=7, color=soft)

    def cell(a, c, face, text="", color=ink):
        a.add_patch(FancyBboxPatch((c[1] + .05, c[0] + .05), .9, .9, boxstyle="round,pad=0,rounding_size=.1", fc=face, ec="none"))
        a.text(c[1] + .5, c[0] + .5, text, ha="center", va="center", color=color, fontsize=11)
    board(ax[0], "Relocations executed to serve each item")
    for c in CELLS:
        n = need.get(c)
        cell(ax[0], c, "#f1f1f1" if c not in cells else "#ffffff" if n is None else blues[n], "" if c not in cells else "?" if n is None else str(n),
             "white" if n is not None and n > 1 else ink)
    t = tuple(hard["target"])
    board(ax[1], f"Hardest request: item at row {t[0]}, column {t[1]}")
    moves = [(tuple(s["item"]), tuple(s["to"])) for s in hard["steps"][:-1]]
    for c in CELLS:
        cell(ax[1], c, "#f1f1f1" if c not in cells else "#d9d9d9")
    cell(ax[1], t, blues[3], "out", "white")
    for k, (a, b) in enumerate(moves, 1):
        cell(ax[1], a, blues[1], str(k))
        ax[1].annotate("", (b[1] + .5, b[0] + .62), (a[1] + .5, a[0] + .25), arrowprops=dict(arrowstyle="-|>", color="#f47230", lw=1.8, connectionstyle="arc3,rad=.12"))
        ax[1].text(b[1] + .5, b[0] + .3, str(k), ha="center", va="center", fontsize=9, color=ink)
    fig.tight_layout()
    fig.savefig(to / f"{('zero', 'one', 'two', 'three')[hard['relocations']]}_moves.png", dpi=170, bbox_inches="tight", pad_inches=0.15)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True)
    ap.add_argument("--traces", type=Path)
    ap.add_argument("--tag", default="")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--front", action="store_true", help="--load: hand items over upright in front of the shelf")
    ap.add_argument("--passes", type=int, default=1, help="--load: repeat, handing items over shifted by the slip seen before")
    ap.add_argument("--placed", type=Path, help="start from the positions a --load run ended with")
    ap.add_argument("--film")
    ap.add_argument("--draw", action="store_true")
    ap.add_argument("--to", type=Path)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--load", action="store_true", help="execute the loading sequence into an empty shelf")
    ap.add_argument("--save", type=Path, help="--load: file for the full settled state")
    ap.add_argument("--moves", type=int, help="most other items a request may handle")
    ap.add_argument("--state", type=Path, help="start from copies of a --save state")
    ap.add_argument("--inventory", default="nominal", help="a name from sim.scenes, or a JSON list of object records in the order of the cells")
    a = ap.parse_args()
    os.nice(15)
    lay = json.load(open(a.layout))
    cells = [tuple(c) for c in lay["layout"]]
    file = lambda t: a.traces / f"{a.tag.replace('/', '_')}r{t[0]}c{t[1]}.npz"
    if a.load:
        slip = {}
        for k in range(a.passes):
            rows = stock(cells, lay["unload"], a.traces, a.tag.replace("/", "_"), slip, a.front, a.inventory, a.save if k == a.passes - 1 else None)
            print("pass", k + 1, "loaded", sum(r["ok"] for r in rows), "largest offset, mm", max(r["off_mm"] for r in rows), [(r["cell"], *(np.round(1000 * (r["xy"] - XY[CELLS.index(r["cell"])]), 1).tolist())) for r in rows], flush=True)
            for r in rows:
                slip[r["cell"]] = slip.get(r["cell"], 0) + (0.5 if k else 1) * np.array([*(r["xy"] - XY[CELLS.index(r["cell"])]), 0])
        a.out.write_text("".join(json.dumps(r) + "\n" for r in rows))
        print(sum(r["ok"] for r in rows), "of", len(cells), "loaded")
    elif a.film:
        t = tuple(map(int, a.film.split(",")))
        film((cells, t, file(t), None, a.inventory), a.to)
    elif a.draw:
        draw(cells, [json.loads(x) for x in a.out.read_text().splitlines()], a.to)
    else:
        placed = a.placed and {tuple(r["cell"]): r["xy"] for r in map(json.loads, a.placed.read_text().splitlines())}
        with get_context("spawn").Pool(min(a.workers, 8)) as pool:
            rows = pool.map(partial(run, moves=a.moves), [(cells, t, file(t), placed, a.inventory, a.state) for t in cells], chunksize=1)
        a.out.write_text("".join(json.dumps(r) + "\n" for r in rows))
        for r in rows:
            print(r["target"], r["relocations"], "ok" if r["ok"] else "FAIL", r["worst_offset_mm"], [(s["item"], s["to"], s["ok"], s["max_moved_mm"], s["tilt_until_out"], s["back_in_mm"]) for s in r["steps"]], "strict", r["strict"], *r["reasons"])
        print(sum(r["ok"] for r in rows), "of", len(rows), "served; most relocations", max(r["relocations"] for r in rows))
        print("strict:", {k: sum(r["strict"][k] for r in rows) for k in rows[0]["strict"]}, "of", len(rows), "CPU s", round(sum(r["cpu_s"] for r in rows)), NOTE)
