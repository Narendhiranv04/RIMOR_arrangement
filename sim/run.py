"""Run the extraction study. Resumable: finished jobs in the output file are skipped.

  python -m sim.run empty   --out out/empty.jsonl
  python -m sim.run layouts --out out/layouts.jsonl
  python -m sim.run relocate --out out/relocate.jsonl
  GRID_MM=1 python -m sim.run wide --only open19 --out out/fine.jsonl     (and --only closed21)
  python -m sim.run geometry --out out/geometry.jsonl     (planar verdicts only)
  python -m sim.run realhand --out out/realhand.jsonl     (the same for two aisles, real open hand at 5 mm)
  python -m sim.run source --out out/source.jsonl         (cross-check with the unmodified planner)
  python -m sim.run wide --out out/wide.jsonl             (one two-column aisle, and the capacity optima)
"""
import argparse
import json
import os
import time
import traceback
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .footprint import Slice, clearance, min_removals, turning_connected
from .scenes import inventory, scene, wide_aisle

KINDS = ("nominal", "mixed0", "mixed1", "mixed2")
# layouts returned by sim.capacity: hand and reach only; closed hand with wrist; open hand with wrist (the source's own rule)
PLANAR22 = [(r, c) for r in range(4) for c in (0, 1, 4, 5)] + [(4, 1), (4, 4), (5, 0), (5, 2), (5, 3), (5, 5)]
CLOSED21 = [(0, c) for c in range(6)] + [(1, 0), (1, 1), (1, 2), (1, 3), (1, 5), (2, 4), (2, 5), (3, 4), (3, 5),
                                         (4, 0), (4, 4), (5, 1), (5, 2), (5, 3), (5, 5)]
OPEN19 = [(0, c) for c in range(6)] + [(1, 0), (1, 1), (1, 2), (1, 5), (2, 4), (2, 5), (3, 4), (3, 5),
                                       (5, 0), (5, 1), (5, 2), (5, 4), (5, 5)]
TRACES = None


def slim(rec):
    return {k: v for k, v in rec.items() if k != "plan"}


def save_trace(key, rec):
    if TRACES:
        np.savez_compressed(Path(TRACES) / (key.replace("/", "_") + ".npz"),
                            **{f"{k}_{ph}": np.asarray(v if v is not None else 0.0, np.float32)
                               for k, (ph, v) in enumerate(rec["plan"])})


def geometry(s, name):
    """Planar verdicts for one target at every yaw. 'proof' tests lower the gap by the grid error."""
    from .extract import FRONT, HALF_WIDTH, TOL
    from .footprint import SLACK
    r = s.TS.footprint_radius(s.objs[name])
    p, others = s.e.obj_pos(name)[:2], s.others(name)
    gap = s.gap
    res = dict(rule=[], rule_proof=[], reach_proof=[], solid_proof=[], narrow=[], over=[])
    seen, hands, allow, grasps = set(), {}, {}, s.grasps(name)
    z, tops = s.e.table_z, {o["name"]: o["height"] for o in s.e.objects}
    for g in grasps:
        az = g["azimuth_deg"]
        # with the virtual columns dropped: does the real hand fit at the grasp among items that reach its height?
        tall = [q for q, o in zip(others, [o for o in s.e.objects if o["name"] != name])
                if tops[o["name"]] > g["position"][2] - z - max(s.TS._HAND_EX)]
        if clearance(p[:1], p[1:], az, tall, s.solid(g["width"]), r)[0] >= 0:
            res["over"].append([az, g["grasp_level"]])
        if az in seen:
            continue
        seen.add(az)
        hand, solid = s.route_hand(g), s.solid(g["width"])
        hands[az] = hand
        allow[az] = s.reach_mask([h for h in grasps if h["azimuth_deg"] == az])
        mk = lambda h, gap, hw=HALF_WIDTH, ok=None, slack=SLACK: Slice(az, others, h, r, gap, FRONT, hw, tol=TOL, slack=slack,
                                                       outline=s.outline(g["width"]), allow=ok).connected(p)
        for k, ok in (("rule", mk(hand, gap, slack=0)), ("rule_proof", mk(hand, gap)),
                      ("reach_proof", mk(hand, gap, ok=allow[az])),
                      ("solid_proof", mk(solid, 0.0)), ("narrow", mk(hand, gap, 0.225))):
            if ok:
                res[k].append(az)
    # item alone (no hand): what the corridor idea implicitly tests, in metric form
    far = lambda u, v: np.full(np.shape(u), 1.0)
    res["item_only"] = Slice(0, others, far, r, s.TS.CARRY_GAP, FRONT, HALF_WIDTH, tol=TOL).connected(p)
    if not res["solid_proof"]:
        w = 2 * s.objs[name]["size"]
        n, gone, az = min_removals(p, sorted(seen), others, {a: s.solid(w) for a in seen}, r, 0.0,
                                   outline=s.outline(w), slack=SLACK)
        res["solid_removals"] = n
        res["turning_proof"] = turning_connected(p, sorted(seen), others, s.true_hand(w, reach=0.155), r, 0.155,
                                                 half_width=HALF_WIDTH, outline=s.true_outline(w, reach=0.155))
    # link6 and link7 at the grasp, over every joint-7 angle: needs a yaw that also passes the tests above
    res["wrist_proof"], res["wrist_real_mm"], must = [], {}, {}
    for az in seen:
        must[az] = None
        for g in [g for g in grasps if g["azimuth_deg"] == az]:
            ok, alone, room = s.wrist_at(name, g)
            if room is None:
                continue
            must[az] = set(alone) if must[az] is None else must[az] & set(alone)
            if az in res["reach_proof"]:
                res["wrist_real_mm"][az] = max(res["wrist_real_mm"].get(az, -99), round(1000 * room, 1))
                if ok and az not in res["wrist_proof"]:
                    res["wrist_proof"].append(az)
    if not res["wrist_proof"]:
        n, gone, az = min_removals(p, sorted(seen), others, hands, r, gap, slack=SLACK, must=must,
                                    outline=s.outline(2 * s.objs[name]["size"]), allow=allow)
        names = [o["name"] for o in s.e.objects if o["name"] != name]
        res["removals"] = dict(count=n, items=[names[k] for k in gone or []], az=az)
    return res


def extract_target(s, name, key, all_grasps=False, max_exec=3):
    t0 = time.process_time()
    tried, result, runs = [], None, 0
    grasps = s.grasps(name)
    for g, tier in [(g, 0) for g in grasps] + ([] if all_grasps else [(g, 1) for g in grasps]):
        if tier and next(t for t in tried if (t["az"], t["level"]) == (g["azimuth_deg"], g["grasp_level"]))["stage"] == "outline":
            continue
        rec = s.attempt(name, g, tier=tier)
        if rec["ok"] and (runs < max_exec) and result is None:
            snap = (s.e.data.qpos.copy(), s.e.data.qvel.copy(), s.e.data.ctrl.copy(), s.e.data.act.copy())
            runs += 1
            rec["run"] = s.execute(name, rec)
            if rec["run"]["verified"]:
                result = slim(rec)
                save_trace(key, rec)
            s.e.data.qpos[:], s.e.data.qvel[:], s.e.data.ctrl[:], s.e.data.act[:] = snap
            s.e.held = None
            import mujoco
            mujoco.mj_forward(s.e.model, s.e.data)
        tried.append(slim(rec))
        if (result and not all_grasps) or runs >= max_exec and not all_grasps:
            break
    cls = ("VERIFIED" if result else "EXEC_FAIL" if runs else "NO_PLAN")
    return dict(cls=cls, tried=tried, chosen=result, cpu=round(time.process_time() - t0, 1))


def job(j):
    from .extract import Shelf
    key, t0 = j["key"], time.process_time()
    try:
        if j["mode"] == "geometry":
            objs, cells = scene(j["kind"], j["n"], j.get("layout"))
            s, name = Shelf(objs, cells, j.get("carry", "rule")), objs[j["item"]]["id"]
            out = dict(cls="GEOMETRY", geometry=geometry(s, name), cell=list(cells[name]))
        elif j["mode"] == "source":
            # independent of the planar test: can the unmodified source planner bring the item to the empty front row?
            objs, cells = scene(j["kind"], j["n"])
            s, name, out = Shelf(objs, cells), objs[j["item"]]["id"], dict(cls="NO_PLAN", goals={})
            del s.e._object_hits                      # drop this study's wrapper: source checks only
            for goal in ((0, 1), (0, 4), (0, 0), (0, 5)):
                plan, info = s.A.query(s.e, name, goal)
                out["goals"][str(goal)] = info["azimuth"] if plan else None
                if plan:
                    out["cls"] = "MOVED"
                    break
            out["cell"] = list(cells[name])
        elif j["mode"] == "empty":
            o = inventory("nominal", 1)
            s = Shelf(o, {o[0]["id"]: tuple(j["cell"])})
            out = extract_target(s, o[0]["id"], key, all_grasps=True)
        elif j["mode"] == "layout":
            objs, cells = scene(j["kind"], j["n"], j.get("layout"))
            name = objs[j["item"]]["id"]
            s = Shelf(objs, cells, j.get("carry", "rule"))
            geo = geometry(s, name)
            out = extract_target(s, name, key)
            out.update(geometry=geo, cell=list(cells[name]), item=objs[j["item"]])
            if out["cls"] == "NO_PLAN":
                if not geo["rule_proof"]:
                    out["cls"] = "GEOM_BLOCKED"
                elif not geo["reach_proof"]:
                    out["cls"] = "REACH_BLOCKED"
                elif not geo["wrist_proof"]:
                    out["cls"] = "WRIST_BLOCKED"
        else:
            out = relocate(j, key)
        return dict(j, **out, cpu_total=round(time.process_time() - t0, 1))
    except Exception:
        return dict(j, cls="ERROR", error=traceback.format_exc()[-1500:])


def relocate(j, key):
    """n = 25: move the item at (5, 1) to (0, 4) with the source planner, return to q_ref, then extract."""
    from .extract import Shelf
    objs, cells = scene(j["kind"], 25)
    mover = next(k for k, c in cells.items() if c == (5, 1))
    s = Shelf(objs, cells)
    e, r = s.e, dict(mover=mover)
    others = {n: e.obj_pos(n) for n in e.obj_index if n != mover}
    plan, info = s.A.query(e, mover, (0, 4))
    r["relocation"] = dict(planned=plan is not None, **{k: v for k, v in info.items() if k != "tried"})
    how = "source planner"
    if plan is None:
        # diagnosis only: place it by hand so the second half of the claim can still be tested
        e.teleport(mover, (0, 4))
        how = "placed without the arm"
    else:
        e.run_plan(plan)
        home = e.plan_free_move(e.q_now(), s.q_ref)
        e.execute(e.segment_traj(dict(kind="joint", q=home)))
        r["relocation"].update(end=e.cell_of(mover), moved_mm=round(1000 * max(
            float(np.linalg.norm(e.obj_pos(n) - p)) for n, p in others.items()), 1))
    r["how"] = how
    name = objs[j["item"]]["id"]
    out = extract_target(s, name, key)
    out.update(r, geometry=geometry(s, name), cell=list(cells[name]))
    return out


def jobs(mode):
    if mode == "empty":
        return [dict(mode="empty", cell=[r, c], key=f"empty/r{r}c{c}") for r in range(6) for c in range(6)]
    if mode == "wide":
        return [dict(mode="layout", kind=k, n=len(layout), item=i, layout=layout, carry=carry, key=f"{tag}/{carry}/{k}/i{i:02d}")
                for tag, layout, carry, kinds in (("wide20", wide_aisle(20), "mesh", KINDS), ("wide20", wide_aisle(20), "rule", KINDS[:1]),
                                                  ("planar22", PLANAR22, "mesh", KINDS[:1]), ("closed21", CLOSED21, "mesh", KINDS[:1]),
                                                  ("open19", OPEN19, "mesh", KINDS[:1]))
                for k in kinds for i in range(len(layout))]
    if mode == "source":
        return [dict(mode="source", kind=k, n=20, item=i, key=f"{k}/n20/i{i:02d}") for k in KINDS for i in range(20)]
    if mode == "realhand":
        return [dict(j, carry="mesh") for j in jobs("geometry") if j["key"].count("/") == 2]
    if mode in ("layouts", "geometry"):
        two = [dict(mode=mode.removesuffix("s"), kind=k, n=n, item=i, key=f"{k}/n{n}/i{i:02d}")
               for k in KINDS for n in (20, 24, 25) for i in range(n)]
        return two if mode == "layouts" else two + [dict(j, mode="geometry") for j in jobs("wide")]
    out = []
    for k in KINDS:
        objs, cells = scene(k, 25)
        for i, o in enumerate(objs):
            if cells[o["id"]] in ((5, 0), (5, 2)):
                out.append(dict(mode="relocate", kind=k, n=25, item=i, key=f"reloc/{k}/i{i:02d}"))
    return out


def init(traces):
    global TRACES
    TRACES = traces


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["empty", "layouts", "relocate", "geometry", "source", "wide", "realhand"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    out = Path(a.out)
    done = {json.loads(x)["key"] for x in out.read_text().splitlines()} if out.exists() else set()
    todo = [j for j in jobs(a.mode) if j["key"] not in done and j["key"].startswith(a.only)]
    traces = out.parent / "traces"
    traces.mkdir(parents=True, exist_ok=True)
    os.nice(15)
    with get_context("spawn").Pool(min(a.workers, 8), init, (str(traces),), maxtasksperchild=20) as pool, out.open("a") as f:
        for k, r in enumerate(pool.imap_unordered(job, todo), 1):
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(k, len(todo), r["key"], r["cls"], r.get("cpu_total"), r.get("error", "")[-300:], flush=True)
