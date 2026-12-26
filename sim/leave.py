"""Other ways from the front opening to the handoff, for paths that exist. Everything up to the opening stays as it was.

  python -m sim.leave --setup S.json --policies policy.json --only alone-all --shelves shelves/mixed0 --out leave/mixed0

The stored paths carry the item out by 3 to 6 cm and then turn the hand down in a joint-space move that ignores the front plane once the
item has been outside. A tall item then swings back over the front strip. Two repairs, each planned once per target from the state that a
practice shelf has at the end of the straight way out, with the item as it really sits in the hand:

  clear   go straight on until the item could turn about the hand in any direction without reaching the front plane, then turn
  turn    go straight on only until the margin is there, then plan the turn with the front plane as a wall for the item

`margin` covers what the item moves in the hand afterwards. A path is written as a policy with the same targets, so both are scored by
sim.trials on the same shelves as the original. A target without a new way out keeps its old path and is counted as such.
"""
import argparse
import json
import os
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

MARGINS = 0.015, 0.010, 0.006
W = {}


def begin(setup, shelves):
    from .shelves import Rig
    from .quick import install
    W.update(setup=setup, shelves=shelves, rig=Rig(setup["layout"], setup["inventory"]))
    install(W["rig"].s)


def onward(s, name, q, metres, step=0.005):
    """Joint path that carries the hand straight towards the robot side by `metres` at most, as far as the arm can. (path, metres reached)"""
    e = s.e
    d = e.ik_data
    d.qpos[e.qadr] = q
    import mujoco
    mujoco.mj_kinematics(e.model, d)
    p, R = d.site_xpos[e.site_id].copy(), d.site_xmat[e.site_id].reshape(3, 3).copy()
    if metres <= 0:
        return [], 0.0
    e._focus(e.obj_id(name))
    s.carried = W["held"]
    try:
        qs, ps, _ = s.chain(q, [p, p - [metres, 0, 0]], R, step)
    finally:
        s.carried = None
    return qs[1:], float(p[0] - ps[-1][0])


def job(j):
    """(target, how, new last part of the path or None, record)"""
    from .extract import FRONT, extent_x
    from .replay import steps_of
    target, how, file, seed = j
    t0, rig, rec = time.process_time(), W["rig"], W["shelves"][seed]
    s, steps = rig.s, steps_of(file)
    e, last = s.e, steps[-1]
    assert last[-1][0] == "carry_out"
    s.outside = None
    rig.run(target, steps[:-1] + [last[:-1]], rec["full"], rec["friction"], W["setup"]["moves"])
    name = f"i{rig.cells.index(tuple(target)):02d}"
    o, b, R = s.objs[name], e.data.body(name), e.data.site_xmat[e.site_id].reshape(3, 3).copy()
    W["held"] = e.obj_id(name), s._relative(name), R.T @ b.xmat.reshape(3, 3)
    q, x, inner = e.q_now().copy(), e.obj_pos(name)[0], extent_x(o, b.xpos, b.xmat.reshape(3, 3))
    size = o["size"] * (2 ** 0.5 if o["shape"] == "box" else 1)
    reach = float(np.hypot(o["height"] / 2 + abs(s._relative(name)[0]), size)) + float(np.linalg.norm(s._relative(name)[1:]))   # farthest point of the item from the hand
    out = dict(target=target, how=how, seed=seed, held=bool(np.linalg.norm(s._relative(name)[1:]) < 0.03 and abs(s._relative(name)[0]) < o["height"] / 2), reach_mm=round(1000 * reach, 1), path=None)
    if out["held"]:
        for m in MARGINS:
            more, went = onward(s, name, q, (x - FRONT + reach + m) if how == "clear" else (inner - FRONT + m + 0.002))
            enough = went >= ((x - FRONT + reach + m) if how == "clear" else inner - FRONT + m) - 1e-6
            out.update(margin=m, further_mm=round(1000 * went, 1), enough=bool(enough))
            if not enough:
                continue
            s.carried, e._check_width = W["held"], None
            s.outside = m if how == "turn" else None
            try:
                for k in range(6):
                    home, why = s.free(more[-1] if more else q, s.q_off, k)
                    if home is not None:
                        break
            finally:
                s.carried, s.outside = None, None
            out["why"] = why
            if home is not None:
                was = dict(last)
                out["path"] = steps[:-1] + [last[:-2] + [("lift_carry", np.vstack([was["lift_carry"], *more])), ("carry_out", np.array(home))]]
                break
    return dict(out, cpu_s=round(time.process_time() - t0, 1))


if __name__ == "__main__":
    from .shelves import read
    from .trials import paths_in, setup_of, store
    ap = argparse.ArgumentParser()
    ap.add_argument("--setup", required=True)
    ap.add_argument("--policies", type=Path, required=True)
    ap.add_argument("--only", required=True, help="the policy to change")
    ap.add_argument("--shelves", type=Path, required=True)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2], help="practice shelves to plan from; the next one is used if an item was not held")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    S, shelves = setup_of(a.setup), read(a.shelves, "practice")
    old = {t: c for _, t, c in paths_in(json.loads(a.policies.read_text())["policies"][a.only])[0]}
    a.out.mkdir(parents=True, exist_ok=True)
    P, log, todo = {"old": old}, [], [(t, how, c["file"], a.seeds[0]) for how in ("clear", "turn") for t, c in old.items()]
    with get_context("spawn").Pool(a.workers, begin, (S, shelves)) as pool:
        for k in range(len(a.seeds)):
            again = []
            for r in pool.imap_unordered(job, todo):
                t, how, steps = tuple(r["target"]), r["how"], r.pop("path")
                if steps:
                    f = a.out / f"r{t[0]}c{t[1]}_{how}.npz"
                    about = store(f, steps, dict(r, name=how))
                    P.setdefault(how, {})[t] = dict(name=f"{how}", path=about["path"], file=str(f), transfers=about["transfers"])
                elif k + 1 < len(a.seeds):
                    again.append((t, how, old[t]["file"], a.seeds[k + 1]))
                log.append(r)
                print(r, flush=True)
            todo = again
    kept = {how: sorted("{},{}".format(*t) for t in old if t not in P.get(how, {})) for how in ("clear", "turn")}
    P = {n: {"{},{}".format(*t): dict(name=c["name"], path=c["path"], file=c["file"], transfers=c["transfers"]) for t, c in sorted({**old, **p}.items())} for n, p in P.items()}
    (a.out / "policy.json").write_text(json.dumps(dict(policies=P, setup=S["id"], kept_old=kept, log=log), indent=1))
    print("kept the old way out:", kept, "CPU s", round(sum(r["cpu_s"] for r in log)))
