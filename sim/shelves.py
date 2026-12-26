"""Shelves stocked by executing the loading paths with a different disturbance each time. The full simulator state is kept.

  python -m sim.shelves --layout L.json --inventory nominal --traces T --tag e1/ --split practice --out shelves/nominal

Every item starts in the hand just outside the opening and is set down by the arm, one after the other, as in sim.replay --load.
What varies (VARIES below) is how the items sit in the hand and the friction. No hardware was measured, so these are assumed sizes: the
results describe this population only. The largest part of the placement error is not random at all: an item slides 5 to 10 mm along the
fingers while it is gripped and carried, the same way each time.

Splits use separate seeds: practice for making and choosing paths, dev for decisions about the method, test for the final numbers only.
A loading that fails is kept as a failure. --shift applies a fixed correction (cell -> metres along the approach) found on practice shelves.
"""
import argparse
import json
import os
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

SPLITS = dict(practice=range(0, 100), dev=range(100, 1000), test=range(1000, 2000))
VARIES = dict(shared_along=0.0015, along=0.002, across=0.0005, up=0.001, turn=np.radians(2), friction=(0.8, 1.2))   # metres and radians; see variation()


def variation(cells, seed, scale=1.0):
    """One shelf: friction factor, and per item (up, across, along, turn). along has a part shared by the whole shelf. scale: all sizes times this."""
    rng, v = np.random.default_rng((20261226, seed)), {k: x if k == "friction" else scale * x for k, x in VARIES.items()}
    shared, n = rng.normal(0, v["shared_along"]), len(cells)
    along = shared + rng.normal(0, v["along"], n)
    rows = np.stack([rng.uniform(0, v["up"], n), rng.normal(0, v["across"], n), np.clip(along, -0.008 * scale, 0.008 * scale), rng.normal(0, v["turn"], n)], 1)
    rub = float(rng.uniform(*v["friction"]))
    return rub if scale == 1 else 1 + scale * (rub - 1), {tuple(c): r for c, r in zip(cells, rows)}


class Rig:
    """One simulator for all shelves of a layout. Every use starts from a captured state and its friction."""

    def __init__(self, cells, kind, scale=1.0):
        from .replay import make
        self.cells, self.kind, self.scale = [tuple(c) for c in cells], kind, scale
        self.s = make(self.cells, kind)
        self.friction = self.s.e.model.geom_friction.copy()

    def rub(self, factor):
        self.s.e.model.geom_friction[:] = self.friction
        self.s.e.model.geom_friction[:, 0] *= factor

    def square(self, paths):
        """cell -> turn (rad) that puts a box with its flat sides against the fingers. Held across its corners, as the archived loading does
        when the hand comes in at an angle, a box slowly turns until its sides are flat, moves by up to 2 cm, or drops."""
        import mujoco
        e, out = self.s.e, {}
        for k, c in enumerate(self.cells):
            if self.s.objs[f"i{k:02d}"]["shape"] == "box":
                d = mujoco.MjData(e.model)
                d.qpos[e.qadr] = dict(paths[c])["reach"][-1]
                mujoco.mj_kinematics(e.model, d)
                R = d.site_xmat[e.site_id].reshape(3, 3)
                out[c] = float((np.arctan2(R[1, 2], R[0, 2]) + np.pi / 4) % (np.pi / 2) - np.pi / 4)
        return out

    def load(self, order, paths, seed, shift=None, square=False):
        """(record, captured state or None)"""
        from .replay import capture, fingerprint, stock
        t0, (factor, hand) = time.process_time(), variation(self.cells, seed, self.scale)
        for c, x in (shift or {}).items():
            hand[c] = hand[c] + [0, 0, x, 0]
        for c, x in (self.square(paths) if square else {}).items():
            hand[c] = hand[c] + [0, 0, 0, x]
        self.rub(factor)
        rows = stock(self.cells, order, None, None, {}, True, self.kind, shelf=self.s, hand=hand, paths=paths)
        ok, e = len(rows) == len(self.cells) and all(r["ok"] for r in rows), self.s.e
        rec = dict(seed=seed, ok=ok, friction=round(factor, 4), items=rows, failed=None if ok else [rows[-1]["cell"], {k: v for k, v in rows[-1].items() if k != "cell"}])
        full = None
        if ok:
            e.wait(500)
            full = capture(e)
            rec.update(state=fingerprint(full), tilt=round(max(float(np.degrees(np.arccos(min(1, e.data.body(n).xmat[8])))) for n in self.s.objs), 3))
        return dict(rec, cpu_s=round(time.process_time() - t0, 1)), full

    def run(self, target, steps, full, factor, moves, gaps=False, **more):
        """One request with the paths `steps`, from a captured state. Scored by sim.replay."""
        from .replay import run
        self.rub(factor)
        return run((self.cells, target, steps, None, self.kind), gaps=gaps, states=False, shelf=self.s, full=full, moves=moves, **more)


def put(rig, xy):
    """(record, state) of a shelf that no arm stocked: every item upright and at rest at the given place, as in sim.robust."""
    import mujoco
    from .replay import capture, fingerprint
    e = rig.s.e
    e.reset()
    rig.rub(1.0)
    for k, c in enumerate(rig.cells):
        a = e.obj_qadr[e.obj_id(f"i{k:02d}")]
        e.data.qpos[a:a + 2] = xy["{},{}".format(*c)]
    e.data.qvel[:] = 0
    mujoco.mj_forward(e.model, e.data)
    full = capture(e)
    return dict(ok=True, friction=1.0, items=[], failed=None, state=fingerprint(full), cpu_s=0), full


def read(folder, split=None):
    """seed -> record, with the state under `full` where the loading succeeded. Fails on a state that is not the recorded one."""
    from .replay import fingerprint
    out = {}
    for f in sorted(Path(folder).glob("s*.json")):
        r = json.loads(f.read_text())
        if split is None or r["seed"] in SPLITS[split]:
            r["full"] = np.load(f.with_suffix(".npy")) if r["ok"] else None
            assert not r["ok"] or fingerprint(r["full"]) == r["state"], f
            out[r["seed"]] = r
    return out


def slide(cells, kind, paths, shelves):
    """cell -> how far (m) the item landed beyond its cell along the approach, median over stocked shelves; and the same across it."""
    import mujoco
    rig = Rig(cells, kind)
    e, out = rig.s.e, {}
    for c in rig.cells:
        d = mujoco.MjData(e.model)
        d.qpos[e.qadr] = dict(paths[c])["reach"][-1]
        mujoco.mj_kinematics(e.model, d)
        a = d.site_xmat[e.site_id].reshape(3, 3)[:2, 2]
        a = a / np.linalg.norm(a)
        off = np.array([np.array(x["xy"]) - e.cell_xy(c) for r in shelves for x in r["items"] if tuple(x["cell"]) == c and x["ok"]]).reshape(-1, 2)
        out[c] = [round(float(np.median(v)), 5) if len(off) else 0.0 for v in (off @ a, off @ [-a[1], a[0]])] + [round(float(np.std(off @ a)), 5) if len(off) else 0.0, len(off)]
    return out


RIG = None


def start(cells, kind, scale):
    global RIG
    RIG = Rig(cells, kind, scale)


def work(job):
    order, paths, seed, shift, square, file = job
    rec, full = RIG.load(order, paths, seed, shift, square)
    if full is not None:
        np.save(file.with_suffix(".tmp.npy"), full)
        file.with_suffix(".tmp.npy").replace(file.with_suffix(".npy"))
    file.with_suffix(".tmp").write_text(json.dumps(rec))
    file.with_suffix(".tmp").replace(file)
    return rec


if __name__ == "__main__":
    from .replay import steps_of
    from .trials import path_hash
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True)
    ap.add_argument("--inventory", default="nominal")
    ap.add_argument("--traces", type=Path)
    ap.add_argument("--tag", default="")
    ap.add_argument("--split", choices=SPLITS, default="practice")
    ap.add_argument("--n", type=int, required=True)
    ap.add_argument("--correct", type=Path, help="write a correction for the shelves in this folder to --out, on top of --shift, and stop")
    ap.add_argument("--shift", type=Path, help="JSON: cell -> metres along the approach")
    ap.add_argument("--swap", type=Path, help="JSON: cell -> file of another path for that loading step, whose last part is followed backwards")
    ap.add_argument("--draws", type=Path, help="no loading: place the items as in these draws of sim.robust, numbered from the start of the split")
    ap.add_argument("--square", action="store_true", help="hand boxes over with their flat sides against the fingers")
    ap.add_argument("--scale", type=float, default=1.0, help="all disturbances times this")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    lay = json.load(open(a.layout))
    if a.draws:
        rig, all_ = Rig(lay["layout"], a.inventory), [d for v in json.loads(a.draws.read_text()).values() for d in v["draws"]][:a.n]
        assert len(all_) == a.n
        a.out.mkdir(parents=True, exist_ok=True)
        for s, d in zip(SPLITS[a.split], all_):
            rec, full = put(rig, d)
            np.save(a.out / f"s{s:04d}.npy", full)
            (a.out / f"s{s:04d}.json").write_text(json.dumps(dict(rec, seed=s)))
        raise SystemExit
    cells, order = [tuple(c) for c in lay["layout"]], [tuple(c) for c in lay["unload"]]
    paths = {c: steps_of(a.traces / f"{a.tag.replace('/', '_')}unload{n:02d}.npz")[0] for n, c in enumerate(order)}
    swap = json.loads(a.swap.read_text()) if a.swap else {}
    paths.update({tuple(map(int, k.split(","))): steps_of(f)[-1] for k, f in swap.items()})
    shift = {tuple(map(int, k.split(","))): v for k, v in json.loads(a.shift.read_text()).items()} if a.shift else None
    if a.correct:
        got = slide(cells, a.inventory, paths, [r for r in read(a.correct, "practice").values()][:a.n])
        a.out.write_text(json.dumps({"{},{}".format(*c): round((shift or {}).get(c, 0) - v[0], 5) for c, v in got.items()}))
        for c, v in got.items():
            print(c, "along, across, spread (mm)", [round(1000 * x, 1) for x in v[:3]], "of", v[3])
        raise SystemExit
    a.out.mkdir(parents=True, exist_ok=True)
    me = json.loads(json.dumps(dict(layout=lay["layout"], order=order, inventory=a.inventory, varies=VARIES, shift=a.shift and json.loads(a.shift.read_text()), **(dict(square=True) if a.square else {}), **(dict(scale=a.scale) if a.scale != 1 else {}),
                              **(dict(swap={k: path_hash(steps_of(f)) for k, f in swap.items()}) if swap else {}))))
    about = a.out / "about.json"
    assert not about.exists() or json.loads(about.read_text()) == me, "this folder holds shelves of another setup"
    about.write_text(json.dumps(me))
    jobs = [(order, paths, s, shift, a.square, f) for s in SPLITS[a.split][:a.n] if not (f := a.out / f"s{s:04d}.json").exists()]
    with get_context("spawn").Pool(a.workers, start, (cells, a.inventory, a.scale)) as pool:
        for r in pool.imap_unordered(work, jobs):
            print(r["seed"], "ok" if r["ok"] else "FAIL", r.get("state"), "largest offset, mm", max(x["off_mm"] for x in r["items"]), r["failed"], r["cpu_s"], "s", flush=True)
