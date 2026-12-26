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
import hashlib
import json
import os
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

FORMAT = 2                                              # 2: exact friction, pose and friction spread apart
SPLITS = dict(practice=range(0, 100), dev=range(100, 1000), test=range(1000, 2000))
VARIES = dict(shared_along=0.0015, along=0.002, across=0.0005, up=0.001, turn=np.radians(2), friction=(0.8, 1.2))   # metres and radians; see variation()


def variation(cells, seed, scale=1.0, rub=None):
    """One shelf: friction factor, and per item (up, across, along, turn). along has a part shared by the whole shelf. scale: pose errors times
    this. rub: spread of the friction times this, the same as scale if not given. Draw k belongs to item k, wherever that item stands."""
    wide = scale if rub is None else rub
    rng, v = np.random.default_rng((20261226, seed)), {k: x if k == "friction" else scale * x for k, x in VARIES.items()}
    shared, n = rng.normal(0, v["shared_along"]), len(cells)
    along = shared + rng.normal(0, v["along"], n)
    rows = np.stack([rng.uniform(0, v["up"], n), rng.normal(0, v["across"], n), np.clip(along, -0.008 * scale, 0.008 * scale), rng.normal(0, v["turn"], n)], 1)
    mu = float(rng.uniform(*v["friction"]))
    return mu if wide == 1 else 1 + wide * (mu - 1), {tuple(c): r for c, r in zip(cells, rows)}


class Rig:
    """One simulator for all shelves of a layout. Every use starts from a captured state and its friction."""

    def __init__(self, cells, kind, scale=1.0, rub=None):
        from .replay import make
        self.cells, self.kind, self.scale, self.wide = [tuple(c) for c in cells], kind, scale, rub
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
        t0, (factor, hand) = time.process_time(), variation(self.cells, seed, self.scale, self.wide)
        for c, x in (shift or {}).items():
            hand[c] = hand[c] + [0, 0, x, 0]
        for c, x in (self.square(paths) if square else {}).items():
            hand[c] = hand[c] + [0, 0, 0, x]
        self.rub(factor)
        rows = stock(self.cells, order, None, None, {}, True, self.kind, shelf=self.s, hand=hand, paths=paths)
        ok, e = len(rows) == len(self.cells) and all(r["ok"] for r in rows), self.s.e
        rec = dict(seed=seed, ok=ok, friction=factor, items=rows, failed=None if ok else [rows[-1]["cell"], {k: v for k, v in rows[-1].items() if k != "cell"}])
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


def stand(state, friction, policy):
    """The identity of a stocked shelf: its state, its exact friction, and the disturbance policy with everything else in about.json."""
    return hashlib.sha256(json.dumps([state, float(friction).hex(), policy], sort_keys=True).encode()).hexdigest()[:16]


def read(folder, split=None):
    """seed -> record, with the state under `full` where the loading succeeded and the identity under `stand`. Fails on a state that is not
    the recorded one, and on shelves of the first format, whose friction was rounded after loading."""
    from .replay import fingerprint
    out, about = {}, Path(folder) / "about.json"
    policy = json.loads(about.read_text()) if about.exists() else None
    if policy is None or policy.get("format") != FORMAT:
        raise ValueError(f"{folder} holds shelves of another format; read them with the code they were made with (commit ad218fa)")
    for f in sorted(Path(folder).glob("s*.json")):
        r = json.loads(f.read_text())
        if split is None or r["seed"] in SPLITS[split]:
            r["full"] = np.load(f.with_suffix(".npy")) if r["ok"] else None
            assert not r["ok"] or fingerprint(r["full"]) == r["state"], f
            r["stand"] = stand(r["state"], r["friction"], policy) if r["ok"] else None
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


def start(cells, kind, scale, rub):
    global RIG
    RIG = Rig(cells, kind, scale, rub)


def work(job):
    order, paths, seed, shift, square, file = job
    rec, full = RIG.load(order, paths, seed, shift, square)
    if full is not None:
        np.save(file.with_suffix(".tmp.npy"), full)
        file.with_suffix(".tmp.npy").replace(file.with_suffix(".npy"))
    file.with_suffix(".tmp").write_text(json.dumps(rec))
    file.with_suffix(".tmp").replace(file)
    return rec


def fill(cells, inventory, order, paths, seeds, out, workers, shift=None, square=True, scale=1.0, rub=None, run=None, **more):
    """Stock one shelf per seed that is not there yet. Returns the new records. A folder holds one kind of shelf only. run: a function that does the
    jobs with workers that are there already."""
    from .identity import source
    from .trials import path_hash
    key = lambda c: "{},{}".format(*c)
    out.mkdir(parents=True, exist_ok=True)
    me = json.loads(json.dumps(dict(format=FORMAT, code=source("load"), varies=VARIES, scale=scale, rub=scale if rub is None else rub, layout=cells, order=order, inventory=inventory,
                                    square=square, shift={key(c): v for c, v in (shift or {}).items()}, paths={key(c): path_hash([p]) for c, p in sorted(paths.items())}, **more)))
    about = out / "about.json"
    assert not about.exists() or json.loads(about.read_text()) == me, "this folder holds shelves of another setup"
    about.write_text(json.dumps(me))
    jobs, got = [(order, paths, s, shift, square, f) for s in seeds if not (f := out / f"s{s:04d}.json").exists()], []
    pool = None if run or not jobs else get_context("spawn").Pool(min(workers, len(jobs)), start, (cells, inventory, scale, rub))
    try:
        for r in (run or (pool and pool.imap_unordered) or map)(work, jobs):
            got.append(r)
            print(r["seed"], "ok" if r["ok"] else "FAIL", r.get("state"), "largest offset, mm", max(x["off_mm"] for x in r["items"]), r["failed"], r["cpu_s"], "s", flush=True)
    finally:
        if pool:
            pool.terminate()
    return got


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
    ap.add_argument("--scale", type=float, default=1.0, help="all pose errors times this")
    ap.add_argument("--rub", type=float, help="spread of the friction times this; the same as --scale if not given")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    lay = json.load(open(a.layout))
    if a.draws:
        rig, all_ = Rig(lay["layout"], a.inventory), [d for v in json.loads(a.draws.read_text()).values() for d in v["draws"]][:a.n]
        assert len(all_) == a.n
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / "about.json").write_text(json.dumps(dict(format=FORMAT, layout=lay["layout"], inventory=a.inventory, draws=hashlib.sha256(a.draws.read_bytes()).hexdigest()[:16])))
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
    swapped = {k: path_hash(steps_of(f)) for k, f in swap.items()}
    fill(cells, a.inventory, order, paths, SPLITS[a.split][:a.n], a.out, a.workers, shift, a.square, a.scale, a.rub, swap=swapped)
