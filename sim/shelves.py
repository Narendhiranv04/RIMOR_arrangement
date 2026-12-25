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


def variation(cells, seed):
    """One shelf: friction factor, and per item (up, across, along, turn). along has a part shared by the whole shelf."""
    rng, v = np.random.default_rng((20261226, seed)), VARIES
    shared, n = rng.normal(0, v["shared_along"]), len(cells)
    along = shared + rng.normal(0, v["along"], n)
    rows = np.stack([rng.uniform(0, v["up"], n), rng.normal(0, v["across"], n), np.clip(along, -0.008, 0.008), rng.normal(0, v["turn"], n)], 1)
    return float(rng.uniform(*v["friction"])), {tuple(c): r for c, r in zip(cells, rows)}


class Rig:
    """One simulator for all shelves of a layout. Every use starts from a captured state and its friction."""

    def __init__(self, cells, kind):
        from .replay import make
        self.cells, self.kind = [tuple(c) for c in cells], kind
        self.s = make(self.cells, kind)
        self.friction = self.s.e.model.geom_friction.copy()

    def rub(self, factor):
        self.s.e.model.geom_friction[:] = self.friction
        self.s.e.model.geom_friction[:, 0] *= factor

    def load(self, order, paths, seed, shift=None):
        """(record, captured state or None)"""
        from .replay import capture, fingerprint, stock
        t0, (factor, hand) = time.process_time(), variation(self.cells, seed)
        for c, x in (shift or {}).items():
            hand[c] = hand[c] + [0, 0, x, 0]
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

    def run(self, target, steps, full, factor, moves, **more):
        """One request with the paths `steps`, from a captured state. Scored by sim.replay."""
        from .replay import run
        self.rub(factor)
        return run((self.cells, target, steps, None, self.kind), gaps=False, states=False, shelf=self.s, full=full, moves=moves, **more)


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


def start(cells, kind):
    global RIG
    RIG = Rig(cells, kind)


def work(job):
    order, paths, seed, shift, file = job
    rec, full = RIG.load(order, paths, seed, shift)
    if full is not None:
        np.save(file.with_suffix(".tmp.npy"), full)
        file.with_suffix(".tmp.npy").replace(file.with_suffix(".npy"))
    file.with_suffix(".tmp").write_text(json.dumps(rec))
    file.with_suffix(".tmp").replace(file)
    return rec


if __name__ == "__main__":
    from .replay import steps_of
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True)
    ap.add_argument("--inventory", default="nominal")
    ap.add_argument("--traces", type=Path, required=True)
    ap.add_argument("--tag", default="")
    ap.add_argument("--split", choices=SPLITS, default="practice")
    ap.add_argument("--n", type=int, required=True)
    ap.add_argument("--correct", type=Path, help="write a correction for the shelves in this folder to --out, on top of --shift, and stop")
    ap.add_argument("--shift", type=Path, help="JSON: cell -> metres along the approach")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    lay = json.load(open(a.layout))
    cells, order = [tuple(c) for c in lay["layout"]], [tuple(c) for c in lay["unload"]]
    paths = {c: steps_of(a.traces / f"{a.tag.replace('/', '_')}unload{n:02d}.npz")[0] for n, c in enumerate(order)}
    shift = {tuple(map(int, k.split(","))): v for k, v in json.loads(a.shift.read_text()).items()} if a.shift else None
    if a.correct:
        got = slide(cells, a.inventory, paths, [r for r in read(a.correct, "practice").values()][:a.n])
        a.out.write_text(json.dumps({"{},{}".format(*c): round((shift or {}).get(c, 0) - v[0], 5) for c, v in got.items()}))
        for c, v in got.items():
            print(c, "along, across, spread (mm)", [round(1000 * x, 1) for x in v[:3]], "of", v[3])
        raise SystemExit
    a.out.mkdir(parents=True, exist_ok=True)
    me = json.loads(json.dumps(dict(layout=lay["layout"], order=order, inventory=a.inventory, varies=VARIES, shift=a.shift and json.loads(a.shift.read_text()))))
    about = a.out / "about.json"
    assert not about.exists() or json.loads(about.read_text()) == me, "this folder holds shelves of another setup"
    about.write_text(json.dumps(me))
    jobs = [(order, paths, s, shift, f) for s in SPLITS[a.split][:a.n] if not (f := a.out / f"s{s:04d}.json").exists()]
    with get_context("spawn").Pool(a.workers, start, (cells, a.inventory)) as pool:
        for r in pool.imap_unordered(work, jobs):
            print(r["seed"], "ok" if r["ok"] else "FAIL", r.get("state"), "largest offset, mm", max(x["off_mm"] for x in r["items"]), r["failed"], r["cpu_s"], "s", flush=True)
