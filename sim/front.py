"""Which front poses of the arm tables join the ready pose and the handoff by a joint-space move.

  python -m sim.front --tables tables

Front nodes are grouped into connected regions of the empty shelf. A region counts as joined when the planner's own
RRT finds a move for one of several poses in it. A region that is not joined is undecided, not proved cut off.
"""
import argparse
import os
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from . import identity
from .arm import CELLS
from .extract import Shelf
from .reach import load
from .scenes import inventory


def job(a):
    k, folder, tries, margin, made = a
    if identity.kept(Path(folder) / f"front{k:02d}.npz", made):
        return k, "kept"
    R = load(folder, margin=margin, only=[k], flat=False)
    d, n = R.t[0], None
    where = np.searchsorted(d["first"], np.arange(d["first"][-1]), side="right") - 1
    front = np.flatnonzero(R.goal[where]).astype(np.int32)
    rng, s = np.random.default_rng(k), Shelf(inventory("nominal", 1), {"i00": (5, 5)}, carry="mesh")
    e, res = s.e, {}
    e._focus(0)
    g = next(g for g in s.grasps("i00") if g["azimuth_deg"] == d["az"] and g["grasp_level"] == str(d["level"]))
    pg = np.array(g["position"])
    e._check_width = g["open_width"]
    for name, place, opened in (("into", np.zeros_like(d["hand"]), R.goal), ("outof", np.zeros_like(d["hand"]), R.goal & R.carry_open)):
        left, good, regions = front[opened[where[front]].astype(bool)], np.zeros(d["first"][-1], bool), []
        none = np.zeros(len(opened), np.uint8)
        while len(left):
            # the region of one node: nodes whose flood, with that node as the only goal, succeeds
            seed = rng.choice(left)
            want = np.zeros(d["first"][-1], np.uint8)
            want[seed] = 1
            goal = none.copy(); goal[where[seed]] = 1
            c = R.flood(d, left, 0, place, opened, goal, want=want)[0]
            region = left[c]
            ok = False
            for q in d["q"][rng.permutation(region)[:tries]].astype(float):
                if name == "outof":
                    s.carried = 0, g["R"].T @ (e.obj_pos("i00") - pg), g["R"].T.copy()
                path, _ = s.free(s.q_ref, q) if name == "into" else s.free(q, s.q_off)
                s.carried = None
                if path is not None:
                    ok = True
                    break
            good[region] = ok
            regions.append((len(region), ok))
            left = left[~c]
        res[name] = good
        res[name + "_regions"] = regions
    identity.savez(Path(folder) / f"front{k:02d}.npz", made, into=res["into"], outof=res["outof"])
    return k, d["az"], str(d["level"]), res["into_regions"], res["outof_regions"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tables", required=True)
    ap.add_argument("--tries", type=int, default=6)
    ap.add_argument("--threads", type=int, default=min(8, identity.CORES), help="processes, one thread each")
    a = ap.parse_args()
    identity.threads(a.threads)
    t, src = identity.read(a.tables)["table"], identity.source("front")
    os.nice(15)
    with get_context("spawn").Pool(min(a.threads, 32)) as pool:
        for r in pool.imap_unordered(job, [(k, a.tables, a.tries, t["margin"], dict(source=src, table=t["files"][f"t{k:02d}.npz"], tries=a.tries))
                                           for k in range(32)]):
            print(*r, flush=True)
    identity.record(a.tables, "front")
