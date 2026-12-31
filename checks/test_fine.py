"""The box tables behind "no motion" (sim.fine) against the planner's own collision checks at random states between the grid points. Needs the simulator.

  python checks/test_fine.py STEP_MM STEPS EXTRA [--folder data/fine] [--places 400] [--tables all] [--seed 0] [--depth 0] [--cuts 0]

At a random hand position and random joint-7 angles, sim.arm lists every posture of the arm that the planner accepts, and for each the cells whose item it would
be too close to. The box around such a state must be open, and a cell that shuts the box must be among the cells that are too close. One exception refutes the
tables. States that are accepted although everything is close to the limit are the interesting ones: how many lie within 2 mm of a limit is counted.
--depth D --cuts M: also tests M boxes of each table that a search with this depth shut under items: at accepted states inside such a box at least one of the
cells named by the cut must be too close. The same for M statements about an item that stands exactly at a cell centre."""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import boxes  # noqa: E402
from sim.fine import Fine  # noqa: E402
from sim.moved import Moved  # noqa: E402



def refused(x, y, clear):
    """Rule II of docs/cover.md: the carried item stands beyond the opening or too close to the back wall. sim.arm looks only at the arm, the hand and the shelf boards."""
    return x + boxes.R0 > boxes.FRONT and abs(y) > boxes.WIDE - boxes.R0 or x + boxes.R0 > boxes.BACK - clear


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("step", type=float)
    ap.add_argument("steps", type=int)
    ap.add_argument("extra", type=int)
    ap.add_argument("--folder", default="data/fine")
    ap.add_argument("--places", type=int, default=400)
    ap.add_argument("--tables", default="all")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--margin", type=float, default=0.005, help="least distance to items")
    ap.add_argument("--clear", type=float, default=0.003, help="least distance to the shelf")
    ap.add_argument("--hand", choices=boxes.WIDTH, default="planner", help="as in sim.certify")
    ap.add_argument("--depth", type=int, default=0)
    ap.add_argument("--cuts", type=int, default=0)
    ap.add_argument("--stop", type=float, default=0, help="mm, as in sim.certify: statements about an item are then tested anywhere in this square")
    ap.add_argument("--ends", type=int, default=0, help="as in sim.certify")
    a = ap.parse_args()
    B = boxes.bodies(a.hand)                                                             # before Moved, which changes the clearance for this process
    A, total, tight, past = Moved(clear=a.clear, hand=a.hand), np.zeros(5, np.int64), np.zeros(4, np.int64), np.zeros(2, np.int64)
    lo, hi = map(int, a.tables.split("-")) if a.tables != "all" else (0, len(B["grasps"]) - 1)
    held = a.hand != "empty"
    rng, one = np.random.default_rng([a.seed, 5]), np.uint64(1)
    for k in range(lo, hi + 1):
        F, g = Fine(B, a.step / 1000, a.steps, a.margin, a.folder, a.extra, [k], depth=a.depth, clear=a.clear, stop=a.stop / 1000, ends=a.ends), A.grasps[k % 32]
        lift = A.s.TS.CARRY_LIFT if k < 32 else 0
        z, zi = g["position"][2] + lift, A.e.obj_pos("i00")[2] + lift
        n = np.zeros(5, np.int64)
        for _ in range(a.places):
            x, y, nf = rng.uniform(0.1505, 0.6635), rng.uniform(-0.3515, 0.3465), int(rng.integers(50, 200))
            key, _, mask, hand = A.pose(np.array([x, y, z]), g["R"], nphi=nf, margin=a.margin, item=(x, y, zi) if held else None)
            if held and refused(x, y, a.clear) or not len(key):
                continue
            q7 = -np.pi + 2 * np.pi * (key >> 3) / nf
            near = np.zeros(1, np.uint64)
            for c, (cx, cy) in enumerate(boxes.XY):
                if held and np.hypot(cx - x, cy - y) < 2 * boxes.R0 + a.margin:
                    near |= one << np.uint64(c)
            place, step, inside = F.boxes(np.full(len(key), x), np.full(len(key), y), q7)
            assert inside.all()
            b = F.blocked(0, place, step)
            shut, wrong = b >> np.uint64(63) & one, (b & ~(one << np.uint64(63))) & ~(mask | np.uint64(hand) | near)
            missed = (mask | np.uint64(hand) | near) & ~b
            n += [1, len(key), int(shut.sum()), int((wrong != 0).sum()), int((missed != 0).sum())]
        total += n
        m, r = np.zeros(4, np.int64), F.results(0) if a.cuts else None
        rows = np.flatnonzero(r["kind"] == 0) if a.cuts else np.zeros(0, int)
        centre = r["box"][rows] >= len(F.X) * len(F.Y) * a.steps if a.cuts else rows
        pick = [rng.choice(v, min(a.cuts, len(v)), replace=False) for v in (rows[~centre.astype(bool)], rows[centre.astype(bool)]) if len(v)]
        for i in np.concatenate(pick) if pick else []:
            place, s = divmod(int(r["box"][i]), a.steps)
            spot = place - len(F.X) * len(F.Y)                                     # from 0 on: the item exactly at the centre of this cell
            x, y = boxes.XY[spot] + rng.uniform(-1, 1, 2) * a.stop / 1000 if spot >= 0 else (F.X[place // len(F.Y)] + rng.uniform(-0.5, 0.5) * F.step, F.Y[place % len(F.Y)] + rng.uniform(-0.5, 0.5) * F.step)
            nf = int(rng.integers(900, 1500))
            key, _, mask, hand = A.pose(np.array([x, y, z]), g["R"], nphi=nf, margin=a.margin, item=(x, y, zi) if held else None)
            q7 = -np.pi + 2 * np.pi * (key >> 3) / nf
            here = np.abs((q7 - (-np.pi + 2 * np.pi * s / a.steps) + np.pi) % (2 * np.pi) - np.pi) <= np.pi / a.steps
            near = np.uint64(sum(1 << c for c, (cx, cy) in enumerate(boxes.XY) if held and np.hypot(cx - x, cy - y) < 2 * boxes.R0 + a.margin))
            ok = (mask[here] | np.uint64(hand) | near) & r["cells"][i] != 0
            if held and refused(x, y, a.clear):                                             # such a state is not allowed, whatever the arm does: the cut may rest on that
                past += [here.sum(), (~ok).sum()]
                continue
            m += [1, here.any(), here.sum(), (~ok).sum()]
        tight += m
        if a.cuts:
            print(k, "cuts %d, with accepted states %d, states %d, none of the named cells too close %d" % tuple(m), flush=True)
        print(k, "places %d, accepted states %d, in a shut box %d, cell shut wrongly %d, blocked in truth but open here %d" % tuple(n), flush=True)
    print("all: places %d, accepted states %d, in a shut box %d, cell shut wrongly %d, blocked in truth but open here %d" % tuple(total))
    if a.cuts:
        print("all: cuts %d, with accepted states %d, states %d, none of the named cells too close %d" % tuple(tight))
        print("left out, item beyond the opening or the back limit: states %d, of these none of the named cells too close %d" % tuple(past))
    good = total[1] and not total[2] and not total[3] and not tight[3]
    print("PASS" if good else "FAIL")
    sys.exit(not good)
