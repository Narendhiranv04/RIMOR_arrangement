"""Is there a layout of N identical items within K relocations, for continuous motion under the rules of docs/cover.md? With a proof file if there is none.

  python -m sim.moved --margin 0.005 --clear 0.003 --out grid/base                                      the arm's grid for the same clearances, once
  python -m sim.certify --moves 1 --items 21 20 --turn --grid grid/base --folder boxes --out r/x5       sizes from the largest down; needs up to 45 GB and hours

The grid says "yes" quickly, the certified boxes (sim.fine) confirm every "no". Status "none": proved under the rules, written to OUT_K_N.json.gz and checked by sim.proof.
"found": only a candidate that the boxes cannot exclude; it has to be planned (sim.realise, with --turn for sim.turned). "stopped": time is up; the same command goes on.
"""
import argparse
import os
import pickle
import time
from pathlib import Path

from . import boxes
from .cover import cells_of, decide, write_proof
from .fine import Fine, Layers
from .moved import cover
from .proof import check, read


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--moves", type=int, required=True)
    ap.add_argument("--items", type=int, nargs="+", required=True)
    ap.add_argument("--margin", type=float, default=0.005, help="least distance to items")
    ap.add_argument("--clear", type=float, default=0.003, help="least distance to the shelf")
    ap.add_argument("--turn", action="store_true", help="a relocated item may also be taken out, turned outside and put back")
    ap.add_argument("--hand", choices=boxes.WIDTH, default="planner", help="sim.boxes.bodies. empty: only the hand's way to an item and away from it counts; the item may be carried in any way")
    ap.add_argument("--removal", action="store_true", help="a relocated item disappears once the hand can get to it (docs/removal.md): a limit for every carry and every place it may go to. Implies --hand empty")
    ap.add_argument("--learn", nargs="*", default=[], help=".pkl files of the same boxes: their blocks for the way to the front are taken over")
    ap.add_argument("--grid", required=True, help="folder of sim.moved with the same clearances")
    ap.add_argument("--folder", default="boxes", help="stored box tables")
    ap.add_argument("--level", type=float, nargs=3, default=(3.75, 128, 2), metavar=("MM", "STEPS", "EXTRA"))
    ap.add_argument("--depth", type=int, default=6, help="how often a box may be halved")
    ap.add_argument("--all", action="store_true", help="every failing item of a proposed layout gives a conflict, not only the one farthest back")
    ap.add_argument("--seconds", type=float, default=14000)
    ap.add_argument("--out", required=True, help="start of the file names")
    a = ap.parse_args()
    if a.removal:
        a.hand = "empty"
    mm, steps, extra = a.level
    fine = Fine(boxes.bodies(a.hand), mm / 1000, int(steps), a.margin, a.folder, int(extra), clear=a.clear, depth=a.depth)
    layers = Layers([fine], front=a.turn or a.hand == "empty")
    M = cover(a.grid, a.margin)
    M.outer(layers)
    M.gone(a.removal)
    conflicts, last = {}, [time.time()]
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    rule = f"{1000 * a.margin:g} mm to items, {1000 * a.clear:g} mm to the shelf, {'relocated items disappear' if a.removal else 'item carried in any way' if a.hand == 'empty' else 'turning outside allowed' if a.turn else 'inside only'}, hand: {a.hand}, continuous motion, boxes {mm:g} mm, {int(steps)} steps, up to {a.depth} halvings"

    for f in a.learn:
        with open(f, "rb") as g:
            old, _, no = pickle.load(g)
        same = lambda r: (r.split(", ")[:2], r.split("hand: ")[1])
        if same(old) != same(rule):
            raise SystemExit(f"{f} belongs to other boxes: {old}")
        for (x, y), blocks in no.items():
            for b in blocks if y == 36 else ():
                M.learn(x, y, b)

    def store(file):
        with open(f"{file}.tmp", "wb") as f:
            pickle.dump((rule, conflicts, M.lists()), f)
        os.replace(f"{file}.tmp", file)
        if a.depth:
            fine.keep()
        last[0] = time.time()
    for n in a.items:
        file = f"{a.out}_{a.moves}_{n}.pkl"
        if os.path.exists(file):
            with open(file, "rb") as f:
                old, more, no = pickle.load(f)
            if old != rule:
                raise SystemExit(f"{file} belongs to other rules: {old}")
            conflicts.update(more)
            for (x, y), blocks in no.items():
                for b in blocks:
                    M.learn(x, y, b)

        def say(*what, **k):
            print(*what, **k)
            if time.time() - last[0] > 1800:
                store(file)
        status, x, facts = decide(M, a.moves, n, conflicts, seconds=a.seconds, log=say, every=20, first=not a.all)
        store(file)
        print(f"K {a.moves} N {n}: {status}", cells_of(x) if x else "", facts, flush=True)
        if status != "none":
            break
        proof = f"{a.out}_{a.moves}_{n}.json.gz"
        write_proof(M, a.moves, n, conflicts, proof, about=dict(rule=rule, model="docs/removal.md" if a.removal else "docs/cover.md"), gone=a.removal)
        print(proof, "accepted:", check(read(proof)), flush=True)


if __name__ == "__main__":
    main()
