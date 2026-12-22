"""Small impartial scorer for the front-extraction corridor task. Python 3.10+, no packages.

Run with no arguments to test the scorer. To score a solver output, run
python checks/corridor.py RESULT.json --items 20
Only checks a claimed upper bound. Never reads simulator records as evidence.
"""
import argparse
import json
from collections import deque
from itertools import combinations
from pathlib import Path


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def visible(occupied, cell, width):
    """Straight lane or an adjacent lane with one turn at the source row."""
    row, column = divmod(cell, width)
    for lane in (column, column - 1, column + 1):
        if 0 <= lane < width:
            depth = row + int(lane != column)
            if all(i * width + lane not in occupied for i in range(depth)):
                return True
    return False


def successors(state, target, width):
    empty = set(range(width**2)) - state
    for src in sorted(state - {target}):
        if visible(state, src, width):
            other = state - {src}
            for dst in sorted(empty):
                if visible(other, dst, width):
                    yield src, dst, other | {dst}


def shortest(cells, target, width):
    """Exhaustive oracle for one fixed query on a small shelf."""
    start = frozenset(cells)
    require(target in start, "target absent")
    seen, pending = {start}, deque([(start, [])])
    while pending:
        state, path = pending.popleft()
        if visible(state, target, width):
            return path
        for src, dst, child in successors(state, target, width):
            if child not in seen:
                pending.append((child, path + [[src, dst]]))
                seen.add(child)
    return None


def score(result, n, width=6):
    """IDs are indices into cells. A plan lists [actor ID, destination cell]."""
    require(type(result) is dict and result.get("model") == "front-extraction-v1", "wrong model")
    require(1 <= n <= width**2, "invalid inventory size")
    cells = result.get("cells")
    require(type(cells) is list and len(cells) == n, "wrong inventory")
    legal = set(range(width**2))
    require(all(type(c) is int and c in legal for c in cells), "bad storage cell")
    require(len(set(cells)) == n, "duplicate cell")
    order = result.get("load")
    require(type(order) is list and all(type(i) is int for i in order)
            and sorted(order) == list(range(n)), "load must permute item IDs")
    placed = set()
    for i in order:
        require(visible(placed, cells[i], width), f"cannot insert item {i}")
        placed.add(cells[i])
    plans = result.get("plans")
    require(type(plans) is list and len(plans) == n, "one plan per item required")
    for target, plan in enumerate(plans):
        pos = list(cells)
        require(type(plan) is list, f"bad plan for target {target}")
        for step in plan:
            require(type(step) is list and len(step) == 2 and
                    all(type(x) is int for x in step), "bad action")
            actor, dst = step
            require(0 <= actor < n and actor != target, "illegal actor")
            require(dst in legal and dst not in pos, "illegal destination")
            src = pos[actor]
            require(visible(set(pos), src, width), "cannot pick")
            require(visible(set(pos) - {src}, dst, width), "cannot park")
            pos[actor] = dst
        require(visible(set(pos), pos[target], width), f"target {target} still blocked")
    # A clear lane is a complete extraction to the exterior in this toy.
    return max(map(len, plans))


def self_test():
    w = 3
    available = sorted(set(range(w*w)))
    count = 0
    for n in range(1, len(available)+1):
        for cells in combinations(available, n):
            state = frozenset(cells)
            direct = {c for c in cells if visible(state, c, w)}
            for t in cells:
                path = shortest(cells, t, w)
                require((path == []) == (t in direct), "wrong zero-cost answer")
                if path is not None:
                    s = state
                    for src, dst in path:
                        s = next(y for a, b, y in successors(s, t, w)
                                 if (a, b) == (src, dst))
                    require(visible(s, t, w), "path did not deliver")
                count += 1
    require(count == 2304, "unexpected case count")
    # Front row full. Clearing one lane opens a route, but the lifted
    # blocker needs a reachable destination that does not reblock it.
    cells = [0, 1, 2, 4, 7]
    require(visible(set(cells) - {0}, 7, 3), "single deletion must suffice")
    require(len(shortest(cells, 7, 3)) == 2, "parking counterexample failed")
    sample = {"model": "front-extraction-v1", "cells": [0, 1], "load": [0, 1], "plans": [[], []]}
    require(score(sample, 2) == 0, "replay failure")
    parked = {"model": "front-extraction-v1", "cells": [0,1,3],
              "load": [2,0,1], "plans": [[],[],[[0,2]]]}
    require(score(parked,3,3)==1, "legal parking failed")
    for invalid in ({"cells": [0,0]}, {"cells": [0,36]}, {"plans": [[]]},
                    {"plans": [[[0,1]],[]]}, {"load": [0,0]}, {"plans": [[[1,0]],[]]}):
        try:
            score({**sample, **invalid}, 2)
        except ValueError:
            continue
        raise AssertionError("invalid witness accepted")
    print(f"PASS {count} fixed-layout toy queries, two-move regression, witness checks")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", nargs="?", type=Path)
    parser.add_argument("--items", type=int, default=20)
    args = parser.parse_args()
    if args.result is None:
        self_test()
    else:
        U = score(json.loads(args.result.read_text(encoding="utf-8")), args.items)
        print(f"front-extraction-v1 | n={args.items} | all targets served | witnessed U={U}")
