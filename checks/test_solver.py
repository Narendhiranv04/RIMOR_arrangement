"""Cross-check the solver against the unchanged scorer's oracle and against brute force.

  python checks/test_solver.py          (about 20 s)
"""
import sys
from collections import Counter
from itertools import combinations
from math import inf
from pathlib import Path

sys.path[:0] = [str(Path(__file__).parent), str(Path(__file__).parents[1] / "solver")]
import corridor as ref
from front_extraction import Shelf, aisle, cost, evaluate, solve, zero_capacity


def loadable(cells, w):
    """Forward search over insertion orders with the scorer's test, not greedy peeling."""
    seen, stack = set(), [frozenset()]
    while stack:
        s = stack.pop()
        if len(s) == len(cells):
            return True
        for c in set(cells) - s:
            if ref.visible(s, c, w) and s | {c} not in seen:
                seen.add(s | {c})
                stack.append(s | {c})
    return False


def small_exact():
    shelf, pairs, table = Shelf(3), 0, {}
    # Loadability never excludes a layout in this model; asserted so the fact stays visible.
    for n in range(1, 10):
        best = inf
        for cells in combinations(range(9), n):
            worst = 0
            for t in cells:
                a = ref.shortest(cells, t, 3)
                b, complete = shelf.retrieve(cells, t)
                assert complete and (a is None) == (b is None)
                assert a is None or len(a) == len(b), (cells, t, a, b)
                worst = max(worst, inf if a is None else len(a))
                pairs += 1
            assert loadable(cells, 3) and shelf.loading(cells) is not None
            best = min(best, worst)
        low, found = solve(shelf, n, max_k=8)
        assert low <= best and (found is None) == (best == inf)
        if found:
            assert ref.score(found, n, 3) == cost(found)[0] == best
        table[n] = best
    assert pairs == 2304
    print("3x3: 2304 distances agree; solver attains exact K* by n =", table)


def capacity_by_rows(w):
    """Independent exact count of K=0 layouts by size. State: columns occupied in earlier rows."""
    states = Counter({(0, 0): 1})
    for _ in range(w):
        nxt = Counter()
        for (above, n), ways in states.items():
            for row in range(1 << w):
                closed = above | row
                ok = all(not row >> c & 1 or not above >> c & 1
                         or (c > 0 and not closed >> (c - 1) & 1)
                         or (c < w - 1 and not closed >> (c + 1) & 1) for c in range(w))
                if ok:
                    nxt[closed, n + row.bit_count()] += ways
        states = nxt
    sizes = Counter()
    for (_, n), ways in states.items():
        sizes[n] += ways
    return sizes


def wide_visible(occ, cell, w, lane, overhang):
    """Literal cell-by-cell reading of the wide-lane rule used only in the ablation."""
    r, c = divmod(cell, w)
    for left in range(-lane, w + 1):
        cols = range(left, left + lane)
        real = [x for x in cols if 0 <= x < w]
        if not real or (len(real) < lane and not overhang):
            continue
        near = min(abs(x - c) for x in cols if 0 <= x < w)
        if near <= 1 and all(i * w + x not in occ for x in real for i in range(r + near)):
            return True
    return False


def ablation_rule():
    for lane, overhang in ((1, False), (2, True), (2, False), (3, True), (3, False)):
        shelf, w, best = Shelf(4, lane, overhang), 4, 0
        for mask in range(1 << 16):
            occ = {c for c in range(16) if mask >> c & 1}
            front = shelf.profile(occ)
            views = [wide_visible(occ, c, w, lane, overhang) for c in sorted(occ)]
            assert views == [shelf.direct(front, c) for c in sorted(occ)]
            if all(views):
                best = max(best, len(occ))
        assert best == zero_capacity(shelf)[0]
        print(f"4x4 lane={lane} overhang={overhang}: capacity {best} agrees on 65536 layouts")


def replay_wide(result, lane, overhang, w=6):
    """Score an ablation witness with the literal rule. Mirrors the scorer's checks."""
    see = lambda occ, cell: wide_visible(occ, cell, w, lane, overhang)
    placed = set()
    for i in result["load"]:
        assert see(placed, result["cells"][i])
        placed.add(result["cells"][i])
    assert len(placed) == len(result["cells"]) == len(result["plans"]) == len(result["load"])
    for target, plan in enumerate(result["plans"]):
        pos = list(result["cells"])
        for actor, dst in plan:
            assert actor != target and dst not in pos and see(set(pos), pos[actor])
            assert see(set(pos) - {pos[actor]}, dst)
            pos[actor] = dst
        assert see(set(pos), pos[target])
    return max(map(len, result["plans"]))


def ablation_witnesses():
    low, found = solve(Shelf(6, 2, True), 20)
    assert low == 1 == replay_wide(found, 2, True)
    # Found by the reviewer's local search, back row first. Upper bound only.
    rows = "##.##. #..##. ##.##. #...## ##..#. #...##".split()[::-1]
    cells = [r * 6 + c for r in range(6) for c in range(6) if rows[r][c] == "#"]
    strict = Shelf(6, 2, False)
    found = evaluate(strict, cells, 3)
    assert len(cells) == 20 > zero_capacity(strict)[0] == 14
    assert replay_wide(found, 2, False) == 3
    print("6x6 two-column lane, n=20: K*=1 with overhang, 1<=K*<=3 without; witnesses replay")


if __name__ == "__main__":
    small_exact()
    sizes = capacity_by_rows(6)
    assert max(sizes) == zero_capacity(Shelf())[0] == 24
    print("6x6: independent row count of K=0 layouts,", {n: sizes[n] for n in (20, 23, 24, 25)})
    for n, target in ((20, 0), (25, 1)):
        low, found = solve(Shelf(), n)
        assert low == target == ref.score(found, n) == ref.score(evaluate(Shelf(), aisle(n)), n)
    print("6x6: K* = 0 at n=20 and 1 at n=25; aisle baseline attains both")
    ablation_rule()
    ablation_witnesses()
