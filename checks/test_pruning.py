"""The relocation search against a plain breadth-first reference without any pruning, on random toy geometry.

  python checks/test_pruning.py          (standard library and NumPy only; about 20 s; not evidence about the robot)

Six cells exist. Each move (cell to cell, or out) has up to two routes, each needing some cells empty. The cases include
repeated moves of one item, vacated cells that are used again, and items that can be moved but cannot leave.
"""
import itertools
import random
import sys
from collections import Counter
from pathlib import Path
from types import ModuleType

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
reach = ModuleType("sim.reach")
reach.CELLS = [divmod(i, 6) for i in range(36)]
reach.BIT = BIT = [1 << i for i in range(36)]
reach.bits = lambda cells: sum(BIT[k] for k in cells)
reach.load = lambda *a, **k: TOY
sys.modules["sim.reach"] = reach
from sim.onemove import Judge, cells_of  # noqa: E402

N, TOY = 6, None


class Toy:
    relaxed = False

    def __init__(self, rnd):
        self.need = {(a, b): [reach.bits(rnd.sample([c for c in range(N) if c != a], rnd.randint(0, 3))) | (BIT[b] if b < N else 0)
                              for _ in range(rnd.randint(0, 2))] for a in range(N) for b in range(N + 1) if a != b}

    def way(self, a, b, others):
        return any(not u & others & ~BIT[a] for u in self.need.get((a, b), []))

    def goes(self, t, others, shift):
        return self.way(t, N, others) or shift and any(self.way(t, b, others) for b in range(N) if b != t and not others >> b & 1)

    def direct(self, t, others, shift=False):
        keep = others & ~BIT[t]
        if self.goes(t, keep, shift):
            return True, 0
        for c in range(N):                                                     # a smallest set that still blocks
            if keep >> c & 1 and not self.goes(t, keep & ~BIT[c], shift):
                keep &= ~BIT[c]
        return False, keep

    def parks(self, a, b, others):
        return b < N and self.way(a, b, others)


def reference(toy, t, s, moves):
    level = {s}
    for k in range(moves + 1):
        if any(toy.way(t, N, x & ~BIT[t]) for x in level):
            return k
        level = {x & ~BIT[a] | BIT[b] for x in level for a in cells_of(x) if a != t for b in range(N)
                 if not x >> b & 1 and toy.way(a, b, x & ~BIT[a])}


def run(movable=None):
    global TOY
    seen = Counter()
    for seed in range(400):
        TOY = Toy(random.Random(seed))
        j = Judge(None, 0.005, 2)
        if movable:
            j.movable = lambda o, s, j=j: movable(j, o, s)
        for m in (2, 3, 4, 5):
            for c in itertools.combinations(range(N), m):
                for t in c:
                    seen[reference(TOY, t, reach.bits(c), 2), j.least(t, reach.bits(c))] += 1
    return seen


if __name__ == "__main__":
    good, free = run(), run(lambda j, o, s: True)                              # the filter in use, and no filter
    old = run(lambda j, o, s: j.R.direct(o, s)[0])                             # before: only items that can leave may be moved
    assert all(a == b for a, b in good) and good == free, (good, free)
    missed = sum(n for (a, b), n in old.items() if a != b)
    assert missed, "the toy no longer shows the fault"
    print(f"PASS {sum(good.values())} queries equal the reference; the earlier filter misses {missed} of {good[2, 2]} two-move answers")
