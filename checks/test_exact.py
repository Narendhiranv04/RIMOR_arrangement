"""The compiled two-move search and the route lists against plain references on random toy geometry. Not evidence about the robot.

  python checks/test_exact.py          (NumPy and a C++ compiler; about 30 s)
"""
import itertools
import random
import sys
from collections import Counter
from pathlib import Path
from types import ModuleType

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.exact import Moves, bits, cells_of, joint  # noqa: E402

if "sim.reach" not in sys.modules:                       # sim.routes needs only these names from it
    fake = ModuleType("sim.reach")
    fake.CELLS, fake.BIT = [divmod(i, 6) for i in range(36)], [1 << i for i in range(36)]
    fake.GX = fake.NODE = fake.TAU = fake.load = None
    arm = ModuleType("sim.arm")
    arm.AX = arm.AY = arm.NPHI = None
    sys.modules.update({"sim.reach": fake, "sim.arm": arm})
from sim.routes import routes, smallest  # noqa: E402


def geometry(rnd, n, most=3):
    """{(cell, cell or 36): [sets that must be empty]} on the first n cells."""
    return {(a, b): [bits(rnd.sample([c for c in range(n) if c != a], rnd.randint(0, most))) | (1 << b if b < n else 0) for _ in range(rnd.randint(0, 2))]
            for a in range(n) for b in [*range(n), 36] if a != b}


def way(G, a, b, others):
    return any(not u & others & ~(1 << a) for u in G.get((a, b), []))


def reference(G, n, t, s, moves):
    """Breadth first over whole states, no pruning."""
    level = {s}
    for k in range(moves + 1):
        if any(way(G, t, 36, x & ~(1 << t)) for x in level):
            return k
        level = {x & ~(1 << a) | 1 << b for x in level for a in cells_of(x) if a != t for b in range(n) if not x >> b & 1 and way(G, a, b, x)}


def loadable(G, s):
    left = s
    while out := [t for t in cells_of(left) if way(G, t, 36, left)]:
        left &= ~(1 << out[0])
    return not left


def main():
    rnd, seen = random.Random(0), Counter()
    # 1. every single layout: compiled answer = reference, and the reported empty cells really suffice
    import ctypes as C
    for _ in range(300):
        G = geometry(rnd, 6)
        M = Moves([(a, b, us) for (a, b), us in G.items()])
        for m in range(1, 6):
            for c in itertools.combinations(range(6), m):
                s = bits(c)
                assert (M.stuck(s) == 0) == loadable(G, s)
                for t in c:
                    want, need = reference(G, 6, t, s, 2), C.c_uint64()
                    got = M.L.least(M.m, t, C.c_uint64(s), 2, C.byref(need))
                    assert got == (-1 if want is None else want), (G, c, t, want, got)
                    if got >= 0:
                        full = 63 & ~need.value | 1 << t
                        assert not need.value & s and reference(G, 6, t, full, 2) is not None, "the returned set of empty cells does not suffice"
                    seen[want] += 1
    print("PASS", sum(seen.values()), "single requests", dict(seen))
    # 2. all layouts of a size: compiled search = enumeration, for one and several threads
    total = 0
    for i in range(120):
        n, G = 9, geometry(rnd, 9, 2)
        M = Moves([(a, b, us) for (a, b), us in G.items()])
        for k in (0, 1, 2):
            for items in (4, 6):
                want = {bits(c) for c in itertools.combinations(range(n), items) if loadable(G, bits(c)) and all(reference(G, n, t, bits(c), k) is not None for t in c)}
                r, _ = M.search(k, items, threads=1 + i % 3, depth=i % 4, keep=100000)
                assert set(r["layouts"]) == want and r["found"] == len(want) and r["status"] == ("all" if want else "none"), (k, items, len(want), r)
                total += len(want)
    print("PASS 720 exhaustive searches,", total, "layouts, equal to enumeration")
    # 2b. stopping at the layout limit and going on, again and again, gives the same list; impossible arguments are refused
    stops = 0
    for i in range(60):
        n, G = 9, geometry(rnd, 9, 2)
        M = Moves([(a, b, us) for (a, b), us in G.items()])
        want, before, skip = set(M.search(1, 4, keep=100000)[0]["layouts"]), None, None
        for keep in range(1, 2000):
            r, done = M.search(1, 4, threads=2, depth=2, keep=keep, skip=skip)
            before, skip = joint(r, before), done
            if before["status"] != "stopped":
                break
            stops += 1
        assert set(before["layouts"]) == want and before["status"] == ("all" if want else "none")
        assert all(s.bit_count() == 2 for s in M.search(2, 2, depth=5)[0]["layouts"])
    for bad in (dict(items=0), dict(items=4, keep=0)):
        try:
            M.search(1, **bad)
            raise AssertionError("accepted")
        except ValueError:
            pass
    print("PASS 60 searches interrupted", stops, "times")
    # 3. the route lists: complete and smallest, for hidden random monotone questions
    for _ in range(3000):
        n = rnd.randint(1, 10)
        hidden = smallest([bits(rnd.sample(range(n), rnd.randint(0, min(n, 5)))) for _ in range(rnd.randint(0, 6))])
        got, _ = routes(lambda o: any(not u & o for u in hidden), (1 << n) - 1)
        assert sorted(got) == sorted(hidden), (hidden, got)
    print("PASS 3000 route lists recovered exactly")


if __name__ == "__main__":
    main()
