"""Fewest relocations with item classes, and route lists over three obstacle classes, against plain references on toy geometry.
Not evidence about the robot.

  python checks/test_mixed.py          (NumPy and a C++ compiler; about 30 s)
"""
import itertools
import random
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.mixed import Moves, closed, code, kind, routes, smallest, width  # noqa: E402

N = 5


def ways(rnd, a, b):
    """Random routes as {cell: widest class allowed, -1 for empty}. Kept as plain dictionaries for the reference."""
    out = []
    for _ in range(rnd.randint(0, 2)):
        u = {c: rnd.choice((-1, -1, 0, 1)) for c in rnd.sample([c for c in range(N) if c != a], rnd.randint(0, 3))}
        if b < 36:
            u[b] = -1
        out.append(u)
    return out


def encode(u):
    return sum(sum(1 << c + 36 * j for j in range(m + 1, 3)) for c, m in u.items())


def can(G, at, a, b):
    """at: {cell: class}. The item at a carries its class along."""
    return any(all(c not in at or c == a or at[c] % 3 <= m for c, m in u.items()) for u in G[at[a], a, b])


def reference(G, at, t, k):
    """Breadth first over whole states, no pruning. Items keep their class."""
    level = {frozenset(at.items())}
    for n in range(k + 1):
        if any(can(G, dict(s), t, 36) for s in level):
            return n
        new = set()
        for s in level:
            x = dict(s)
            for a in x:
                for b in range(N):
                    if a != t and b not in x and can(G, x, a, b):
                        new.add(frozenset({**{c: v for c, v in x.items() if c != a}, b: x[a]}.items()))
        level = new


def main():
    rnd, seen = random.Random(0), Counter()
    for _ in range(400):
        G = {(k, a, b): ways(rnd, a, b) for k in range(6) for a in range(N) for b in [*range(N), 36] if a != b}
        M = Moves([(*k, [encode(u) for u in us]) for k, us in G.items()])
        for _ in range(12):
            at = {c: rnd.randrange(6) for c in rnd.sample(range(N), rnd.randint(1, N - 1))}
            full = [at.get(c, -1) for c in range(36)]
            need, stuck, order = M.all(full, 3)
            for t in at:
                want = reference(G, at, t, 3)
                got, plan = M.least(full, t, 3)
                assert got == want and need[t] == (4 if want is None else want), (at, t, want, got)
                x = dict(at)
                for a, b in plan:                                          # the plan is legal, and the item serves it from its new cell
                    assert can(G, x, a, b) and a != t and b not in x
                    x[b] = x.pop(a)
                assert got is None or can(G, x, t, 36)
                seen[want] += 1
            left = dict(at)
            for c in order:
                assert can(G, left, c, 36)
                del left[c]
            assert len(left) == stuck and not any(can(G, left, c, 36) for c in left)
    print("PASS", sum(seen.values()), "requests", dict(seen))
    assert min(seen[k] for k in (0, 1, 2, 3, None)) > 20
    # a thinner item is never harder to pass
    for _ in range(300):
        us = [encode(u) for u in ways(rnd, 0, 36)]
        o = [code(rnd.randrange(3), c) if rnd.random() < 0.7 else 0 for c in range(1, N)]
        for thin in itertools.product((0, 1), repeat=N - 1):
            less = [x & (1 << 72) - 1 if t else x for x, t in zip(o, thin)]
            assert not any(not u & sum(o) for u in us) or any(not u & sum(less) for u in us)
    # route lists: complete and smallest for hidden random questions
    for _ in range(1500):
        n = rnd.randint(1, 8)
        hidden = smallest([encode({c: rnd.choice((-1, 0, 1)) for c in rnd.sample(range(n), rnd.randint(0, min(n, 5)))}) for _ in range(rnd.randint(0, 6))])

        def works(o):
            assert o == closed(o)
            return any(not u & o for u in hidden)
        got, _ = routes(works, sum(code(2, c) for c in range(n)))
        assert sorted(got) == sorted(hidden), (hidden, got)
    print("PASS 1500 route lists recovered exactly")
    box, thin, mid = dict(shape="box", size=0.0136, height=0.1), dict(shape="cylinder", size=0.0165, height=0.12), dict(shape="cylinder", size=0.0186, height=0.115)
    assert (width(box), width(thin), width(mid)) == (2, 0, 1) and (kind(box), kind(thin), kind(mid)) == (2, 3, 1)
    print("PASS classes")


if __name__ == "__main__":
    main()
