"""The searches of sim.bound and sim.joint against plain enumeration on small random models. NumPy and a C++ compiler only.

  python checks/test_bound.py          (about 1 min)
"""
import itertools
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.bound import CERT, LEARN, LOAD, Bound, cells_of  # noqa: E402
from sim.joint import Joint, envelope, only, stairs  # noqa: E402

FULL, OUT = (1 << 36) - 1, 36
bits = lambda cells: sum(1 << c for c in cells)
code = lambda w, c: sum(1 << c + 36 * j for j in range(w + 1))


def least(ways, at, t, k):
    """Fewest relocations by breadth-first search over whole shelves. at: {cell: class}. ways(class, cell, to) -> sets that must be clear. k + 1: more."""
    can = lambda s, a, b: any(not u & sum(code(w % 3, c) for c, w in s if c != a) for u in ways(dict(s)[a], a, b))
    level, seen = {frozenset(at.items())}, set()
    for n in range(k + 1):
        if any(can(s, t, OUT) for s in level):
            return n
        seen |= level
        level = {s - {(a, w)} | {(b, w)} for s in level for a, w in s if a != t for b in CELL if b not in dict(s) and can(s, a, b)} - seen
    return k + 1


def loadable(ways, at):
    at = dict(at)
    while at:
        t = next((t for t in at if any(not u & sum(code(w % 3, c) for c, w in at.items() if c != t) for u in ways(at[t], t, OUT))), None)
        if t is None:
            return False
        del at[t]
    return True


CELL = [0, 1, 2, 6, 7, 8, 12, 13]                          # the cells the small models use


def model(rnd, classes, tight=(0, 1, 1, 2, 2, 3)):
    """Random ways. Cells 0-2 are the front. A wider or less handy class gets ways of its own, so classes are not ordered."""
    rows = []
    for k in classes:
        for a in CELL:
            for b in [*CELL, OUT]:
                if a == b or rnd.random() < 0.25:
                    continue
                us = []
                for _ in range(rnd.randrange(1, 3)):
                    others = [c for c in CELL if c not in (a, b)]
                    u = 0
                    for c in rnd.sample(others, min(len(others), rnd.choice(tight))):
                        u |= sum(1 << c + 36 * j for j in range(rnd.randrange(3) if len(classes) > 1 else 0, 3 if len(classes) > 1 else 1))
                    us.append(u | (sum(1 << b + 36 * j for j in range(3 if len(classes) > 1 else 1)) if b < 36 else 0))
                rows.append((k, a, b, us))
    return rows


def main():
    rnd = random.Random(5)
    # 1. one class: all feasible sets of every size, and the capacity, for each way of searching
    tried = yes = 0
    for trial in range(25):
        rows = model(rnd, [0])
        table = {(a, b): us for _, a, b, us in rows}
        ways, M = lambda k, a, b: table.get((a, b), ()), Bound([(a, b, us) for _, a, b, us in rows])
        for K in (0, 1, 2, 3):
            good = {n: [] for n in range(1, 9)}
            for n in good:
                for s in itertools.combinations(CELL, n):
                    at = {c: 0 for c in s}
                    need, left = M.least(bits(s), K)
                    want = {t: least(ways, at, t, K) for t in s} if n < 6 or trial < 6 else None
                    assert want is None or all(need[t] == want[t] for t in s), (s, K, want, need)
                    assert (left == 0) == loadable(ways, at)
                    tried += want is not None
                    if left == 0 and all(need[t] <= K for t in s):
                        good[n].append(bits(s))
            yes += sum(map(len, good.values()))
            top = max((n for n in good if good[n]), default=0)
            for n in range(1, 9):
                M.fresh()
                runs = [M.cores(K, n, among=bits(CELL), threads=2, keep=999, **kw) for kw in ({}, dict(memory=3), dict(memory=500), dict(hand=False, memory=500), dict(pack=False), dict(tries=3))]
                runs += [M.search(K, n, order=CELL, flags=f, threads=2, keep=999) for f in (LOAD, LOAD | CERT, LOAD | CERT | LEARN)]
                for r in runs:
                    assert sorted(r["layouts"]) == sorted(good[n]) and r["status"] == ("all" if good[n] else "none"), (trial, K, n, r, good[n])
            M.fresh()
            assert M.capacity(K, order=CELL, threads=2, log=None)["capacity"] == top
    print(f"one class: 25 models, K = 0 to 3: {tried} shelves agree with a plain search, {yes} feasible sets found by all nine searches")
    # 2. several classes: which cell sets can hold a given mix, and the decision for the mix
    done = found = alone = 0
    for trial in range(14):
        rows = model(rnd, range(6), (1, 2, 3, 3) if trial % 2 else (2, 3, 4))
        table = {(k, a, b): us for k, a, b, us in rows}
        ways, J = lambda k, a, b: table.get((k, a, b), ()), Joint(rows)
        env = {(a, b): us for a, b, us in envelope(rows)}
        for K, n in ((0, 4), (0, 5), (1, 5), (1, 6), (2, 5)):
            kinds, any_ = [rnd.randrange(6) for _ in range(n)], False
            sets, want = [bits(s) for s in itertools.combinations(CELL, n)], []
            for s in map(cells_of, sets):
                ok = False
                for p in set(itertools.permutations(kinds)):
                    at = dict(zip(s, p))
                    need, stuck, _ = J.least(p, s, K)
                    if done < 4000:
                        assert all(need[t] == least(ways, at, t, K) for t in s) and (stuck == 0) == loadable(ways, at)
                        done += 1
                    if not stuck and max(need[t] for t in s) <= K:
                        ok = True
                        plain = {c: 0 for c in s}                              # the same cells with envelope items are feasible (S6)
                        assert all(least(lambda k, a, b: env.get((a, b), ()), plain, t, K) <= K for t in s)
                want.append(ok)
                any_ |= ok
            v, cells, _ = J.assign(kinds, sets, K, threads=2, stop=False)
            assert [x == 1 for x in v] == want and (cells is not None) == any_, (trial, K, v, want)
            if cells:
                need, stuck, _ = J.least(kinds, cells, K)
                assert not stuck and max(need) <= K and len(set(cells)) == n
            J.B.fresh()
            status, cells, how = J.decide(kinds, K, threads=2)
            assert status == ("found" if any_ else "none"), (status, any_, how)
            found += any_
            alone += not any_ and how["by"] == "assignment"
            # the same mix with one item after the other added: the largest size that some arrangement serves
            most = 0
            for m in range(1, n + 1):
                if any(not J.least(p, s, K)[1] and max(J.least(p, s, K)[0][list(s)]) <= K for s in itertools.combinations(CELL, m) for p in set(itertools.permutations(kinds[:m]))):
                    most = m
            r = stairs(J, kinds, [K], evals=50, seeds=1, threads=1, log=lambda *a, **k: None)
            assert (r[0]["least"], r[0]["most"]) == (most, most) if most else not r, (r, most)
            # with an envelope for the classes at hand: never a looser limit, the same answers
            Own = Joint(only(rows, set(kinds)))
            r = stairs(Own, kinds, [K], evals=50, seeds=1, threads=1, log=lambda *a, **k: None)
            assert (r[0]["least"], r[0]["most"]) == (most, most) if most else not r, (r, most)
    print(f"six classes: 70 mixes, {done} shelves agree with a plain search, {found} mixes can be served, {alone} fail although the envelope does not, every decision and largest size equal")
    assert found > 5 and alone > 5
    print("PASS bounds")


if __name__ == "__main__":
    main()
