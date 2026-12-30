"""The removal relaxation (docs/removal.md) in sim.cover and sim.proof against its definition, on small worlds. NumPy and a C++ compiler only.

  python checks/test_removal.py          (about 20 s)

Checked: D by plain recursion; it never asks for more than moves with a destination do; removing an item never makes D larger; capacities by listing all sets of
cells; every proof is accepted and changed copies are refused."""
import copy
import itertools
import random
import sys
import tempfile
from functools import lru_cache
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim.cover import OUT, Cover, cells_of, decide, write_proof  # noqa: E402
from sim.proof import Rejected, bits, check, digest, read  # noqa: E402
from test_bound import CELL, least  # noqa: E402
from test_cover import lists, refuses  # noqa: E402


def world(seed):
    rnd, rows, ways = lists(seed)
    out = {a: us for a, b, us in rows if b == OUT}
    P = lambda t, s: any(not u & s & ~(1 << t) for u in out.get(t, ()))

    @lru_cache(None)
    def D(t, s, k):
        return P(t, s) or k > 0 and any(P(x, s) and D(t, s & ~(1 << x), k - 1) for x in cells_of(s) if x != t)

    def loads(s):
        while s:
            x = next((x for x in cells_of(s) if P(x, s)), None)
            if x is None:
                return False
            s &= ~(1 << x)
        return True
    def moves(k, a, b):
        """Any carry, but the hand has to come to a from the front and to leave b to the front: the assumption under which D is a lower limit."""
        if b == OUT:
            return ways(k, a, b)
        return [u & ~(1 << b) | v & ~(1 << a) for u in out.get(a, ()) for v in out.get(b, ())]
    return rnd, rows, ways, D, loads, moves


if __name__ == "__main__":
    asked = proofs = below = 0
    for seed in range(60):
        rnd, rows, ways, D, loads, moves = world(seed)
        M = Cover()
        M.ways(rows)
        M.gone()
        for _ in range(20):
            s = rnd.sample(CELL, rnd.randrange(2, 8))
            for t in s[:3]:
                for k in range(4):
                    got = M.within(t, bits(s), k)
                    assert got == D(t, bits(s), k), (seed, s, t, k)
                    if got and len(s) > 1:                                       # fewer items are never harder
                        assert D(t, bits(s) & ~(1 << next(c for c in s if c != t)), k)
                    asked += 1
                m = least(moves, {c: 0 for c in s}, t, 3)
                d = next((k for k in range(4) if D(t, bits(s), k)), 4)
                assert d <= m, "a plan with destinations that the relaxation does not have"
                below += d < m
        for k in (0, 1, 2, 3):
            works = lambda s: loads(bits(s)) and all(D(t, bits(s), k) for t in s)
            cap = max((m for m in range(1, len(CELL) + 1) if any(works(s) for s in itertools.combinations(CELL, m))), default=0)
            if cap:
                st, x, _ = decide(M, k, cap, seed=seed, first=seed % 2 == 0)
                assert st == "found" and x.bit_count() == cap and works(cells_of(x))
            known = {}
            assert decide(M, k, cap + 1, known, seed=seed, first=seed % 2 == 0)[0] == "none"
            with tempfile.TemporaryDirectory() as d:
                write_proof(M, k, cap + 1, known, f"{d}/p.json.gz", rounds=2, gone=True)
                p = read(f"{d}/p.json.gz")
            assert p["removal"] and all(b == OUT for a, b, B in p["blocks"])
            assert check(p, rows)["items"] == cap + 1
            proofs += 1

            def bad(change, kind=(Rejected, IndexError), routes=rows):
                q = copy.deepcopy(p)
                if change(q) is None:
                    q["digest"] = digest(q)
                    assert refuses(check, q, routes, kind=kind), change

            def fewer(q):                                                       # one cell less in a block: the lists hold a way around it
                b = rnd.choice(q["blocks"])
                if not b[2]:
                    return 0
                b[2] = b[2][1:]
            bad(fewer)
            bad(lambda q: q.update(items=cap))
            bad(lambda q: q["tree"].pop() and None)
            bad(lambda q: q["conflicts"].pop() and None if len(q["conflicts"]) > 1 else 0)
            bad(lambda q: q["blocks"].append([0, 1, [2]]), routes=None)         # a statement about a destination has no place here
            bad(lambda q: q["blocks"].append([0, OUT, [0]]), routes=None)
            bad(lambda q: q["blocks"].append([40, OUT, [0]]), routes=None)
            q = copy.deepcopy(p)
            del q["removal"]
            assert refuses(check, q, kind=Rejected), "the kind of proof is part of the hash"
            q = copy.deepcopy(p)
            q["rule"] = "another rule"
            assert refuses(check, q, kind=Rejected), "the rule is part of the hash"
    assert below, "the relaxation never differed from the real problem: nothing was tested"
    print("PASS %d questions, %d proofs with changed copies; the relaxation needs fewer moves %d times" % (asked, proofs, below))
