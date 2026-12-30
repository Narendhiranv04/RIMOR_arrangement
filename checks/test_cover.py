"""Geometry on demand (sim.cover), its proofs (sim.proof) and the records behind the results, against plain enumeration and with things broken on purpose.
NumPy and a C++ compiler only.

  python checks/test_cover.py          (about 1 min)
"""
import copy
import itertools
import json
import random
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim.bound import Bound  # noqa: E402
from sim.cover import ALL, OUT, Cover, cells_of, decide, write_proof  # noqa: E402
from sim.exact import Moves  # noqa: E402
from sim.mixed import parts  # noqa: E402
from sim.proof import Rejected, bits, check, digest, read  # noqa: E402
from sim.summary import evidence, tried  # noqa: E402
from test_bound import CELL, least, loadable, model  # noqa: E402


def refuses(f, *a, kind=ValueError):
    try:
        f(*a)
    except kind:
        return True
    return False


def lists(seed):
    """A small random world in two forms: route lists of one class, and ways(class, a, b) for plain enumeration."""
    rnd = random.Random(seed)
    rows = [(a, b, us) for k, a, b, us in model(rnd, [0])]
    return rnd, rows, lambda k, a, b, w={(a, b): us for a, b, us in rows}: w.get((a, b), [])


def small_models(n):
    """Fewest relocations, capacities, proofs; removing an item never makes the others harder."""
    shelves = proofs = 0
    for seed in range(n):
        rnd, rows, ways = lists(seed)
        M, X = Cover(), Moves(rows)
        M.ways(rows)
        for _ in range(12):
            s = rnd.sample(CELL, rnd.randrange(2, 7))
            at = {c: 0 for c in s}
            assert (not M.stuck(bits(s))) == loadable(ways, at)
            for t in s[:3]:
                want = least(ways, at, t, 3)
                got = next((k for k in range(4) if M.within(t, bits(s), k)), 4)
                assert got == want, (seed, s, t, got, want)
                assert X.least(t, bits(s), 2) == (want if want < 3 else None)
                rest = [c for c in s if c != t]
                fewer = least(ways, {c: 0 for c in s if c != rest[0]}, t, 3)
                assert fewer <= want
                shelves += 1
        for k in (0, 1, 2):
            works = lambda s: loadable(ways, {c: 0 for c in s}) and all(least(ways, {c: 0 for c in s}, t, k) <= k for t in s)
            cap = max((m for m in range(1, len(CELL) + 1) if any(works(s) for s in itertools.combinations(CELL, m))), default=0)
            if cap:
                st, x, _ = decide(M, k, cap, seed=seed, first=seed % 2 == 0)
                assert st == "found" and x.bit_count() == cap and works(cells_of(x))
            known = {}
            assert decide(M, k, cap + 1, known, seed=seed, first=seed % 2 == 0)[0] == "none"
            with tempfile.TemporaryDirectory() as d:
                write_proof(M, k, cap + 1, known, f"{d}/p.json.gz", rounds=2)
                p = read(f"{d}/p.json.gz")
            assert check(p, rows)["items"] == cap + 1
            proofs += 1
            broken(p, rows, k, cap, rnd)
    return shelves, proofs


def turning(n):
    """Lists for items that may also be taken out and put back (sim.turned), against the definition."""
    from sim.bound import turned
    asked = 0
    for seed in range(n):
        rnd, rows, ways = lists(seed)
        new = {(a, b): us for a, b, us in turned(rows)}
        for _ in range(300):
            a, b = rnd.sample(CELL, 2)
            b = OUT if rnd.random() < 0.2 else b
            o = bits(c for c in CELL if c not in (a, b) and rnd.random() < 0.4)
            free = lambda x, y, o: any(not u & o for u in ways(0, x, y))
            want = free(a, b, o) or b != OUT and free(a, OUT, o) and free(b, OUT, o)      # b is empty when the item leaves a, and a when it comes back to b
            assert any(not u & o for u in new.get((a, b), [])) == want, (seed, a, b, o)
            asked += 1
    return asked


def broken(p, rows, k, cap, rnd):
    """Changed proofs. The hash is made good again each time, so the content itself has to be caught. A change that is still accepted must still say
    something true: never that `cap` items are impossible, and never a block that the lists contradict."""
    q = copy.deepcopy(p)
    q["items"] += 1
    assert refuses(check, q, rows, kind=Rejected)                             # only the hash is wrong
    for what in ("items", "block", "conflict", "end", "more", "tree", "names"):
        q = copy.deepcopy(p)
        if what == "items":
            q["items"] = cap
        elif what == "block":                                                 # one cell less: the lists must hold a way around it, unless the block was not smallest
            b = rnd.choice(q["blocks"])
            if not b[2]:
                continue
            b[2] = b[2][1:]
        elif what == "conflict":
            c = rnd.choice(q["conflicts"])
            if len(c[1]) < 2:
                continue
            c[1].remove(next(x for x in c[1] if x != c[0]))
        elif what == "end":
            q["tree"] = q["tree"][:-1]
        elif what == "more":
            q["tree"] = q["tree"] + [0]
        elif what == "tree":
            q["tree"][0] = 0
        elif what == "names":
            q["blocks"][0][2] = q["blocks"][0][2] + [q["blocks"][0][0]]
        q["digest"] = digest(q)
        assert refuses(check, q, rows, kind=(Rejected, IndexError)), what
    if len(p["conflicts"]) > 1:                                               # a conflict that the tree needs is gone
        q = copy.deepcopy(p)
        q["conflicts"].pop()
        q["digest"] = digest(q)
        assert refuses(check, q, rows, kind=(Rejected, IndexError))


def tables(n):
    """Reachability in random tables (6 x 6 places, joint-7 steps in a ring) against plain search in Python."""
    asked = 0
    for seed in range(n):
        rnd = random.Random(seed)
        nf, M, T = rnd.choice((4, 9, 72, 128)), Cover(), []
        for _ in range(rnd.choice((1, 2))):
            rows = [(p, s, bits(rnd.sample(range(36), rnd.randrange(3)))) for p in range(36) for s in range(nf) if rnd.random() < 0.45]
            place, goal = [bits(rnd.sample(range(36), rnd.randrange(3))) & ~(1 << p) for p in range(36)], [int(p < 6) for p in range(36)]
            M.table(6, 6, nf, np.searchsorted([r[0] for r in rows], range(37)), [r[1] for r in rows], np.array([r[2] for r in rows], np.uint64), np.array(place, np.uint64), goal, range(36))
            T.append((rows, place, goal))

        def reach(a, b, o):
            for rows, place, goal in T:
                free = {(p, s) for p, s, m in rows if not (m | place[p]) & o}
                todo = [x for x in free if x[0] == a]
                seen = set(todo)
                while todo:
                    p, s = todo.pop()
                    if goal[p] if b == OUT else p == b:
                        return True
                    for i, j, d in itertools.product((-1, 0, 1), repeat=3):
                        if 0 <= p // 6 + i < 6 and 0 <= p % 6 + j < 6 and (y := (p + 6 * i + j, (s + d) % nf)) in free and y not in seen:
                            seen.add(y)
                            todo.append(y)
            return False
        for _ in range(60):
            a, b = rnd.randrange(36), rnd.choice((OUT, OUT, rnd.randrange(36)))
            o = bits(rnd.sample(range(36), rnd.randrange(14))) & ~(1 << a)
            if a == b or b < 36 and o >> b & 1:
                continue
            assert M.can(a, b, o) == reach(a, b, o), (seed, a, b)
            asked += 1
        for yes in (False, True):                                             # what was learned: smallest sets that decide
            for (a, b), sets in M.lists(yes).items():
                for s in sets[:4]:
                    if yes:
                        world = ALL & ~(1 << a) & ~(1 << b if b < 36 else 0)
                        assert reach(a, b, world & ~s) and all(not reach(a, b, world & ~s | 1 << c) for c in cells_of(s))
                    else:
                        assert not reach(a, b, s) and all(reach(a, b, s & ~(1 << c)) for c in cells_of(s))
    return asked


def records(d):
    """Stopped, foreign and contradictory records are refused."""
    log = d / "x.parts.jsonl"
    made = dict(tables="a", margin=0.005)
    assert parts(log, made) == {} and parts(log, made) == {}
    with open(log, "a") as f:
        f.write(json.dumps([0, 1, 2, [], 5, 1.0]) + "\n" + '[0, 1, 3, [')
    assert list(parts(log, made)) == [(0, 1, 2)] and log.read_text().endswith("\n")
    assert refuses(parts, log, dict(tables="b", margin=0.005))
    log.write_text(json.dumps([0, 1, 2, [], 5, 1.0]) + "\n")
    assert refuses(parts, log, made)                                          # a log of the older kind, without origin

    R = lambda k, n, s, f, **x: dict(moves=k, items=n, status=s, found=f, **x)
    e = evidence([R(1, 18, "all", 70), R(1, 19, "none", 0), R(2, 20, "found", 1), R(2, 22, "none", 0), R(3, 19, "stopped", 0)])
    assert e[1] == dict(least=18, most=18, optima=70, status="exact")
    assert e[2] == dict(least=20, most=21, optima=None, status="open")
    assert e[3] == dict(least=20, most=None, optima=None, status="open")      # a stopped search says nothing, but K = 2 carries over
    for bad in ([R(1, 18, "none", 3)], [R(1, 18, "all", 0)], [R(1, 18, "done", 1)], [dict(moves=1, items=3)], [R(1, 18, "all", 1), R(1, 17, "none", 0)], [R(1, 3, "all", 1, layouts=[3])]):
        assert refuses(evidence, bad)

    f = d / "real"
    f.mkdir()
    lay = dict(inventory="i", items=2, moves=1, works=True, tag="A", layout=[[0, 0], [0, 1]], unload=[], least=[])
    ask = lambda t, ok=True: dict(key="A" + str(t), target=t, ok=ok, moves=[], cpu_s=1)
    put = lambda rows, name="attempts": (f / f"{name}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    put([lay], "layouts")
    put([ask([0, 0]), ask([0, 1])])
    assert tried(f)["works"]
    for rows in ([ask([0, 0])], [ask([0, 0]), ask([0, 0])], [ask([0, 0]), ask([0, 1], False)], [ask([0, 0]), ask([5, 5])]):
        put(rows)
        assert refuses(tried, f)
    put([ask([0, 0]), ask([0, 1])])
    put([dict(target=[0, 0], ok=True)] * 2, "replay")
    assert refuses(tried, f)                                                  # one target replayed twice is not two targets

    lists_ = d / "routes.json"
    _, rows, _ = lists(1)
    lists_.write_text(json.dumps(dict(routes=[[a, b, u] for a, b, u in rows])))
    B = Bound(rows)
    assert refuses(B.least, 7, 5) and refuses(B.search, 5, 3) and refuses(Moves(rows).least, 0, 7, 3)                 # tables inside are sized for K <= 4
    done = d / "s.json"
    go = lambda *x: subprocess.run([sys.executable, "-m", "sim.joint", "--routes", str(lists_), "--inventory", "mixed0", "--stairs", "0", "--threads", "1", "--seconds", "30", "--out", str(done), *x],
                                   cwd=Path(__file__).resolve().parents[1], capture_output=True, text=True)
    done.write_text(json.dumps([dict(inventory="mixed0", made=dict(routes="other"), stairs=[])]))
    r = go()
    assert r.returncode and "was made from" in r.stderr, r.stderr[-500:]


def main():
    print("models: %d targets, %d proofs with their broken copies" % small_models(40))
    print("lists with the way outside: %d questions" % turning(40))
    print("tables: %d questions" % tables(60))
    with tempfile.TemporaryDirectory() as d:
        records(Path(d))
    print("records refused as they should be\nPASS")


if __name__ == "__main__":
    main()
