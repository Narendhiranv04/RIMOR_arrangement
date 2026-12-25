"""Choose one stored path per target so that as many practice shelves as possible are served completely. NumPy not needed.

A[t] is a list of candidates (shelves served, as a set of bits; relocations). `alone` takes the best candidate of each target by itself,
as sim.robust choose does. `joint` maximises the number of shelves on which every target is served:

    a set C of shelves can be served completely  <=>  every target has a candidate whose shelves include C

so it is enough to combine the targets one at a time and keep the largest sets of shelves still possible. That is exact, and small
because sets inside other ones are dropped. Ties: the worst target's coverage, then relocations, then total coverage, then
the order of the candidates.
"""


def maximal(sets):
    out = []
    for s in sorted(set(sets), key=lambda s: -s.bit_count()):
        if not any(s & o == s for o in out):
            out.append(s)
    return out


def alone(A):
    """target -> index of the candidate that serves most shelves; the first one among equals."""
    return {t: max(range(len(c)), key=lambda p: (c[p][0].bit_count(), -p)) for t, c in A.items()}


def joint(A, shelves):
    """target -> index. shelves: how many there are."""
    if any(not c for c in A.values()):
        raise ValueError("a target without any candidate")
    best = [(1 << shelves) - 1]
    for c in A.values():
        best = maximal(s & x for s in best for x, _ in c)
    top, found = max(s.bit_count() for s in best), []
    for C in (s for s in best if s.bit_count() == top):
        fit = {t: [p for p, (x, _) in enumerate(c) if x & C == C] for t, c in A.items()}
        worst = min(max(A[t][p][0].bit_count() for p in ps) for t, ps in fit.items())
        pick = {t: min((p for p in ps if A[t][p][0].bit_count() >= worst), key=lambda p: (A[t][p][1], -A[t][p][0].bit_count(), p)) for t, ps in fit.items()}
        found.append((-worst, sum(A[t][p][1] for t, p in pick.items()), -sum(A[t][p][0].bit_count() for t, p in pick.items()), sorted(pick.items()), pick))
    return min(found, key=lambda x: x[:4])[4]


def served(A, pick, shelves):
    """The shelves on which every target is served by the chosen paths."""
    s = (1 << shelves) - 1
    for t, p in pick.items():
        s &= A[t][p][0]
    return s


def ceiling(A, shelves):
    """Shelves on which every target has some candidate that works: what choosing with hindsight could reach."""
    s = (1 << shelves) - 1
    for c in A.values():
        u = 0
        for x, _ in c:
            u |= x
        s &= u
    return s


def dominated(A, shelves):
    """target -> candidates that can be dropped: another one serves the same shelves or more with no more relocations."""
    out = {}
    for t, c in A.items():
        out[t] = [p for p, (x, m) in enumerate(c) if any(x & y == x and n <= m and ((x, m) != (y, n) or q < p) for q, (y, n) in enumerate(c) if q != p)]
    return out
