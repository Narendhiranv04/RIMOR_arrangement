"""The relocation model with a direction per item, against a slow version of the same rules, on made-up route lists. Needs a C++ compiler."""
import itertools
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import direct
from sim.direct import FREE, Directed, anneal, approach_of, risk, search, yaw_of
from sim.mixed import LEVELS, OUT, code

CELLS = [0, 1, 2, 6, 7, 8]                              # a small shelf inside the grid of 36


def parts(seed, share=0.5):
    """Routes for six cells: per table (height and level, width, yaw) a few random sets of cells that must be clear."""
    rnd, out = random.Random(seed), []
    for g, w, y in itertools.product(range(3), range(3), range(0, 16)):
        rows = []
        for t in CELLS:
            for c in [OUT, *CELLS]:
                if c != t and rnd.random() < share * (0.3 if y % 4 else 1):
                    need = sum(code(2, x) for x in CELLS if x not in (t, c) and rnd.random() < 0.5)
                    rows.append((t, c, need | (code(2, c) if c < OUT else 0)))
        out.append((g, w, y, rows))
    return out


def least(P, kinds, cells, ways, target, k, near):
    """Fewest relocations by trying everything. cells: item -> cell."""
    fill = lambda pos, skip: sum(code(kinds[i] % 3, c) for i, c in enumerate(pos) if i != skip and c is not None)

    def can(pos, i, c):
        o = fill(pos, i)
        for g, w, y, rows in P:
            if 3 * LEVELS[g][0] + w == kinds[i] and (ways[i] == FREE or min((y - ways[i]) % 16, (ways[i] - y) % 16) <= near):
                if any(t == pos[i] and d == c and not u & o for t, d, u in rows):
                    return True
        return False

    def go(pos, k):
        if can(pos, target, OUT):
            return 0
        best = None
        if k:
            for i in range(len(pos)):
                for c in range(36):
                    if i != target and c not in pos and can(pos, i, c):
                        r = go(pos[:i] + [c] + pos[i + 1:], k - 1)
                        if r is not None and (best is None or r + 1 < best):
                            best = r + 1
        return best
    return go(list(cells), k)


class Direct(unittest.TestCase):
    def case(self, seed):
        rnd = random.Random(seed)
        n = 4
        return parts(seed), [rnd.randrange(6) for _ in range(n)], rnd.sample(CELLS, n), [rnd.choice([FREE, *range(16)]) for _ in range(n)]

    def test_anneal(self):
        """The energy is that of the layout returned, never above the start's; every item keeps a cell of its own; given-up places are left."""
        for seed in range(4):
            P, _, cells, _ = self.case(seed)
            kinds = [0, 1, 4, 5]
            M = Directed(P)

            def energy(c):
                need, stuck, _ = M.use.all(M.at(kinds, c, [FREE] * 4), 2)
                return 100 * (stuck + sum((i, x, FREE) in M.banned for i, x in enumerate(c))) + sum((0, 1, 4, 20)[min(n, 3)] for n in need.tolist() if n >= 0) + 0.25 * sum(x != y for x, y in zip(c, cells))
            e, c = anneal(M, kinds, cells, 2, 300, seed)
            self.assertEqual((e, len(set(c))), (energy(c), 4))
            self.assertLessEqual(e, energy(cells))
            M.banned = {(0, cells[0], FREE)}
            self.assertNotEqual(anneal(M, kinds, cells, 2, 300, seed)[1][0], cells[0])

    def test_against_trying_everything(self):
        seen = set()
        for seed in range(25):
            P, kinds, cells, ways = self.case(seed)
            for near in (0, 1):
                M = Directed(P, near)
                need = M.use.all(M.at(kinds, cells, ways), 2)[0]
                for i, c in enumerate(cells):
                    want = least(P, kinds, cells, ways, i, 2, near)
                    self.assertEqual(int(need[c]), 3 if want is None else want)
                    seen.add(want)
        self.assertEqual(seen, {0, 1, 2, None})

    def test_a_restriction_never_helps(self):
        """What is served within K with directions is served within K without them: the bound carries over."""
        fewer = 0
        for seed in range(60):
            P, kinds, cells, ways = self.case(seed)
            M = Directed(P)
            a, b = (M.use.all(M.at(kinds, cells, w), 2)[0] for w in ([FREE] * 4, ways))
            self.assertTrue((a[cells] <= b[cells]).all())
            fewer += (a[cells] < b[cells]).any()
        self.assertGreater(fewer, 5)

    def test_loading_uses_the_exact_direction(self):
        M = Directed([(0, 0, 5, [(0, OUT, code(2, 1)), (1, OUT, 0), (1, 2, code(2, 2))])])       # item 0 needs item 1 gone, which can go to cell 2
        M.wanted = (True, True)
        for d, stuck in ((5, 0), (4, 2)):                                       # one yaw step away is good enough to take out, not to put in
            (s, late, *_), need, order = M.score([3, 3], [0, 1], [d, d], 3)
            self.assertEqual((s, late, order, int(need[0]), int(need[1])), (stuck, 0, [1, 0] if d == 5 else [], 1, 0))
        self.assertEqual(M.score([3, 3], [0, 1], [3, 5], 3)[0][:2], (1, 1))        # two steps away: not served either

    def test_search(self):
        P, kinds, cells, _ = self.case(3)
        M = Directed(P)
        for what in ("fixed", "assign", "cells"):
            best, c, d, trace = search(M, kinds, [True] * 4, cells, [FREE] * 4, 2, 400, 1, what)
            self.assertEqual(best, M.score(kinds, c, d, 2, cells)[0])
            self.assertEqual([v for _, v in trace], sorted((v for _, v in trace), reverse=True))
            self.assertEqual(len(set(c)), 4)
            if what == "fixed":
                self.assertEqual(c, cells)
            if what == "assign":
                self.assertEqual(sorted(c), sorted(cells))
        M.banned = {(i, x, y) for i, x in enumerate(cells) for y in range(16)}      # nothing may stay where it is with a direction
        self.assertEqual(search(M, kinds, [True] * 4, cells, [FREE] * 4, 2, 400, 1, "fixed")[0][2], 4)

    def test_angles(self):
        for y in range(16):
            self.assertEqual(yaw_of(approach_of(y)), y)
        self.assertEqual((yaw_of(0.0), yaw_of(-180), yaw_of(180)), (8, 0, 0))
        order = sorted(range(-4, 5), key=lambda t: (risk(True, t), t))
        self.assertEqual(order[0], 0)
        self.assertEqual(set(order[-2:]), {-2, 2})                             # the corners of a box come last
        self.assertLess(risk(False, 2), risk(False, 4))


if __name__ == "__main__":
    unittest.main()
