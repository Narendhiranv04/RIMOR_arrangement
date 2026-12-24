"""Controlled tests of enumeration and proposal logic. Run as a script with NumPy only."""
import sys
import unittest
from pathlib import Path
from types import ModuleType
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
reach = ModuleType("sim.reach")
reach.CELLS = [divmod(i, 6) for i in range(36)]
reach.BIT = [1 << i for i in range(36)]
reach.bits = lambda cells: sum(reach.BIT[k] for k in cells)
reach.load = lambda *args, **kwargs: SimpleRoutes()
with patch.dict(sys.modules, {"sim.reach": reach}):
    from sim.onemove import Judge, ParkingLimit, cells_of
    from sim.swap import search


class SimpleRoutes:
    relaxed = False

    def direct(self, target, occupied, shift=False):
        blockers = occupied & reach.bits([18, 19]) if target == 0 else 0
        return not blockers, blockers

    def parks(self, origin, dest, rest):
        return origin == 18 or (origin == 19 and dest == 20 and bool(rest & reach.BIT[35]))


class ProbeDone(Exception):
    pass


class OneMissing:
    def __init__(self, items):
        self.items = items
        self.probes = 0

    def ok(self, target, occupied, k):
        if occupied.bit_count() != self.items:
            raise AssertionError("changed inventory size")
        if target == cells_of(occupied)[0]:
            self.probes += 1
            if self.probes == 500:
                raise ProbeDone
            return False
        return True

    def least(self, *args):
        return 0

    def stuck(self, s):
        return 0, cells_of(s)


def quiet(*args, **kwargs):
    pass


class Limits(unittest.TestCase):
    def test_count_across_proposals(self):
        for n in [1, 20, 35]:
            for seed in [1, 21, 86]:
                with self.subTest(n=n, seed=seed), self.assertRaises(ProbeDone):
                    search(OneMissing(n), n, 2, seed, 15, climb=2, log=quiet)

    def test_invalid_initial_layouts(self):
        for bad in [[], [1], [1, 1], [-1, 2], [2, 36]]:
            with self.assertRaises(ValueError):
                search(OneMissing(2), 2, 2, 21, 1, start=bad, log=quiet)

    def test_capped_then_full(self):
        j, s = Judge(None, 0.005, 2), reach.bits(range(20))
        with self.assertRaises(ParkingLimit):
            j.least(0, s, 250)
        self.assertNotIn(("least", 0, s, 2), j.memo)
        self.assertEqual(next(j.sequences(s, 0, 2)), [((3, 0), (5, 5)), ((3, 1), (3, 2))])
        self.assertEqual(j.least(0, s), 2)
        self.assertEqual(Judge(None, 0.005, 2).least(0, s), 2)

    def test_zero_budget_and_finished_miss(self):
        j, s = Judge(None, 0.005, 2), reach.bits(range(20))
        self.assertEqual(j.least(1, s, 0), 0)
        with self.assertRaises(ParkingLimit):
            j.least(0, s, 0)
        j.moves = 1
        self.assertIsNone(j.least(0, s))
        self.assertIn(("least", 0, s, 1), j.memo)

    def test_final_check_retries_unresolved(self):
        j = Judge(None, 0.005, 2)
        r = search(j, 20, 2, 21, 5, start=range(20), climb=2, log=quiet)
        self.assertEqual(len(r["layout"]), 20)
        self.assertEqual(r["least"]["0,0"], 2)

    def test_full_board_no_invalid_swap(self):
        self.assertIsNone(search(OneMissing(36), 36, 2, 21, 1, log=quiet))


if __name__ == "__main__":
    unittest.main()
