"""Bookkeeping of sim.arrange. No simulator."""
import json
import tempfile
import unittest
from pathlib import Path

from sim.arrange import Purse, blame
from sim.direct import FREE


class Arrange(unittest.TestCase):
    def test_blame(self):
        old, kinds = [(0, 0), (0, 1), (0, 2)], [1, 1, 2]
        places = lambda got: {(i, c) for i, c, d in got}
        moved = [(1, 0), (0, 1), (0, 2)]
        self.assertEqual(places(blame(moved, old, kinds, [(1, 0)])), {(0, 6), (1, 6)})      # the class, not only the item
        self.assertEqual(len(blame(moved, old, kinds, [(1, 0)])), 2 * (FREE + 1))
        self.assertEqual(places(blame(moved, old, kinds, [(0, 2)])), {(0, 6)})               # an item that stayed: the moves are to blame
        self.assertEqual(blame(old, old, kinds, [(0, 2)]), [])                               # nothing moved, nothing to give up
        swap = [(0, 1), (0, 0), (0, 2)]
        self.assertEqual(places(blame(swap, old, kinds, [(0, 1)])), {(0, 1)})                # never the place where an item of the class stood before

    def test_purse_goes_on(self):
        with tempfile.TemporaryDirectory() as d:
            p = Purse(Path(d, "p.json"), 100)
            p.pay("make", 30)
            p.pay("replay", 20.04)
            self.assertAlmostEqual(Purse(Path(d, "p.json"), 100).left, 50, places=6)


if __name__ == "__main__":
    unittest.main()
