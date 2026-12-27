"""Scores and paired comparisons of sim.confirm. No simulator."""
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from sim.confirm import by_relocations, outcome, paired, report
from sim.trials import Wrong


def made(n=3):
    S = dict(layout=[[0, 0], [0, 1]], id="s", moves=3)
    policy = {"0,0": dict(path="p"), "0,1": dict(path="q")}
    shelves = {s: dict(ok=True, stand=f"z{s}") for s in range(n)}
    row = lambda s, k, ok=True, moves=0: dict(item=f"i{k:02d}", setup="s", key="x", ok=ok, transfers=moves, planned=moves, step=moves, strict=dict(one_way=k == 0), reasons=[] if ok else [dict(why="contact")])
    rows = {(f"z{s}", (0, k), "pq"[k]): row(s, k) for s in range(n) for k in range(2)}
    return S, policy, shelves, rows, row


class Confirm(unittest.TestCase):
    def test_outcome(self):
        S, policy, shelves, rows, row = made()
        rows["z1", (0, 1), "q"] = row(1, 1, ok=False)
        rows["z2", (0, 0), "p"] = row(2, 0, moves=4)                         # served, but with more relocations than allowed
        x, one, why, _ = outcome(policy, S, shelves, rows, range(3))
        self.assertEqual(x.tolist(), [[1, 1], [1, 0], [0, 1]])
        self.assertEqual(one.tolist(), [[1, 0], [1, 0], [0, 0]])
        self.assertEqual(why["contact (delivery)"], 1)

    def test_failures_count(self):
        S, policy, shelves, rows, _ = made()
        shelves[0] = dict(ok=False, stand=None)
        x, *_, = outcome(dict(policy, **{"0,1": None}), S, shelves, rows, range(3))
        self.assertEqual(x.tolist(), [[0, 0], [1, 0], [1, 0]])

    def test_missing(self):
        S, policy, shelves, rows, _ = made()
        with self.assertRaises(Wrong):
            outcome(policy, S, shelves, rows, range(4))
        del rows["z1", (0, 0), "p"]
        with self.assertRaises(Wrong):
            outcome(policy, S, shelves, rows, range(3))

    def test_paired(self):
        r = paired([np.array([1, 1, 0, 0]), np.array([0, -1])])
        self.assertEqual((r["gain"], r["better"], r["worse"], r["sign_test"]), (0.0, 2, 1, 1.0))
        self.assertEqual(paired([np.ones(6, int)])["sign_test"], 2 / 64)

    def test_by_relocations(self):
        rows = [dict(inventory="m", used=[0, 1, 2], served=[[1, 1, 0], [1, 0, 0]]), dict(inventory="m", used=[3, 0, 0], served=[[1, 1, 1], [0, 1, 1]])]
        r = by_relocations(rows)
        self.assertEqual(r["lost"], {0: [0, 6], 1: [1, 2], 2: [2, 2], 3: [1, 2]})
        self.assertAlmostEqual(r["difference"], 3 / 4 - 1 / 8, places=4)

    def test_common_stockings(self):
        """An arm with fewer stockings is compared on those that both have, found by seed."""
        with tempfile.TemporaryDirectory() as d:
            for arm, seeds, served in (("B", [5, 6, 7], [[1], [0], [1]]), ("R", [5, 6], [[0], [0]])):
                Path(d, arm).write_text(json.dumps(dict(inventory="m", arm=arm, pose=2, rub=1, seeds=seeds, loaded=[True] * len(seeds), least=3, served=served, one_way=served, failures={})))
            c = report([Path(d, "B"), Path(d, "R")])[0]["contrasts"]["B against R"]
            self.assertEqual((c["gain"], c["complete"], c["stockings"]), (0.5, [1, 0], [2]))

    def test_report_by_item(self):
        """Arms are compared by stocking, whatever cells their items stand in."""
        with tempfile.TemporaryDirectory() as d:
            for arm, served in (("B", [[1, 1], [1, 0]]), ("C", [[1, 1], [1, 1]])):
                Path(d, arm).write_text(json.dumps(dict(inventory="m", arm=arm, pose=2, rub=1, seeds=[5, 6], loaded=[True] * 2, least=3, served=served, one_way=served, failures={})))
            r = report([Path(d, "B"), Path(d, "C")])[0]
            self.assertEqual((r["contrasts"]["C against B"]["gain"], r["arms"]["B"]["worst_item"]["m"]), (0.5, ["i01", 1, 2]))


if __name__ == "__main__":
    unittest.main()
