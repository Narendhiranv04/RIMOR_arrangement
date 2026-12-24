"""Scoring, resampling, rejection and intervals of sim.robust. Run as a script with NumPy only."""
import copy
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.robust import boot, centre, clear, clopper, draw, offsets, reasons, strict, summary

CELLS = [(0, 1), (1, 1), (4, 3)]
DENSE = dict(contact_mm=0.0, support_mm=0.2, drift_mm=0.1, back_in_mm=None)
STEP = dict(ok=True, touch={}, max_moved_mm=0.0, aperture_violations=0, slip_mm=5.0, lag=0.001, tilt_until_out=1.0)


def row():
    move = dict(STEP, item=(0, 1), to=(0, 0), tilt=0.1, off_mm=8.0, dense=dict(DENSE))
    leave = dict(STEP, item=(1, 1), to=None, outside=True, held=True, at_handoff=True, dense=dict(DENSE, back_in_mm=0.0))
    return copy.deepcopy(dict(target=(1, 1), ok=True, steps=[move, leave]))


class Score(unittest.TestCase):
    def test_clean_run(self):
        self.assertEqual(strict(row()), dict(contact=True, drift=True, one_way=True, all=True))
        self.assertEqual(reasons(row()), [])

    def test_strict_parts_are_separate(self):
        for part, step, field, value in (("contact", 0, "contact_mm", 0.01), ("contact", 1, "support_mm", 0.6), ("drift", 0, "drift_mm", 4.1),
                                         ("one_way", 1, "back_in_mm", 3.0), ("one_way", 1, "back_in_mm", None)):
            r = row()
            r["steps"][step]["dense"][field] = value
            got = strict(r)
            self.assertEqual([k for k, v in got.items() if not v], [part, "all"])

    def test_historic_failure_fails_strict_total(self):
        r = row()
        r["ok"] = r["steps"][1]["ok"] = False
        r["steps"][1]["tilt_until_out"] = 13.4
        self.assertFalse(strict(r)["all"])
        self.assertEqual([(x["step"], x["why"], x["value"]) for x in reasons(r)], [(1, "tilt_until_out", 13.4)])

    def test_every_failed_step_has_a_reason(self):
        r = row()
        r["steps"][0].update(ok=False)
        self.assertEqual(reasons(r)[0]["why"], "not_upright_in_an_empty_cell")
        r["steps"][0].update(touch={"a~b": 0.4, "c~d": 2.0})
        self.assertEqual([(x["why"], x["value"]) for x in reasons(r)], [("contact", ["c~d", 2.0])])

    def test_undelivered_request_is_not_one_way(self):
        r = row()
        r["steps"].pop()
        self.assertFalse(strict(r)["one_way"])


class Draws(unittest.TestCase):
    seen = np.array([[0.006, 0.0], [0.002, -0.003]])

    def test_offsets(self):
        got = offsets([dict(cell=c, xy=centre(c) + [0.001, -0.002]) for c in CELLS])
        np.testing.assert_allclose(got, [[0.001, -0.002]] * 3)

    def test_resampled_vectors_are_seen_ones(self):
        got, tried = draw(CELLS, [0.018] * 3, 4, 7, seen=self.seen)
        self.assertEqual(tried, 4)
        for d in got:
            for c in CELLS:
                off = d[f"{c[0]},{c[1]}"] - centre(c)
                self.assertLess(np.linalg.norm(self.seen - off, axis=1).min(), 1e-6)

    def test_seeds(self):
        a, b, c = (draw(CELLS, [0.018] * 3, n, s, disc=0.01)[0] for n, s in ((2, 7), (5, 7), (2, 8)))
        self.assertEqual(a, b[:2])
        self.assertNotEqual(a, c)
        self.assertNotEqual(b[0], b[1])

    def test_scales_share_directions(self):
        a, b = (draw(CELLS, [0.018] * 3, 1, 3, disc=r)[0][0]["4,3"] - centre((4, 3)) for r in (0.002, 0.01))
        np.testing.assert_allclose(b, 5 * a, atol=1e-5)
        self.assertLessEqual(np.linalg.norm(b), 0.01 + 1e-6)

    def test_overlap_is_rejected(self):
        self.assertTrue(clear([[0, 0], [0.04, 0]], [0.018, 0.018]))
        self.assertFalse(clear([[0, 0], [0.035, 0]], [0.018, 0.018]))
        got, tried = draw(CELLS, [0.036] * 3, 20, 1, disc=0.01)
        self.assertGreater(tried, 20)
        for d in got:
            self.assertTrue(clear(list(d.values()), [0.036 - 1e-6] * 3))
        with self.assertRaises(RuntimeError):
            draw(CELLS, [0.05] * 3, 1, 1, disc=0.001, most=50)


class Intervals(unittest.TestCase):
    def test_clopper(self):
        np.testing.assert_allclose(clopper(5, 5), [0.478, 1.0], atol=1e-3)
        np.testing.assert_allclose(clopper(0, 5), [0.0, 0.522], atol=1e-3)
        np.testing.assert_allclose(clopper(3, 10), [0.067, 0.652], atol=1e-3)

    def test_draws_are_the_unit(self):
        def rows(table):
            return [dict(set="s", arm="frozen", draw=d, target=t, ok=bool(x), reasons=[], strict=None) for d, xs in enumerate(table) for t, x in zip(CELLS, xs)]
        least = {"0,1": 0, "1,1": 1, "4,3": 1}
        got = summary(rows([[1, 1, 1], [1, 0, 0]]), least)["s/frozen"]
        self.assertEqual((got["served_per_draw"], got["draws_all_served"], got["draws"]), ([3, 1], 1, 2))
        self.assertEqual(got["mean_ci"], [0.333, 1.0])
        self.assertEqual(got["by_relocations"][1]["served"], 2)
        self.assertEqual(got["per_request"]["1,1"][:2], [1, 2])
        self.assertEqual(boot([0.5, 0.5]), [0.5, 0.5])
        part = summary(rows([[1, 1, 1], [1, 0, 0]])[:-1], least)["s/frozen"]
        self.assertEqual((part["draws"], part["unfinished_draws"]), (1, 1))

    def test_paired_difference(self):
        rows = [dict(set="s", arm=a, draw=0, target=t, ok=ok, reasons=[], strict=None, first_try=ok, relocations=0) for a, oks in (("frozen", (1, 0, 0)), ("replan", (0, 1, 1))) for t, ok in zip(CELLS, oks)]
        got = summary(rows, {"0,1": 0, "1,1": 1, "4,3": 1})["s/replan minus frozen"]
        self.assertEqual((got["only_replan"], got["only_frozen"], got["mean"]), (2, 1, 0.333))


if __name__ == "__main__":
    unittest.main()
