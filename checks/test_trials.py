"""Joint path selection against brute force, and the bookkeeping of complete-shelf trials. NumPy only."""
import itertools
import json
import random
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import choice, identity, robust
from sim.reliability import needed, power
from sim.shelves import stand, variation
from sim.trials import Wrong, index, key_of, matrix, paired, path_hash, paths_in, rows_of, setup_id, summary, table

bits = lambda *shelves: sum(1 << s for s in shelves)


class Choice(unittest.TestCase):
    A = {"A": [(bits(1, 2, 3), 0), (bits(3, 4), 0)], "B": [(bits(3, 4), 0)]}

    def test_individual_choice_loses(self):
        for more in (0, 18):                                                   # targets that always succeed change nothing
            A = {**self.A, **{f"x{k}": [(bits(1, 2, 3, 4), 1)] for k in range(more)}}
            a, j = choice.alone(A), choice.joint(A, 5)
            self.assertEqual((a["A"], choice.served(A, a, 5)), (0, bits(3)))
            self.assertEqual((j["A"], choice.served(A, j, 5)), (1, bits(3, 4)))
            self.assertEqual(choice.ceiling(A, 5), bits(3, 4))

    def test_against_all_combinations(self):
        rnd, better = random.Random(1), 0
        for _ in range(400):
            S, A = rnd.randint(1, 7), {}
            for t in range(rnd.randint(1, 4)):
                A[t] = [(sum(1 << s for s in range(S) if rnd.random() < 0.7), rnd.randint(0, 3)) for _ in range(rnd.randint(1, 4))]

            def value(p):
                return (choice.served(A, p, S).bit_count(), min(A[t][x][0].bit_count() for t, x in p.items()), -sum(A[t][x][1] for t, x in p.items()))
            best = max(value(dict(zip(A, c))) for c in itertools.product(*(range(len(c)) for c in A.values())))
            self.assertEqual(value(choice.joint(A, S)), best)
            alone = choice.served(A, choice.alone(A), S).bit_count()
            self.assertLessEqual(alone, best[0])
            better += alone < best[0]
            self.assertLessEqual(best[0], choice.ceiling(A, S).bit_count())
        self.assertGreater(better, 20)

    def test_dropping_dominated_paths_keeps_the_answer(self):
        rnd = random.Random(2)
        for _ in range(300):
            S, A = 6, {t: [(sum(1 << s for s in range(6) if rnd.random() < 0.7), rnd.randint(0, 2)) for _ in range(4)] for t in range(3)}
            out = choice.dominated(A, S)
            B = {t: [c for p, c in enumerate(cs) if p not in out[t]] for t, cs in A.items()}
            f = lambda X: (lambda p: (choice.served(X, p, S).bit_count(), min(X[t][x][0].bit_count() for t, x in p.items()), sum(X[t][x][1] for t, x in p.items())))(choice.joint(X, S))
            self.assertEqual(f(A), f(B))

    def test_no_candidate(self):
        with self.assertRaises(ValueError):
            choice.joint({"A": []}, 3)


T = [(0, 1), (1, 1), (4, 3)]
ITEMS = {t: f"i{k:02d}" for k, t in enumerate(T)}
SHELVES = {s: dict(seed=s, ok=True, state=f"state{s}", stand=f"stand{s}") for s in range(3)}
POLICY = {t: f"path{k}" for k, t in enumerate(T)}


def rows(ok=lambda s, t: True, **more):
    return [dict(dict(key=f"{s}/{t}", format=2, setup="S", seed=s, state=f"state{s}", stand=f"stand{s}", target=list(t), item=ITEMS[t], path=POLICY[t], ok=ok(s, t), transfers=1, planned=1), **more) for s in SHELVES for t in T]


class Trials(unittest.TestCase):
    ask = lambda self, r, shelves=SHELVES, policy=POLICY, moves=2: table(policy, moves, shelves, 3, 0, r, ITEMS, "S")

    def test_complete(self):
        targets, x = self.ask(rows(lambda s, t: (s, t) != (1, (1, 1))))
        r = summary(targets, x, [True] * 3)
        self.assertEqual((r["complete"], r["complete_if_unknown_work"], r["requests"], r["worst_target"]), (2, 2, [8, 9], ("1,1", [2, 3])))

    def test_missing_is_unknown(self):
        for gone in (lambda r: r["seed"] == 1, lambda r: r["target"] == [1, 1], lambda r: r["seed"] == 2 and r["target"] == [4, 3]):
            targets, x = self.ask([r for r in rows() if not gone(r)])          # a whole shelf, a target everywhere, a single row
            r = summary(targets, x, [True] * 3)
            self.assertLess(r["rows_known"], r["rows_expected"])
            self.assertLess(r["complete"], r["complete_if_unknown_work"])
            self.assertEqual((r["shelves"], len(r["per_target"])), (3, 3))
            with self.assertRaises(Wrong):
                paired(x, x)

    def test_shelf_without_record(self):
        with self.assertRaises(Wrong):
            self.ask(rows(), {s: r for s, r in SHELVES.items() if s != 2})

    def test_failed_loading_counts(self):
        shelves = {**SHELVES, 1: dict(seed=1, ok=False)}
        targets, x = self.ask(rows(), shelves)
        r = summary(targets, x, [True, False, True])
        self.assertEqual((r["complete"], r["shelves"], r["loaded"], r["complete_of_loaded"], r["requests"]), (2, 3, 2, [2, 2], [6, 6]))

    def test_more_moves_than_allowed(self):
        targets, x = self.ask(rows(transfers=3))                               # each replay succeeded, but handled three items; K is 2
        self.assertEqual(summary(targets, x, [True] * 3)["complete"], 0)
        r = dict(target=(1, 1), relocations=3, allowed=2, steps=[], ok=False)
        self.assertEqual(robust.reasons(r)[0]["why"], "over_budget")

    def test_wrong_rows(self):
        for change in (dict(item="i09"), dict(setup="other")):
            with self.assertRaises(Wrong):
                self.ask(rows(**change))
        with self.assertRaises(Wrong):
            index(rows() + rows(lambda s, t: False))
        with self.assertRaises(Wrong):
            self.ask(rows(), policy={t: p for t, p in POLICY.items() if t != (4, 3)})
        self.assertTrue(np.isnan(self.ask(rows(stand="old"))[1]).all())        # results from other shelves answer nothing

    def test_cut_off_line(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "r.jsonl"
            f.write_text(json.dumps(rows()[0]) + "\n" + json.dumps(rows()[1])[:40])
            self.assertEqual(len(rows_of([f, Path(d) / "none"])), 1)

    def test_paired(self):
        a, b = np.ones((8, 3)), np.ones((8, 3))
        a[:5, 0] = 0
        b[7, 2] = 0
        r = paired(a, b)
        self.assertEqual((r["only_new"], r["only_old"], r["gain"]), (5, 1, 0.5))
        self.assertAlmostEqual(r["sign_test"], 0.21875)

    def test_matrix_needs_every_row(self):
        lib = {t: [dict(name="a0", path=POLICY[t], transfers=1)] for t in T}
        A, C, good = matrix(lib, SHELVES, range(3), rows(lambda s, t: s != 1))
        self.assertEqual(A[(1, 1)], [(bits(0, 2), 1)])
        with self.assertRaises(Wrong):
            matrix(lib, SHELVES, range(3), rows()[:-1])
        for moves, fine in ((1, True), (0, False)):                            # a path that never ran is left out only behind a perfect one that needs no more moves
            more = {t: [dict(name="a0", path=POLICY[t], transfers=1), dict(name="a1", path="never run", transfers=moves)] for t in T}
            if fine:
                self.assertEqual([len(c) for c in matrix(more, SHELVES, range(3), rows())[0].values()], [1, 1, 1])
            for r in (rows(lambda s, t: s != 1), *([] if fine else [rows()])):
                with self.assertRaises(Wrong):
                    matrix(more, SHELVES, range(3), r)

    def test_matrix_checks_the_rows(self):
        lib = {t: [dict(name="a0", path=POLICY[t], transfers=1)] for t in T}
        self.assertEqual(matrix(lib, SHELVES, range(3), rows(), setup="S", moves=0)[0][(1, 1)], [(0, 1)])       # over the limit is a failure
        with self.assertRaises(Wrong):
            matrix(lib, SHELVES, range(3), rows(), setup="another")
        for change in (dict(ok=False), dict(transfers=2), dict(item="i99")):
            with self.assertRaises(Wrong):
                index(rows() + [dict(rows()[0], **change)])

    def test_a_path_per_shelf(self):
        policy = {s: {t: None if (s, t) == (1, (1, 1)) else p for t, p in POLICY.items()} for s in SHELVES}
        targets, x = self.ask(rows(), policy=policy)                          # no plan within the time limit is a failure, not unknown
        self.assertEqual(x.sum(), 8)
        self.assertFalse(np.isnan(x).any())
        self.assertEqual(np.isnan(self.ask(rows(), policy={s: p for s, p in policy.items() if s})[1]).sum(), 3)

    def test_identity_of_a_shelf(self):
        """The same state is another shelf with another friction, however close, or another disturbance policy."""
        policy = dict(scale=1.0, rub=1.0)
        a = stand("state0", 1.0, policy)
        self.assertEqual(a, stand("state0", 1.0, dict(reversed(policy.items()))))
        self.assertNotEqual(a, stand("state0", 1.0 + 1e-12, policy))
        self.assertNotEqual(a, stand("state0", 1.0, dict(policy, rub=2.0)))
        other = [dict(r, stand="stand0 with another friction", ok=False) for r in rows() if r["seed"] == 0]
        self.assertEqual(len(index(rows() + other)), 12)                       # two answers to two questions, not a conflict
        self.assertEqual(self.ask(rows() + other)[1].sum(), 9)                  # and the other one is not used

    def test_identity_of_the_rules(self):
        """Changing a rule of the score, or the simulator, changes the setup, and rows of the old one are refused."""
        S = identity.SOURCES["replay"]
        self.assertTrue({"strict", "reasons", "CONTACT", "DRIFT"} <= set(S["robust.py"]) and S["extract.py"] is None)
        with tempfile.TemporaryDirectory() as d:
            for f in S:
                (Path(d) / f).write_text((identity.HERE / f).read_text())
            real, made = identity.HERE, dict(code=identity.source("replay"), packages={})
            identity.HERE = Path(d)
            try:
                self.assertEqual(identity.source("replay"), made["code"])
                text = (Path(d) / "robust.py").read_text()
                (Path(d) / "robust.py").write_text(text.replace("CONTACT, DRIFT = 0.5, 4.0", "CONTACT, DRIFT = 0.4, 4.0"))
                new = dict(code=identity.source("replay"), packages={})
            finally:
                identity.HERE = real
        ids = {setup_id(T, [], 2, m) for m in (made, new, dict(made, packages=dict(mujoco="x")))} | {setup_id(T, [], 3, made)}
        self.assertEqual(len(ids), 4)
        with self.assertRaises(Wrong):
            index(rows(setup="old"), "new")

    def test_rows_of_the_first_format(self):
        with self.assertRaises(Wrong):
            index([{k: v for k, v in rows()[0].items() if k != "format"}])

    def test_draws_belong_to_items(self):
        """An item keeps its hand-over error wherever it stands, and the two spreads are scaled apart."""
        cells = [(0, 0), (1, 1), (2, 2)]
        (f, a), (g, b) = variation(cells, 7), variation([(1, 1), (0, 0), (5, 5)], 7)
        self.assertEqual(f, g)
        for x, y in zip(a.values(), b.values()):
            self.assertTrue(np.array_equal(x, y))
        (p, x), (r, y), (q, z) = variation(cells, 7, 2, 1), variation(cells, 7, 1, 2), variation(cells, 7, 2)
        self.assertEqual((p, r), (f, q))
        self.assertAlmostEqual(q - 1, 2 * (f - 1))
        self.assertTrue(np.array_equal(y[(0, 0)], a[(0, 0)]) and np.array_equal(x[(0, 0)], z[(0, 0)]) and not np.array_equal(x[(0, 0)], a[(0, 0)]))

    def test_an_item_without_a_path_fails(self):
        policy = {key_of(t): dict(path=p) if t != (1, 1) else None for t, p in POLICY.items()}
        todo, form = paths_in(policy)
        self.assertEqual((len(todo), form[(1, 1)]), (2, None))
        targets, x = self.ask(rows(), policy=form)
        self.assertEqual((np.isnan(x).sum(), x.sum(), summary(targets, x, [True] * 3)["complete"]), (0, 6, 0))

    def test_path_hash(self):
        a = [[("open", 0.04), ("reach", np.ones((2, 7))), ("close", None)]]
        b = [[("open", 0.04), ("reach", np.ones((2, 7)) + 1e-4), ("close", None)]]
        self.assertNotEqual(path_hash(a), path_hash(b))


class Power(unittest.TestCase):
    def test_planned_sizes(self):
        self.assertEqual([needed(p, q) for p, q in ((0.25, 0.05), (0.15, 0.05), (0.10, 0.05), (0.05, 0.01), (0.03, 0.01))], [61, 168, 498, 307, 843])

    def test_against_all_outcomes(self):
        from math import comb, factorial as f
        for n, p, q in itertools.product((6, 14), (0.3, 0.6), (0.05, 0.3)):
            total = 0
            for u in range(n + 1):
                for d in range(n - u + 1):
                    m = u + d
                    if m and 2 * sum(comb(m, k) for k in range(min(u, d) + 1)) / 2 ** m <= 0.05:
                        total += f(n) / f(u) / f(d) / f(n - m) * p ** u * q ** d * (1 - p - q) ** (n - m)
            self.assertAlmostEqual(power(n, p, q), total, 10)


class Archived(unittest.TestCase):
    """The repairs described for the supplied patch, on the older commands."""
    lay = dict(layout=[list(t) for t in T], executed={"0,1": 0, "1,1": 3, "4,3": 1}, predicted={"0,1": 0, "1,1": 2, "4,3": 1})

    def rows(self, arms=("frozen",), draws=2):
        return [dict(set="s", arm=a, draw=d, target=t, ok=True, reasons=[], strict=None, first_try=True, relocations=0) for a in arms for d in range(draws) for t in T]

    def test_mixed_counts(self):
        self.assertEqual(robust.counts_of(self.lay), {"0,1": 0, "1,1": 3, "4,3": 1})
        self.assertEqual(robust.counts_of(dict(layout=self.lay["layout"], least={"(0, 1)": 0, "(1, 1)": 1, "(4, 3)": 2}))["4,3"], 2)
        for bad in (dict(self.lay, layout=self.lay["layout"][:2]), dict(self.lay, layout=self.lay["layout"] + [[0, 1]])):
            with self.assertRaises(ValueError):
                robust.counts_of(bad)

    def test_targets(self):
        self.assertEqual(robust.chosen("1,1", T), [(1, 1)])
        with self.assertRaises(ValueError):
            robust.chosen("5,5", T)
        with self.assertRaises(ValueError):
            robust.summary([dict(self.rows()[0], target=(5, 5))], {"0,1": 0})

    def test_rows(self):
        least = robust.counts_of(self.lay)
        with self.assertRaises(ValueError):
            robust.summary(self.rows() + self.rows()[:1], least)
        r = robust.summary([x for x in self.rows() if x["target"] != (4, 3)], least)["s/frozen"]
        self.assertEqual((r["draws"], r["unfinished_draws"]), (0, 2))          # a target missing everywhere is noticed
        r = robust.summary(self.rows(), least, dict(s=5))["s/frozen"]
        self.assertEqual((r["draws"], r["unfinished_draws"]), (2, 3))          # and so are draws that never ran

    def test_pairs_need_complete_draws(self):
        r = robust.summary(self.rows(("frozen", "replan"))[:-1], robust.counts_of(self.lay))["s/replan minus frozen"]
        self.assertEqual((r["draws"], r["pairs"]), (1, 3))


if __name__ == "__main__":
    unittest.main()
