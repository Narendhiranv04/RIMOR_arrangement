"""Stale files are refused, and searches stop on time without inventing an answer. Run as a script with NumPy only.

The table folders are tiny fakes and the native code is replaced, so nothing here is evidence about the robot.
"""
import contextlib
import io
import json
import shutil
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
for name in ("mujoco", "scipy", "scipy.sparse", "scipy.spatial"):              # imported by the modules, not used here
    sys.modules.setdefault(name, MagicMock())
from sim import identity, onemove, reach, swap  # noqa: E402
from sim.arm import AX, AY, NPHI, STEP  # noqa: E402
from sim.identity import Mismatch  # noqa: E402

GRASPS = [(22.5 * i, v) for v in ("middle", "top") for i in range(16)]
NODES = len(AX) * len(AY)
HANDS = {az: lambda u, v: np.hypot(u, v) for az, _ in GRASPS}
reach.library = lambda: MagicMock(table=lambda *a: 1)
quiet = lambda *a, **k: None


def table(file, k, made=None, **change):
    a = dict(low=np.ones(3, bool), first=np.r_[np.zeros(NODES, np.int32), np.int32(3)], key=np.arange(3, dtype=np.int32), q=np.zeros((3, 7), np.float32),
             mask=np.zeros(3, np.uint64), hand=np.zeros(NODES, np.uint64), az=GRASPS[k][0], level=GRASPS[k][1], margin=0.005, step=STEP, nphi=NPHI, hardware=False)
    a.update(change)
    np.savez(file, **a, **({} if made is None else dict(made=json.dumps(made))))


def front(file, n=3, **more):
    np.savez(file, into=np.ones(n, bool), outof=np.ones(n, bool), **more)


class Files(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir)

    def folder(self, name="tab", flat=True, fronts=True, adopt=True, made=None):
        d = self.dir / name
        d.mkdir()
        if flat:
            (d / "flat").mkdir()
        for k in range(32):
            table(d / f"t{k:02d}.npz", k, made)
            if flat:
                table(d / "flat" / f"t{k:02d}.npz", k, made)
            if fronts:
                front(d / f"front{k:02d}.npz")
        if adopt:
            identity.adopt(d, 0.005)
        return d

    def refused(self, text, f, *a, **k):
        with self.assertRaises(Mismatch) as e:
            f(*a, **k)
        self.assertIn(text, str(e.exception))

    def load(self, d, **k):
        return reach.Reach(d, HANDS, **dict(dict(only=[0]), **k))

    def test_good_folder(self):
        d = self.folder()
        R = self.load(d, joined=True)
        self.assertTrue(R.flat and R.t[0]["flat"] and R.t[0]["in"] is not None)
        self.assertFalse(self.load(d, flat=False).flat or self.load(d, relaxed=True).flat)
        ids = [json.dumps(self.load(d, **k).identity) for k in ({}, dict(flat=False), dict(joined=True), dict(relaxed=True))]
        self.assertEqual(len(set(ids)), 4)
        m = identity.read(d)
        self.assertIn("asserted, not proved (0 of 32", m["table"]["origin"])
        identity.adopt(d, 0.005)                                               # again, unchanged
        self.assertEqual(identity.read(d), m)

    def test_missing(self):
        d = self.folder(flat=False, fronts=False, adopt=False)
        self.refused("no manifest.json", self.load, d)
        identity.adopt(d, 0.005)
        self.refused("front files are required", self.load, d, joined=True)
        self.refused("flat files are required", self.load, d, flat=True)
        self.assertFalse(self.load(d).flat)
        (d / "flat").mkdir()
        self.refused("0 of 32 flat", self.load, d)
        table(d / "flat/t00.npz", 0)
        for flat in (None, True, False):
            self.refused("1 of 32 flat", self.load, d, flat=flat)
        self.refused("1 of 32 flat", identity.adopt, d, 0.005)
        for k in range(32):
            table(d / f"flat/t{k:02d}.npz", k)
        self.refused("flat files are not in the manifest", self.load, d)
        d = self.folder("b")
        (d / "front00.npz").unlink()
        self.refused("front00.npz is missing", self.load, d, joined=True)
        self.refused("31 of 32 front", identity.adopt, d, 0.005)
        (d / "t00.npz").unlink()
        self.refused("t00.npz is missing", self.load, d)

    def test_settings_and_contents(self):
        d = self.folder()
        self.refused("margin: stored 0.005, needed 0.008", self.load, d, margin=0.008)
        with patch("sim.arm.STEP", 0.005):
            self.refused("step: stored", self.load, d)
        with patch("sim.arm.NPHI", 120):
            self.refused("nphi: stored", self.load, d)
        with patch("sim.identity.item", lambda: ["cylinder", 0.02, 0.15]):
            self.refused("item: stored", self.load, d)
        with patch.dict(identity.SOURCES, front={"arm.py": None}):
            self.refused("source of the front files", self.load, d, joined=True)
            self.load(d)
        with patch.dict(identity.SOURCES, table={"arm.py": None}):
            self.refused("source of the table files", self.load, d)
        table(d / "t00.npz", 0, mask=np.ones(3, np.uint64))
        self.refused("t00.npz differs from the manifest", self.load, d)
        self.refused("files of the earlier manifest (table)", identity.adopt, d, 0.005)
        (d / "manifest.json").unlink()                                         # new tables behind the old front files
        old = identity.read(self.folder("old"))
        identity.write(d / "manifest.json", dict(identity.adopt(d, 0.005), front=old["front"]))
        self.refused("table behind the front files", self.load, d, joined=True)

    def test_adopt_checks(self):
        d = self.folder(adopt=False)
        self.refused("margin: stored 0.005, needed 0.008", identity.adopt, d, 0.008)
        self.refused("hardware: stored False, needed True", identity.adopt, d, 0.005, True)
        for text, change in (("grid 0.005, 72", dict(step=0.005)), ("120; this process", dict(nphi=120)), ("array shapes", dict(low=np.ones(2, bool))),
                             ("array shapes", dict(q=np.zeros((2, 7)))), ("array shapes", dict(hand=np.zeros(5, np.uint64))),
                             ("settings within the folder", dict(margin=0.008)), ("settings within the folder", dict(hardware=True)), ("16 yaws", dict(az=0.0))):
            with self.subTest(text=text, change=list(change)):
                table(d / "t03.npz", 3, **change)
                self.refused(text, identity.adopt, d, 0.005)
        table(d / "t03.npz", 3)
        table(d / "flat/t03.npz", 4); table(d / "flat/t04.npz", 3)
        self.refused("flat against table", identity.adopt, d, 0.005)
        table(d / "flat/t03.npz", 3); table(d / "flat/t04.npz", 4)
        front(d / "front05.npz", 4)
        self.refused("for a table of 3 configurations", identity.adopt, d, 0.005)
        self.assertFalse((d / "manifest.json").exists())

    def test_built_files(self):
        made = dict(source=identity.source("table"), margin=0.005)
        d = self.folder(flat=False, fronts=False, adopt=False, made=made)
        identity.record(d, "table")
        self.assertIn("built: every file records", identity.read(d)["table"]["origin"])
        self.assertTrue(identity.kept(d / "t00.npz", made))
        self.assertFalse(identity.kept(d / "t99.npz", made))
        self.refused("margin: stored 0.005, needed 0.008", identity.kept, d / "t00.npz", dict(made, margin=0.008))
        for k in range(32):
            front(d / f"front{k:02d}.npz", made=json.dumps(dict(source=identity.source("front"), table="other")))
        self.refused("made from another table", identity.record, d, "front")
        table(d / "t00.npz", 0, dict(made, source={}))
        self.refused("t00.npz: source", identity.adopt, d, 0.005)
        table(d / "t00.npz", 0)
        self.refused("does not record its source", identity.record, d, "table")
        self.refused("does not record its source", identity.kept, d / "t00.npz", made)

    def test_cuts_and_results(self):
        d, f, out = self.folder(), self.dir / "x.cuts", self.dir / "x.json"
        with patch("sim.reach.hands", lambda: HANDS):
            me = lambda items=20, moves=1, **k: onemove.Judge(d, 0.005, moves, **k).identity(items=items)
            identity.write(f, dict(identity=me(), cuts=[7]))
            self.assertEqual(onemove.resume(f, me()), [7])
            for key, k in (("moves", dict(moves=2)), ("items", dict(items=19)), ("shift", dict(shift=True)), ("real", dict(real=True)),
                           ("relaxed", dict(relaxed=True)), ("front", dict(joined=True)), ("flat", dict(flat=False))):
                with self.subTest(key=key):
                    self.refused(key + ": stored", onemove.resume, f, me(**k))
            with patch.dict(identity.SOURCES, cuts={"arm.py": None}):
                self.refused("code: stored", onemove.resume, f, me())
        f.write_text("[7]")
        self.refused("does not say which model", onemove.resume, f, {})
        identity.begin(out, dict(seed=1))
        self.assertEqual(json.loads(out.read_text())["status"], "UNKNOWN")
        identity.begin(out, {})
        identity.write(out, dict(status="found"))
        self.refused("holds a finished result", identity.begin, out, {})

    def test_threads(self):
        with patch.object(identity, "CORES", 8), patch.dict("os.environ"):
            identity.threads(8, workers=7, cp_threads=8)
            for total, parts in ((0, {}), (9, {}), (4, dict(workers=5)), (4, dict(cp_threads=0))):
                with self.assertRaises(ValueError):
                    identity.threads(total, **parts)


class Routes:
    """Target 0 is blocked by 18 and 19. 18 parks anywhere, 19 only at 20 once 18 stands at 35. Counts the queries."""
    relaxed, identity = False, {}

    def __init__(self, wait=0.0):
        self.n, self.wait, self.routes, self.blocks = 0, wait, [[] for _ in range(72)], [[] for _ in range(72)]

    def direct(self, t, s, shift=False):
        self.n += 1
        time.sleep(self.wait)
        met = s & reach.bits([18, 19]) if t == 0 else 0
        return not met, met

    def parks(self, o, c, rest):
        self.n += 1
        return o == 18 or o == 19 and c == 20 and bool(rest & reach.BIT[35])


def judge(moves=2, wait=0.0, **k):
    with patch.object(onemove, "load", lambda *a, **b: Routes(wait)):
        return onemove.Judge(None, 0.005, moves, **k)


class Pool:
    """Runs the work in this process."""
    def __init__(self, n, start, args):
        start(*args)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        pass

    def imap_unordered(self, f, jobs):
        it = map(f, jobs)
        return MagicMock(next=lambda timeout: next(it))


class Time(unittest.TestCase):
    S = reach.bits(range(20))

    def test_late_judge_caches_nothing(self):
        j = judge()
        j.deadline = 0
        for f in (lambda: j.ok(0, self.S), lambda: j.least(0, self.S), lambda: next(j.sequences(self.S, 0, 2)), lambda: j.stuck(self.S),
                  lambda: j.cut(0, self.S, np.random.default_rng(0))):
            with self.assertRaises(onemove.OutOfTime):
                f()
        self.assertEqual(j.memo, {})
        j.deadline = float("inf")
        self.assertEqual(j.least(0, self.S), 2)

    def test_interrupted_part_way(self):
        """Stopping after any number of clock readings leaves a memory that still gives the right answer."""
        for stop in range(0, 60, 7):
            j, left = judge(), [stop]

            def tick():
                left[0] -= 1
                if left[0] < 0:
                    raise onemove.OutOfTime
            with patch.object(j, "tick", tick), contextlib.suppress(onemove.OutOfTime):
                j.least(0, self.S)
            self.assertEqual(j.least(0, self.S), 2)

    def test_worker_makes_no_cut(self):
        job = 0, self.S, 1, [], []
        with patch.object(onemove, "J", judge(1)):
            self.assertEqual(onemove.work(job)[1:3], (True, {reach.bits([0, 18, 19])}))
            onemove.J.memo.clear()
            onemove.J.deadline = 0
            self.assertEqual(onemove.work(job)[1:3], (None, set()))
        with patch.object(onemove, "J", judge(1)), patch.object(onemove.J, "cut", MagicMock(side_effect=onemove.OutOfTime)):
            self.assertEqual(onemove.work(job)[1:3], (True, set()))            # the failure is known, a smallest cut is not

    def solve(self, seconds, wait=0.0, pool=Pool, moves=1):
        x = np.arange(36) < 20
        with tempfile.TemporaryDirectory() as d, patch.object(onemove, "load", lambda *a, **b: Routes(wait)), \
                patch.object(onemove, "get_context", lambda _: MagicMock(Pool=pool)), \
                patch.object(onemove, "propose", lambda cuts, items, bound, *a: (None, bound, "none") if cuts else (x, bound, "ok")):
            r = onemove.solve(None, 0.005, moves, 20, 1, seconds, f"{d}/c", log=quiet, grace=0)
            f = Path(d, "c")
            return r, json.loads(f.read_text())["cuts"] if f.exists() else []

    def test_solve(self):
        self.assertEqual(self.solve(60)[0]["status"], "none")
        self.assertEqual(self.solve(60, moves=2)[0]["status"], "found")
        t = time.monotonic()
        r, cuts = self.solve(0.05, wait=0.02)
        self.assertEqual((r["status"], r["cuts"], cuts), ("UNKNOWN", 0, []))
        self.assertLess(time.monotonic() - t, 1)

        class Hung(Pool):
            def imap_unordered(self, f, jobs):
                return MagicMock(next=MagicMock(side_effect=onemove.TimeoutError))
        r, cuts = self.solve(0.05, pool=Hung)
        self.assertEqual((r["status"], cuts), ("UNKNOWN", []))
        self.assertIn("did not answer", r["reason"])

    def test_propose_limits(self):
        """CP-SAT receives the threads and the time that is left; stopping early is UNKNOWN, not infeasible."""
        cp = MagicMock(INFEASIBLE=3, OPTIMAL=4, FEASIBLE=2)
        v = cp.CpSolver.return_value
        names = {"ortools": MagicMock(), "ortools.sat": MagicMock(), "ortools.sat.python": MagicMock(cp_model=cp)}
        with patch.dict(sys.modules, names):
            for code, status in ((0, "UNKNOWN"), (3, "none")):
                v.solve.return_value = code
                self.assertEqual(onemove.propose([], 20, 36, 1, 5, 12.5)[2], status)
                self.assertEqual((v.parameters.num_workers, v.parameters.max_time_in_seconds), (5, 12.5))

    def test_swap_reports_failure(self):
        """The final check has no placement cap, so only the deadline ends it."""
        j, stats = judge(wait=0.005), {}
        t = time.monotonic()
        with patch.object(j, "ok", lambda *a: True), patch.object(j.R, "parks", lambda *a: False):
            self.assertIsNone(swap.search(j, 20, 2, 0, 0.5, climb=0, start=range(20), log=quiet, stats=stats))
        self.assertLess(time.monotonic() - t, 1.5)
        self.assertEqual((stats["status"], stats["reason"]), ("UNKNOWN", "deadline"))
        self.assertIn("unfinished_finalist", stats)
        self.assertEqual(j.deadline, float("inf"))

    def test_swap_counts_truncated(self):
        j, stats = judge(), {}
        r = swap.search(j, 20, 2, 0, 30, climb=2, start=range(20), log=quiet, stats=stats)
        self.assertEqual((stats["status"], stats["truncated"], r["moves"]), ("found", 1, 2))

    def test_swap_command_writes_failures(self):
        with tempfile.TemporaryDirectory() as d:
            import runpy
            cli = ["swap", "--tables", "x", "--moves", "2", "--no-flat", "--seconds", "0", "--out", f"{d}/o.json"]
            with patch.object(onemove, "load", lambda *a, **b: Routes()), patch.object(sys, "argv", cli), patch("os.nice"), \
                    contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as e:
                sys.modules.pop("sim.swap")
                runpy.run_module("sim.swap", run_name="__main__")
            r = json.loads(Path(d, "o.json").read_text())
        self.assertEqual((e.exception.code, r["status"], r["truncated"]), (3, "UNKNOWN", 0))
        self.assertNotIn("layout", r)

    def test_query_count(self):
        """A guard against slower search logic: table queries, not seconds."""
        j = judge()
        j.least(0, self.S)
        first = j.R.n
        j.least(0, self.S)
        self.assertEqual(j.R.n, first)                                         # remembered
        k = judge()
        for t in range(20):
            k.least(t, self.S)
        self.assertTrue(first <= QUERIES[0] and k.R.n <= QUERIES[1], (first, k.R.n))


QUERIES = 1336, 1355

if __name__ == "__main__":
    unittest.main()
