"""The fast item check gives the answers of the source's own, on random arm poses, shelves, margins and modes. Needs the simulator."""
import sys
import unittest
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.quick import install
from sim.replay import make


class Same(unittest.TestCase):
    def test_random_poses(self):
        import json
        rng, some = np.random.default_rng(0), 0
        for kind, f in (("nominal", "two_moves_20"), ("mixed2", "three_moves_mixed2")):
            cells = [tuple(c) for c in json.loads((Path(__file__).resolve().parents[1] / "results" / f"{f}.json").read_text())["layout"]]
            s = make(cells, kind)
            e = s.e
            old = install(s)
            for n in range(4000):
                if n % 40 == 0:                                                # other places, another item in work, another finger opening
                    for a in e.obj_qadr:
                        e.data.qpos[a:a + 2] += rng.normal(0, 0.004, 2)
                    if n % 80:                                                 # also with positions that lag behind, as after a step
                        mujoco.mj_forward(e.model, e.data)
                    e._focus_i = [None, *range(len(cells))][rng.integers(len(cells) + 1)]
                    e._check_width = [None, 0.05, 0.06][rng.integers(3)]
                    e._excuse = set(rng.choice(sorted(e.obj_index), 2)) if n % 80 else set()
                q = np.array([rng.uniform(-1, 1), rng.uniform(-1.2, 1.2), rng.uniform(-1, 1), rng.uniform(0.2, 2.6), rng.uniform(-3, 3), rng.uniform(-1, 2.6), rng.uniform(-3, 3)])
                margin, every = [None, 0.005, 0.012, 0.02][rng.integers(4)], bool(rng.integers(2))
                a = old(q, 0.005 if margin is None else margin, every)
                self.assertEqual(a, s._base_hits(q, margin, every))
                some += bool(a)
        self.assertGreater(some, 1500)
        print("with contact:", some, "of 8000")


if __name__ == "__main__":
    unittest.main()
