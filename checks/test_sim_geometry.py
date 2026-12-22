"""Checks of the planar hand model. Needs numpy and scipy, no simulator.

  python checks/test_sim_geometry.py          (about 30 s)
"""
import sys
from itertools import combinations
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.footprint import (SLACK, Hand, Slice, clearance, hull_distance, min_removals, rect_distance,  # noqa: E402
                           turning_connected)

RECTS = [(-0.015, 0.015, 0.040), (0.035, 0.005, 0.072), (0.175, 0.125, 0.052)]
HAND = Hand(rect_distance(RECTS))
AZ = [22.5 * k for k in range(16)]
cell = lambda r, c: (0.42 + (r - 2.5) * 0.075, (c - 2.5) * 0.075)


def items(cells, r=0.018):
    return [(*cell(*c), r) for c in cells]


def tables():
    rng = np.random.default_rng(0)
    u, v = rng.uniform(-0.09, 0.39, 20000), rng.uniform(-0.19, 0.19, 20000)
    assert abs(HAND(u, v) - rect_distance(RECTS)(u, v)).max() < 0.001
    box = np.array([(-0.03, -0.04), (0.10, -0.04), (0.10, 0.04), (-0.03, 0.04)])
    assert abs(hull_distance([box])(u, v) - rect_distance([(0.035, 0.065, 0.04)])(u, v)).max() < 1e-9
    # clearance against a direct sum in the world frame
    for az in (0, 67.5, 200):
        a = np.radians(az)
        p, q = rng.uniform(0.2, 0.6, 2), rng.uniform(0.2, 0.6, 2)
        d = q - p
        want = min(rect_distance(RECTS)(d @ [np.cos(a), np.sin(a)], d @ [-np.sin(a), np.cos(a)]),
                   np.hypot(*d) - 0.018) - 0.02
        got = clearance(p[:1], p[1:], az, [(*q, 0.02)], HAND, 0.018)[0]
        assert abs(got - want) < 0.001 or got > 0.05


def routes():
    alone = Slice(180, [], HAND, 0.018, 0.006)
    assert alone.connected(cell(5, 2)) and len(alone.routes(cell(5, 2))) == 3
    ring = items([(r, c) for r in (2, 3, 4) for c in (1, 2, 3) if (r, c) != (3, 2)])
    assert not any(Slice(a, ring, HAND, 0.018, 0.006, slack=SLACK).connected(cell(3, 2)) for a in AZ)
    assert not turning_connected(cell(3, 2), AZ, ring, Hand(rect_distance([(0.035, 0.065, 0.05)])), 0.018, 0.12)
    s = Slice(225, items([(2, 2), (4, 4), (1, 0)]), HAND, 0.018, 0.006)
    for path in s.routes(cell(3, 2)):                      # every returned route keeps the gap along its length
        assert path[-1][0] <= 0.155 - 0.018 - 0.005
        for a, b in zip(path, path[1:]):
            q = a + (b - a) * np.linspace(0, 1, 400)[:, None]
            assert clearance(q[:, 0], q[:, 1], 225, s.others, HAND, 0.018).min() > 0.006 - 0.001


def bound_against_brute_force():
    """min_removals must equal the smallest deleted subset that opens a route, over all subsets."""
    rng, checked, wall = np.random.default_rng(1), [], [np.array([(-0.03, -0.05), (0.15, -0.05), (0.15, 0.05), (-0.03, 0.05)])]
    az, hands = AZ[::2], {a: HAND for a in AZ}
    allow = {a: np.ones(Slice(0, [], HAND, 0.018, 0.006).free.shape, bool) for a in az}
    for a in az:
        allow[a][:, :40] = False                           # an arbitrary extra restriction, as the reach limit is
    for _ in range(12):
        t = int(rng.integers(2, 5)), int(rng.integers(1, 5))
        near = [(r, c) for r in range(6) for c in range(6) if 0 < max(abs(r - t[0]), abs(c - t[1])) <= 2 and r <= t[0] + 1]
        cells = [t] + [near[k] for k in rng.choice(len(near), 9, replace=False)]
        others = items(cells[1:])
        opens = lambda keep: any(Slice(a, keep, HAND, 0.018, 0.006, outline=wall, allow=allow[a], slack=SLACK).connected(cell(*t))
                                 for a in az)
        want = next((k for k in range(10) if any(opens([o for i, o in enumerate(others) if i not in gone])
                                                for gone in combinations(range(9), k))), 10)
        got = min_removals(cell(*t), az, others, hands, 0.018, 0.006, limit=9, outline=wall, allow=allow, slack=SLACK)[0]
        assert got == want, (cells, got, want)
        checked.append(want)
    assert sum(w > 0 for w in checked) >= 8 and max(checked) >= 2
    print(f"removal bound equals brute force on 12 random scenes (removals {sorted(checked)})")


if __name__ == "__main__":
    tables()
    routes()
    bound_against_brute_force()
    print("PASS planar hand model")
