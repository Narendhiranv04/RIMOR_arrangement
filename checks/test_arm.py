"""The native arm layer against the planner's own IK and collision checks. Needs the planner source.

  python checks/test_arm.py          (about 1 min)
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.arm import CELLS, Arm  # noqa: E402


def main():
    a, rng = Arm(), np.random.default_rng(0)
    s, e = a.s, a.e
    # 1. closed-form solutions reproduce the hand pose, and every random configuration is among them
    found, d0 = 0, mujoco.MjData(e.model)
    for _ in range(4000):
        q = rng.uniform(e.jrange[:, 0], e.jrange[:, 1])
        d0.qpos[e.qadr] = q
        mujoco.mj_kinematics(e.model, d0)
        p, R = d0.site_xpos[e.site_id].copy(), d0.site_xmat[e.site_id].reshape(3, 3).copy()
        sols = [x for x in (a.solve(p, R, q[6], b) for b in range(8)) if x is not None]
        for x in sols:
            ep, er = e.pose_error(x, p, R)
            assert ep < 1e-6 and er < 1e-5, (q, x, ep, er)
        d = [np.abs(np.remainder(x - q + np.pi, 2 * np.pi) - np.pi).max() for x in sols]
        assert d and min(d) < 1e-4, (q, sols)
        found += len(sols)
    print(f"4000 random configurations recovered, {found / 4000:.1f} solutions each")
    # 2. shelf, self and item verdicts equal the planner's, at level hand poses inside and outside the shelf
    e._focus(0)
    e._check_width = a.grasps[0]["open_width"]
    n = clear = hits = 0
    e._focus_i = None
    for _ in range(150):
        g = a.grasps[rng.integers(32)]
        p = np.array([rng.uniform(0.16, 0.62), rng.uniform(-0.33, 0.33), g["position"][2] + 0.025])
        key, qs, mask, hand = a.pose(p, g["R"], nphi=24)
        have = dict(zip(key.tolist(), zip(qs, (mask | np.uint64(hand)).tolist())))
        for f in rng.permutation(24)[:6]:
            for b in range(8):
                q = a.solve(p, g["R"], -np.pi + 2 * np.pi * f / 24, b)
                if q is None:
                    assert 8 * f + b not in have
                    continue
                free = not e._static_hits(q)
                assert free == (8 * f + b in have), (g["azimuth_deg"], p, q, e._static_hits(q))
                n += 1
                if free:
                    want = {int(x[1:]) for x in e._object_hits(q, every=True)}
                    got = {c for c in range(36) if have[8 * f + b][1] >> c & 1}
                    assert want == got, (p, q, want ^ got)
                    clear += 1; hits += len(got)
    print(f"{n} configurations: shelf verdicts equal, {clear} clear, {hits / clear:.1f} blocked cells each, all equal")
    assert clear > 200 and len(CELLS) == 36
    print("PASS arm layer")


if __name__ == "__main__":
    main()
