"""One more way to relocate an item: take it out, turn the hand in front of the shelf, put it back from another side. The item never leaves the hand.

  python -m sim.turned --routes strict6.json --out strict6t.json                 route lists with this freedom
  (then sim.bound and sim.realise --turn with these lists)

Lists: an item goes from a to b also if it can leave from a and, with a empty, from b: a way in is a way out reversed. The lists ignore that both must use the same grasp
height; the planner here does not. A plan is the first half of one delivery path, a turn outside with the item held, and another delivery path backwards. The turn keeps the hand
level, so that the item does not slide in it; a free joint-space move is only tried if there is no level one.
"""
import argparse
import json

import mujoco
import numpy as np

from .bound import turned
from .witness import CELLS, Bench


class Turning(Bench):
    tries = 8                                                                  # paths at each end that are planned in full: grasps, and arm postures for them

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        inner, self.memo = self.R.parks, {}
        self.R.parks = lambda t, c, others: inner(t, c, others) or bool(self.heights(t, others & ~(1 << t)) & self.heights(c, others & ~(1 << t)))

    def heights(self, c, others):
        """Grasp heights at which an item at cell c can leave past the others, with the hand getting to it."""
        if (c, others) not in self.memo:
            self.memo[c, others] = {str(d["level"]) for d in self.R.t if self.R.leaves(c, others, d)[0]}
        return self.memo[c, others]

    def halves(self, s, name, cell, others):
        """Delivery plans from this cell that end in different ways: other grasp or other arm posture."""
        seen = []
        for p in super().plan(s, name, cell, others):
            end = np.array(dict(p["plan"])["lift_carry"][-1])
            if all((p["az"], p["level"]) != (o["az"], o["level"]) or np.abs(end - np.array(dict(o["plan"])["lift_carry"][-1])).max() > 0.5 for o in seen):
                seen.append(p)
                if len(seen) == self.tries:
                    break
        return seen

    def tilt(self, s, path):
        """Largest angle (rad) between the hand's upright axis and the vertical along a joint path that starts level."""
        e, up, most = s.e, None, 0.0
        d = mujoco.MjData(e.model)
        d.qpos[:] = e.data.qpos
        for a, b in zip(path, path[1:]):
            for t in np.linspace(0, 1, 1 + int(np.ceil(np.abs(np.subtract(b, a)).max() / 0.05))):
                d.qpos[e.qadr] = np.array(a) * (1 - t) + np.array(b) * t
                mujoco.mj_kinematics(e.model, d)
                z = d.site_xmat[e.site_id].reshape(3, 3)[2]
                up = z.copy() if up is None else up
                most = max(most, float(np.arccos(np.clip(z @ up, -1, 1))))
        return most

    def level(self, s, a, b, wide=False, steps=72):
        """Joint path from a to b (hand level at both, item held) that turns the hand about the vertical and keeps it level and at its height. Layers of arm solutions along
        a few simple hand paths, each solution joined to one of the layer before. None if there is none among these. wide: paths that go somewhere else to turn."""
        e = s.e
        d = mujoco.MjData(e.model)

        def hand(q):
            d.qpos[:] = e.data.qpos
            d.qpos[e.qadr] = q
            mujoco.mj_forward(e.model, d)
            return d.site_xpos[e.site_id].copy(), d.site_xmat[e.site_id].reshape(3, 3).copy()
        (p0, R0), (p1, R1) = hand(a), hand(b)
        spin, lo, hi = np.arctan2(*(R1 @ R0.T)[[1, 0], 0]), e.jrange[:, 0], e.jrange[:, 1]

        def way_of(turn, out):
            """Hand poses (place, angle turned) from one end to the other, through corners. out: how far it bows out while turning; or (back, x, y): straight back
            from the shelf, to a place where it turns, and in again straight from the front: a hand that stands sideways reaches into the opening."""
            if np.ndim(out) == 0:
                n = max(4, int(np.ceil(max(abs(turn) / 0.06, np.linalg.norm(p1 - p0) / 0.02, 2.5 * out / 0.02))))
                return [(p0 + (p1 - p0) * t - [out * np.sin(np.pi * t), 0, 0], turn * t) for t in np.arange(n + 1) / n]
            back, v = np.array([out[0], 0, 0]), np.array([out[1], out[2], p0[2]])
            corners, poses = [(p0, 0), (p0 - back, 0), (v, 0), (v, turn), (p1 - back, turn), (p1, turn)], [(p0, 0.0)]
            for (p, w), (q, u) in zip(corners, corners[1:]):
                n = int(np.ceil(max(np.linalg.norm(q - p) / 0.02, abs(u - w) / 0.06)))
                poses += [(p + (q - p) * t, w + (u - w) * t) for t in np.arange(1, n + 1) / n]
            return poses

        def between(poses, i, t):
            (p, w), (q, u) = poses[i], poses[min(i + 1, len(poses) - 1)]
            w = w + (u - w) * t
            c, z = np.cos(w), np.sin(w)
            return p + (q - p) * t, np.array([[c, -z, 0], [z, c, 0], [0, 0, 1]]) @ R0

        def fine(q):
            return not (np.any(q < lo) or np.any(q > hi) or e._static_hits(q) or s._hits(q, self.margin))
        angles = np.linspace(-np.pi, np.pi, steps, endpoint=False)
        for turn in sorted({spin, spin - 2 * np.pi * np.sign(spin or 1)}, key=abs):
            for out in [(back, x, y) for back in (0.06, 0.12) for y in (0.0, 0.2, -0.2, 0.3, -0.3) for x in (0.0, -0.06)] if wide else (0.0, 0.05, 0.1, 0.15, 0.2):
                poses = way_of(turn, out)
                n = len(poses) - 1
                layers = [(np.array([a]), None)]
                for i in range(1, n + 1):
                    if self.late():
                        return None
                    p, R = between(poses, i, 0)
                    new = [b] if i == n else [x for f in angles for k in range(8) if (x := self.arm.solve(p, R, f, k)) is not None]
                    if not new:
                        break
                    new = np.array(new)
                    far = np.abs(new[:, None] - layers[-1][0][None]).max(2)
                    keep = [j for j in np.flatnonzero(far.min(1) < 0.7) if fine(new[j])]
                    if not keep:
                        break
                    layers.append((new[keep], far[keep].argmin(1)))
                else:
                    way, j = [], 0
                    for q, before in reversed(layers):
                        way.append(q[j])
                        j = before[j] if before is not None else 0
                    way, path = way[::-1], [a]
                    for i in range(n):                                          # in between: the same hand path in smaller steps
                        parts = max(4, int(np.ceil(np.abs(way[i + 1] - way[i]).max() / 0.04)))      # near the robot's base a small step turns joint 1 a lot
                        for m in range(1, parts + 1):
                            t = m / parts
                            p, R = between(poses, i, t)
                            guess = way[i] + (way[i + 1] - way[i]) * t
                            x = [y for k in range(8) if (y := self.arm.solve(p, R, guess[6], k)) is not None] if (i, m) != (n - 1, parts) else [b]
                            x = min(x, key=lambda y: np.abs(y - path[-1]).max(), default=None)
                            if x is None or np.abs(x - path[-1]).max() > 0.12 or not fine(x):
                                path = None
                                break
                            path.append(x)
                        if path is None:
                            break
                    if path:
                        return path[1:]
        return None

    def plan(self, s, name, cell, others, goal=None, strict=True):
        yield from super().plan(s, name, cell, others, goal, strict)
        if goal is None:
            return
        why, e = self.why, s.e
        if not self.heights(CELLS.index(tuple(cell)), others) & self.heights(CELLS.index(tuple(goal)), others):
            return
        go = self.halves(s, name, cell, others)
        snap, a = e.data.qpos.copy(), e.obj_qadr[e.obj_id(name)]
        e.data.qpos[a:a + 2] = e.cell_xy(goal)                                 # the scene as it will be
        mujoco.mj_forward(e.model, e.data)
        try:
            come = self.halves(s, name, goal, others)
        finally:
            e.data.qpos[:] = snap
            mujoco.mj_forward(e.model, e.data)
        self.why, stands = why, e.data.body(name).xmat.reshape(3, 3).copy()
        grasps = {(g["azimuth_deg"], g["grasp_level"]): g for g in s.grasps(name)}
        far = lambda x: np.abs(np.subtract(dict(x[0]["plan"])["lift_carry"][-1], dict(x[1]["plan"])["lift_carry"][-1])).max()
        pairs = sorted(((p, q) for p in go for q in come if p["level"] == q["level"]), key=far)

        def held(p):
            g = grasps[p["az"], p["level"]]
            pg = np.array(g["position"])
            pg[:2] = e.cell_xy(cell) + self.grip * (pg[:2] - e.cell_xy(cell))
            s.carried, e._check_width = (e.obj_id(name), g["R"].T @ (e.obj_pos(name) - pg), g["R"].T @ stands), dict(p["plan"])["open"]

        def whole(p, q, *turn):
            a, b = dict(p["plan"]), dict(q["plan"])
            return dict(az=p["az"], level=p["level"], plan=[("open", a["open"]), ("to_front", a["to_front"]), ("reach", a["reach"]), ("close", None), *turn,
                                                            ("release", b["open"]), ("retreat", b["reach"][::-1]), ("to_front", b["to_front"][::-1])])
        ends = lambda p, q: (dict(p["plan"])["lift_carry"], dict(q["plan"])["lift_carry"][::-1])
        for p, q, wide in [(*x, False) for x in pairs] + [(*x, True) for x in pairs[:4]]:      # level turns first
            a, b = ends(p, q)
            held(p)
            try:
                turn = self.level(s, np.array(a[-1]), np.array(b[0]), wide)
            finally:
                s.carried = None
            if turn:
                yield whole(p, q, ("lift_carry", [*a, *turn, *b[1:]]))
        free = []
        for p, q in pairs[:4]:
            a, b = ends(p, q)
            held(p)
            try:
                for seed in range(4):
                    turn = None if self.late() else s.free(np.array(a[-1]), np.array(b[0]), seed)[0]
                    if turn is not None:
                        free.append((self.tilt(s, turn), len(free), whole(p, q, ("lift_carry", a), ("carry_out", turn), ("lift_carry", b))))
            finally:
                s.carried = None
        if not free:
            why.append("turn outside")
        for *_, plan in sorted(free):
            yield plan


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    d = json.load(open(a.routes))
    d["routes"], n = turned(d["routes"]), sum(len(u) for *_, u in d["routes"])
    print("ways", n, "->", sum(len(u) for *_, u in d["routes"]))
    json.dump(dict(d, turned=True), open(a.out, "w"))
