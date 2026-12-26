"""Plan and execute extraction of one item through the front, with the RIMOR planner's own checks.

Every attempt returns the stage it reached and what stopped it:
  outline   the hand and item outline has no route at this yaw (planar, deterministic)
  reach_limit  the wrist would be further from the shoulder than the arm is long (proved)
  ik        no IK start converged at the grasp
  structure IK converged but every solution touches the shelf
  carry / reach   straight-line IK failed on the way out / on the way in (ik, structure, object, jump)
  move      the joint-space search between the front and q_ref or the handoff found nothing
"""
import math

import mujoco
import numpy as np

from .footprint import X, Y, Hand, Slice, hull_distance, rect_distance
from .source import Q_REF, teacher

FRONT, HALF_WIDTH, TOL = 0.155, 0.365, 0.005
STRIP = FRONT + 0.055                    # item centre in front of row 0: a joint-space move may start here
ROUTES, RRT_ITERS = 3, 2000
TIERS = ((17, 4), (90, 12))               # (IK starts, solutions kept); tier 2 adds mirrored starts
STATIC = ("base", "floor_board", "back_wall", "ceiling", "front_step", "pedestal")


class Shelf:
    outside = None                       # a distance (m): the carried item may not come nearer to the front plane than this; for the way to the handoff

    def __init__(self, objs, cells, carry="rule"):
        """carry: 'rule' routes with the source's simplified hand outline (6 mm gap); 'mesh' routes with
        the real hand outline (5 mm gap). Either way every waypoint passes the source's 5 mm mesh check."""
        self.carry = carry
        self.A, self.TS = teacher()
        self.gap = self.TS.CARRY_GAP if carry == "rule" else self.TS.OBJECT_MARGIN
        self.A.RRT_ITERS = RRT_ITERS
        self.objs = {o["id"]: o for o in objs}
        self.e = e = self.A.build(objs, cells)
        assert np.allclose(e.q_ready, Q_REF, atol=1e-4), "start configuration differs from q_ref"
        g = e.model.geom("floor_board")
        assert abs(g.pos[0] - g.size[0] - FRONT) < 1e-6, "front plane differs"
        self.q_ref = np.array(e.q_ready)
        # handoff: hand down, 4 cm further out than q_ref and turned so the held item lies along the front
        self.q_off = e.ik_pose(np.array([FRONT - 0.09, 0.0, 0.75]), self.TS.grasp_frame(270, 0), self.q_ref)
        assert self.q_off is not None and not e._static_hits(self.q_off), "handoff pose touches the shelf"
        self.carried = None
        self._base_hits = e._object_hits
        e._object_hits = self._hits
        m = e.model
        self.static = [m.geom(n).id for n in STATIC]
        hand = set(e._subtree(m, m.body(self.TS.HAND_ROOT).id))
        self.links = [g for g in e._robot_geoms if m.geom_bodyid[g] not in hand]
        self._reach_limit()
        self.rule = {}                   # carry-rule outlines by finger opening
        self.ikc = {}

    def _reach_limit(self):
        """Longest shoulder-to-wrist distance, and where the wrist can sit relative to the hand.

        The joint-2 and joint-6 anchors are joined by links whose distance depends on joint 4 alone.
        """
        m, d = self.e.model, mujoco.MjData(self.e.model)
        j2, j4, j6 = (m.joint(self.e.model.joint(n).id).id for n in ("joint2", "joint4", "joint6"))
        rng, qadr = np.random.default_rng(0), self.e.qadr

        def at(q):
            d.qpos[qadr] = q
            mujoco.mj_kinematics(m, d)
            return d.xanchor[j2].copy(), d.xanchor[j6].copy()
        spread, longest = 0.0, 0.0
        for q4 in np.linspace(*m.jnt_range[j4], 400):
            ds = []
            for _ in range(3):
                q = rng.uniform(-3, 3, 7)
                q[3] = q4
                a, b = at(q)
                ds.append(np.linalg.norm(a - b))
            spread, longest = max(spread, np.ptp(ds)), max(longest, max(ds))
        assert spread < 1e-6, "arm geometry differs from the assumption behind the reach proof"
        self.shoulder, wrist = at(self.q_ref)
        R = d.site_xmat[self.e.site_id].reshape(3, 3)
        t = R.T @ (wrist - d.site_xpos[self.e.site_id])
        phi = np.linspace(0, 2 * np.pi, 721)
        self.wrist = np.stack([np.hypot(t[0], t[1]) * np.cos(phi), np.hypot(t[0], t[1]) * np.sin(phi),
                               np.full(721, t[2])], 1)
        self.longest = longest

    def beyond_reach(self, p, R, tol=0.005):
        """True only if no joint angles can put the pads at (p, R): the wrist would be too far."""
        return bool(np.linalg.norm(p + self.wrist @ R.T - self.shoulder, axis=1).min() > self.longest + tol)

    def reach_mask(self, g_list):
        """Item positions the wrist can serve at this yaw, at any of the given grasp heights or lifted."""
        gx, gy = np.meshgrid(X, Y, indexing="ij")
        out = np.zeros(gx.shape, bool)
        for g in g_list:
            w = self.wrist[::4] @ g["R"].T
            for z in (g["position"][2], g["position"][2] + self.TS.CARRY_LIFT):
                q = np.stack([gx, gy, np.full(gx.shape, z)], -1) - self.shoulder
                d2 = np.min([((q + v) ** 2).sum(-1) for v in w], axis=0)
                out |= d2 <= (self.longest + 0.005) ** 2
        return out

    def _wrist_sweep(self, step_deg=1.0):
        """Poses of the link6 and link7 geoms relative to the pads, for every joint-7 angle."""
        if not hasattr(self, "sweep"):
            e, m, d = self.e, self.e.model, mujoco.MjData(self.e.model)
            ids = [g for g in self.links if m.body(m.geom_bodyid[g]).name in ("link6", "link7")]
            assert {m.body(m.geom_bodyid[g]).name for g in ids} == {"link6", "link7"}
            rel, others = [], np.random.default_rng(1).uniform(-1, 1, (2, 6))
            for a in np.radians(np.arange(-180, 180, step_deg)):
                poses = []
                for q in others:                             # joints 1-6 must not matter
                    d.qpos[e.qadr] = [*q, a]
                    mujoco.mj_kinematics(m, d)
                    p, R = d.site_xpos[e.site_id], d.site_xmat[e.site_id].reshape(3, 3)
                    poses.append(np.concatenate([np.c_[(d.geom_xpos[ids] - p) @ R,
                                                       (R.T @ d.geom_xmat[ids].reshape(-1, 3, 3)).reshape(-1, 9)]]))
                assert np.allclose(*poses, atol=1e-6), "link6 does not depend on joint 7 alone"
                rel.append(poses[0])
            # farthest point of those geoms from the joint-7 axis (the approach axis): error of the angle step
            far = max(np.hypot(r[0], r[1]) + m.geom_rbound[g] for g, r in zip(ids, rel[0]))
            self.sweep = ids, rel, float(far * np.radians(step_deg / 2))
        return self.sweep

    def wrist_gaps(self, p, R, geoms, cap=0.012):
        """Gap (m, capped) of link6 and link7 from each geom with the pads at (p, R), one row per joint-7 angle.

        The angle-step error is added, so a gap is never understated. Link7 is fixed to the hand and link6 turns
        about the approach axis with joint 7 alone, so the rows cover every arm configuration at this hand pose.
        """
        m, d = self.e.model, self.e.ik_data                   # geoms must already be placed in d
        ids, rel, err = self._wrist_sweep()
        at = np.array([d.geom_xpos[c] for c in geoms]).reshape(-1, 3)
        # upright columns and items: compare in plan, on their radius
        far = np.array([m.geom_size[c][0] * 2 ** 0.5 for c in geoms])
        out = np.full((len(rel), len(geoms)), cap)
        for row, T in zip(out, rel):
            for k, x in zip(ids, T):
                d.geom_xpos[k] = p + R @ x[:3]
                d.geom_xmat[k] = (R @ x[3:].reshape(3, 3)).ravel()
                near = np.hypot(*(at - d.geom_xpos[k])[:, :2].T) < m.geom_rbound[k] + far + cap
                for c in np.flatnonzero(near):
                    row[c] = min(row[c], mujoco.mj_geomDistance(m, d, k, int(geoms[c]), cap, None))
        return out + err

    def wrist_at(self, name, g):
        """At this grasp: (some joint-7 angle keeps the source margins, others that alone rule out every angle,
        best gap from the items' real shapes, None if the shelf alone rules it out)."""
        e, m, d = self.e, self.e.model, self.e.ik_data
        d.qpos[:] = e.data.qpos
        mujoco.mj_kinematics(m, d)
        i, p, R = e.obj_id(name), np.array(g["position"]), g["R"]
        idx = [j for j in range(len(e._col_ids)) if j != i]
        ids, rel, err = self._wrist_sweep()
        shelf = []
        for T in rel:
            for k, x in zip(ids, T):
                d.geom_xpos[k], d.geom_xmat[k] = p + R @ x[:3], (R @ x[3:].reshape(3, 3)).ravel()
            shelf.append(min(mujoco.mj_geomDistance(m, d, k, c, 0.01, None) for k in ids for c in self.static) + err)
        shelf = np.array(shelf) >= self.TS.STATIC_MARGIN
        if not shelf.any():
            return False, [], None
        if not idx:
            return True, [], 0.01
        cols = self.wrist_gaps(p, R, [int(e._col_ids[j]) for j in idx])[shelf] >= self.TS.OBJECT_MARGIN
        real = self.wrist_gaps(p, R, [int(e._obj_geoms[j][0]) for j in idx])[shelf]
        return bool(cols.all(1).any()), np.flatnonzero(~cols.any(0)).tolist(), float(real.min(1).max())

    # ---- checks
    def _hits(self, q, margin=None, every=False):
        """The planner's object check, plus the item in hand when one is attached."""
        margin = self.TS.OBJECT_MARGIN if margin is None else margin
        names = self._base_hits(q, margin, every and self.carried is None)
        return names + self._item_hits(margin) if self.carried is not None else names

    def _item_hits(self, margin):
        e, m, d = self.e, self.e.model, self.e.ik_data              # d already holds this q
        i, pr, Rr = self.carried
        R = d.site_xmat[e.site_id].reshape(3, 3) @ Rr
        p = d.site_xpos[e.site_id] + d.site_xmat[e.site_id].reshape(3, 3) @ pr
        a = e.obj_qadr[i]
        d.qpos[a:a + 3], d.qpos[a + 3:a + 7] = p, self.TS.rot_to_quat(R)
        mujoco.mj_kinematics(m, d)
        geom, out = int(e._obj_geoms[i][0]), []
        for j, c in enumerate(e._col_ids):
            if j != i and mujoco.mj_geomDistance(m, d, geom, int(c), margin, None) < margin:
                out.append(f"item~{e.objects[j]['name']}")
        out += [f"item~{m.geom(g).name}" for g in self.static
                if mujoco.mj_geomDistance(m, d, geom, g, 0.01, None) < self.TS.STATIC_MARGIN]
        out += [f"item~{m.body(m.geom_bodyid[g]).name}" for g in self.links
                if mujoco.mj_geomDistance(m, d, geom, int(g), 0.01, None) < self.TS.STATIC_MARGIN]
        if not in_aperture(self.objs[e.objects[i]["name"]], p, R):
            out.append("item~aperture")
        if self.outside is not None and extent_x(self.objs[e.objects[i]["name"]], p, R) > FRONT - self.outside:
            out.append("item~front")
        return out

    def touching(self, q):
        """Robot bodies touching the shelf, or each other, at q."""
        ck = self.e.static_ck
        return sorted({ck.m.body(ck.m.geom_bodyid[g]).name for pair in ck.collisions(q) for g in pair if ck.role[g] == 1})

    def who(self, q):
        """(robot body, item) pairs within the object margin at q, for reports."""
        e, m = self.e, self.e.model
        self._base_hits(q)
        d, out = e.ik_data, set()
        for j, c in enumerate(e._col_ids):
            if j != e._focus_i:
                for g in e._robot_geoms:
                    if mujoco.mj_geomDistance(m, d, int(g), int(c), 0.005, None) < self.TS.OBJECT_MARGIN:
                        out.add((m.body(m.geom_bodyid[g]).name, e.objects[j]["name"]))
        return sorted(out)

    # ---- planar geometry
    def hand(self, width):
        """The planner's own level-hand carry outline for this finger opening."""
        key = round(width, 5)
        if key not in self.rule:
            self.rule[key] = Hand(rect_distance([((lo + hi) / 2, (hi - lo) / 2, self.TS._HAND_EY[k](width))
                                                 for k, (lo, hi) in enumerate(self.TS.HAND_BANDS)]))
        return self.rule[key]

    def route_hand(self, g):
        return self.hand(g["open_width"]) if self.carry == "rule" else self.solid(g["open_width"])

    def others(self, name, with_self=False):
        return [(*self.e.obj_pos(o["name"])[:2], self.TS.footprint_radius(o)) for o in self.e.objects
                if with_self or o["name"] != name]

    def slice(self, name, g, carry=True):
        r = self.TS.footprint_radius(self.objs[name])
        return Slice(g["azimuth_deg"], self.others(name, not carry), self.route_hand(g), r,
                     self.gap, FRONT, HALF_WIDTH, with_item=carry, tol=TOL,
                     outline=self.outline(g["width"]), wall=self.TS.STATIC_MARGIN)

    # ---- arm
    def ik(self, p, R, tier=0):
        """Clear IK solutions from fixed starts, and what happened to the rest."""
        key = (tier, *np.round(p, 4), *np.round(R.ravel(), 3))
        if key not in self.ikc:
            e, home = self.e, self.e.q_home
            base = math.atan2(p[1], p[0])
            turned = lambda dq: np.concatenate([[base + dq], home[1:]])
            starts = [home, e.q_ready, turned(0), turned(.5), turned(-.5)]
            rng = np.random.default_rng(7)               # the first 17 starts are the source planner's
            starts += [turned(0) + rng.normal(scale=0.9, size=7) for _ in range(12)]
            if tier:                                     # the arm is symmetric about y = 0; the starts are not
                starts += [turned(0) + rng.normal(scale=0.9, size=7) for _ in range(TIERS[1][0] // 2 - 17)]
                flip = np.array([-1, 1, -1, 1, -1, 1, -1])
                starts += [np.concatenate([[2 * base], np.zeros(6)]) + flip * s for s in starts]
            sols, parts, converged = [], {}, 0
            for s in starts:
                q = e.ik(p, R, s, iters=250, tol=1e-5)
                ep, er = e.pose_error(q, p, R)
                if ep < 1e-3 and er < 1e-2:
                    converged += 1
                    hit = e._static_hits(q)
                    for h in hit:
                        parts[h] = parts.get(h, 0) + 1
                    if not hit and all(np.linalg.norm(q - o) > 0.05 for o in sols):
                        sols.append(q)
            sols.sort(key=lambda q: np.linalg.norm(q - e.q_ready))
            self.ikc[key] = sols[:TIERS[tier][1]], converged, parts
        return self.ikc[key]

    def chain(self, q, points, R, step=0.005):
        """Follow a polyline at fixed orientation. Returns (path, None) or (valid part, failure)."""
        e, qs, ps = self.e, [np.array(q)], [np.array(points[0])]
        for a, b in zip(points[:-1], points[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
            for t in range(1, n + 1):
                p = a + (b - a) * t / n
                new = e.ik(p, R, qs[-1], iters=60, tol=2e-4)
                ep, er = e.pose_error(new, p, R)
                fail = None
                if ep > 2e-3 or er > 2e-2:
                    fail = dict(kind="ik")
                elif hit := e._static_hits(new):
                    fail = dict(kind="structure", by=hit, link=self.touching(new))
                elif e._object_hits(new):
                    fail = dict(kind="object", by=self.who(new))
                elif np.max(np.abs(new - qs[-1])) > 0.12:
                    fail = dict(kind="jump")
                if fail:
                    return qs, ps, dict(fail, at=[round(float(v), 3) for v in p])
                qs.append(new); ps.append(p)
        return qs, ps, None

    def free(self, qa, qb, seed=0):
        try:
            return self.e.plan_free_move(qa, qb, seed), None
        except RuntimeError as err:
            return None, str(err).removeprefix("free move: ")

    # ---- one grasp
    def attempt(self, name, g, seed=0, tier=0):
        """Plan q_ref -> grasp -> outside -> handoff. Returns a record; record['plan'] holds segments."""
        e, TS = self.e, self.TS
        i = e.obj_id(name)
        e._focus(i)
        rec = dict(az=g["azimuth_deg"], level=g["grasp_level"], tier=tier, ok=False, fails=[])
        R, pg = g["R"], np.array(g["position"])
        side = -np.array(g["approach"])
        out = self.slice(name, g)
        rec["outline"] = out.connected(pg)
        if not rec["outline"]:
            return dict(rec, stage="outline")
        routes = out.routes(pg, ROUTES)
        if not routes:
            return dict(rec, stage="outline", outline="marginal")
        sols, converged, parts = self.ik(pg, R, tier)
        rec.update(ik_converged=converged, ik_clear=len(sols), ik_parts=parts)
        if not sols:
            return dict(rec, stage="structure" if converged else "reach_limit" if self.beyond_reach(pg, R) else "ik")
        back = self.slice(name, g, carry=False)
        e._check_width = g["open_width"]
        order = ["reach", "carry", "move"]
        lift = pg + [0, 0, TS.CARRY_LIFT]
        try:
            for b, q_g in enumerate(sols):
                carry = None
                for route in routes:
                    pts = [pg, lift] + [np.array([*xy, lift[2]]) for xy in route[1:]]
                    qs, ps, fail = self.chain(q_g, pts, R)
                    if fail and ps[-1][0] > STRIP:
                        rec["fails"].append(dict(fail, stage="carry", branch=b, reached=round(float(ps[-1][0]), 3)))
                        continue
                    obj = e.obj_pos(i)
                    self.carried = i, R.T @ (obj - pg), R.T @ np.eye(3)
                    home, why = self.free(qs[-1], self.q_off, seed)
                    self.carried = None
                    if home is None:
                        rec["fails"].append(dict(stage="move", kind="carry_out", why=why, branch=b))
                        continue
                    carry = qs, home, route
                    break
                if carry is None:
                    continue
                entry, how = self._reach(name, g, q_g, pg, side, R, back, seed, rec, b)
                if entry is None:
                    continue
                qs, home, route = carry
                rec.update(ok=True, stage="planned", branch=b, reach=how, exit_y=round(float(route[-1][1]), 3))
                rec["plan"] = [("open", g["open_width"])] + entry + [
                    ("close", None), ("lift_carry", qs), ("carry_out", home)]
                return rec
        finally:
            e._check_width, self.carried = None, None
        far = max(rec["fails"], key=lambda f: (order.index(f["stage"]), -f.get("reached", 0)))
        return dict(rec, stage=far["stage"], why=far)

    def _reach(self, name, g, q_g, pg, side, R, back, seed, rec, b):
        """Level route in from the front; else the source planner's 130 mm hover and joint-space move."""
        hover_chain, last = None, None
        for d in (0.13, 0.11, 0.09, 0.07):
            hover = pg + side * d
            qs, ps, fail = self.chain(q_g, [pg, hover], R)
            if fail:
                last = fail
                continue
            hover_chain = hover_chain or qs
            for route in back.routes(hover, 2):
                pts = [hover] + [np.array([*xy, pg[2]]) for xy in route[1:]]
                q2, p2, fail = self.chain(qs[-1], pts, R)
                if fail and p2[-1][0] > STRIP:
                    last = fail
                    continue
                start, why = self.free(self.q_ref, q2[-1], seed)
                if start is not None:
                    return [("to_front", start), ("reach", (qs + q2[1:])[::-1])], "level"
                last = dict(kind="search", why=why)
            break
        if hover_chain is not None:
            start, why = self.free(self.q_ref, hover_chain[-1], seed)
            if start is not None:
                return [("to_hover", start), ("reach", hover_chain[::-1])], "hover"
            last = dict(kind="search", why=why)
        rec["fails"].append(dict(last, stage="reach", branch=b))
        return None, None

    def grasps(self, name):
        i = self.e.obj_id(name)
        self.e._focus(i)
        self.e.objects[i]["pos"] = self.e.obj_pos(i)
        return self.TS.grasp_poses(self.e.objects[i], self.e.table_z)

    # ---- execution
    def execute(self, name, rec, every=5, frames=None, monitor=None):
        """Run a plan from the current state. Nothing is reset or corrected.
        monitor: a Monitor, called after every simulation step. It only reads, so the result is the same without it."""
        e, m = self.e, self.e.model
        i = e.obj_id(name)
        o = self.objs[name]
        before = {n: e.obj_pos(n) for n in e.obj_index if n != name}
        robot, obj_geom = set(map(int, e._robot_geoms)), int(e._obj_geoms[i][0])
        touch, bad_aperture, count, step0 = {}, 0, [0], e.step
        lag, rel1 = 0.0, None

        def step(n=1):
            nonlocal bad_aperture
            if monitor is None:
                step0(n)
            else:
                for _ in range(n):
                    step0(1)
                    monitor(phase)
            count[0] += n
            if frames is not None:
                frames(self)
            if count[0] % every:
                return
            d = e.data
            for c in d.contact[:d.ncon]:
                a, b = int(c.geom1), int(c.geom2)
                if c.dist >= 0:
                    continue
                if (a in robot) != (b in robot) and obj_geom not in (a, b) or \
                        obj_geom in (a, b) and not {a, b} & robot and phase in ("lift_carry", "carry_out"):
                    x = b if a in robot or a == obj_geom else a
                    y = a if x == b else b
                    key = f"{m.body(m.geom_bodyid[y]).name}~{m.geom(x).name or m.body(m.geom_bodyid[x]).name}"
                    touch[key] = round(max(touch.get(key, 0), -float(c.dist) * 1000), 3)
            if phase in ("lift_carry", "carry_out"):
                b = d.body(name)
                bad_aperture += not in_aperture(o, b.xpos, b.xmat.reshape(3, 3), slack=0.0)
        e.step, phase = step, ""
        try:
            for phase, val in rec["plan"]:
                if phase == "open":
                    e.set_gripper_width(val); e.wait(200)
                elif phase == "close":
                    e.set_gripper(False); e.wait(400)
                    rel0 = self._relative(name)
                elif phase == "release":
                    rel1 = self._relative(name)
                    if monitor is not None:
                        monitor.save("release")
                    e.set_gripper_width(val); e.wait(300)
                else:
                    kind = "joint" if phase in ("to_front", "to_hover", "carry_out") else "cart"
                    lag = max(lag, e.execute(e.segment_traj(dict(kind=kind, q=val))))
            e.wait(100)
            if monitor is not None:
                monitor.save("end")
        finally:
            del e.step
        b = e.data.body(name)
        moved = {n: round(float(np.linalg.norm(e.obj_pos(n) - p)) * 1000, 1) for n, p in before.items()}
        res = dict(outside=bool(extent_x(o, b.xpos, b.xmat.reshape(3, 3)) <= FRONT - TOL),
                   at_handoff=bool(np.max(np.abs(e.q_now() - self.q_off)) < 0.05),
                   slip_mm=round(float(np.linalg.norm((self._relative(name) if rel1 is None else rel1) - rel0)) * 1000, 1),
                   aperture_violations=int(bad_aperture), max_moved_mm=max(moved.values(), default=0.0),
                   touch=touch, lag=round(lag, 4))
        res["held"] = res["slip_mm"] < 20 and e.pad_gap() > o["size"]
        res["verified"] = (res["outside"] and res["held"] and res["at_handoff"]
                           and not bad_aperture and res["max_moved_mm"] <= 4 and max(touch.values(), default=0) <= 0.5)
        return res

    def _relative(self, name):
        e = self.e
        R = e.data.site_xmat[e.site_id].reshape(3, 3)
        return R.T @ (e.obj_pos(name) - e.grasp_pos())

    # ---- actual hand outline
    def true_outline(self, width, reach=None):
        """Convex outlines of the hand's collision geoms seen from above. reach drops far geoms."""
        from scipy.spatial import ConvexHull
        e, m, d = self.e, self.e.model, self.e.ik_data
        d.qpos[:] = e.data.qpos
        d.qpos[e.qadr] = self.q_ref
        d.qpos[e.grip_qadr] = e._finger_q(width)
        mujoco.mj_kinematics(m, d)
        ps, Rs = d.site_xpos[e.site_id].copy(), d.site_xmat[e.site_id].reshape(3, 3).copy()
        hand, polys = set(e._subtree(m, m.body(self.TS.HAND_ROOT).id)), []
        for g in map(int, e._robot_geoms):
            if m.geom_bodyid[g] not in hand:
                continue
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                k = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
            elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
                v = np.array(np.meshgrid(*[(-1, 1)] * 3)).reshape(3, -1).T * m.geom_size[g]
            else:
                raise RuntimeError(f"unexpected hand geom type {m.geom_type[g]}")
            w = (v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] - ps) @ Rs
            uv = np.stack([-w[:, 2], w[:, 1]], 1)
            uv = uv[ConvexHull(uv).vertices]
            if reach is None or np.linalg.norm(uv, axis=1).max() <= reach:
                polys.append(uv)
        return polys

    def outline(self, width):
        key = "outline", round(width, 3)
        if key not in self.rule:
            self.rule[key] = self.true_outline(width)
        return self.rule[key]

    def solid(self, width):
        key = "solid", round(width, 3)
        if key not in self.rule:
            self.rule[key] = self.true_hand(width)
        return self.rule[key]

    def true_hand(self, width, reach=None):
        return Hand(hull_distance(self.true_outline(width, reach)))


class Monitor:
    """Measurements at every simulation step while one item is handled. Reads the simulator, never changes it.

    contact   deepest contact (mm) of the robot or the handled item with anything else, except the held item on the board where
              it is picked up and set down (within 5 mm), which is `support`. Before the grip the item just rests on the board
    pushed    how far the hand moved the item before it was lifted (mm)
    gap       least separation (mm, up to `cap`) of the arm with hand, and of the item in it, from each bystander's real shape
              and from the shelf. Measured every step within 2 mm, and further apart no later than a closing speed of 1 m/s
              allows. These are samples: they do not certify separation between steps
    drift     largest distance (mm) of any bystander from its position in `home`, at any time
    tilt, back_in   largest tilt until the whole item is outside, and how far it later comes back over the front plane
    swing     signed and not rounded: the innermost point of the item (mm behind the front plane, negative outside) after it has once been
              outside, its rotation included; and the deepest contact since then
    events    the first time (simulation step, phase, detail) of each kind of trouble. The earliest one is where a failure begins:
              touch   the robot or the handled item presses more than 0.5 mm into something it should not touch
              push    a bystander has moved by more than 4 mm
              lean    the item tilts by more than 10 degrees before all of it is outside
              slide   the item has moved more than 10 mm in the closed hand
              lost    more than 20 mm
    """
    def __init__(self, shelf, name, home, cap=0.02, gaps=True):
        e, m = shelf.e, shelf.e.model
        self.s, self.name, self.o, self.cap, self.gaps = shelf, name, shelf.objs[name], cap, gaps
        i, self.body = e.obj_id(name), m.body(name).id
        self.robot, self.item = np.zeros(m.ngeom, bool), int(e._obj_geoms[i][0])
        self.robot[e._robot_geoms] = True
        self.shelf_geoms = np.array([m.geom(n).id for n in ("floor_board", "back_wall", "ceiling", "front_step")])
        assert np.all(m.geom_type[self.shelf_geoms] == mujoco.mjtGeom.mjGEOM_BOX)
        self.board, self.by = m.geom("floor_board").id, [o["name"] for o in e.objects if o["name"] != name]
        self.by_geoms = np.array([int(e._obj_geoms[e.obj_id(n)][0]) for n in self.by], int)
        self.adr = np.array([e.obj_qadr[e.obj_id(n)] for n in self.by], int)
        self.home = np.array([home[n] for n in self.by]).reshape(-1, 3)
        self.start, self.floor = e.obj_pos(name)[:2], []
        self.contact, self.where, self.support, self.steps, self.checks, self.due = 0.0, None, 0.0, 0, 0, 0
        self.drift, self.drifted, self.tilt, self.back, self.out = 0.0, None, 0.0, 0.0, False
        self.near, self.states, self.pushed = {}, {}, 0.0
        self.swing, self.swing_contact, self.events, self.grip, self.slid = None, 0.0, {}, None, 0.0

    def label(self, g):
        m = self.s.e.model
        return m.geom(int(g)).name or m.body(m.geom_bodyid[int(g)]).name

    def __call__(self, phase):
        m, d = self.s.e.model, self.s.e.data
        self.steps += 1
        if d.ncon:
            g, dist = d.contact.geom[:d.ncon], d.contact.dist[:d.ncon]
            a, b = g[:, 0], g[:, 1]
            ra, rb, ia, ib = self.robot[a], self.robot[b], a == self.item, b == self.item
            mine = (dist < 0) & ((ra | ia) != (rb | ib))
            for k in np.flatnonzero(mine):
                x, y = (a[k], b[k]) if ra[k] or ia[k] else (b[k], a[k])
                deep = -1000 * float(dist[k])
                if x == self.item and y == self.board:                          # resting or scraping: decided at the end
                    if phase in ("lift_carry", "carry_out"):
                        self.floor.append((*d.xpos[self.body][:2], deep, phase))
                else:
                    if deep > 0.5:
                        self.note("touch", phase, f"{self.label(x)}~{self.label(y)}")
                    if self.out:
                        self.swing_contact = max(self.swing_contact, deep)
                    if deep > self.contact:
                        self.contact, self.where = deep, f"{self.label(x)}~{self.label(y)} in {phase}"
        if len(self.by):
            far = np.linalg.norm(d.qpos[self.adr[:, None] + np.arange(3)] - self.home, axis=1)
            k = int(far.argmax())
            if 1000 * far[k] > self.drift:
                self.drift, self.drifted = 1000 * float(far[k]), self.by[k]
                if self.drift > 4:
                    self.note("push", phase, self.by[k])
        p, R = d.xpos[self.body], d.xmat[self.body].reshape(3, 3)
        if phase in ("open", "to_front", "reach", "close"):
            self.pushed = max(self.pushed, 1000 * float(np.linalg.norm(p[:2] - self.start)))
        over = 1000 * float(extent_x(self.o, p, R) - FRONT)
        if self.out:
            self.back = max(self.back, over)
            self.swing = over if self.swing is None else max(self.swing, over)
        else:
            self.tilt = max(self.tilt, float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))))
            if self.tilt > 10:
                self.note("lean", phase, round(self.tilt, 1))
            self.out = bool(over <= -5)
        if phase in ("lift_carry", "carry_out"):
            if self.grip is None:
                self.grip = self.s._relative(self.name)
            elif self.steps % 5 == 0:
                self.slid = max(self.slid, 1000 * float(np.linalg.norm(self.s._relative(self.name) - self.grip)))
                for kind, limit in (("slide", 10), ("lost", 20)):
                    if self.slid > limit:
                        self.note(kind, phase, round(self.slid, 1))
        if self.gaps and self.steps >= self.due:
            self.checks += 1
            self.due = self.steps + int(np.clip(1000 * self.measure(m, d, phase) / 2, 1, 1000 * self.cap / 2))

    def note(self, kind, phase, what):
        self.events.setdefault(kind, (self.steps, phase, what))

    def measure(self, m, d, phase):
        held, least = phase in ("lift_carry", "carry_out"), self.cap
        robot = self.s.e._robot_geoms
        for who, geoms in (("arm", robot),) + ((("item", np.array([self.item])),) if held else ()):
            c, r = d.geom_xpos[geoms], m.geom_rbound[geoms]
            for what, others in (("item", self.by_geoms), ("shelf", self.shelf_geoms)):
                for y in others:
                    if who == "item" and y == self.board and phase == "lift_carry":
                        continue                                                # it starts and ends on the board
                    if what == "shelf":
                        far = np.linalg.norm(np.maximum(np.abs(c - d.geom_xpos[y]) - m.geom_size[y], 0), axis=1) - r
                    else:
                        far = np.linalg.norm(c - d.geom_xpos[y], axis=1) - r - m.geom_rbound[y]
                    for g in geoms[far < self.cap]:
                        x = mujoco.mj_geomDistance(m, d, int(g), int(y), self.cap, None)
                        least = min(least, x)
                        key = who, self.label(y)
                        if x < self.near.get(key, self.cap):
                            self.near[key] = x
        return max(least, 0)

    def save(self, when):
        """The state now: every pose and velocity, arm and gripper included, in the simulator's own order."""
        d = self.s.e.data
        self.states[when] = dict(time=round(d.time, 3), **{k: np.round(getattr(d, k), 6).tolist() for k in ("qpos", "qvel", "ctrl", "act")})

    def result(self):
        end = self.s.e.obj_pos(self.name)[:2]
        for x, y, deep, phase in self.floor:
            if min(np.linalg.norm((x, y) - self.start), np.linalg.norm((x, y) - end)) <= 0.005:
                self.support = max(self.support, deep)
            elif deep > self.contact:
                self.contact, self.where = deep, f"{self.name}~floor_board in {phase}"
        least = lambda who, names: min(((1000 * v, k[1]) for k, v in self.near.items() if k[0] == who and k[1] in names), default=None)
        by, shelf = [self.label(g) for g in self.by_geoms], [self.label(g) for g in self.shelf_geoms]
        gap = {f"{who}~{what}": None if (x := least(who, names)) is None else [round(x[0], 2), x[1]]
               for who in ("arm", "item") for what, names in (("bystander", by), ("shelf", shelf))}
        return dict(name=self.name, contact_mm=round(self.contact, 3), contact_with=self.where, support_mm=round(self.support, 3), pushed_mm=round(self.pushed, 2),
                    drift_mm=round(self.drift, 3), drift_of=self.drifted, tilt_until_out=round(self.tilt, 2), out=self.out,
                    back_in_mm=round(self.back, 1) if self.out else None, sampled_steps=self.steps,
                    swing_mm=self.swing, swing_contact_mm=self.swing_contact, slid_mm=self.slid, events=self.events,
                    **(dict(gap_mm=gap, gap_cap_mm=1000 * self.cap, gap_samples=self.checks,
                            gap_each_mm={f"{a}~{b}": round(1000 * v, 2) for (a, b), v in sorted(self.near.items())}) if self.gaps else {}))


def records(kind, n):
    """Object records: a named inventory, a JSON file with a list of records, or the list itself."""
    if isinstance(kind, str):
        if not kind.endswith(".json"):
            from .scenes import inventory
            return inventory(kind, n)
        import json
        kind = json.load(open(kind))
    assert len(kind) >= n
    return [dict(o, id=f"i{k:02d}") for k, o in enumerate(kind[:n])]


def extent_x(o, p, R):
    a = R[:, 2]
    if o["shape"] == "cylinder":
        return p[0] + abs(a[0]) * o["height"] / 2 + o["size"] * math.sqrt(max(0, 1 - a[0] ** 2))
    return p[0] + abs(a[0]) * o["height"] / 2 + o["size"] * (abs(R[0, 0]) + abs(R[0, 1]))


def in_aperture(o, p, R, slack=0.015):
    """True if the item is fully outside, or wholly between the shelf's side limits."""
    if extent_x(o, p, R) <= FRONT:
        return True
    ax = R[1]
    if o["shape"] == "cylinder":
        w = abs(ax[2]) * o["height"] / 2 + o["size"] * math.sqrt(max(0, 1 - ax[2] ** 2))
    else:
        w = abs(ax[2]) * o["height"] / 2 + o["size"] * (abs(ax[0]) + abs(ax[1]))
    return abs(p[1]) + w <= HALF_WIDTH - slack
