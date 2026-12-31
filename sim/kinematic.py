"""A layout served exactly by motion alone: every item stands and is set down exactly at a cell centre, no physics. The upper side of docs/removal.md.

  CLEARANCES=0.006,0.005 python -m sim.kinematic plan --run r/20 --moves 2 --tables tab6 --margin 0.006 --out k/20       plan loading and every request
  python -m sim.kinematic drop --run r/20 --moves 2 --out k/20                                                          forget the plans that failed the last check; plan then makes new ones
  python -m sim.kinematic check --run r/20 --moves 2 --out k/20 [--margin 0.005 --clear 0.003]                          check them with other code

plan uses the planner of sim.witness and keeps a path only if it passes the check below. Instead of executing a relocation, the item is put exactly at the centre of its new cell.
check reads only the layout and the joint paths. Between two joint vectors the arm moves along the straight line in joint space. No point of a body moves farther than
the sum over the joints below it of (angle turned) x (length of the chain from that joint to the farthest point of the body). So if a distance at the middle of a piece
exceeds its limit by more than that sum over half the piece, the whole piece keeps the limit. Otherwise the piece is halved. Nothing is sampled for clearances.
"""
import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

from .arm import CELLS
from .replay import steps_of

LIM = dict(item=5e-3, shelf=3e-3, wanted=0.0, held_item=5e-3, held_shelf=3e-3, board=-1e-4, self=0.0, grip=4e-3)


def plan(a):
    from . import witness
    witness.Bench.clean = True
    witness.init(a.tables, a.margin, a.moves, None, "nominal", a.limit)
    if a.turn:
        from .turned import Turning
        witness.B = Turning(a.tables, a.margin, a.moves, None, "nominal", a.limit)
    B, lay = witness.B, json.load(open(a.run / "layout.json"))
    B.exit, B.outside = [0.06, 0.045, 0.03], (0.01,)
    cells, out = [tuple(c) for c in lay["layout"]], []
    made = {}
    for x in map(json.loads, (a.run / "attempts.jsonl").read_text().splitlines()):
        if x["key"].startswith(lay["tag"]) and x.get("target") and x["ok"]:
            made[tuple(x["target"])] = [(tuple(p), tuple(q)) for p, q in x["moves"]]
    log, C, zero = (a.out / "plans.jsonl").open("a"), None, lambda: dict(level_deg=0.0, yaw_deg=0.0, height_mm=0.0, centre_mm=0.0, gap_rad=0.0)
    LIM.update(item=a.need[0], shelf=a.need[1], held_item=a.need[0], held_shelf=a.need[1])

    def first(options, at, last, loading, most=40):
        """The first plan that also passes the check of whole paths below."""
        nonlocal C
        for n, p in zip(range(most), options):
            C = C or Checker(cells, dict(p["plan"])["open"])
            r = zero()
            way, _, _, fine = legs(C, p["plan"], list(at), last, loading, r)
            bad = next((kind for kind, qs, *w in way if not C.path(np.atleast_2d(qs), *w)), None)
            bad = bad or ("tolerances" if fine and not exact(C, way, r) else None) or (fine and closed(C, way))
            if fine and not bad:
                return p
            B.why.append(f"check: {bad} {C.failed if bad else r}")
        return None
    done = {json.loads(x)["key"] for x in (a.out / "plans.jsonl").read_text().splitlines()}

    def put(e, name, xy, z=None):
        q = e.obj_qadr[e.obj_id(name)]
        e.data.qpos[q:q + 2] = xy
        if z is not None:
            e.data.qpos[q + 2] = z
        __import__("mujoco").mj_forward(e.model, e.data)

    def serve(target, moves):
        s = B.shelf(cells)
        e, at, steps = s.e, {c: f"i{k:02d}" for k, c in enumerate(cells)}, []
        for src, dst in [*moves, (target, None)]:
            name = at.pop(src)
            p = first(B.plan(s, name, src, witness.bits(CELLS.index(c) for c in at), goal=dst), [*at, src], dst is None, False)
            if p is None:
                return None, (src, dst, B.why[-12:])
            steps.append(p["plan"])
            if dst is not None:
                put(e, name, e.cell_xy(dst))
                at[dst] = name
        return steps, None

    def unload(n):
        s = B.shelf(cells)
        left = [tuple(c) for c in lay["unload"][n:]]
        for k, c in enumerate(cells):
            if c not in left:
                put(s.e, f"i{k:02d}", [3 + 0.2 * k, 3])
        p = first(B.plan(s, f"i{cells.index(left[0]):02d}", left[0], witness.bits(CELLS.index(x) for x in left[1:])), left, True, True)
        return p and [p["plan"]], None if p else (left[0], None, B.why[-12:])
    jobs = [("unload%02d" % n, None, n) for n in range(len(cells))] + [("r%dc%d" % c, c, None) for c in cells]
    if a.stop:
        jobs = sorted(jobs, key=lambda j: (j[1] is None, -lay.get("least", {}).get("%d,%d" % j[1], 0) if j[1] else 0))
    for key, target, n in jobs:
        if key in done:
            continue
        t0, tried = time.process_time(), []
        B.t0 = t0
        if target is None:
            steps, why = unload(n)
            seq = []
        else:
            s = witness.bits(CELLS.index(c) for c in cells)
            more = (q for k in range(a.moves + 1) for q in B.judge.sequences(s, CELLS.index(target), k) if len(q) == k)
            steps, seqs = None, [made[target]] if target in made else []
            for seq in [*seqs, *B.first(more, 60)]:
                seq = [(tuple(x), tuple(y)) for x, y in seq]
                if B.late():
                    break
                steps, why = serve(target, seq)
                if steps:
                    break
                tried.append([seq, why])
        if steps:
            np.savez_compressed(a.out / f"{key}.npz", **{f"{x}_{y:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float64) for x, p in enumerate(steps) for y, (ph, v) in enumerate(p)})
        log.write(json.dumps(dict(key=key, target=target, moves=seq if steps else None, ok=bool(steps), tried=tried, cpu_s=round(time.process_time() - t0, 1))) + "\n")
        log.flush()
        print(key, "ok" if steps else "NO PLAN", seq if steps else tried[-1:], round(time.process_time() - t0), "s", flush=True)
        if a.stop and not steps:
            raise SystemExit("stopped at the first request without a plan, which proves nothing about it")


class Checker:
    def __init__(self, cells, opening, gap=0.006):
        """opening: of the fingers (m). gap: what the rule of the way in asks for on each side of the item."""
        import mujoco
        from .replay import make
        self.mj, self.cells, self.open, self.gap = mujoco, cells, float(opening), gap
        self.e = e = make(cells).e
        self.m, self.d = m, d = e.model, mujoco.MjData(e.model)
        d.qpos[:] = e.data.qpos
        d.qpos[e.grip_qadr] = e._finger_q(opening)
        self.jnt = [m.joint(f"joint{k}").id for k in range(1, 8)]
        self.adr = [int(m.jnt_qposadr[j]) for j in self.jnt]
        self.links = [int(m.jnt_bodyid[j]) for j in self.jnt]
        up = lambda b: next((k for k, x in reversed(list(enumerate(self.links))) if b == x or self.below(b, x)), None)
        self.geoms = [(int(g), up(int(m.geom_bodyid[g]))) for g in e._robot_geoms if m.geom_contype[g] or m.geom_conaffinity[g]]
        self.fixed = [g for g, k in self.geoms if k is None]
        self.geoms = [(g, k) for g, k in self.geoms if k is not None]
        mujoco.mj_kinematics(m, d)
        o = [d.xpos[b].copy() for b in self.links]
        self.fingers = {}
        for name, w in (("closed", 2 * float(m.geom_size[int(e._obj_geoms[0][0])][0])), ("open", self.open)):      # closed: on the item
            d.qpos[e.grip_qadr] = q = e._finger_q(w)
            mujoco.mj_kinematics(m, d)
            far = np.zeros((len(self.geoms), 7))                                 # farthest that a point of the geom can be from the axis of joint j
            for i, (g, k) in enumerate(self.geoms):
                for j in range(k + 1):
                    far[i, j] = sum(np.linalg.norm(o[x + 1] - o[x]) for x in range(j, k)) + np.linalg.norm(d.geom_xpos[g] - o[k]) + m.geom_rbound[g]
            self.fingers[name] = np.array(q, float), far
        self.len = self.fingers["open"][1]
        self.range = np.array([m.jnt_range[j] for j in self.jnt])
        self.cols = [int(g) for g in e._col_ids]
        self.board = self.m.geom("floor_board").id
        self.item, a = int(e._obj_geoms[0][0]), e.obj_qadr[0]                    # a loose item stands for the held one
        self.free, self.away = slice(a, a + 7), np.array([9, 9, 9, 1, 0, 0, 0.0])
        for q in e.obj_qadr:
            d.qpos[q:q + 3] = 9, 9, 9
        self.held_len = np.array([sum(np.linalg.norm(o[x + 1] - o[x]) for x in range(j, 6)) + np.linalg.norm(d.site_xpos[e.site_id] - o[6]) for j in range(7)])
        self.shelf = [m.geom(n).id for n in ("base", "floor_board", "back_wall", "ceiling", "front_step")]
        self.site, self.r, self.h = e.site_id, float(m.geom_size[self.cols[0]][0]), 2 * float(e.table_z)
        x = e.obj_pos("i00")
        self.half = float(x[2] - e.table_z)                                    # half the item's height
        self.worst, self.pieces, self.failed = {}, 0, None
        ex = {tuple(sorted((int(x) >> 16, int(x) & 0xFFFF))) for x in m.exclude_signature}
        body, par = m.geom_bodyid, m.body_parentid
        self.pairs = [(i, j) for i, (g, a) in enumerate(self.geoms) for j, (h, b) in enumerate(self.geoms) if b > a + 1
                      and tuple(sorted((int(body[g]), int(body[h])))) not in ex]
        self.base = [(g, j) for g in self.fixed for j, (h, b) in enumerate(self.geoms) if b > 0]

    def grip(self, name):
        q, self.len = self.fingers[name]
        self.d.qpos[self.e.grip_qadr] = q

    def pinch(self, q, stands):
        """The fingers close or open with the hand at rest at q: least distance to other items and to the shelf at nine openings from open to closed."""
        (a, _), (b, _) = self.fingers["open"], self.fingers["closed"]
        self.pose(q)
        for c, g in zip(self.cells, self.cols):
            self.m.geom_pos[g, :2] = 50, 50
        for k, xy in enumerate(stands):
            self.m.geom_pos[self.cols[k], :2] = xy
        items = shelf = 0.05
        for t in np.linspace(0, 1, 9):
            self.d.qpos[self.e.grip_qadr] = a + t * (b - a)
            self.mj.mj_kinematics(self.m, self.d)
            for g, k in self.geoms:
                if k == 6:
                    items = min([items, *(self.near(g, c, items) for c in self.cols[:len(stands)])])
                    shelf = min([shelf, *(self.near(g, h, shelf) for h in self.shelf)])
        self.grip("open")
        return items, shelf

    def below(self, b, top):
        while b:
            if b == top:
                return True
            b = int(self.m.body_parentid[b])
        return False

    def pose(self, q):
        self.d.qpos[self.adr] = q
        self.mj.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    def near(self, g, h, most):
        return self.mj.mj_geomDistance(self.m, self.d, int(g), int(h), most, None)

    def ok(self, q, move, stands, wanted, held, far):
        """Are all limits kept at q with room for a motion of up to move[i] for geom i? Records the least clearance beyond the limits."""
        P, R = self.pose(q)
        lim, good = LIM, True

        def seen(what, d, need):
            self.worst[what] = min(self.worst.get(what, 9), d)
            if d < need:
                self.short = what, round(1000 * d, 3)
            return d >= need
        for c, g in zip(self.cells, self.cols):
            self.m.geom_pos[g, :2] = 50, 50
        for k, xy in enumerate(stands):
            self.m.geom_pos[self.cols[k], :2] = xy
        self.mj.mj_kinematics(self.m, self.d)
        for i, (g, _) in enumerate(self.geoms):
            for h in self.shelf:
                x = lim["shelf"] + move[i]
                good &= seen("arm to shelf", self.near(g, h, x + 0.01) - move[i], lim["shelf"])
            c, rb = self.d.geom_xpos[g], self.m.geom_rbound[g]
            for k, xy in enumerate(stands):
                x = lim["item"] + move[i]
                if np.hypot(*(c[:2] - xy)) < rb + self.r + x + 0.01:
                    good &= seen("arm to items", self.near(g, self.cols[k], x + 0.01) - move[i], lim["item"])
            if wanted is not None and np.hypot(*(c[:2] - wanted)) < rb + self.r + move[i] + 0.01:
                self.m.geom_pos[self.cols[-1], :2] = wanted
                self.mj.mj_kinematics(self.m, self.d)
                good &= seen("hand to the item it comes for", self.near(g, self.cols[-1], move[i] + 0.01) - move[i], lim["wanted"])
        if held is not None:                                                     # far: how far any point of the held item moves
            p, T = P + R @ held[0], R @ held[1]
            quat = np.zeros(4)
            self.mj.mju_mat2Quat(quat, T.ravel())
            self.d.qpos[self.free] = [*p, *quat]
            self.mj.mj_kinematics(self.m, self.d)
            for k, xy in enumerate(stands):                                      # to items as tall as the space
                x = lim["held_item"] + far
                if np.hypot(*(p[:2] - xy)) < self.m.geom_rbound[self.item] + self.r + x + 0.01:
                    good &= seen("held item to items", self.near(self.item, self.cols[k], x + 0.01) - far, lim["held_item"])
            for h in self.shelf:
                board = h == self.board and np.abs(T[:2, 2]).max() < 1e-3     # upright over the board: it may stand on it
                need = lim["board" if board else "held_shelf"]
                if board:
                    lo, hi = self.d.geom_xpos[h] - self.m.geom_size[h], self.d.geom_xpos[h] + self.m.geom_size[h]
                    tilt = np.hypot(*T[:2, 2])
                    d = p[2] - self.half - self.r * tilt - hi[2] - far
                    if d < need and (np.maximum(lo[:2] - p[:2], p[:2] - hi[:2]) > self.r + self.half * tilt + far + lim["held_shelf"]).any():
                        continue                                                 # beside it
                else:
                    d = self.near(self.item, h, max(0.0, need) + far + 0.01) - far
                good &= seen("held item to board" if board else "held item to shelf", d, need)
            self.d.qpos[self.free] = self.away
        for i, j in self.pairs:
            x = move[i] + move[j]
            good &= seen("arm to itself", self.near(self.geoms[i][0], self.geoms[j][0], x + 0.005) - x, lim["self"])
        for g, j in self.base:
            good &= seen("arm to itself", self.near(g, self.geoms[j][0], move[j] + 0.005) - move[j], lim["self"])
        return good

    def path(self, qs, stands, wanted=None, held=None, depth=14):
        """True if the whole joint path keeps all limits."""
        todo, qs = [(a, b, 0) for a, b in zip(qs[:-1], qs[1:])], np.asarray(qs)
        if len(qs) == 1:
            todo = [(qs[0], qs[0], 0)]
        while todo:
            a, b, n = todo.pop()
            half = np.abs(b - a) / 2
            self.pieces += 1
            keep = dict(self.worst)
            if self.ok((a + b) / 2, self.len @ half, stands, wanted, held, held and (self.held_len + held[2]) @ half):
                continue
            self.worst = keep
            if n >= depth:
                P, _ = self.pose((a + b) / 2)
                self.failed = P.round(4).tolist()
                self.ok((a + b) / 2, self.len @ half, stands, wanted, held, held and (self.held_len + held[2]) @ half)
                self.failed = [self.failed, *self.short]
                return False
            m = (a + b) / 2
            todo += [(a, m, n + 1), (m, b, n + 1)]
        return True


xy_of = lambda c: np.array([0.2325 + 0.075 * c[0], 0.0375 + 0.075 * (c[1] - 3)])


def legs(C, step, at, last, loading, r):
    """The paths of one step, each with what stands around it, what the open hand comes for and what it holds. Changes `at` (occupied cells). Returns (legs, from, to, kept the rule of the way in)."""
    P = [(k, None if v is None else np.asarray(v)) for k, v in step]
    get = dict(P)
    legal = abs(C.open - (2 * C.r + 2 * C.gap)) < 1e-6
    g, R = C.pose(get["reach"][-1])
    src = min(at, key=lambda c: np.hypot(*(xy_of(c) - g[:2])))
    at.remove(src)
    here, others = xy_of(src), [xy_of(c) for c in at]
    r["centre_mm"] = max(r["centre_mm"], 1000 * float(np.hypot(*(here - g[:2]))))
    item = np.array([*here, C.e.table_z + C.half])
    held = R.T @ (item - g), R.T, float(np.linalg.norm(item - g) + np.hypot(C.r, C.half))      # where it sits in the hand, and its farthest point from the grasp point
    names = [k for k, _ in P]
    carried = [v for k, v in P[names.index("close") + 1:len(P) if last else names.index("release")] if not (last and k == "carry_out")]      # with a turn outside: several pieces
    way = [("free", get["to_front"] if last else dict(P[:names.index("close")])["to_front"], others, here, None), ("in", get["reach"], others, here, None), ("carry", np.vstack(carried), others, None, held)]
    dst = None
    if last:
        way.append(("out", get["carry_out"], others, None, held))                # loading is unloading reversed: it starts at the handoff
    else:
        g2, _ = C.pose(get["retreat"][0])
        dst = min(CELLS, key=lambda c: np.hypot(*(xy_of(c) - g2[:2])))
        p2, R2 = C.pose(get["lift_carry"][-1])
        r["centre_mm"] = max(r["centre_mm"], 1000 * float(np.linalg.norm(p2 + R2 @ held[0] - [*xy_of(dst), item[2]])))
        legal &= dst not in at
        at.append(dst)
        tos = names.index("retreat")
        way += [("in", get["retreat"], others, xy_of(dst), None), ("free", P[tos + 1][1], others, xy_of(dst), None)]
    end = None
    for n, (kind, qs, *w) in enumerate(way):                                     # one joint path without gaps: a leg starts where the one before ended (at most `gap_rad` from its own first point)
        qs = np.atleast_2d(qs)
        if end is not None:
            r["gap_rad"] = max(r["gap_rad"], float(np.abs(qs[0] - end).max()))
            qs = np.vstack([end, qs])
        way[n], end = (kind, qs, *w), qs[-1]
        if kind == "in":                                                         # the way the lower limit speaks about: level, one direction, one of the heights, from x <= 0.21 m to the centre
            ends = [C.pose(q)[0] for q in (qs[0], qs[-1])]
            legal &= min(p[0] for p in ends) <= 0.21
            R0, zs = C.pose(qs[-1])[1], np.array([C.pose(q)[0][2] for q in qs])
            z0 = zs.min()
            for q in [x for p, q in zip(qs[:-1], qs[1:]) for x in (p, (p + q) / 2)]:
                p, Rq = C.pose(q)
                T = Rq @ R0.T
                r["level_deg"] = max(r["level_deg"], float(np.degrees(np.arccos(np.clip(T[2, 2], -1, 1)))))
                r["yaw_deg"] = max(r["yaw_deg"], abs(float(np.degrees(np.arctan2(T[1, 0], T[0, 0])))))
                if min(np.hypot(*(p[:2] - e[:2])) for e in ends) >= 1e-3:
                    r["height_mm"] = max(r["height_mm"], 1000 * min(abs(p[2] - z0), abs(p[2] - z0 - 0.025)))
                    legal &= p[0] <= 0.669 and abs(p[1]) <= 0.354
    return way, src, dst, bool(legal)


def closed(C, way):
    """The legs with an item in the hand once more with the fingers on the item, where their tips reach farther forward. Clearance to items and shelf: LIM["grip"]."""
    keep = dict(LIM)
    C.grip("closed")
    LIM.update(item=LIM["grip"], shelf=min(LIM["shelf"], LIM["grip"]))
    try:
        return next((kind for kind, qs, *w in way if w[2] is not None and not C.path(np.atleast_2d(qs), *w)), None)
    finally:
        LIM.update(keep)
        C.grip("open")


def exact(C, way, r):
    """Tolerances on what the rule of the way in asks for exactly, the joint limits, and the fingers at the ends."""
    good = r["level_deg"] <= 0.05 and r["yaw_deg"] <= 0.05 and r["height_mm"] <= 0.15 and r["centre_mm"] <= 0.05 and r["gap_rad"] <= 0.02
    for kind, qs, stands, wanted, held in way:
        qs = np.atleast_2d(qs)
        good &= bool((np.abs(qs[:, [0, 2, 4, 6]]) <= 3.1001).all() and (np.abs(qs[:, 1] - 0.0175) <= 2.0770).all() and (qs[:, 3] >= -0.1921).all() and (qs[:, 3] <= 3.1001).all()
                     and (qs[:, 5] >= -1.6931).all() and (qs[:, 5] <= 3.1001).all() and (qs >= C.range[:, 0] - 1e-9).all() and (qs <= C.range[:, 1] + 1e-9).all())
        if kind == "in":
            q = max((qs[0], qs[-1]), key=lambda v: C.pose(v)[0][0])              # the end at the cell
            R = C.pose(q)[1]
            az = np.degrees(np.arctan2(R[1, 2], R[0, 2])) if abs(R[2, 2]) < 0.5 else np.degrees(np.arctan2(R[1, 0], R[0, 0]))
            r["direction_deg"] = max(r.get("direction_deg", 0.0), abs((az + 11.25) % 22.5 - 11.25))
            items, shelf = C.pinch(q, stands)
            r["pinch_mm"] = [round(min(x, 1000 * y), 2) for x, y in zip(r.get("pinch_mm", (99, 99)), (items, shelf))]
    return good and r.get("direction_deg", 0) <= 0.05 and r["pinch_mm"][0] >= 1000 * LIM["item"] + 0.5 and r["pinch_mm"][1] >= 1000 * LIM["shelf"] + 0.5


def check(a):
    lay = json.load(open(a.run / "layout.json"))
    cells = [tuple(c) for c in lay["layout"]]
    LIM.update(item=a.margin, shelf=a.clear, held_item=a.margin, held_shelf=a.clear)
    rows, total = [], {}
    plans = {r["key"]: r for r in map(json.loads, (a.out / "plans.jsonl").read_text().splitlines()) if r["ok"]}
    keys = ["unload%02d" % n for n in range(len(cells))] + ["r%dc%d" % c for c in cells]
    C = None
    for key in keys[a.part[0]::a.part[1]] if a.part else keys:
        r = dict(key=key, ok=False)
        rows.append(r)
        if key not in plans:
            r["why"] = "no plan"
            continue
        t0, steps = time.process_time(), steps_of(a.out / f"{key}.npz")
        if a.open is None:
            assert len({float(dict(p)["open"]) for p in steps}) == 1
        C = C or (Checker(cells, dict(steps[0])["open"]) if a.open is None else Checker(cells, 0.036 + a.open / 500, a.open / 1000))
        assert a.open is not None or C.open == float(dict(steps[0])["open"])
        C.worst, C.pieces = {}, 0
        at = [tuple(c) for c in (lay["unload"][int(key[6:]):] if key.startswith("unload") else cells)]
        target = at[0] if key.startswith("unload") else tuple(plans[key]["target"])
        r.update(target=target, relocations=len(steps) - 1, moves=[], level_deg=0.0, yaw_deg=0.0, height_mm=0.0, centre_mm=0.0, gap_rad=0.0)
        good, legal, grip = True, True, 9.0
        for n, step in enumerate(steps):
            last = n == len(steps) - 1
            way, src, dst, fine = legs(C, step, at, last, key.startswith("unload"), r)
            legal &= fine
            if n:                                                                # from the ready pose where the step before ended
                r["gap_rad"] = max(r["gap_rad"], float(np.abs(np.atleast_2d(way[0][1])[0] - end).max()))
            end = np.atleast_2d(way[-1][1])[-1]
            good &= src == target if last else dst != target and src != target
            if not last:
                r["moves"].append([src, dst])
            for kind, qs, stands, wanted, h in way:
                if not C.path(np.atleast_2d(qs), stands, wanted, h):
                    good = False
                    r.setdefault("why", []).append([n, kind, C.failed])
            if not exact(C, way, r):
                good = False
                r.setdefault("why", []).append([n, "tolerances"])
            keep = C.worst
            C.worst = {}
            if bad := closed(C, way):
                good = False
                r.setdefault("why", []).append([n, bad, "fingers closed", C.failed])
            grip, C.worst = min(grip, C.worst.get("arm to items", 9)), keep
        r.update(ok=bool(good and legal and (len(steps) - 1 <= a.moves) and (key.startswith("unload") or target == tuple(plans[key]["target"]))), rule_of_the_way_in=bool(legal),
                 least_mm={**{k: round(1000 * v, 2) for k, v in C.worst.items()}, "closed hand to items": round(1000 * grip, 2)}, pieces=C.pieces, cpu_s=round(time.process_time() - t0, 1))
        print(json.dumps(r), flush=True)
    name = "check.json" if not a.part else f"check{a.part[0]}.json"
    (a.out / name).write_text(json.dumps(rows))
    print("loading steps", sum(r["ok"] for r in rows if r["key"][0] == "u"), "requests", sum(r["ok"] for r in rows if r["key"][0] == "r"), "of", len(cells),
          "most relocations", max(r.get("relocations", 99) for r in rows))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("plan", "check", "drop"))
    ap.add_argument("--run", type=Path, required=True, help="folder of sim.realise with layout.json")
    ap.add_argument("--moves", type=int, required=True)
    ap.add_argument("--tables")
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--clear", type=float, default=0.003)
    ap.add_argument("--turn", action="store_true", help="relocated items may also be turned outside (sim.turned)")
    ap.add_argument("--stop", action="store_true", help="plan: end at the first request without a plan; the items with the most relocations come first, loading last")
    ap.add_argument("--need", type=float, nargs=2, default=(0.005, 0.003), help="plan: clearances to items and shelf that whole paths must keep")
    ap.add_argument("--limit", type=float, default=600)
    ap.add_argument("--open", type=float, help="check: the same joint paths with the fingers open by this many mm on each side of the item, in place of the stored 6")
    ap.add_argument("--part", type=int, nargs=2, metavar=("I", "N"))
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    a.out.mkdir(parents=True, exist_ok=True)
    if a.do == "drop":
        bad, f = {r["key"] for r in json.load(open(a.out / "check.json")) if not r["ok"]}, a.out / "plans.jsonl"
        f.write_text("".join(x + "\n" for x in f.read_text().splitlines() if json.loads(x)["key"] not in bad))
        print("dropped", sorted(bad))
    else:
        plan(a) if a.do == "plan" else check(a)
