"""Serve every item of a layout in simulation from the same stocked state, with as few relocations as the tables allow.

  python -m sim.witness --layout out/two20.json --tables tables --moves 2 --out out/witness.jsonl

Routes come from the arm tables. They are refined to 2.5 mm steps, checked at every step with the source planner's own
collision tests, and executed. Within a request nothing is reset: each relocation ends at the ready pose and the next action
starts from whatever state it left. Loading is checked separately (--unload): emptying the shelf item by item with checked
routes, whose reverse is a loading sequence.
"""
import argparse
import json
import os
import time
from multiprocessing import get_context
from pathlib import Path

import mujoco
import numpy as np

from . import identity
from .arm import CELLS, NPHI, Arm
from .extract import FRONT, Monitor, Shelf, records
from .onemove import Judge, actions, cells_of, known_bad, spread
from .quick import install
from .reach import AX, AY, BIT, GX, bits


TOUCH = 0.4                       # mm: accepted contact with the shelf or another item; sim.replay allows 0.5 and measures slightly differently


def across(o, R, closing):
    """Width (m) of an item along the closing direction of the hand. The source assumes that a box stands square to the shelf; after it was
    gripped at another angle it does not."""
    if o["shape"] == "cylinder":
        return 2 * o["size"]
    return 2 * o["size"] * (abs(closing[:2] @ R[:2, 0]) + abs(closing[:2] @ R[:2, 1]))


def turned(o, R, az):
    """0 if the hand at this azimuth (deg) meets the flat sides of a box, 1 at its corners. 0 for a cylinder."""
    return 0.0 if o["shape"] == "cylinder" else round(abs(np.sin(2 * (np.radians(az) - np.arctan2(R[1, 0], R[0, 0])))), 3)


class Bench:
    mixed = False                                               # the tables are for the reference cylinder only; see sim.mixed
    clean = False                                               # True: the open hand must also stay 1 mm clear of the item it comes for, all the way in
    outside = ()                                                # distances (m): on the way to the handoff the item should keep this far in front of the shelf; if no way is found, the next, last any way
    toward = {}                                                 # item -> azimuths (deg) from which the hand may come, best first; see sim.direct

    def __init__(self, folder, margin, moves, placed=None, inventory="nominal", limit=None):
        """limit: CPU seconds for one request. Running out is reported as such and says nothing about feasibility."""
        self.arm, self.last, self.placed, self.inventory = Arm(), None, placed or {}, inventory
        self.limit, self.t0 = limit or float("inf"), 0
        self.judge = Judge(folder, margin, moves, joined=True)
        self.R = self.judge.R
        self.margin = max(self.arm.s.TS.OBJECT_MARGIN, margin - 0.002)      # between nodes; never below the source's 5 mm, or what CLEARANCES says
        self.exit, self.mix = 0.03, None                        # how far (m) the item's centre goes out before the final swing, or several, first one that works; an rng for other plans
        self.full, self.creep, self.counts = None, 0.0, None    # a captured state to start from; expected slide (m) of the item in the hand; relocation counts to try
        self.grip = 1.0                                         # where the hand closes: 1 at the item, 0 at the centre of its cell
        self.goals = (GX <= 0.17).ravel().astype(np.uint8), self.R.goal      # well in front of the items first

    def shelf(self, cells):
        objs = records(self.inventory, len(cells))
        if not self.mixed and any([o["shape"], o["size"], o["height"]] != identity.item() for o in objs):
            raise identity.Mismatch("these tables are for the reference cylinder; use sim.mixed for other items")
        s = Shelf(objs, {o["id"]: c for o, c in zip(objs, cells)}, carry="mesh")
        install(s)
        for k, c in enumerate(cells):                                          # start from where loading left the items
            if c in self.placed:
                a = s.e.obj_qadr[s.e.obj_id(f"i{k:02d}")]
                s.e.data.qpos[a:a + 2] = self.placed[c]
        mujoco.mj_forward(s.e.model, s.e.data)
        if self.full is not None:
            from .replay import restore
            restore(s.e, self.full)
        return s

    def late(self):
        return time.process_time() - self.t0 > self.limit

    def straight(self, s, d, path, R, z, first, name, approach, at):
        """The hand's way in along table nodes, ending in a straight approach: 70 mm or more as the source does
        if possible, else shorter, else along the nodes only. Every step is checked in all cases.
        at: where the hand must end. The last node is the cell centre; an item that stands elsewhere is gripped where it is."""
        where = np.searchsorted(d["first"], path, side="right") - 1
        pts = np.stack([AX[where // len(AY)], AY[where % len(AY)]], 1)
        off = np.linalg.norm(at - pts[-1]) > 0.001
        if off:
            pts[-1] = at
        last = d["key"][path[-1]] >> 3
        for back in (0.13, 0.11, 0.09, 0.07, 0.05, 0.03):
            h = pts[-1] - approach[:2] * back
            far = np.linalg.norm(pts - h, axis=1)
            for k in np.flatnonzero(far < 0.03)[np.argsort(far[far < 0.03])][:4]:
                a = self.dense(s, d, path[:k + 1], R, z, first, name=name, end=(h, last))
                b = a and self.dense(s, d, path[:0] if off else path[-1:], R, z, a[-1], name=name, start=h, end=(at, last) if off else None)
                if b:
                    return a + b
        return self.dense(s, d, path[:-1] if off else path, R, z, first, name=name, end=(at, last) if off else None)

    def dense(self, s, d, path, R, z, first, carried=None, name=None, start=None, end=None):
        """Joint path along table nodes at hand height z, checked at every step. None if a step fails.
        start: a hand position to come from instead of the first node. end: (hand position, joint-7 index) to finish at."""
        e = s.e
        where = np.searchsorted(d["first"], path, side="right") - 1
        pts = np.stack([AX[where // len(AY)], AY[where % len(AY)]], 1)
        key = d["key"][path] >> 3
        if start is not None:
            pts, key = np.vstack([start, pts]), np.r_[key[0] if len(key) else end[1], key]
        if end is not None:
            pts, key = np.vstack([pts, end[0]]), np.r_[key, end[1]]
        phi, plain = -np.pi + 2 * np.pi * key / NPHI, start is None and end is None
        q = np.array(first)
        out, lo, hi = [], e.jrange[:, 0], e.jrange[:, 1]
        home = e.obj_pos(name)[:2] if name else None

        def near(p, f, prev):
            best = None
            for b in range(8):
                x = self.arm.solve(np.array([*p, z]), R, f, b)
                if x is None:
                    continue
                if best is None or np.abs(x - prev).max() < np.abs(best - prev).max():
                    best = x
            return best

        def bad(x, p):
            if np.any(x < lo) or np.any(x > hi) or e._static_hits(x):
                return True
            if carried is not None:
                return bool(s._hits(x, self.margin))
            near = home is not None and np.linalg.norm(p - home) <= 0.14        # the planner leaves the item it comes for out of its check there
            if s._base_hits(x, self.margin, home is not None and not near):
                return True
            if not (self.clean and near):
                return False
            m, d, item = e.model, e.ik_data, int(e._obj_geoms[e.obj_id(name)][0])   # d holds x
            return any(mujoco.mj_geomDistance(m, d, int(g), item, 0.002, None) < 0.001 for g in e._robot_geoms)

        def go(p0, f0, p1, f1, prev, depth=0):
            x = near(p1, f1, prev)
            if x is None:
                self.last = p1, "no solution"
                return None
            if np.abs(x - prev).max() > 0.06:
                if depth > 5:
                    self.last = p1, "jump", np.abs(x - prev).round(3)
                    return None
                pm, fm = (p0 + p1) / 2, (f0 + f1) / 2
                a = go(p0, f0, pm, fm, prev, depth + 1)
                b = a and go(pm, fm, p1, f1, a[-1], depth + 1)
                return a + b if b else None
            if bad(x, p1):
                self.last = p1, e._static_hits(x), s._base_hits(x, s.TS.OBJECT_MARGIN, True), carried is not None and s._hits(x)
                return None
            return [x]
        s.carried = carried
        try:
            start = near(pts[0], phi[0], q)                 # q may belong to a hand height 25 mm away
            if start is None or bad(start, pts[0]):
                self.last = pts[0], "start", start is None or (e._static_hits(start), s._base_hits(start, s.TS.OBJECT_MARGIN, True))
                return None
            out.append(start)
            i, end = 0, len(pts) - 1
            while i < end:
                j = end                                                 # longest straight piece that stays clear
                while True:
                    leg, prev = [], out[-1]
                    n = max(1, int(np.ceil(max(np.linalg.norm(pts[j] - pts[i]) / 0.0025, abs(phi[j] - phi[i]) / 0.03))))
                    for m in range(1, n + 1):
                        a, b = (m - 1) / n, m / n
                        step = go(pts[i] + (pts[j] - pts[i]) * a, phi[i] + (phi[j] - phi[i]) * a,
                                  pts[i] + (pts[j] - pts[i]) * b, phi[i] + (phi[j] - phi[i]) * b, prev)
                        if step is None:
                            leg = None
                            break
                        leg += step
                        prev = step[-1]
                    # the piece must end on the branch the route continues on
                    if leg and (j == end or not plain or near(pts[j + 1], phi[j + 1], leg[-1]) is not None
                                and np.abs(np.array(d["q"][path[j]]) - leg[-1]).max() < 0.35):
                        break
                    if j == i + 1:
                        return None
                    j = i + max(1, (j - i) * 2 // 3)
                out += leg
                i = j
            return out
        finally:
            s.carried = None

    def vertical(self, s, q, p, R, z0, z1):
        """Straight up or down at a fixed joint-7 angle. The item rests on the board at one end, so only the arm is checked."""
        out = [np.array(q)]
        for z in np.linspace(z0, z1, 11):
            best = None
            for b in range(8):
                x = self.arm.solve(np.array([*p, z]), R, out[-1][6], b)
                if x is not None:
                    if best is None or np.abs(x - out[-1]).max() < np.abs(best - out[-1]).max():
                        best = x
            if best is None or np.abs(best - out[-1]).max() > 0.1 or s.e._static_hits(best):
                return None
            if s._base_hits(best, s.TS.OBJECT_MARGIN, False):
                return None
            out.append(best)
        return out[1:]

    def options(self, find, first=None, allowed=None):
        """Routes in every table and arm branch, first those that end well in front of the shelf. first: tables with small values come first.
        allowed: only tables of these azimuths, in this order."""
        done, tables = set(), self.R.t if self.mix is None else [self.R.t[k] for k in self.mix.permutation(len(self.R.t))]
        if first:
            tables = sorted(tables, key=first)
        if allowed is not None:
            tables = sorted((d for d in tables if d["az"] % 360 in allowed), key=lambda d: allowed.index(d["az"] % 360))
        for pick in range(4):
            for goal in self.goals:
                for d in tables:
                    if self.late():
                        self.why.append("time limit")
                        return
                    if (d["k"], pick) in done:
                        continue
                    self.R.goal = goal
                    try:
                        r = find(self.R, d, pick)
                    finally:
                        self.R.goal = self.goals[1]
                    if r is not None:
                        done.add((d["k"], pick))
                        yield d, r

    def free(self, s, a, b):
        for seed in range(8):
            q, _ = s.free(a, b, seed)
            if q is not None:
                return q
        return None

    def plan(self, s, name, cell, others, goal=None, strict=True):
        """Yield executable plans to deliver the item, or to put it at cell `goal`.
        strict: a delivered item is carried upright until all of it is outside, before the joint-space move to the handoff."""
        e, t = s.e, CELLS.index(tuple(cell))
        e._focus(e.obj_id(name))
        grasps = {(g["azimuth_deg"], g["grasp_level"]): g for g in s.grasps(name)}   # their order depends on the item
        if goal is None:
            find = lambda R, d, i: (lambda r: r[2] if r[0] else None)(R.leaves(t, others, d, path=True, pick=i))
        else:
            find = lambda R, d, i: None if i else R.park(t, CELLS.index(tuple(goal)), others, d)[0]
        why, stands, o = [], e.data.body(name).xmat.reshape(3, 3).copy(), s.objs[name]
        self.why = why
        for g in grasps.values():
            g["width"] = across(o, stands, g["closing"])
            g["open_width"] = g["width"] + 2 * s.TS.FINGER_CLEARANCE
        for d, r in self.options(find, (lambda d: turned(o, stands, d["az"])) if self.full is not None else None, self.toward.get(name)):
            g = grasps[d["az"], str(d["level"])]
            R, pg, lift = g["R"], np.array(g["position"]), s.TS.CARRY_LIFT
            pg[:2] = e.cell_xy(cell) + self.grip * (pg[:2] - e.cell_xy(cell))
            e._check_width = g["open_width"]
            carry, (din, entry) = r if goal is None else (r[1], r[0])
            held = e.obj_id(name), R.T @ (e.obj_pos(name) - pg) + [0, 0, self.creep], R.T @ stands
            try:
                q0 = np.array(din["q"][entry[0]], float)
                reach = self.straight(s, din, entry, R, pg[2], q0, name, g["approach"], pg[:2])       # at grasp height, else above and down
                if reach is None:
                    reach = self.straight(s, din, entry, R, pg[2] + lift, q0, name, g["approach"], pg[:2])
                    down = reach and self.vertical(s, reach[-1], pg[:2], R, pg[2] + lift, pg[2])
                    if not down:
                        why.append("approach" if reach is None else "down")
                        continue
                    reach = reach + down
                up = self.vertical(s, reach[-1], pg[:2], R, pg[2], pg[2] + lift)
                end = None
                if goal is None and strict:
                    n = int(np.searchsorted(d["first"], carry[-1], side="right")) - 1
                    end = [(np.array([FRONT - x, AY[n % len(AY)]]), d["key"][carry[-1]] >> 3) for x in np.atleast_1d(self.exit)]
                away = np.linalg.norm(pg[:2] - e.cell_xy(cell)) > 0.001
                for x in end or [None]:
                    if out := up and self.dense(s, d, carry, R, pg[2] + lift, up[-1], held, start=pg[:2] if away else None, end=x):
                        break
                if not out:
                    why.append("carry" if up else "lift")
                    continue
                start = self.free(s, s.q_ref, reach[0])
                if start is None:
                    why.append("free move in")
                    continue
                head = [("open", g["open_width"]), ("to_front", start), ("reach", reach), ("close", None)]
                if goal is None:
                    found, wall = 0, (*self.outside, None)
                    for seed, keep in [(k, m) for m in wall for k in range(8 if m is None else 2)]:      # a few different ways to the handoff
                        s.carried, e._check_width, s.outside = held, g["open_width"], keep
                        home, _ = s.free(out[-1], s.q_off, seed)
                        s.carried = s.outside = None
                        if home is not None:
                            found += 1
                            yield dict(az=g["azimuth_deg"], level=g["grasp_level"], plan=head + [("lift_carry", up + out), ("carry_out", home)])
                        if found == 3:
                            break
                    if not found:
                        why.append("free move out")
                    continue
                xy = e.cell_xy(goal)
                low = self.vertical(s, out[-1], xy, R, pg[2] + lift, pg[2])
                if not low:
                    why.append("lower")
                    continue
                snap = e.data.qpos.copy()                                       # look at the scene as it will be
                a = e.obj_qadr[e.obj_id(name)]
                e.data.qpos[a:a + 2] = xy
                mujoco.mj_forward(e.model, e.data)
                try:
                    # the way out is a checked way in, reversed, on the arm branch the hand is on
                    dout, away = r[2]
                    qs = np.array(dout["q"][away[0]], float)
                    back = self.straight(s, dout, away, R, pg[2], qs, name, g["approach"], xy)
                    if back is None:
                        back = self.straight(s, dout, away, R, pg[2] + lift, qs, name, g["approach"], xy)
                        drop = back and self.vertical(s, back[-1], xy, R, pg[2] + lift, pg[2])
                        back = drop and back + drop
                    back = back[::-1] if back and np.abs(back[-1] - low[-1]).max() < 0.02 else None
                    ready = back and self.free(s, back[-1], s.q_ref)
                finally:
                    e.data.qpos[:] = snap
                    mujoco.mj_forward(e.model, e.data)
                if ready:
                    yield dict(az=g["azimuth_deg"], level=g["grasp_level"],
                               plan=head + [("lift_carry", up + out + low), ("release", g["open_width"]), ("retreat", back), ("to_front", ready)])
                else:
                    why.append("free move back" if back else "retreat")
            finally:
                e._check_width, s.carried, s.outside = None, None, None

    def serve(self, cells, target, moves, tries=6):
        """One request from the stocked state: the relocations in `moves`, then the delivery."""
        s = self.shelf(cells)
        e, at, rec, steps = s.e, {c: f"i{k:02d}" for k, c in enumerate(cells)}, dict(target=target, moves=moves, runs=[], why=[]), []
        for src, dst in [*moves, (target, None)]:
            name, others = at.pop(tuple(src)), 0
            others = bits(CELLS.index(c) for c in at)
            home = {n: e.obj_pos(n) for n in e.obj_index}
            state = e.data.qpos.copy(), e.data.qvel.copy(), e.data.ctrl.copy(), e.data.act.copy()
            good = False
            for p in self.first(self.plan(s, name, src, others, goal=dst), tries):
                watch = Monitor(s, name, home, gaps=False)
                r = s.execute(name, p, monitor=watch)
                light = max(r["touch"].values(), default=0) <= TOUCH
                good = light and bool(r["verified"]) and watch.tilt < 10 if dst is None else light and (       # the same tilt limit as sim.replay
                    (e.cell_of(name) or ())[:2] == tuple(dst) and r["max_moved_mm"] <= 4
                    and not r["aperture_violations"] and abs(float(e.obj_pos(name)[2]) - e.table_z - s.objs[name]["height"] / 2) < 0.003
                    and bool(np.max(np.abs(e.q_now() - s.q_ref)) < 0.05))
                off = None if dst is None else round(1000 * float(np.linalg.norm(e.obj_pos(name)[:2] - e.cell_xy(dst))), 1)
                rec["runs"].append(dict(item=src, to=dst, az=p["az"], level=p["level"], ok=good, off_mm=off, tilt_until_out=round(watch.tilt, 1), **r))
                if good:
                    steps.append(p["plan"])
                    break
                # a failed trial is discarded and another route is tried from the state before it
                e.data.qpos[:], e.data.qvel[:], e.data.ctrl[:], e.data.act[:] = state
                e.held = None
                mujoco.mj_forward(e.model, e.data)
            if not good:
                return dict(rec, ok=False, why=[src, dst, self.why])
            if dst is not None:
                at[tuple(dst)] = name
        return dict(rec, ok=True, steps=steps)

    def unload(self, cells, order, n, tries=16):
        """An executed route for item number n of this unloading order, after the ones before it have gone.
        Reversed, the routes load the shelf. Trials that failed are kept in the record."""
        s = self.shelf(cells)
        e, left = s.e, [tuple(c) for c in order[n:]]
        for k, c in enumerate(cells):
            if c not in left:
                a = e.obj_qadr[e.obj_id(f"i{k:02d}")]
                e.data.qpos[a:a + 3] = [3 + 0.2 * k, 3, s.objs[f"i{k:02d}"]["height"] / 2]
        mujoco.mj_forward(e.model, e.data)
        c = left[0]
        name, start, runs = f"i{cells.index(c):02d}", e.data.qpos.copy(), []
        home, inside = {q: e.obj_pos(q) for q in e.obj_index}, [f"i{cells.index(q):02d}" for q in left[1:]]
        for p in self.first(self.plan(s, name, c, bits(CELLS.index(x) for x in left[1:])), tries):
            watch = Monitor(s, name, home, gaps=False)
            r = s.execute(name, dict(plan=p["plan"][:-1]), monitor=watch)      # loading starts upright at the front, not at the handoff pose
            moved = max([1000 * float(np.linalg.norm(e.obj_pos(q) - home[q])) for q in inside], default=0)
            ok = r["held"] and not r["aperture_violations"] and moved <= 4 \
                and max(r["touch"].values(), default=0) <= TOUCH and watch.tilt < 10
            runs.append(dict(az=p["az"], level=p["level"], ok=bool(ok), slip_mm=r["slip_mm"], tilt=round(watch.tilt, 1), moved_mm=round(moved, 1), touch=r["touch"]))
            if ok:
                return dict(cell=c, ok=True, trials=runs), [p["plan"]]
            e.data.qpos[:], e.data.qvel[:], e.held = start, 0, None
            e.q_cmd = s.q_ref.copy()
            e.data.ctrl[e.act_arm] = e.q_cmd
            mujoco.mj_forward(e.model, e.data)
        return dict(cell=c, ok=False, trials=runs, why=self.why), None

    @staticmethod
    def first(it, n):
        for k, x in enumerate(it):
            if k >= n:
                return
            yield x


B = None


def init(*args):
    global B
    B = Bench(*args)


def job(j):
    t0, (key, cells, target, moves, order) = time.time(), j
    B.t0 = time.process_time()
    try:
        if target is None:
            r, plans = B.unload(cells, order, moves)
            return dict(r, key=key, seconds=round(time.time() - t0)), plans
        t, s = CELLS.index(target), bits(CELLS.index(c) for c in cells)
        tried, dead = [], []
        for k in range(moves + 1) if B.counts is None else B.counts:           # fewest relocations first
            n = 0
            # with a time limit, that decides: 400 sequences may all start with one move that is already known to fail
            again = bool(tried) or B.counts is not None                        # shorter plans exist but failed when executed, or are not asked for
            seqs = B.first(B.judge.sequences(s, t, k, exact=again), 400 if B.limit == float("inf") else 100_000)
            if again:
                seqs = spread([q for q in B.first(seqs, 5000) if len(q) == k], target)
            if B.mix is not None:
                seqs = [q for q in B.first(seqs, 2000) if len(q) == k]
                seqs = [seqs[i] for i in B.mix.permutation(len(seqs))]
            for seq in seqs:
                if B.late():
                    break
                if len(seq) != k or known_bad(seq, target, dead):              # the same start fails the same way
                    continue
                if n == 12:
                    break
                n += 1
                rec = B.serve(cells, target, seq)
                if rec["ok"]:
                    return dict({x: v for x, v in rec.items() if x != "steps"}, key=key, tried=tried, seconds=round(time.time() - t0)), rec["steps"]
                dead.append(actions(seq, target)[:sum(x["ok"] for x in rec["runs"]) + 1])
                tried.append((seq, rec["why"], [(x["ok"], x["slip_mm"], x["max_moved_mm"], x["aperture_violations"]) for x in rec["runs"]]))
        return dict(key=key, target=target, ok=False, tried=tried, time_limit=B.late(), seconds=round(time.time() - t0)), None
    except Exception:
        import traceback
        return dict(key=key, target=target, ok=False, error=traceback.format_exc()[-1500:]), None


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True)
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--moves", type=int, required=True)
    ap.add_argument("--unload", action="store_true", help="also check the loading order")
    ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=7)
    ap.add_argument("--tag", default="")
    ap.add_argument("--placed", help="output of sim.replay --load: start from those positions")
    ap.add_argument("--only", help="one target, as row,column")
    ap.add_argument("--inventory", default="nominal", help="a name from sim.scenes, or a JSON list of object records in the order of the cells")
    ap.add_argument("--limit", type=float, help="CPU seconds per request")
    a = ap.parse_args()
    lay = json.load(open(a.layout))
    cells = [tuple(c) for c in lay["layout"]]
    os.nice(15)
    out = Path(a.out)
    traces = out.parent / "witness_traces"
    traces.mkdir(exist_ok=True)
    jobs = [(f"{a.tag}r{c[0]}c{c[1]}", cells, c, a.moves, None) for c in reversed(cells)]
    if a.only:
        jobs = [j for j in jobs if "{},{}".format(*j[2]) == a.only]
    placed = a.placed and {tuple(r["cell"]): r["xy"] for r in map(json.loads, open(a.placed))}
    if a.unload:
        jobs = [(f"{a.tag}unload{n:02d}", cells, None, n, lay["unload"]) for n in range(len(cells))] + jobs
    done = {json.loads(x)["key"] for x in out.read_text().splitlines()} if out.exists() else set()
    jobs = [j for j in jobs if j[0] not in done]
    with get_context("spawn").Pool(min(a.workers, 8), init, (a.tables, a.margin, a.moves, placed, a.inventory, a.limit)) as pool, out.open("a") as f:
        for r, steps in pool.imap_unordered(job, jobs):
            f.write(json.dumps(r) + "\n"); f.flush()
            if steps:
                np.savez_compressed(traces / (r["key"].replace("/", "_") + ".npz"),
                                    **{f"{i}_{k:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float32)
                                       for i, plan in enumerate(steps) for k, (ph, v) in enumerate(plan)})
            print(r["key"], "ok" if r["ok"] else "FAIL", r.get("moves"), [(x["ok"], x["slip_mm"], x["max_moved_mm"], x["off_mm"]) for x in r.get("runs", [])],
                  r.get("seconds"), "" if r["ok"] else str(r.get("tried", r.get("why")))[:900], r.get("error", ""), flush=True)
