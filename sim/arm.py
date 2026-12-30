"""Exact arm layer: every xArm7 configuration at a level hand pose, for any layout of identical cylinders.

The arm has seven joints and a hand pose fixes six numbers, so one number is free. With joint 7 fixed the other six
joints have at most eight solutions in closed form. A table over hand position and joint 7 therefore holds every arm
configuration up to the grid spacing, with no IK starts. Items are full-height columns here, as in the source planner, so each
configuration stores the set of cells it cannot share with an item, and any layout is answered from the same table.

  python -m sim.arm --out tables            (one file per yaw and grasp height)
"""
import argparse
import ctypes as C
import hashlib
import os
import subprocess
from multiprocessing import get_context
from pathlib import Path

import mujoco
import numpy as np

from . import identity
from .extract import FRONT, HALF_WIDTH, STRIP, Shelf
from .scenes import inventory
from .source import teacher

CELLS = [(r, c) for r in range(6) for c in range(6)]
STEP = float(os.environ.get("ARM_MM", 7.5)) / 1000        # must divide the 75 mm pitch, so that cell centres are nodes
NPHI = int(os.environ.get("ARM_NPHI", 72))
AX = 0.2325 + STEP * np.arange(-round(0.075 / STEP), round(0.435 / STEP))
AY = 0.0375 + STEP * np.arange(-round(0.39 / STEP), round(0.315 / STEP) + 1)
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))


def library():
    here = Path(__file__).parent / "native"
    root = Path(mujoco.__file__).parent
    tag = hashlib.sha256((here / "arm.cc").read_bytes() + mujoco.__version__.encode()).hexdigest()[:12]     # file times do not survive a copy
    so = Path(os.environ.get("ARM_BUILD", here)) / f"arm-{tag}.so"
    if not so.exists():
        lib = next(root.glob("libmujoco.so.*"))
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-shared", "-fPIC", f"-I{root / 'include'}", str(here / "arm.cc"),
                        str(lib), f"-Wl,-rpath,{root}", "-o", str(tmp)], check=True)
        tmp.replace(so)
    L = C.CDLL(str(so))
    L.world.restype = L.table.restype = C.c_void_p
    return L


class Arm:
    """The planner's models with an item in all 36 cells, handed to the native code."""

    def __init__(self, tmp="/tmp", hardware=False, width=None):
        """hardware: use the arm's own joint limits instead of the source planner's (3.1 rad on every joint).
        width: opening of the fingers (m). None as in the source planner: 6 mm wider than the item on each side towards items, fully open towards the shelf."""
        objs = inventory("nominal", 25)
        objs = [dict(objs[0], id=f"i{k:02d}") for k in range(36)]
        self.s = s = Shelf(objs, {o["id"]: c for o, c in zip(objs, CELLS)}, carry="mesh")
        self.L, e, TS = library(), s.e, s.TS
        self.e, m, ck = e, e.model, e.static_ck
        pm = ck.m
        self.grasps = s.grasps("i00")
        given, width = width, width or self.grasps[0]["open_width"]
        body = lambda M, g: M.body(M.geom_bodyid[g]).name
        hand = {m.body(b).name for b in e._subtree(m, m.body(TS.HAND_ROOT).id)}
        frame = lambda n: 8 if n in hand else int(n[4:]) if n[4:].isdigit() else 0
        gm = [int(g) for g in e._robot_geoms if frame(body(m, g))]
        gs, used = [], set()
        for g in gm:                                       # the same geom in the planner's static model
            q = next(k for k in range(pm.ngeom) if k not in used and body(pm, k) == body(m, g) and pm.geom_type[k] == m.geom_type[g]
                     and np.allclose(pm.geom_pos[k], m.geom_pos[g], atol=1e-6) and np.allclose(pm.geom_size[k], m.geom_size[g], atol=1e-6)
                     and pm.geom_contype[k] == m.geom_contype[g])
            used.add(q); gs.append(q)
        # pairs the source's structure check looks at, with MuJoCo's own contact filters
        weld, par = pm.body_weldid, pm.body_parentid
        excl = {tuple(sorted((int(x) >> 16, int(x) & 0xFFFF))) for x in pm.exclude_signature}
        pairs = []
        for a in range(pm.ngeom):
            for b in range(a + 1, pm.ngeom):
                ra, rb = ck.role[a], ck.role[b]
                if not (ra or rb) or not (pm.geom_contype[a] & pm.geom_conaffinity[b] or pm.geom_contype[b] & pm.geom_conaffinity[a]):
                    continue
                x, y = int(pm.geom_bodyid[a]), int(pm.geom_bodyid[b])
                wx, wy = weld[x], weld[y]
                if wx == wy or tuple(sorted((x, y))) in excl or wx and wy and (wx == weld[par[wy]] or wy == weld[par[wx]]):
                    continue
                if ra and rb and ck.group[a] == ck.group[b]:
                    continue
                pairs.append((a, b, frame(body(pm, a)), frame(body(pm, b)), 0.0 if ra and rb else TS.STATIC_MARGIN))
        self.pairs, self.gm, self.gs, self.fr = pairs, gm, gs, [frame(body(m, g)) for g in gm]
        qpos = e.data.qpos.copy()
        qpos[e.qadr] = s.q_ref
        qpos[e.grip_qadr] = e._finger_q(width)
        sq = ck.d.qpos.copy()
        sq[ck.qadr] = s.q_ref
        if given:
            names = [m.joint(int(np.flatnonzero(m.jnt_qposadr == q)[0])).name for q in e.grip_qadr]
            sq[[pm.jnt_qposadr[pm.joint(n).id] for n in names]] = e._finger_q(given)
        # geom and pad poses relative to link 7
        self.rel = []
        for M, q, ids in ((m, qpos, gm), (pm, sq, gs)):
            d = mujoco.MjData(M)
            d.qpos[:] = q
            mujoco.mj_kinematics(M, d)
            b = M.body("link7").id
            R, p = d.xmat[b].reshape(3, 3), d.xpos[b]
            self.rel.append(((d.geom_xpos[ids] - p) @ R, R.T @ d.geom_xmat[ids].reshape(-1, 3, 3)))
            if M is m:
                self.site = R.T @ d.site_xmat[e.site_id].reshape(3, 3), R.T @ (d.site_xpos[e.site_id] - p)
        a, b = Path(tmp) / f"scene{os.getpid()}.mjb", Path(tmp) / f"static{os.getpid()}.mjb"
        mujoco.mj_saveModel(m, str(a), None); mujoco.mj_saveModel(pm, str(b), None)
        i32 = lambda v: np.array(v, np.int32)
        cols = i32(e._col_ids)
        A = [i32(v) for v in (gm, gs, self.fr)] + [i32(v) for v in list(zip(*pairs))[:4]]
        lim = np.array([p[4] for p in pairs], float)
        for c, k in zip(CELLS, cols):
            m.geom_pos[k, :2] = e.cell_xy(c)
        mujoco.mj_saveModel(m, str(a), None)
        lim7 = np.array([m.jnt_range[m.joint(f"joint{k}").id] for k in range(1, 8)]) if hardware else e.jrange
        self.lo, self.hi = (np.ascontiguousarray(lim7[:, k], float) for k in (0, 1))
        self.w = self.L.world(str(a).encode(), str(b).encode(), P(cols, C.c_int), len(cols), *[P(v, C.c_int) for v in A[:3]], len(gm),
                              *[P(v, C.c_int) for v in A[3:]], P(lim, C.c_double), len(pairs), int(e._obj_geoms[0][0]),
                              P(qpos, C.c_double), P(sq, C.c_double), P(self.lo, C.c_double), P(self.hi, C.c_double))
        assert self.w, "models did not load"
        a.unlink(); b.unlink()
        self.buf = np.zeros(8 * 720, np.int32), np.zeros((8 * 720, 7), np.float32), np.zeros(8 * 720, np.uint64)

    def link7(self, p, R):
        R7 = R @ self.site[0].T
        return np.ascontiguousarray(R7), p - R7 @ self.site[1]

    def solve(self, p, R, q7, branch):
        R7, p7 = self.link7(np.asarray(p, float), R)
        q = np.zeros(7)
        ok = self.L.solve(P(R7, C.c_double), P(p7, C.c_double), C.c_double(q7), branch, P(q, C.c_double))
        return q if ok else None

    def pose(self, p, R, nphi=None, margin=None, item=None):
        """Every arm configuration clear of the shelf and itself: key = 8 * joint-7 index + branch, joints, cells that
        links 1-6 block; and the cells that link 7 and the gripper block, which depend on the pose alone."""
        nphi, margin = nphi or NPHI, self.s.TS.OBJECT_MARGIN if margin is None else margin
        R7, p7 = self.link7(np.asarray(p, float), R)
        G = []
        for x, r in self.rel:
            G += [np.ascontiguousarray(x @ R7.T + p7), np.ascontiguousarray(R7 @ r)]
        it = None if item is None else np.array(item, float)
        (k, q, mask), hand = self.buf, C.c_uint64()
        n = self.L.pose(C.c_void_p(self.w), P(R7, C.c_double), P(p7, C.c_double), *[P(g, C.c_double) for g in G], nphi, C.c_double(margin),
                        None if it is None else P(it, C.c_double), C.c_double(self.s.TS.STATIC_MARGIN), len(k), P(k, C.c_int32),
                        P(q, C.c_float), P(mask, C.c_uint64), C.byref(hand))
        assert n >= 0
        return k[:n].copy(), q[:n].copy(), mask[:n].copy(), hand.value


ARM = None


def build(job):
    global ARM
    k, out, margin, hardware, flat, made = job
    f = Path(out) / f"t{k:02d}.npz"
    if identity.kept(f, made):
        return k, -1
    ARM = ARM or Arm(hardware=hardware)
    g = ARM.grasps[k]
    lift = ARM.s.TS.CARRY_LIFT
    if flat:                                                                   # the hand at the grasp height itself
        lift = 0
    z, zi = g["position"][2] + lift, ARM.e.obj_pos("i00")[2] + lift
    first, K, Q, M, H = [0], [], [], [], []
    for x in AX:
        for y in AY:
            a, b, c, h = ARM.pose(np.array([x, y, z]), g["R"], margin=margin, item=(x, y, zi))
            K.append(a); Q.append(b); M.append(c); H.append(h); first.append(first[-1] + len(a))
    # configurations that are also clear at the grasp itself, one lift lower, at each cell
    low = np.zeros(first[-1], bool)
    K = np.concatenate(K)
    for r, c in CELLS:
        x, y = 0.2325 + 0.075 * r, 0.0375 + 0.075 * (c - 3)
        n = int(np.argmin(abs(AX - x))) * len(AY) + int(np.argmin(abs(AY - y)))
        low[first[n]:first[n + 1]] = np.isin(K[first[n]:first[n + 1]], ARM.pose(np.array([x, y, z - lift]), g["R"], margin=margin)[0])
    identity.savez(f, made, low=low, first=np.array(first, np.int32), key=K, q=np.concatenate(Q), mask=np.concatenate(M), hand=np.array(H, np.uint64),
             az=g["azimuth_deg"], level=g["grasp_level"], margin=margin, step=STEP, nphi=NPHI, hardware=hardware)
    return k, first[-1]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--threads", "--workers", type=int, default=min(8, identity.CORES), help="processes, one thread each")
    ap.add_argument("--margin", type=float)
    ap.add_argument("--hardware", action="store_true", help="the arm's own joint limits instead of the planner's")
    ap.add_argument("--flat", action="store_true", help="hand at grasp height, for the empty hand's way in and out; use DIR/flat")
    a = ap.parse_args()
    identity.threads(a.threads)
    out, kind = Path(a.out), "flat" if a.flat else "table"
    if (out.name == "flat") != a.flat:
        ap.error("--flat tables go to DIR/flat, and only they do")
    margin = teacher()[1].OBJECT_MARGIN if a.margin is None else a.margin
    made = dict(source=identity.source(kind), margin=margin, step=STEP, nphi=NPHI, hardware=a.hardware, flat=a.flat, item=identity.item())
    if a.flat:                                                                 # they belong to the tables one level up
        identity.compare({k: identity.read(out.parent)["table"][k] for k in identity.SETTINGS}, {k: made[k] for k in identity.SETTINGS}, str(out.parent))
    out.mkdir(parents=True, exist_ok=True)
    library()
    os.nice(15)
    with get_context("spawn").Pool(min(a.threads, 32)) as pool:
        for k, n in pool.imap_unordered(build, [(k, a.out, margin, a.hardware, a.flat, made) for k in range(32)]):
            print(k, n, flush=True)
    identity.record(out.parent if a.flat else out, kind)
