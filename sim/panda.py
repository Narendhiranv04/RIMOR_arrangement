"""A second arm at the same shelf: the Franka Panda with the xArm's gripper, its shoulder where the xArm7 has its own. Grid tables only, no limit for continuous motion.

  python -m sim.panda check --model panda.xml                                  the closed-form solution and the models against MuJoCo
  python -m sim.panda tables --model panda.xml --out grid/panda                as sim.moved, about as long
  python -m sim.panda capacity --grid grid/panda --moves 0 1                   items that fit on the grid: relocations inside, and removal alone

--model: the Panda without a hand from the MuJoCo Menagerie (bodies link0 to link7, collision meshes in group 3). It is only read. What is the same as for the xArm7: gripper, its
opening, grasps, shelf, ceiling, items, clearances, grid. What differs: links, joint limits (the Panda's own), and the flange, on which the gripper sits as Franka's own hand does,
turned by -45 degrees. Bounds of sim.fine are derived for the xArm7 and are not used here.
"""
import argparse
import ctypes as C
import os
import tempfile
from pathlib import Path

import numpy as np

from .moved import Moved, build, cover

FLANGE, SHOULDER = 0.107, 0.387
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))


CHAIN = (                                              # the same chain as the xArm7's with other lengths, axis 5 reversed and the last axis turned the other way
    ("SZ = 0.387, D3 = 0.293, A3 = 0.0525, A4 = 0.0775, D5 = 0.3425, A6 = 0.076, D6 = 0.097", "SZ = 0.387, D3 = 0.316, A3 = 0.0825, A4 = -0.0825, D5 = -0.384, A6 = 0.088, D6 = 0"),
    ("mul(mul(R7, rz(-q7)), RXP)", "mul(mul(R7, rz(-q7)), RXN)"),
    ("if (q4 < -0.5) q4 += 2*M_PI;", ""),
    ("mul(T(mul(R4, RXP)), R6)", "mul(T(mul(R4, RXN)), R6)"),
    ("if (q[5] < -1.693)", "if (q[5] < -0.5)"),
    ("F.R[5] = mul(mul(R4, RXP), rz(q[4]))", "F.R[5] = mul(mul(R4, RXN), rz(q[4]))"))


def native():
    """native/arm.cc with the Panda's chain. That file itself stays as it is: stored tables of the xArm7 carry its hash. check() compares the result with MuJoCo."""
    from . import arm
    here = Path(arm.__file__).parent
    text = (here / "native/arm.cc").read_text()
    for old, new in CHAIN:
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    with tempfile.TemporaryDirectory() as d:
        (Path(d) / "native").mkdir()
        (Path(d) / "native/arm.cc").write_text(text)
        os.environ.setdefault("ARM_BUILD", str(here / "native"))
        real, arm.__file__ = arm.__file__, f"{d}/arm.py"
        try:
            return arm.library()
        finally:
            arm.__file__ = real


def flat(geoms, meshes, items):
    """A model with every geom in the world body, for distances only. geoms: (name, type, size, pos, quat, mesh)."""
    import mujoco
    S = mujoco.MjSpec()
    for name, v in meshes.items():
        x = S.add_mesh(name=name)
        x.uservert = np.asarray(v, float).ravel()
        x.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX
    for name, kind, size, pos, quat, mesh in geoms:
        g = S.worldbody.add_geom(name=name, type=kind, size=size, pos=pos, quat=quat)
        if mesh:
            g.meshname = mesh
    S.worldbody.add_body(name="b", pos=[9, 9, 9]).add_geom(name="b", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0])
    S.bodies[1].add_freejoint()
    return S.compile()


class Panda(Moved):
    def __init__(self, xml, clear=0.003, hand="planner", ranges=None):
        import mujoco
        super().__init__((0, 0, 0), clear, hand)
        self.L = native()
        m, pm = self.e.model, self.e.static_ck.m
        M = self.M = mujoco.MjModel.from_xml_path(str(xml))
        links = []
        for g in range(M.ngeom):
            n = M.body(M.geom_bodyid[g]).name
            if M.geom_group[g] == 3 and n.startswith("link"):
                i = M.geom_dataid[g]
                v = M.mesh_vert[M.mesh_vertadr[i]:M.mesh_vertadr[i] + M.mesh_vertnum[i]].astype(float)
                R = np.zeros(9)
                mujoco.mju_quat2Mat(R, M.geom_quat[g])
                links.append((int(n[4:]), v @ R.reshape(3, 3).T + M.geom_pos[g]))
        assert {f for f, _ in links} == set(range(8))
        c, s = np.cos(-np.pi / 4), np.sin(-np.pi / 4)
        Q, off = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.array([0, 0, FLANGE])
        self.site = Q @ self.site[0], Q @ self.site[1] + off
        old = [k for k, f in enumerate(self.fr) if f == 8]
        arm = [(f, v) for f, v in links if f]
        self.fr = [f for f, _ in arm] + [8] * len(old)
        self.rel = [(np.concatenate([np.zeros((len(arm), 3)), x[old] @ Q.T + off]), np.concatenate([np.tile(np.eye(3), (len(arm), 1, 1)), Q @ r[old]])) for x, r in self.rel]
        fixed = sorted({p[i] for p in self.pairs for i in (0, 1) if p[2 + i] == 0 and p[4] > 0})      # shelf and ceilings of the planner's model
        zero, box, mesh, cyl, plane = [0, 0, 0], mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_MESH, mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_PLANE
        own = [g for g in fixed if pm.geom_bodyid[g] or pm.geom_type[g] == cyl]   # the xArm's first link and the post under it: the Panda's own first link takes their place
        assert len(own) == 2, own
        fixed = [g for g in fixed if g not in own]
        meshes = {f"p{j}": v for j, (f, v) in enumerate(arm)}
        base = [v + [0, 0, SHOULDER - 0.333] for f, v in links if f == 0]
        meshes.update({f"base{j}": v for j, v in enumerate(base)})
        files, ids, data = [], [], []
        for model, src in ((m, self.gm), (pm, self.gs)):
            G = [(f"p{j}", mesh, zero, zero, [1, 0, 0, 0], f"p{j}") for j in range(len(arm))]
            more = {}
            for j, k in enumerate(old):
                g = int(src[k])
                if model.geom_type[g] == mesh:
                    i = model.geom_dataid[g]
                    more[f"h{j}"] = model.mesh_vert[model.mesh_vertadr[i]:model.mesh_vertadr[i] + model.mesh_vertnum[i]].astype(float)
                    G.append((f"h{j}", mesh, zero, zero, [1, 0, 0, 0], f"h{j}"))
                else:
                    assert model.geom_type[g] == box
                    G.append((f"h{j}", box, model.geom_size[g], zero, [1, 0, 0, 0], None))
            G += [(f"base{j}", mesh, zero, zero, [1, 0, 0, 0], f"base{j}") for j in range(len(base))]
            for g in fixed:
                assert int(pm.geom_type[g]) in (int(box), int(plane)) and pm.geom_bodyid[g] == 0
                G.append((f"s{g}", pm.geom_type[g], pm.geom_size[g], pm.geom_pos[g], pm.geom_quat[g], None))
            for c_, g in enumerate(self.e._col_ids):
                assert m.geom_type[g] == cyl
                G.append((f"c{c_}", cyl, m.geom_size[g], m.geom_pos[g], m.geom_quat[g], None))
            i = int(self.e._obj_geoms[0][0])
            G.append(("item", cyl, m.geom_size[i], [5, 5, 5], [1, 0, 0, 0], None))
            X = flat(G, {**meshes, **more}, None)
            files.append(X)
            ids.append({X.geom(g).name: g for g in range(X.ngeom)})
            # MuJoCo keeps a mesh about its own centre; what the gripper's poses refer to is the old model's centre
            fix = []
            for j, k in enumerate(old):
                g, n = int(src[k]), ids[-1][f"h{j}"]
                if X.geom_type[n] == mesh:
                    R = np.zeros(9)
                    mujoco.mju_quat2Mat(R, X.geom_quat[n])
                    fix.append((X.geom_pos[n].copy(), R.reshape(3, 3).copy()))
                else:
                    fix.append((np.zeros(3), np.eye(3)))
            data.append(fix)
        n = len(arm)
        self.rel = [(np.concatenate([x[:n], [x[n + j] + r[n + j] @ p for j, (p, _) in enumerate(fix)]]), np.concatenate([r[:n], [r[n + j] @ q for j, (_, q) in enumerate(fix)]])) for (x, r), fix in zip(self.rel, data)]
        names = [f"p{j}" for j in range(n)] + [f"h{j}" for j in range(len(old))]
        gm, gs = [ids[0][x] for x in names], [ids[1][x] for x in names]
        pairs = [(g, ids[1][f"s{f}"], fr, 0, clear) for g, fr in zip(gs, self.fr) for f in fixed if fr > 1]
        pairs += [(gs[i], gs[j], self.fr[i], self.fr[j], 0.0) for i in range(len(gs)) for j in range(i + 1, len(gs)) if self.fr[j] > self.fr[i] + 1 + (self.fr[j] == 8)]
        pairs += [(ids[1][f"base{b}"], g, 0, f, 0.0) for b in range(len(base)) for g, f in zip(gs, self.fr) if f > 2]
        self.pairs, self.gm, self.gs = pairs, gm, gs
        rng = np.array([M.jnt_range[M.joint(f"joint{k}").id] for k in range(1, 8)]) if ranges is None else np.asarray(ranges)
        self.lo, self.hi = np.ascontiguousarray(rng[:, 0], float), np.ascontiguousarray(rng[:, 1], float)
        i32 = lambda v: np.array(v, np.int32)
        with tempfile.TemporaryDirectory() as d:
            for x, f in zip(files, ("a", "b")):
                mujoco.mj_saveModel(x, f"{d}/{f}.mjb", None)
            cols, A, lim = i32([ids[0][f"c{c_}"] for c_ in range(36)]), [i32(v) for v in (gm, gs, self.fr)] + [i32(v) for v in list(zip(*pairs))[:4]], np.array([p[4] for p in pairs], float)
            q = [np.array(x.qpos0, float) for x in files]
            self.w = self.L.world(f"{d}/a.mjb".encode(), f"{d}/b.mjb".encode(), P(cols, C.c_int), 36, *[P(v, C.c_int) for v in A[:3]], len(gm), *[P(v, C.c_int) for v in A[3:]], P(lim, C.c_double), len(pairs),
                                  ids[0]["item"], P(q[0], C.c_double), P(q[1], C.c_double), P(self.lo, C.c_double), P(self.hi, C.c_double))
        assert self.w, "models did not load"
        self.models, self.ids = files, ids


def check(A, n=20000):
    """Closed-form solutions against MuJoCo's kinematics of the original file, and clear states against distances asked one by one."""
    import mujoco
    rng, M = np.random.default_rng(0), A.M
    d = mujoco.MjData(M)
    adr = [M.jnt_qposadr[M.joint(f"joint{k}").id] for k in range(1, 8)]
    b, up, worst, found = M.body("link7").id, np.array([0, 0, SHOULDER - 0.333]), 0.0, 0
    for _ in range(n):
        q = rng.uniform(A.lo, A.hi)
        d.qpos[adr] = q
        mujoco.mj_kinematics(M, d)
        R7, p7, out = d.xmat[b].reshape(3, 3).copy(), d.xpos[b] + up, np.zeros(7)
        near = 9.0
        for branch in range(8):
            if A.L.solve(P(np.ascontiguousarray(R7), C.c_double), P(np.ascontiguousarray(p7), C.c_double), C.c_double(q[6]), branch, P(out, C.c_double)):
                near = min(near, np.abs(np.remainder(out - q + np.pi, 2 * np.pi) - np.pi).max())
                d.qpos[adr] = out
                mujoco.mj_kinematics(M, d)
                worst = max(worst, np.abs(d.xpos[b] + up - p7).max(), np.abs(d.xmat[b].reshape(3, 3) - R7).max())
        found += near < 1e-5
    print("solutions: random postures found again", found, "of", n, "| largest error of a solution", worst)
    X, ids = A.models[1], A.ids[1]
    D, states, bad = mujoco.MjData(X), 0, 0
    pose = {}
    for t in range(300):
        g = A.grasps[rng.integers(32)]
        p = np.array([rng.uniform(0.17, 0.6), rng.uniform(-0.3, 0.3), g["position"][2] + A.s.TS.CARRY_LIFT])
        key, Q, _, _ = A.pose(p, g["R"], margin=0.005)
        for q in Q[:3]:
            d.qpos[adr] = q
            mujoco.mj_kinematics(M, d)
            states += 1
            for G in range(M.ngeom):                                           # the meshes of the original file at the poses MuJoCo gives them, against the shelf
                n_ = M.body(M.geom_bodyid[G]).name
                if M.geom_group[G] != 3 or n_ in ("link0", "link1"):
                    continue
                i = M.geom_dataid[G]
                v = M.mesh_vert[M.mesh_vertadr[i]:M.mesh_vertadr[i] + M.mesh_vertnum[i]] @ d.geom_xmat[G].reshape(3, 3).T + d.geom_xpos[G] + up
                for s in (k for k in ids if k[0] == "s" and X.geom_type[ids[k]] == mujoco.mjtGeom.mjGEOM_BOX):
                    c, h = X.geom_pos[ids[s]], X.geom_size[ids[s]]
                    bad += bool((np.linalg.norm(np.maximum(abs(v - c) - h, 0), axis=1) < A.clear - 1e-6).any())
    print("clear states", states, "with a vertex of the original meshes too close to the shelf", bad)
    good = found == n and worst < 1e-6 and states > 100 and not bad
    print("PASS" if good else "FAIL")
    return good


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("check", "tables", "capacity"))
    ap.add_argument("--model")
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--clear", type=float, default=0.003)
    ap.add_argument("--hand", default="planner")
    ap.add_argument("--grid")
    ap.add_argument("--moves", type=int, nargs="+", default=[0, 1])
    ap.add_argument("--seconds", type=float, default=1800)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    os.nice(15)
    if a.do == "capacity":
        from .cover import cells_of
        from .hand import capacity
        for name in ("removal", "inside"):
            M = cover(a.grid, a.margin)
            M.gone(name == "removal")
            for k in a.moves:
                n, x, f = capacity(M, k, {0: 22, 1: 26, 2: 28}.get(k, 32), seconds=a.seconds)
                print("RESULT", a.grid, name, "K", k, "items", n, cells_of(x) if x else "", f.get("seconds"), flush=True)
    else:
        A = Panda(a.model, a.clear, a.hand)
        if a.do == "check":
            raise SystemExit(not check(A))
        a.out.mkdir(parents=True, exist_ok=True)
        build(A, a.out, a.margin)
