"""Statements about single boxes, derived again from the source models by another method (docs/cover.md, B3a). Needs the simulator and stored box tables.

  python -m sim.single --folder data/empty --grasps 0 9 27 40 --each 6

Both checkers of a proof, sim.certify and sim.recheck, take these statements from native/fine.cc: "in this box of x, y and joint 7 the hand or the arm is too close to one of the
cells B, or to the shelf, or the arm has no posture". Here such a statement is proved again with nothing taken from native/fine.cc:
  - link frames, joint axes, meshes, shelf and joint limits are read from the planner's MuJoCo model; the postures come from vectors, and MuJoCo's kinematics confirm each
  - instead of bounds made by hand for each link, every quantity carries its value at the centre, intervals for its derivatives by x, y, joint 7 and swivel, and its own interval
    over the box (mean value form). A box is halved until some point of the arm is certainly too close, a joint is certainly past its stop, or no posture exists
  - where the two swivel solutions meet, the swivel is a fourth free variable with an equation that must hold; so this place is covered as well
Boxes are picked where a mistake would hide: grazing contact, joint stops, meeting solutions, items exactly at the cell centre, and the rim of what is shut by the arm alone.
As a control the same is asked with one cell removed from B: then an allowed state must turn up in many boxes. Double precision with an allowance of 1e-7, not interval rounding.
"""
import argparse
import sys
import time

import numpy as np

from . import boxes
from .boxes import R0, XY

EPS = 1e-7


class J:
    """n quantities as functions of four variables on n boxes: c at the centre, derivatives in [gl, gh] (n, 4), value in [lo, hi]."""
    h = None                                                                     # half sizes (n, 4)

    def __init__(self, c, gl, gh, lo=None, hi=None):
        w = (np.maximum(abs(gl), abs(gh)) * J.h).sum(1)
        self.c, self.gl, self.gh = c, gl, gh
        self.lo, self.hi = c - w, c + w
        if lo is not None:
            self.lo, self.hi = np.maximum(self.lo, lo), np.minimum(self.hi, hi)

    @staticmethod
    def var(c, k):
        g = np.zeros((len(c), 4))
        g[:, k] = 1
        return J(c, g, g)

    @staticmethod
    def const(v):
        n = len(J.h)
        z = np.zeros((n, 4))
        return J(np.full(n, float(v)), z, z)

    def __add__(a, b):
        if not isinstance(b, J):
            return J(a.c + b, a.gl, a.gh, a.lo + b, a.hi + b)
        return J(a.c + b.c, a.gl + b.gl, a.gh + b.gh, a.lo + b.lo, a.hi + b.hi)
    __radd__ = __add__

    def __neg__(a):
        return J(-a.c, -a.gh, -a.gl, -a.hi, -a.lo)

    def __sub__(a, b):
        return a + (-b)

    def __mul__(a, b):
        if not isinstance(b, J):
            return J(a.c * b, a.gl * b, a.gh * b, a.lo * b, a.hi * b) if b >= 0 else -(a * -b)
        l1, h1 = times(a.lo[:, None], a.hi[:, None], b.gl, b.gh)
        l2, h2 = times(b.lo[:, None], b.hi[:, None], a.gl, a.gh)
        return J(a.c * b.c, l1 + l2, h1 + h2, *times(a.lo, a.hi, b.lo, b.hi))
    __rmul__ = __mul__

    def chain(a, c, dl, dh, lo, hi):
        """f(a) with f' in [dl, dh]."""
        return J(c, *times(dl[:, None], dh[:, None], a.gl, a.gh), lo, hi)

    def sin(a):
        return a.chain(np.sin(a.c), *cosine(a.lo, a.hi), *cosine(a.lo - np.pi / 2, a.hi - np.pi / 2))

    def cos(a):
        l, h = cosine(a.lo - np.pi / 2, a.hi - np.pi / 2)
        return a.chain(np.cos(a.c), -h, -l, *cosine(a.lo, a.hi))

    def square(a):
        lo = np.where((a.lo <= 0) & (a.hi >= 0), 0, np.minimum(a.lo ** 2, a.hi ** 2))
        return a.chain(a.c ** 2, 2 * a.lo, 2 * a.hi, lo, np.maximum(a.lo ** 2, a.hi ** 2))

    def sqrt(a):
        lo, hi = np.sqrt(np.maximum(a.lo, 1e-300)), np.sqrt(np.maximum(a.hi, 1e-300))
        return a.chain(np.sqrt(np.maximum(a.c, 0)), 0.5 / hi, 0.5 / lo, lo, hi)   # infinite slope where a may reach 0: then nothing follows

    def inv(a):                                                                   # of something positive
        lo, hi = np.maximum(a.lo, 1e-300), np.maximum(a.hi, 1e-300)
        return a.chain(1 / np.where(a.c > 0, a.c, 1), -1 / lo ** 2, -1 / hi ** 2, 1 / hi, 1 / lo)

    def acos(a):
        lo, hi = np.clip(a.lo, -1, 1), np.clip(a.hi, -1, 1)
        far = np.sqrt(np.maximum(1 - np.maximum(lo ** 2, hi ** 2), 1e-300))
        near = np.sqrt(np.maximum(1 - np.where((lo <= 0) & (hi >= 0), 0, np.minimum(lo ** 2, hi ** 2)), 1e-300))
        return a.chain(np.arccos(np.clip(a.c, -1, 1)), -1 / far, -1 / near, np.arccos(hi), np.arccos(lo))

    def pick(a, i):
        r = object.__new__(J)
        r.c, r.gl, r.gh, r.lo, r.hi = a.c[i], a.gl[i], a.gh[i], a.lo[i], a.hi[i]
        return r


def times(al, ah, bl, bh):
    with np.errstate(invalid="ignore", over="ignore"):
        p = np.stack(np.broadcast_arrays(al * bl, al * bh, ah * bl, ah * bh))
    return np.where(np.isnan(p).any(0), -np.inf, p.min(0)), np.where(np.isnan(p).any(0), np.inf, p.max(0))


def cosine(lo, hi):
    """Range of cos on [lo, hi]."""
    a, b = np.cos(lo), np.cos(hi)
    top = np.floor(hi / (2 * np.pi)) >= np.ceil(lo / (2 * np.pi))
    low = np.floor((hi - np.pi) / (2 * np.pi)) >= np.ceil((lo - np.pi) / (2 * np.pi))
    return np.where(low, -1, np.minimum(a, b)), np.where(top, 1, np.maximum(a, b))


def atan2(y, x):
    """The angle, continued from its value at the centre."""
    r = x.square() + y.square()
    l1, h1 = times(x.lo[:, None], x.hi[:, None], y.gl, y.gh)
    l2, h2 = times(y.lo[:, None], y.hi[:, None], x.gl, x.gh)
    sure = r.lo > 1e-12
    il, ih = np.where(sure, 1 / np.maximum(r.hi, 1e-300), 0), np.where(sure, 1 / np.maximum(r.lo, 1e-300), np.inf)
    gl, gh = times(l1 - h2, h1 - l2, il[:, None], ih[:, None])
    gl, gh = np.where(sure[:, None], gl, -np.inf), np.where(sure[:, None], gh, np.inf)
    out = object.__new__(J)
    with np.errstate(invalid="ignore"):
        w = np.nan_to_num((np.maximum(abs(gl), abs(gh)) * J.h).sum(1), nan=np.inf)
    out.c, out.gl, out.gh = np.arctan2(y.c, x.c), gl, gh
    out.lo, out.hi = out.c - w, out.c + w
    return out


dot = lambda a, b: sum((x * y for x, y in zip(a[1:], b[1:])), a[0] * b[0])
vec = lambda M, v: [sum((M[i][k] * float(v[k]) for k in range(1, 3)), M[i][0] * float(v[0])) for i in range(3)]      # matrix of J times numbers
right = lambda M, Q: [[sum((M[i][k] * float(Q[k, j]) for k in range(1, 3)), M[i][0] * float(Q[0, j])) for j in range(3)] for i in range(3)]
cross = lambda a, b: [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
add = lambda a, b: [x + y for x, y in zip(a, b)]


def spin(M, q):
    """M Rz(q)."""
    c, s = q.cos(), q.sin()
    return [[M[i][0] * c + M[i][1] * s, M[i][1] * c - M[i][0] * s, M[i][2]] for i in range(3)]


class Robot:
    """The arm and the shelf as the planner's models have them."""
    def __init__(self, clear, hand="empty"):
        import mujoco
        from .moved import Moved
        A = self.A = Moved(clear=clear, hand=hand)
        self.mj, self.clear = mujoco, clear
        m = self.m = A.e.model
        ps = A.e.static_ck.m
        self.data, rot = mujoco.MjData(m), lambda q: (lambda R: (mujoco.mju_quat2Mat(R, q), R.reshape(3, 3))[1])(np.zeros(9))
        self.body = [m.body(f"link{k}").id for k in range(1, 8)]
        self.adr = [int(m.jnt_qposadr[m.joint(f"joint{k}").id]) for k in range(1, 8)]
        self.Q, self.t = [rot(m.body_quat[b]) for b in self.body], [m.body_pos[b].copy() for b in self.body]
        for k in range(1, 8):
            j = m.joint(f"joint{k}").id
            assert np.allclose(m.jnt_axis[j], [0, 0, 1]) and np.allclose(m.jnt_pos[j], 0)
        X, R = self.links(np.zeros(7))
        assert np.allclose(R[0], self.Q[0]) and np.allclose(X[1], X[0]) and np.allclose(X[5], X[4])      # joints 1, 2 and 3 meet in one point, 5 and 6 in another
        self.S = X[1]
        d2 = [np.sum((self.links(np.array([0, 0, 0, q, 0, 0, 0]))[0][5] - self.S) ** 2) for q in (0, np.pi / 2, np.pi)]
        self.K = (d2[0] + d2[2]) / 2                                             # |wrist - shoulder|^2 = K + a cos q4 + b sin q4
        a, b = (d2[0] - d2[2]) / 2, d2[1] - self.K
        self.H, self.c4 = np.hypot(a, b), np.arctan2(b, a)
        self.lo, self.hi = A.lo, A.hi

        def hulls(M, ids, rel):
            out = {}
            for n, (g, f) in enumerate(zip(ids, A.fr)):
                if f < 3:
                    continue
                if M.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    i = M.geom_dataid[g]
                    v = M.mesh_vert[M.mesh_vertadr[i]:M.mesh_vertadr[i] + M.mesh_vertnum[i]].astype(float)
                else:
                    assert M.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
                    v = np.array(np.meshgrid(*[(-s, s) for s in M.geom_size[g]])).reshape(3, -1).T
                v = v @ rel[1][n].T + rel[0][n] if f > 6 else v @ rot(M.geom_quat[g]).T + M.geom_pos[g]
                out.setdefault(min(f, 7), []).append(v)
            return out
        self.items, self.shelf = {}, {}                                          # per link: segments (against items), points (against the shelf)
        rng = np.random.default_rng(1)
        from scipy.spatial import ConvexHull
        for store, h in ((self.items, hulls(m, A.gm, A.rel[0])), (self.shelf, hulls(ps, A.gs, A.rel[1]))):
            for f, vs in h.items():
                seg = []
                for v in vs:
                    s = ConvexHull(v).simplices
                    e = np.unique(np.sort(np.concatenate([s[:, [0, 1]], s[:, [1, 2]], s[:, [0, 2]]]), 1), axis=0)
                    seg.append(v[e])
                    q = rng.dirichlet(np.full(min(len(v), 8), 0.5), 40)
                    p = np.einsum("nk,nkd->nd", q, v[rng.integers(len(v), size=q.shape)])
                    seg.append(np.stack([p, p[rng.permutation(len(p))]], 1))    # segments through the inside
                seg = np.concatenate(seg)
                if store is self.shelf:
                    n = np.maximum(1, np.ceil(np.linalg.norm(seg[:, 1] - seg[:, 0], axis=1) / 0.006).astype(int))
                    seg = np.concatenate([a + (b - a) * np.linspace(0, 1, k + 1)[:, None] for (a, b), k in zip(seg, n)])
                    seg = np.unique(seg.round(7), axis=0)
                store[f] = seg
        tested = {p[i] for p in A.pairs for i in (0, 1) if p[2 + i] == 0 and p[4] > 0}      # what the planner keeps the arm away from
        box = sorted(g for g in tested if ps.geom_bodyid[g] == 0 and ps.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and ps.geom_pos[g][2] < 3)
        self.walls = np.array([np.r_[ps.geom_pos[g] - ps.geom_size[g], ps.geom_pos[g] + ps.geom_size[g]] for g in box])
        self.names = [ps.geom(g).name for g in box]
        self.board = float(self.walls[self.names.index("floor_board")][5])
        self.above = float(self.walls[self.names.index("ceiling")][2])
        self.site = A.site
        self.size = {f: max(np.linalg.norm(self.items[f], axis=2).max(), np.linalg.norm(self.shelf[f], axis=1).max()) for f in self.items}
        print("segments and points", {f: (len(self.items[f]), len(self.shelf[f])) for f in self.items}, "shelf", self.names, flush=True)

    def links(self, q):
        self.data.qpos[self.adr] = q
        self.mj.mj_kinematics(self.m, self.data)
        return self.data.xpos[self.body].copy(), self.data.xmat[self.body].reshape(-1, 3, 3).copy()


def prove(rob, grasp, box, cells, margin, most=60000, control=False):
    """box: centre (x, y, q7) and half sizes. Is every state in it out, with an item in each of `cells`? ("shut" | "open" with a state | "undecided", parts, halvings).
    control: stop at the first allowed centre and ask nothing else."""
    R7 = grasp["R"] @ rob.site[0].T
    p7 = np.array([0, 0, grasp["z"]]) - R7 @ rob.site[1]
    c, h = box
    C = np.array([[*c, 0.0]] * 4)
    H = np.array([[*h, 0.0]] * 4)
    mode = np.array([(e, s) for e in (1, -1) for s in (1, -1)])                   # elbow side; swivel side, 0: the swivel is free
    parts = 0
    for level in range(60):
        if not len(C):
            return "shut", parts, level
        if parts + len(C) > most:
            return "undecided", parts, level
        parts += len(C)
        kept, o = [], np.lexsort((C[:, 1], C[:, 0], C[:, 2], C[:, 3], mode[:, 1], mode[:, 0]))      # neighbours together: then few points of the arm matter to a group
        C, H, mode = C[o], H[o], mode[o]
        for i in range(0, len(C), 256):
            r = step(rob, R7, p7, C[i:i + 256], H[i:i + 256], mode[i:i + 256], cells, margin)
            if r[0] is not None:
                return "open", r[0], level
            kept.append(r[1:])
        C, H, mode = (np.concatenate(v) for v in zip(*kept))
    return "undecided", parts, level


def step(rob, R7, p7, C, H, mode, cells, margin):
    """One round: the boxes that are not out, halved. An allowed centre ends the search."""
    J.h = H
    x, y, q7, psi = (J.var(C[:, k], k) for k in range(4))
    n = len(C)
    K = lambda M: [[J.const(v) for v in r] for r in M]
    turn = -q7
    R6 = right(spin(K(R7), turn), rob.Q[6].T)
    off = vec(R6, rob.t[6])
    W = [x + float(p7[0]) - off[0], y + float(p7[1]) - off[1], J.const(p7[2]) - off[2]]
    w = [W[k] + -float(rob.S[k]) for k in range(3)]
    d2 = w[0].square() + w[1].square() + w[2].square()
    cos4 = (d2 + -rob.K) * (1 / rob.H)
    out = (cos4.lo > 1 + EPS) | (cos4.hi < -1 - EPS)                              # too far or too near for the arm
    folded = cos4.lo < -1 + 1e-9
    a4 = cos4.acos()
    e = mode[:, 0].astype(float)
    q4 = J(e * a4.c, np.where(e[:, None] > 0, a4.gl, -a4.gh), np.where(e[:, None] > 0, a4.gh, -a4.gl), np.where(e > 0, a4.lo, -a4.hi), np.where(e > 0, a4.hi, -a4.lo)) + rob.c4
    out |= (q4.lo > rob.hi[3] + EPS) | (q4.hi < rob.lo[3] - EPS)
    vague = (cos4.hi > 1 - 1e-9) | folded & ~out
    # link 3 frame: where the wrist and the axis of joint 5 are, as functions of q4
    Q4 = spin(K(rob.Q[3]), q4)
    a5 = [Q4[i][0] * float(rob.Q[4][0, 2]) + Q4[i][1] * float(rob.Q[4][1, 2]) + Q4[i][2] * float(rob.Q[4][2, 2]) for i in range(3)]
    up = rob.Q[2].T @ rob.t[2]                                                    # from the shoulder to link 3's origin, in link 3: along its axis
    assert abs(up[:2]).max() < 1e-9 and np.allclose(rob.t[4 + 1], 0)
    w3 = add([J.const(v) for v in up + rob.t[3]], vec(Q4, rob.t[4]))
    norm = lambda v: (v[0].square() + v[1].square() + v[2].square()).sqrt()
    unit = lambda v: (lambda k: [q * k for q in v])(norm(v).inv())
    f1, e1 = unit(w3), unit(w)
    al = dot(a5, f1)
    b2 = [p - q * al for p, q in zip(a5, f1)]
    be = norm(b2)
    f2 = [q * be.inv() for q in b2]
    f3 = cross(f1, f2)
    z6 = [R6[i][2] for i in range(3)]
    th = dot(z6, e1)
    g = [p - q * th for p, q in zip(z6, e1)]
    si = norm(g)
    g1 = [q * si.inv() for q in g]
    g2 = cross(e1, g1)
    cp = -(al * th) * (be * si).inv()
    known = np.isfinite(cp.lo) & np.isfinite(cp.hi) & (si.lo > 1e-6)
    vague |= ~known & ~out
    free = mode[:, 1] == 0
    cv = psi.cos()
    out |= known & ((cp.lo > 1 + EPS) | (cp.hi < -1 - EPS) | free & ((cp.lo > cv.hi + EPS) | (cp.hi < cv.lo - EPS)))
    meet = known & ~free & ~out & ((cp.hi > 1 - 1e-9) | (cp.lo < -1 + 1e-9))      # both solutions may meet here: treat the swivel as free
    a = cp.acos()
    s = mode[:, 1].astype(float)
    P = J(np.where(free, psi.c, s * a.c), *(np.where(free[:, None], u, np.where(s[:, None] > 0, v1, v2)) for u, v1, v2 in ((psi.gl, a.gl, -a.gh), (psi.gh, a.gh, -a.gl))),
          np.where(free, psi.lo, np.where(s > 0, a.lo, -a.hi)), np.where(free, psi.hi, np.where(s > 0, a.hi, -a.lo)))
    cP, sP = P.cos(), P.sin()
    F2 = [p * cP + q * sP for p, q in zip(g1, g2)]
    F3 = cross(e1, F2)
    R3 = [[e1[i] * f1[j] + F2[i] * f2[j] + F3[i] * f3[j] for j in range(3)] for i in range(3)]
    p3 = [v + float(o) for v, o in zip(vec(R3, up), rob.S)]
    R4 = spin(right(R3, rob.Q[3]), q4)
    p4 = add(p3, vec(R3, rob.t[3]))
    M5 = right(R4, rob.Q[4])
    u = rob.Q[5][:, 2]
    assert abs(u[2]) < 1e-9
    back = lambda M, v: [dot([M[i][j] for i in range(3)], v) for j in range(3)]
    v = back(M5, z6)
    q5 = atan2(v[1], v[0]) + -float(np.arctan2(u[1], u[0]))
    R5 = spin(M5, q5)
    M6 = right(R5, rob.Q[5])
    v = back(M6, [R6[i][0] for i in range(3)])
    q6 = atan2(v[1], v[0])
    # joints 1 to 3 from link 3: two solutions, the shoulder bent to either side
    B = rob.Q[0]                                                                  # base; joints 1 to 3 are Rz(q1) Q2 Rz(q2) Q3 Rz(q3)
    m = [[sum((R3[k][j] * float(B[k, i]) for k in range(1, 3)), R3[0][j] * float(B[0, i])) for j in range(3)] for i in range(3)]
    sg = float(np.sign((rob.Q[1] @ [0, 1, 0])[2]))                                # which way joint 2 bends link 3's axis
    assert np.allclose(rob.Q[1] @ rob.Q[2], np.eye(3), atol=1e-9)
    ways = np.ones(n, bool)
    qs = []
    for side in (1, -1):
        flip = (lambda t: t) if side > 0 else (lambda t: -t)
        q1 = atan2(flip(m[1][2]), flip(m[0][2]))
        q3 = atan2(flip(m[2][1]), flip(-m[2][0]))
        q2 = atan2(flip((m[0][2].square() + m[1][2].square()).sqrt()), m[2][2])
        q2 = q2 if sg < 0 else -q2
        qs.append((q1, q2, q3))
        bad = np.zeros(n, bool)
        for q, k in ((q1, 0), (q2, 1), (q3, 2)):
            bad |= past(q, rob.lo[k], rob.hi[k])
        ways &= bad
    out |= ways & ~vague
    out |= (past(q5, rob.lo[4], rob.hi[4]) | past(q6, rob.lo[5], rob.hi[5])) & ~vague
    out |= past(q7, rob.lo[6], rob.hi[6])
    # how far the arm is inside something at the centre, and whether it stays there
    frames = {3: (R3, p3), 4: (R4, p4), 5: (R5, W), 6: (R6, W), 7: (K(R7), [x + float(p7[0]), y + float(p7[1]), J.const(p7[2])])}
    deep, split = np.full(n, -np.inf), H.copy()
    live = np.flatnonzero(~out)
    if not hasattr(rob, "seen"):
        rob.seen = 0
    if len(live):                                                                 # MuJoCo's own kinematics at one centre per round
        ok = [i for i in live if not (free | meet | vague)[i]]
        if ok:
            i = ok[0]
            for q1, q2, q3 in qs:
                X, R = rob.links(np.array([q1.c[i], q2.c[i], q3.c[i], q4.c[i], q5.c[i], q6.c[i], q7.c[i]]))
                for f, (M, p) in frames.items():
                    err = max(abs(np.array([[M[a_][b_].c[i] for b_ in range(3)] for a_ in range(3)]) - R[f - 1]).max(), abs(np.array([v.c[i] for v in p]) - X[f - 1]).max())
                    assert err < 1e-7, ("posture is not the arm's", f, err)
            rob.seen += 1
    for f, (M, p) in frames.items():
        i = np.flatnonzero(~out)
        if not len(i):
            break
        if f in (3, 4, 5):
            i = i[~vague[i]]
            if not len(i):
                continue
        Mc = np.stack([np.stack([M[a_][b_].c[i] for b_ in range(3)], 1) for a_ in range(3)], 1)
        pc = np.stack([v.c[i] for v in p], 1)

        def moved(local, to, r):
            """Is the point `local` of the link within r of the place `to` everywhere in the box?"""
            G = [(M[a_][0].pick(i), M[a_][1].pick(i), M[a_][2].pick(i), p[a_].pick(i)) for a_ in range(3)]
            gl, gh = np.zeros((3, len(i), 4)), np.zeros((3, len(i), 4))
            for a_ in range(3):
                gl[a_], gh[a_] = G[a_][3].gl, G[a_][3].gh
                for b_ in range(3):
                    l = local[:, b_][:, None]
                    u1, u2 = G[a_][b_].gl * l, G[a_][b_].gh * l
                    gl[a_] += np.minimum(u1, u2)
                    gh[a_] += np.maximum(u1, u2)
            P0 = np.einsum("nab,nb->na", Mc, local) + pc
            d = P0 - to
            dc = np.linalg.norm(d, axis=1)
            nrm = d / np.maximum(dc, 1e-12)[:, None]
            with np.errstate(invalid="ignore"):
                l, u_ = sum(np.where(nrm[:, a_][:, None] >= 0, nrm[:, a_][:, None] * gl[a_], nrm[:, a_][:, None] * gh[a_]) for a_ in range(3)), \
                    sum(np.where(nrm[:, a_][:, None] >= 0, nrm[:, a_][:, None] * gh[a_], nrm[:, a_][:, None] * gl[a_]) for a_ in range(3))
                along = (np.maximum(abs(l), abs(u_)) * H[i]).sum(1)
                each = np.maximum(abs(gl), abs(gh)) * H[i]                       # (3, n, 4)
                all_ = np.linalg.norm(each.sum(2), axis=0)
                far = np.where(dc > 1e-9, np.minimum(np.hypot(dc + along, all_), dc + all_), all_)
            return np.nan_to_num(far, nan=np.inf) < r - EPS, each.sum(0), P0, np.nan_to_num(each.sum(2), nan=np.inf)
        # A point that is `gap` shallower than the deepest in the middle posture of the group cannot be the deepest anywhere in it, if no point is farther than gap / 2 from there.
        ref = len(i) // 2
        gap = 2 * (np.linalg.norm(Mc - Mc[ref], axis=(1, 2)) * rob.size[f] + np.linalg.norm(pc - pc[ref], axis=1)).max() + 1e-6
        # items
        if len(cells):
            s = rob.items[f]
            d = np.full(len(s), np.inf)
            A_, B_ = (s[:, k] @ Mc[ref].T + pc[ref] for k in (0, 1))
            for cell in cells:
                E_, T = (B_ - A_)[:, :2], XY[cell] - A_[:, :2]
                t = np.clip((E_ * T).sum(1) / np.maximum((E_ ** 2).sum(1), 1e-18), 0, 1)
                d = np.minimum(d, np.linalg.norm(t[:, None] * E_ - T, axis=1))
            flat = np.sort(d)[min(len(d) - 1, 40)]
            s = s[d <= max(d.min() + gap, flat)]
            A_, B_ = (np.einsum("nab,kb->nka", Mc, s[:, k]) + pc[:, None] for k in (0, 1))
            best, who = np.full(len(i), -np.inf), np.zeros((len(i), 3))
            at = np.zeros((len(i), 3))
            for cell in cells:
                E_, T = B_ - A_, XY[cell] - A_[..., :2]
                t = np.clip((E_[..., :2] * T).sum(2) / np.maximum((E_[..., :2] ** 2).sum(2), 1e-18), 0, 1)
                z = A_[..., 2] + t * E_[..., 2]
                d = np.linalg.norm(t[..., None] * E_[..., :2] - T, axis=2)
                d[(z < rob.board + 1e-3) | (z > rob.above - 1e-3)] = np.inf
                j = d.argmin(1)
                v_ = R0 + margin - d[np.arange(len(i)), j]
                new = v_ > best
                tt = t[np.arange(len(i)), j]
                best = np.where(new, v_, best)
                who = np.where(new[:, None], s[j, 0] + tt[:, None] * (s[j, 1] - s[j, 0]), who)
                at = np.where(new[:, None], np.c_[np.tile(XY[cell], (len(i), 1)), np.zeros(len(i))], at)
            P0 = np.einsum("nab,nb->na", Mc, who) + pc
            at[:, 2] = P0[:, 2]
            hit, by, _, ax = moved(who, at, R0 + margin)
            hit &= (P0[:, 2] - ax[2] > rob.board) & (P0[:, 2] + ax[2] < rob.above)
            hit &= best > 0
            better = best > deep[i]
            split[i[better]] = by[better]
            deep[i] = np.maximum(deep[i], best)
            out[i[hit]] = True
        # shelf
        s = rob.shelf[f]
        A_ = s @ Mc[ref].T + pc[ref]
        d = np.min([np.linalg.norm(A_ - np.clip(A_, u[:3], u[3:]), axis=1) - np.maximum(np.minimum(A_ - u[:3], u[3:] - A_).min(1), 0) for u in rob.walls], axis=0)
        s = s[d <= d.min() + gap]
        A_ = np.einsum("nab,kb->nka", Mc, s) + pc[:, None]
        best, who, at = np.full(len(i), -np.inf), np.zeros((len(i), 3)), np.zeros((len(i), 3))
        for wall in rob.walls:
            q = np.clip(A_, wall[:3], wall[3:])
            d = np.linalg.norm(A_ - q, axis=2)
            inside = (np.minimum(A_ - wall[:3], wall[3:] - A_)).min(2)
            d = np.where(d > 0, d, -np.maximum(inside, 0))
            j = d.argmin(1)
            v_, new = rob.clear - d[np.arange(len(i)), j], None
            new = v_ > best
            best = np.where(new, v_, best)
            who = np.where(new[:, None], s[j], who)
            at = np.where(new[:, None], q[np.arange(len(i)), j], at)
        hit, by, P0, ax = moved(who, at, rob.clear)
        deepest = np.zeros(len(i), bool)
        for wall in rob.walls:                                                    # or: its interval box lies close to the wall as a whole
            over = np.maximum(0, np.maximum(wall[:3] - (P0 - ax.T), (P0 + ax.T) - wall[3:]))
            deepest |= np.linalg.norm(over, axis=1) < rob.clear - EPS
        hit = (hit | deepest) & (best > 0)
        better = best > deep[i]
        split[i[better]] = by[better]
        deep[i] = np.maximum(deep[i], best)
        out[i[hit]] = True
    # an allowed state at a centre?
    good = np.flatnonzero(~out & ~free & ~meet & ~vague & (deep < -EPS))
    for i in good:
        inside = lambda v, k: rob.lo[k] <= np.remainder(v + np.pi, 2 * np.pi) - np.pi <= rob.hi[k]
        if any(all(inside(q.c[i], k) for q, k in zip(t, range(3))) for t in qs) and rob.lo[3] <= q4.c[i] <= rob.hi[3] and inside(q5.c[i], 4) and inside(q6.c[i], 5) and inside(q7.c[i], 6):
            if measure(rob, R7, p7, C[i:i + 1], None, cells, margin)[0] < -EPS:   # with every point of the arm
                return ([float(v) for v in C[i, :3]], [float(v.c[i]) for v in (*qs[0], q4, q5, q6, q7)]), None, None, None
    i = np.flatnonzero(~out)
    if not len(i):
        return None, np.zeros((0, 4)), np.zeros((0, 4)), np.zeros((0, 2), int)
    C2, H2, mode2, by = C[i].copy(), H[i].copy(), mode[i].copy(), np.nan_to_num(split[i], nan=1e9, posinf=1e9)
    # where the solutions meet: one box with the swivel around 0 or half a turn, in place of both
    j = meet[i]
    lowest = np.arccos(np.clip(cp.lo[i], -1, 1)) + 1e-6
    turnback = np.pi - np.arccos(np.clip(cp.hi[i], -1, 1)) + 1e-6
    top = cp.hi[i] > 1 - 1e-9
    both = top & (cp.lo[i] < -1 + 1e-9)
    C2[j, 3] = np.where(top, 0, np.pi)[j]
    H2[j, 3] = np.where(both, np.pi, np.where(top, lowest, turnback))[j]
    keep = ~(j & (mode2[:, 1] < 0))                                               # once for both signs
    mode2[j, 1] = 0
    C2, H2, mode2, by, j = C2[keep], H2[keep], mode2[keep], by[keep], j[keep]
    rel = H2 / np.array([1, 1, 0.2, 0.2])
    by = np.where(by.max(1, keepdims=True) > 0, by, rel) + 1e-9 * rel
    by[vague[i][keep]] = rel[vague[i][keep]]
    by[j] = 0
    k = np.where(j, 3, by.argmax(1))
    k = np.where(H2[np.arange(len(k)), k] > 0, k, rel.argmax(1))
    r = np.arange(len(k))
    H2[r, k] /= 2
    A1, A2 = C2.copy(), C2.copy()
    A1[r, k] -= H2[r, k]
    A2[r, k] += H2[r, k]
    return None, np.concatenate([A1, A2]), np.concatenate([H2, H2]), np.concatenate([mode2, mode2])


def past(q, lo, hi):
    """Certainly beyond the stops, whatever full turns are added."""
    mid = np.remainder(np.where(np.isfinite(q.c), q.c, 0) + np.pi, 2 * np.pi) - np.pi
    up, dn = q.hi - q.c, q.c - q.lo
    l, h = mid - dn, mid + up
    clear = lambda s: (h + s < lo - EPS) | (l + s > hi + EPS)
    return np.isfinite(l) & np.isfinite(h) & clear(0) & clear(2 * np.pi) & clear(-2 * np.pi)


def main():
    from .fine import Fine
    ap = argparse.ArgumentParser()
    ap.add_argument("--folder", required=True)
    ap.add_argument("--grasps", type=int, nargs="+", default=[0, 13, 27, 38, 50, 61])
    ap.add_argument("--each", type=int, default=6, help="boxes of each kind and grasp")
    ap.add_argument("--look", type=int, default=600, help="boxes looked at to pick from")
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--clear", type=float, default=0.003)
    ap.add_argument("--depth", type=int, default=6)
    ap.add_argument("--hand", default="empty")
    ap.add_argument("--most", type=int, default=60000)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    B = boxes.bodies(a.hand)
    rob, rng, t0, total, undecided = Robot(a.clear, a.hand), np.random.default_rng(a.seed), time.time(), {}, []
    nf, st = 128, 0.00375
    for k in a.grasps:
        F, g = Fine(B, st, nf, a.margin, a.folder, 2, [k], depth=a.depth, clear=a.clear), B["grasps"][k]
        r, nb, ny = F.results(0), len(F.X) * len(F.Y) * nf, len(F.Y)
        shut = np.flatnonzero(r["kind"] == 0)
        spot = r["box"][shut] >= nb
        O = np.unpackbits(r["open"].view(np.uint8).reshape(len(F.X), ny, -1), axis=2, bitorder="little")[:, :, :nf].astype(bool)
        rim = np.zeros_like(O)
        for ax in (0, 1, 2):
            for s in (1, -1):
                rim |= np.roll(O, s, ax)
        rim = np.argwhere(rim & ~O)

        def where(row):
            """Centre, half sizes and cells of a stored statement; row < 0: a box shut by the arm alone."""
            if row < 0:
                i, j, s = rim[-row - 1]
                return (np.array([F.X[i], F.Y[j], -np.pi + 2 * np.pi * s / nf]), np.array([st / 2, st / 2, np.pi / nf])), []
            b, c = int(r["box"][row]), [x for x in range(36) if int(r["cells"][row]) >> x & 1]
            s = b % nf
            if b >= nb:
                return (np.array([*XY[(b - nb) // nf], -np.pi + 2 * np.pi * s / nf]), np.array([0, 0, np.pi / nf])), c
            p = b // nf
            return (np.array([F.X[p // ny], F.Y[p % ny], -np.pi + 2 * np.pi * s / nf]), np.array([st / 2, st / 2, np.pi / nf])), c

        def look(rows):
            """How deep the arm is inside something at the centre of each box (over its postures, the least), and how close to a stop or a meeting of solutions."""
            v = []
            for row in rows:
                (c, h), cells = where(row)
                v.append(probe(rob, g, c, cells, a.margin))
            return np.array(v)
        some = lambda rows: rng.choice(rows, min(a.look, len(rows)), replace=False) if len(rows) else rows
        cand, picks = some(shut[~spot]), {}
        v = look(cand)
        picks["grazing"] = cand[np.argsort(v[:, 0])[:a.each]]
        picks["joint stop"] = cand[np.argsort(v[:, 1])[:a.each]]
        picks["solutions meet"] = cand[np.argsort(v[:, 2])[:a.each]]
        picks["any"] = cand[:a.each]
        cand = some(shut[spot])
        if len(cand):
            picks["exactly at a cell"] = cand[np.argsort(look(cand)[:, 0])[:a.each]]
        cand = -1 - some(np.arange(len(rim)))
        v = look(cand)
        picks["arm alone, rim"] = np.unique(np.concatenate([cand[np.argsort(v[:, q])[:a.each]] for q in range(3)]))
        for kind, rows in picks.items():
            for row in rows:
                box, cells = where(int(row))
                t1 = time.time()
                res = prove(rob, g, box, cells, a.margin, a.most)
                n = total.setdefault(kind, dict(shut=0, open=0, undecided=0, parts=0, halvings=0, control=0, control_open=0))
                n[res[0]] += 1
                n["parts"] = max(n["parts"], res[1] if res[0] != "open" else 0)
                n["halvings"] = max(n["halvings"], res[2])
                if res[0] != "shut":
                    undecided.append((k, kind, row, res))
                    print("NOT SHUT", k, kind, int(row), box, cells, res, round(time.time() - t1, 1), flush=True)
                if len(cells):                                                    # control: each cell is needed, or it is not; an allowed state must turn up often
                    less = [c for c in cells if c != cells[int(rng.integers(len(cells)))]]
                    n["control"] += 1
                    n["control_open"] += prove(rob, g, box, less, a.margin, 4000)[0] == "open"
        print("grasp", k, round(time.time() - t0), "s", {q: (v["shut"], v["open"], v["undecided"], v["control_open"]) for q, v in total.items()}, flush=True)
    for q, v in total.items():
        print(q, v)
    n = [sum(v[x] for v in total.values()) for x in ("shut", "open", "undecided", "control", "control_open")]
    print("boxes proved again %d, contradicted %d, undecided %d | control: %d of %d open with one cell less | postures confirmed by MuJoCo %d" % (n[0], n[1], n[2], n[4], n[3], rob.seen))
    good = not n[1] and n[0] > 0 and n[4] > 0
    print("PASS" if good else "FAIL")
    sys.exit(not good)


def probe(rob, g, c, cells, margin):
    """At the centre: least depth over the postures, distance to the nearest stop, distance of the two swivel solutions."""
    R7 = g["R"] @ rob.site[0].T
    return measure(rob, R7, np.array([0, 0, g["z"]]) - R7 @ rob.site[1], np.array([[*c, 0.0]]), None, cells, margin)


def measure(rob, R7, p7, C, _, cells, margin):
    """Plain numbers, one box after the other: the postures at C by the same vectors as in step()."""
    q7 = C[0, 2]
    rz = lambda q: np.array([[np.cos(q), -np.sin(q), 0], [np.sin(q), np.cos(q), 0], [0, 0, 1.0]])
    R6 = R7 @ rz(-q7) @ rob.Q[6].T
    P7 = p7 + [C[0, 0], C[0, 1], 0]
    W = P7 - R6 @ rob.t[6]
    w = W - rob.S
    c4 = (w @ w - rob.K) / rob.H
    if abs(c4) >= 1:
        return 9.0, 9.0, 9.0
    depth, stop, meet = 9.0, 9.0, 9.0
    for e in (1, -1):
        q4 = rob.c4 + e * np.arccos(c4)
        stop = min(stop, abs(q4 - rob.lo[3]), abs(q4 - rob.hi[3]))
        if not rob.lo[3] <= q4 <= rob.hi[3]:
            continue
        Q4 = rob.Q[3] @ rz(q4)
        a5, up = Q4 @ rob.Q[4][:, 2], rob.Q[2].T @ rob.t[2]
        w3 = up + rob.t[3] + Q4 @ rob.t[4]
        f1, e1 = w3 / np.linalg.norm(w3), w / np.linalg.norm(w)
        al = a5 @ f1
        f2 = a5 - al * f1
        be = np.linalg.norm(f2)
        f2 /= be
        z6 = R6[:, 2]
        g1 = z6 - (z6 @ e1) * e1
        si = np.linalg.norm(g1)
        g1 /= si
        cp = -al * (z6 @ e1) / (be * si)
        meet = min(meet, abs(1 - abs(cp)))
        if abs(cp) > 1:
            continue
        for s in (1, -1):
            psi = s * np.arccos(cp)
            F2 = np.cos(psi) * g1 + np.sin(psi) * np.cross(e1, g1)
            R3 = np.stack([e1, F2, np.cross(e1, F2)], 1) @ np.stack([f1, f2, np.cross(f1, f2)])
            p3 = rob.S + R3 @ up
            R4, p4 = R3 @ Q4, p3 + R3 @ rob.t[3]
            v, u = (R4 @ rob.Q[4]).T @ z6, rob.Q[5][:, 2]
            q5 = np.arctan2(v[1], v[0]) - np.arctan2(u[1], u[0])
            R5 = R4 @ rob.Q[4] @ rz(q5)
            v = (R5 @ rob.Q[5]).T @ R6[:, 0]
            q6 = np.arctan2(v[1], v[0])
            q5 = np.remainder(q5 + np.pi, 2 * np.pi) - np.pi
            stop = min(stop, *(abs(q - x) for q, k in ((q5, 4), (q6, 5)) for x in (rob.lo[k], rob.hi[k])))
            if not (rob.lo[4] <= q5 <= rob.hi[4] and rob.lo[5] <= q6 <= rob.hi[5]):
                continue
            here = -9.0
            for f, (R, p) in {3: (R3, p3), 4: (R4, p4), 5: (R5, W), 6: (R6, W), 7: (R7, P7)}.items():
                s_ = rob.items[f]
                A, B = s_[:, 0] @ R.T + p, s_[:, 1] @ R.T + p
                for cell in cells:
                    E, T = B - A, XY[cell] - A[:, :2]
                    t = np.clip((E[:, :2] * T).sum(1) / np.maximum((E[:, :2] ** 2).sum(1), 1e-18), 0, 1)
                    z = A[:, 2] + t * E[:, 2]
                    d = np.linalg.norm(t[:, None] * E[:, :2] - T, axis=1)[(z > rob.board) & (z < rob.above)]
                    if len(d):
                        here = max(here, R0 + margin - d.min())
                A = rob.shelf[f] @ R.T + p
                for wall in rob.walls:
                    d = np.linalg.norm(A - np.clip(A, wall[:3], wall[3:]), axis=1).min()
                    here = max(here, rob.clear - d)
            depth = min(depth, here)
    return depth, stop, meet


if __name__ == "__main__":
    np.seterr(invalid="ignore", over="ignore")                                    # not a number: nothing is concluded from it
    main()
