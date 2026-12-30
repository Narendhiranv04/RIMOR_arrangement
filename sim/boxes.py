"""Boxes of arm configurations for sim.cover. Each box stands for every configuration in it, so what it blocks is blocked for continuous motion.

At a fixed yaw and a level hand, the item, the hand and link 7 only slide in the plane, and link 6 also turns about the axis of joint 7. A box is a square of
hand positions times a range of joint 7. No point of these bodies moves further than `slack` from its place at the centre of the box. A distance changes no faster
than that, so an item nearer than margin - slack at the centre is nearer than the margin everywhere in the box.
"""
import numpy as np

from .bound import CELLS

XY = np.array([(0.2325 + 0.075 * r, 0.0375 + 0.075 * (c - 3)) for r, c in CELLS])
R0, FLOOR, TOP, FRONT, BACK, WIDE, STRIP = 0.018, 0.55, 0.80, 0.155, 0.685, 0.365, 0.210
SHOULDER = np.array([0, 0, 0.387])
NUM = 5e-5                                              # allowance for rounding and for the mesh vertices themselves (m)


WIDTH = dict(planner=None, closed=2 * R0, empty=2 * R0 + 0.012)                       # opening of the fingers, see bodies()


def bodies(hand="planner", gap=None):
    """Vertices of the convex pieces of link 6 (in its own frame), link 7 and the hand (in the frame of link 7), from the two models of the planner:
    parts for distances to items, shell for distances to the shelf. hand:
    planner  a carried item, by the planner's rules: fingers 6 mm open on each side of it towards items, fully open towards the shelf, arm below 0.80 m
    closed   a carried item, fingers closed on it, only the shelf's own ceiling at 1.15 m
    empty    no item: the hand on its way to an item or away from it, fingers 6 mm open on each side, at grasp height and 25 mm above it, the shelf's own ceiling
    gap: another opening on each side (m) in place of the 6 mm; only for the empty hand"""
    import mujoco
    from .arm import Arm
    assert gap is None or hand == "empty"
    A = Arm(width=WIDTH[hand] if gap is None else 2 * R0 + 2 * gap)

    def pieces(m, ids, rel, low=6):
        out = []
        for n, (g, f) in enumerate(zip(ids, A.fr)):
            if f < low:
                continue
            kind, size = int(m.geom_type[g]), m.geom_size[g]
            if kind == mujoco.mjtGeom.mjGEOM_MESH:
                i = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]].astype(float)
            elif kind == mujoco.mjtGeom.mjGEOM_BOX:
                v = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]) * size
            else:
                raise ValueError(f"geom type {kind}")
            if f < 7:                                   # in the frame of the link itself
                R = np.zeros(9)
                mujoco.mju_quat2Mat(R, m.geom_quat[g])
                v = v @ R.reshape(3, 3).T + m.geom_pos[g]
            else:
                v = v @ rel[1][n].T + rel[0][n]
            out.append((f, hull3(v)))
        return out
    seen = {q for a, b, fa, fb, _ in A.pairs for q in ((a, fa, fb), (b, fb, fa))}          # which pieces the planner tests against the shelf at all
    free = {f for g, f in zip(A.gs, A.fr) if not any(x == g and fb == 0 for x, fa, fb in seen)}
    grasps = [dict(R=np.array(g["R"]), z=float(g["position"][2] + lift), az=float(g["azimuth_deg"]), level=str(g["grasp_level"])) for lift in ((A.s.TS.CARRY_LIFT, 0) if hand == "empty" else (A.s.TS.CARRY_LIFT,)) for g in A.grasps]
    from .fine import cloud
    shell = pieces(A.e.static_ck.m, A.gs, A.rel[1], 3)
    points = {name: cloud([v for f, v in shell if f in fs]) for name, fs in (("hand", (7, 8)), ("6", (6,)), ("3", (3,)), ("4", (4,)), ("5", (5,)))}
    points.update({name + "i": cloud([v for f, v in shell if f == int(name)], 8e-4, 0) for name in "345"})
    return dict(hand=hand, parts=pieces(A.e.model, A.gm, A.rel[0]), shell=[x for x in shell if x[0] > 5], links=[x for x in shell if x[0] < 6], cloud=points, site=(np.array(A.site[0]), np.array(A.site[1])), grasps=grasps, untested=sorted(free), limits=(A.lo.copy(), A.hi.copy()))


def hull3(v):
    from scipy.spatial import ConvexHull
    return v[ConvexHull(v).vertices]


def hull2(p):
    """Convex outline, counter-clockwise."""
    p = sorted(map(tuple, np.round(p, 9)))
    def half(q):
        h = []
        for x in q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (x[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (x[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(x)
        return h[:-1]
    return np.array(half(p) + half(p[::-1]))


def distance(poly, q):
    """From points q (n, 2) to a convex outline, 0 inside."""
    best, inside = np.full(len(q), np.inf), np.ones(len(q), bool)
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        e, w = b - a, q - a
        if e @ e < 1e-18:                               # the same corner twice
            continue
        t = np.clip(w @ e / (e @ e), 0, 1)
        best = np.minimum(best, ((w - t[:, None] * e) ** 2).sum(1))
        inside &= e[0] * w[:, 1] - e[1] * w[:, 0] >= 0
    return np.where(inside, 0, np.sqrt(best))


RXP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
A3, D3, A4, D5, A6, D6 = 0.0525, 0.293, 0.0775, 0.3425, 0.076, 0.097
rz = lambda q: np.array([[np.cos(q), -np.sin(q), 0], [np.sin(q), np.cos(q), 0], [0, 0, 1.0]])


def reach(q4=(-0.19198, 3.1)):
    """Least and largest distance from shoulder to wrist inside the limits of joint 4."""
    q = np.linspace(*q4, 100001)
    c, s = np.cos(q), np.sin(q)
    d = np.hypot(A3 + A4 * c + D5 * s, D3 + A4 * s - D5 * c)
    return d.min() - 1e-6, d.max() + 1e-6


def table(B, k, step, nf, margin, exact=False, use=("reach", "shelf", "six")):
    """One yaw and height as arguments for Cover.table. exact: centres only, without slack (what an ever finer grid would tend to; no bound)."""
    g = B["grasps"][k]
    X = 0.2325 + step * np.arange(-round(0.0825 / step), round(0.45 / step) + 1)
    Y = 0.0375 + step * np.arange(-round(0.39 / step), round(0.315 / step) + 1)
    nx, ny, half = len(X), len(Y), np.pi / nf
    R7 = g["R"] @ B["site"][0].T
    p7 = np.array([0, 0, g["z"]]) - R7 @ B["site"][1]
    flat = NUM if exact else step / 2 ** 0.5 + NUM
    gx, gy = (a.ravel() for a in np.meshgrid(X, Y, indexing="ij"))
    span = int(np.ceil(0.36 / step))
    dx, dy = np.meshgrid(np.arange(-span, span + 1), np.arange(-span, span + 1), indexing="ij")
    rel = -step * np.stack([dx.ravel(), dy.ravel()], 1)                         # the item's centre as seen from the hand position, by offset of the hand
    cell = np.round((XY - [X[0], Y[0]]) / step).astype(int)
    assert np.allclose(X[cell[:, 0]], XY[:, 0]) and np.allclose(Y[cell[:, 1]], XY[:, 1])
    ix, iy = (a.ravel() for a in np.meshgrid(np.arange(nx), np.arange(ny), indexing="ij"))

    def spread(near):
        """Cells blocked at each place, from the offsets that block."""
        near, out = near.reshape(dx.shape), np.zeros(nx * ny, np.uint64)
        for c, (a, b) in enumerate(cell):
            i, j = ix - a + span, iy - b + span
            ok = (i >= 0) & (j >= 0) & (i <= 2 * span) & (j <= 2 * span)
            out[ok] |= np.where(near[i[ok], j[ok]], np.uint64(1 << c), np.uint64(0))
        return out

    def hits(v, slack):
        """Places where some vertex is certainly too close to the shelf: floor, ceiling of the arm's space, back wall."""
        bad, s = np.zeros(nx * ny, bool), slack - 0.003                        # the planner keeps 3 mm from the shelf
        z = v[:, 2]
        for front, back, wide, low, high, some in ((FRONT, 0.705, 0.385, 0.52, FLOOR, z < FLOOR - s), (FRONT, BACK, WIDE, TOP, 1.15, z > TOP + s),
                                                   (BACK, 0.705, 0.385, 0.55, 1.18, np.argsort(np.argsort(-v[:, 0])) < 40)):       # floor, space the arm must stay below, back wall
            for x, y, h in v[some]:
                d = [np.maximum(front - gx - x, gx + x - back), abs(gy + y) - wide, max(low - h, h - high)]
                bad |= (np.maximum(np.maximum(d[0], d[1]), d[2]) < -s) if s >= 0 else np.maximum(d[0], 0) ** 2 + np.maximum(d[1], 0) ** 2 + max(d[2], 0) ** 2 < s * s
        return bad
    near = np.hypot(*rel.T) < 2 * R0 + margin - flat
    shut = (gx + R0 > BACK - 0.003 + flat) | (gx + R0 > FRONT + flat) & (abs(gy) > WIDE - R0 + flat)
    for f, v in B["parts"]:
        if f > 6:
            w = v @ R7.T + p7
            near |= distance(hull2(w[:, :2]), rel) < R0 + margin - flat
    for f, v in B["shell"]:
        if f > 6 and "shelf" in use:
            shut |= hits(v @ R7.T + p7, flat)
    place = spread(near)
    lo, hi = reach()
    rows, steps, masks = [], [], []
    for n in range(nf):
        R6 = R7 @ rz(np.pi - 2 * np.pi * n / nf) @ RXP                          # joint 7 at -pi + 2 pi n / nf
        W = p7 + R6 @ [-A6, -D6, 0]
        ok, near6 = ~shut, np.zeros(len(rel), bool)
        turn = lambda r: 0 if exact else 2 * r * np.sin(half / 2)               # joint 7 is at most half a step away
        if "reach" in use:
            d = np.sqrt((gx + W[0]) ** 2 + (gy + W[1]) ** 2 + (W[2] - SHOULDER[2]) ** 2)
            ok = ok & (d <= hi + flat + turn(A6)) & (d >= lo - flat - turn(A6))
        for f, v in B["parts"]:
            if f == 6:
                r = max(np.hypot(*((v @ RXP.T + RXP @ [-A6, -D6, 0])[:, :2]).T))   # from the axis of joint 7
                w = v @ R6.T + W
                if "six" in use:
                    near6 |= distance(hull2(w[:, :2]), rel) < R0 + margin - flat - turn(r)
        for f, v in B["shell"]:
            if f == 6 and "shelf" in use:
                r = max(np.hypot(*((v @ RXP.T + RXP @ [-A6, -D6, 0])[:, :2]).T))
                ok = ok & ~hits(v @ R6.T + W, flat + turn(r))
        p = np.flatnonzero(ok)
        rows.append(p), steps.append(np.full(len(p), n)), masks.append(spread(near6)[p])
    rows, steps, masks = map(np.concatenate, (rows, steps, masks))
    o = np.lexsort((steps, rows))
    first = np.searchsorted(rows[o], np.arange(nx * ny + 1))
    return dict(nx=nx, ny=ny, nf=nf, first=first, step=steps[o], mask=masks[o], place=place, goal=gx <= STRIP + (1e-9 if exact else step / 2), at=cell[:, 0] * ny + cell[:, 1])
