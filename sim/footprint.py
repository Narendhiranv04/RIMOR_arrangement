"""Planar model of the level hand and its item among vertical columns.

At a fixed yaw the hand and item translate together, so the configuration space is a 2-D
slice: the item centre (x, y). A slice is free where every other item keeps `gap` from the
hand outline and from the carried item. No arm, no IK, no simulator.
"""
import os

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse import csgraph

STEP = float(os.environ.get("GRID_MM", 2.5)) / 1000    # a finer grid tightens the proofs and changes nothing else
TABLE = 0.002 if STEP == 0.0025 else STEP / 2
X = np.arange(0.03, 0.665, STEP)
Y = np.arange(-0.365, 0.3651, STEP)
FAR = 10.0
# Any real motion passes within half a grid diagonal of the nodes. The hand table is good to 1 mm at the default
# spacing (tested), and to half its own diagonal at any spacing, since a distance changes no faster than position.
# A test that lowers every limit by SLACK can therefore call a route possible by mistake, never impossible.
SLACK = STEP * 2 ** 0.5 / 2 + (0.001 if TABLE == 0.002 else TABLE * 2 ** 0.5 / 2)


def rect_distance(rects):
    """rects: (u centre, half length along u, half width along v). u runs back from the pads."""
    def f(u, v):
        return np.min([np.hypot(np.maximum(abs(u - c) - hu, 0), np.maximum(abs(v) - hv, 0))
                       for c, hu, hv in rects], axis=0)
    return f


def hull_distance(polys):
    """Union of convex outlines, each an (n, 2) counter-clockwise vertex array in (u, v)."""
    def f(u, v):
        best = np.full(np.shape(u), np.inf)
        for P in polys:
            inside, d2 = np.ones(np.shape(u), bool), np.full(np.shape(u), np.inf)
            for a, b in zip(P, np.roll(P, -1, axis=0)):
                e, wu, wv = b - a, u - a[0], v - a[1]
                t = np.clip((wu * e[0] + wv * e[1]) / (e @ e), 0, 1)
                d2 = np.minimum(d2, (wu - t * e[0]) ** 2 + (wv - t * e[1]) ** 2)
                inside &= e[0] * wv - e[1] * wu >= 0
            best = np.minimum(best, np.where(inside, 0, np.sqrt(d2)))
        return best
    return f


class Hand:
    """Distance to a hand outline, tabulated in the hand frame. See SLACK for its error.

    Points off the table take its border value, at least 0.07 m, which is beyond every item radius.
    """
    U, V, H = (-0.10, 0.40), (-0.20, 0.20), TABLE

    def __init__(self, distance):
        u = np.arange(self.U[0], self.U[1], self.H)
        v = np.arange(self.V[0], self.V[1], self.H)
        self.table = distance(*np.meshgrid(u, v, indexing="ij")).astype(np.float32)

    def __call__(self, u, v):
        c = np.stack([(np.ravel(u) - self.U[0]) / self.H, (np.ravel(v) - self.V[0]) / self.H])
        return ndimage.map_coordinates(self.table, c, order=1, mode="nearest").reshape(np.shape(u))


def behind_wall(gx, gy, azimuth_deg, outline, back=0.685, margin=0.0):
    """Where the hand outline would pass the back wall. Only judged within the grid width, where
    the hand cannot stick out past the end of the wall."""
    a = np.radians(azimuth_deg)
    ext = max(float((P[:, 0] * np.cos(a) - P[:, 1] * np.sin(a)).max()) for P in outline)
    return (abs(gy) <= 0.225) & (gx + ext > back - margin)


def clearance(px, py, azimuth_deg, others, hand, r_item=None):
    """Smallest gap from the hand (and item, if given) to any other item. others: rows (x, y, r)."""
    a = np.radians(azimuth_deg)
    s, c = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
    out = np.full(np.shape(px), FAR)
    for x, y, r in others:
        dx, dy = x - px, y - py
        near = np.hypot(dx, dy) < 0.40 + r
        if near.any():
            d = hand((dx * s[0] + dy * s[1])[near], (dx * c[0] + dy * c[1])[near])
            if r_item is not None:
                d = np.minimum(d, np.hypot(dx, dy)[near] - r_item)
            out[near] = np.minimum(out[near], d - r)
    return out


class Slice:
    """One yaw. Free cells, and routes from a start to the outside."""

    def __init__(self, azimuth_deg, others, hand, r_item, gap, front=0.155, half_width=0.365, back=0.685,
                 with_item=True, tol=0.005, outline=None, wall=0.0, allow=None, slack=0.0):
        self.az, self.gap, self.r = azimuth_deg, gap, r_item
        gap, half_width, back = gap - slack, half_width + slack, back + slack
        gx, gy = np.meshgrid(X, Y, indexing="ij")
        self.clear = clearance(gx, gy, azimuth_deg, others, hand, r_item if with_item else None)
        inside = gx > front - r_item
        self.free = (self.clear >= gap) & ~(inside & (abs(gy) > half_width - r_item)) & (gx <= back - r_item)
        if outline is not None:
            self.free &= ~behind_wall(gx, gy, azimuth_deg, outline, back, wall)
        if allow is not None:
            self.free &= allow
        self.out = front - r_item - tol
        self.others, self.hand, self.with_item = others, hand, with_item

    def index(self, p):
        return int(round((p[0] - X[0]) / STEP)), int(round((p[1] - Y[0]) / STEP))

    def connected(self, p):
        """Can the grid node nearest the start reach the outside? 8-connected."""
        i, j = self.index(p)
        if not self.free[i, j]:
            return False
        lab, _ = ndimage.label(self.free, np.ones((3, 3)))
        return bool((lab[X <= self.out] == lab[i, j]).any())

    def routes(self, p, k=3, width=0.09):
        """Up to k routes to different parts of the front, shortest first, preferring clearance."""
        i, j = self.index(p)
        if not self.free[i, j]:
            return []
        ids = np.full(self.free.shape, -1)
        ids[self.free] = np.arange(self.free.sum())
        w = 1 + 0.02 / (np.clip(self.clear, 0, 0.1) + 0.002)
        rows, cols, val = [], [], []
        nx, ny = self.free.shape
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a = (slice(0, nx - di), slice(max(0, -dj), ny - max(0, dj)))
            b = (slice(di, nx), slice(max(0, dj), ny - max(0, -dj)))
            ok = self.free[a] & self.free[b]
            rows.append(ids[a][ok]); cols.append(ids[b][ok])
            val.append(STEP * np.hypot(di, dj) * (w[a][ok] + w[b][ok]) / 2)
        n = int(self.free.sum())
        g = sparse.csr_matrix((np.concatenate(val), (np.concatenate(rows), np.concatenate(cols))), (n, n))
        dist, pred = csgraph.dijkstra(g, directed=False, indices=ids[i, j], return_predecessors=True)
        row = int(np.flatnonzero(X <= self.out)[-1])
        pts, found = np.argwhere(self.free), []
        for lo in np.arange(Y[0], Y[-1], width):
            band = np.flatnonzero((Y >= lo) & (Y < lo + width) & self.free[row])
            if len(band):
                t = ids[row, band]
                m = int(t[np.argmin(dist[t])])
                if np.isfinite(dist[m]):
                    found.append((dist[m], m))
        out = []
        for _, m in sorted(found)[:k]:
            path = []
            while m >= 0:
                path.append((X[pts[m][0]], Y[pts[m][1]]))
                m = pred[m]
            out.append(self.straighten(np.array([p[:2]] + path[::-1][1:])))
        return out

    def straight_ok(self, a, b):
        t = np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / 0.002)))[:, None]
        q = a + (b - a) * t
        return bool((clearance(q[:, 0], q[:, 1], self.az, self.others, self.hand,
                               self.r if self.with_item else None) >= self.gap).all()
                    and (abs(q[:, 1]) <= 0.365 - self.r).all())

    def straighten(self, path):
        out, i = [path[0]], 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.straight_ok(path[i], path[j]):
                j = i + max(1, (j - i) * 3 // 4)
            out.append(path[j])
            i = j
        return np.array(out)


def min_removals(p, azimuths, others, hands, r_item, gap, limit=5, front=0.155, half_width=0.365, tol=0.005,
                 outline=None, wall=0.0, allow=None, slack=0.0, must=None):
    """Fewest other items to delete before some yaw has a route. Exact for the grid test, up to limit.

    Moving an item cannot help more than deleting it, so this bounds relocations from below.
    must: for each yaw, items known to block the grasp itself, or None if the yaw is impossible.
    Returns (count, removed indices, azimuth), or (limit + 1, None, None).
    """
    gx, gy = np.meshgrid(X, Y, indexing="ij")
    gap, half_width, back = gap - slack, half_width + slack, 0.685 + slack
    ok = ~((gx > front - r_item) & (abs(gy) > half_width - r_item)) & (gx <= back - r_item)
    i, j = int(round((p[0] - X[0]) / STEP)), int(round((p[1] - Y[0]) / STEP))
    outside, eight, best = X <= front - r_item - tol, np.ones((3, 3)), (limit + 1, None, None)
    for az in azimuths:
        block = np.array([clearance(gx, gy, az, [o], hands[az], r_item) < gap for o in others])
        ok_az = ok if outline is None else ok & ~behind_wall(gx, gy, az, outline, back, wall)
        if allow is not None:
            ok_az = ok_az & allow[az]
        first = must[az] if must is not None else ()
        if not ok_az[i, j] or first is None:
            continue
        level, seen = {frozenset(k for k in range(len(others)) if block[k, i, j] or k in first)}, set()
        while level:
            size = len(next(iter(level)))
            if size >= best[0]:
                break
            nxt = set()
            for gone in level:
                keep = [k for k in range(len(others)) if k not in gone]
                free = ok_az & ~block[keep].any(0)
                lab, _ = ndimage.label(free, eight)
                comp = lab == lab[i, j]
                if comp[outside].any():
                    best = size, sorted(gone), az
                    nxt = set()
                    break
                rim = ndimage.binary_dilation(comp, eight)
                nxt |= {gone | {k} for k in keep if (block[k] & rim).any()}      # only bordering items matter
            level = nxt - seen
            seen |= level
    return best


def turning_connected(p, azimuths, others, hand, r_item, slack_length=0.15, dstep=2, gap=0.0, **kw):
    """Relaxation: the level hand may also turn while carrying. Errs towards 'possible'.

    Any real motion passes within half a grid diagonal and half a yaw step of the lattice, so the
    gap is lowered by that much. slack_length bounds how far behind the pads the outline is kept.
    """
    slack = SLACK + np.radians(dstep / 2) * slack_length
    yaws = np.arange(0, 360, dstep)
    vol = np.stack([Slice(a, others, hand, r_item, gap, slack=slack, **kw).free for a in yaws])
    lab, _ = ndimage.label(vol, np.ones((3, 3, 3)))
    parent = {}

    def find(a):
        while parent.get(a, a) != a:
            a = parent[a]
        return a
    first, last = lab[0], lab[-1]                    # join yaw 0 to yaw 360
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            s = np.roll(last, (di, dj), (0, 1))
            for a, b in np.unique(np.stack([first, s], -1)[(first > 0) & (s > 0)], axis=0):
                parent[find(a)] = find(b)
    i, j = int(round((p[0] - X[0]) / STEP)), int(round((p[1] - Y[0]) / STEP))
    out = {find(a) for a in np.unique(lab[:, X <= 0.155 - r_item - 0.005]) if a}
    starts = {find(a) for az in azimuths for k in (int(np.floor(az / dstep)), int(np.ceil(az / dstep)) % len(yaws))
              for a in np.unique(lab[k, i - 1:i + 2, j - 1:j + 2]) if a}
    return bool(out & starts)
