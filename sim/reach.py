"""Which items can leave a layout, over every arm configuration in the tables of sim.arm.

An item leaves directly at one yaw and grasp height if one arm configuration holding it is joined, through neighbouring
clear configurations, (a) to the front with the item in hand, and (b) to the front with the empty open hand while the item
still stands. "Front" is the strip where the item is ahead of row 0, from which sim.extract plans the joint-space move out.

A yes is a plan at grid resolution, to be checked by the planner and executed. A no holds at grid resolution only.
"""
import ctypes as C
from functools import lru_cache
from pathlib import Path

import numpy as np

from . import identity
from .arm import AX, AY, CELLS, NPHI, P, STEP, library
from .extract import FRONT, HALF_WIDTH, STRIP
from .footprint import clearance

XY = np.array([(0.2325 + 0.075 * r, 0.0375 + 0.075 * (c - 3)) for r, c in CELLS])
R0, TAU = 0.018, 0.35
GX, GY = np.meshgrid(AX, AY, indexing="ij")
NODE = [int(np.argmin(np.hypot(GX - x, GY - y))) for x, y in XY]
BIT = [1 << k for k in range(36)]


def bits(cells):
    return sum(BIT[k] for k in cells)


def opening(relaxed=False):
    """The front strip, and the nodes where a held item is inside the opening or in front of it."""
    fit = (abs(GY) <= HALF_WIDTH + 1e-9 - R0 - (0 if relaxed else 0.015)) | (GX + R0 <= FRONT)
    return (GX <= STRIP + 1e-9).ravel().astype(np.uint8), (fit & (GX <= 0.685 - R0 - 0.003)).ravel().astype(np.uint8)


class Reach:
    def __init__(self, folder, hands, margin=0.005, only=None, joined=False, relaxed=False, flat=None):
        """hands: yaw -> distance function of the open hand (Shelf.solid).
        joined: end only at front nodes with a found joint-space move to the ready pose and handoff (sim.front). Without it
        every front node counts, which can only make more items accessible.
        flat: True needs the grasp-height tables, False declines them, None does what the folder's manifest states. They play no
        part with relaxed. Files that are missing, stale or made with other settings raise identity.Mismatch.
        relaxed: for limits that must hold however the hand gets in. An item leaves if one clear grasp, lifted, has a carry
        route to the front; no way in for the empty hand, no clear start at the grasp height, and the full opening width."""
        m, flat = identity.check(folder, margin, only, joined, False if relaxed else flat)
        self.flat, h = flat, m["table"]
        self.L, self.t, self.keep = library(), [], []
        self.L.flood.restype = C.c_int
        self.goal, self.carry_open = opening(relaxed)
        item = np.zeros(GX.size, np.uint64)
        for k, (x, y) in enumerate(XY):
            item |= np.where(np.hypot(GX - x, GY - y).ravel() < 2 * R0 + margin, np.uint64(BIT[k]), np.uint64(0))
        self.relaxed = relaxed
        for k in range(32) if only is None else only:
            d = self.table(Path(folder) / f"t{k:02d}.npz")
            d["k"], d["az"], d["carry"] = k, float(d["az"]), d["hand"] | item
            d["starts"] = [np.arange(d["first"][n], d["first"][n + 1], dtype=np.int32) for n in NODE]
            if not relaxed:
                d["starts"] = [s[d["low"][s]] for s in d["starts"]]
            d["in"] = d["out"] = None                    # front nodes known to join the ready pose (in) or the handoff (out)
            if joined:
                w = np.load(Path(folder) / f"front{k:02d}.npz")
                d["in"], d["out"] = w["into"].astype(np.uint8), w["outof"].astype(np.uint8)
            d["entry"] = [((clearance(GX, GY, d["az"], [(x, y, R0)], hands[d["az"]]) >= 0.001).ravel().astype(np.uint8)) for x, y in XY]
            d["flat"] = None
            if flat:                                                           # the empty hand may also move at grasp height
                f = d["flat"] = self.table(Path(folder) / "flat" / f"t{k:02d}.npz")
                assert all(np.all(np.diff(f["key"][f["first"][n]:f["first"][n + 1]]) > 0) for n in NODE)
                f["entry"], f["in"] = d["entry"], None
                f["same"] = []                                                 # the same arm configuration one lift lower, or -1
                for n, s in zip(NODE, d["starts"]):
                    a, b = f["first"][n:n + 2]
                    i = np.searchsorted(f["key"][a:b], d["key"][s])
                    hit = (i < b - a) & (f["key"][a:b][np.minimum(i, b - a - 1)] == d["key"][s]) if b > a else np.zeros(len(s), bool)
                    f["same"].append(dict(zip(s[hit].tolist(), (a + i[hit]).tolist())))
            self.t.append(d)
        # what the answers depend on besides code: files, settings, and the outlines worked out above
        self.identity = dict({k: h[k] for k in identity.SETTINGS}, table=identity.digest(h), flat=identity.digest(m["flat"]) if flat else None,
                             front=identity.digest(m["front"]) if joined else None, relaxed=relaxed,
                             outline=identity.sha(self.goal, self.carry_open, *[a for d in self.t for a in (d["carry"], *d["entry"])]))
        self.moves = {}
        self.routes, self.blocks = [[] for _ in range(72)], [[] for _ in range(72)]

    def table(self, file):
        z = np.load(file)
        d = {n: z[n] for n in z.files if n != "made"}
        d["h"] = C.c_void_p(self.L.table(len(AX), len(AY), NPHI, P(d["first"], C.c_int32), P(d["key"], C.c_int32),
                                         P(d["q"], C.c_float), P(d["mask"], C.c_uint64)))
        return d

    def bare(self, d, q, n, others):
        """Which of the grasps n at cell q the empty hand can reach from the front, raised or at grasp height, with the item
        in place, and the items met."""
        hand = lambda f: f["hand"] & np.uint64(~BIT[q] & (1 << 64) - 1)
        ok, met, _ = self.flood(d, n, others | BIT[q], hand(d), d["entry"][q], self.goal, want=d["in"])
        f = d["flat"]
        if f is not None and not ok.all():
            to = np.array([f["same"][q].get(int(x), -1) for x in n], np.int32)
            if (to >= 0).any():
                low, m, _ = self.flood(f, to[to >= 0], others | BIT[q], hand(f), d["entry"][q], self.goal)
                ok[np.flatnonzero(to >= 0)[low]] = True
                met |= m
        return ok, met & ~BIT[q]

    def bare_path(self, d, q, node, others):
        """(table, path from the front inwards) for one grasp that bare() accepted."""
        good = np.uint64(~BIT[q] & (1 << 64) - 1)
        for f in (d["flat"], d):                                               # at grasp height first: no descent next to items
            x = node if f is d else f and f["same"][q].get(int(node))
            if x is not None:
                ok, _, p = self.flood(f, np.array([x], np.int32), others | BIT[q], f["hand"] & good, d["entry"][q], self.goal, True, want=f["in"])
                if ok.any():
                    return f, p[::-1]
        raise AssertionError("no path for an accepted grasp")

    def flood(self, d, starts, occupied, place, opened, goal, path=False, tau=TAU, want=None):
        comp, front, n = np.zeros(len(starts), np.uint8), C.c_uint64(), C.c_int()
        buf = np.zeros(200000 if path else 1, np.int32)
        r = self.L.flood(d["h"], P(starts, C.c_int32), len(starts), C.c_uint64(occupied), P(place, C.c_uint64), P(opened, C.c_uint8),
                         P(goal, C.c_uint8), C.c_float(tau), int(d["hardware"]), P(comp, C.c_uint8), P(buf, C.c_int32) if path else None, len(buf),
                         C.byref(n), C.byref(front), None if want is None else P(want, C.c_uint8))
        assert r >= 0
        return comp.astype(bool), front.value, buf[:n.value][::-1].copy()

    def leaves(self, t, others, d, path=False, shift=False, pick=0):
        """(ok, items met on the way, paths) for the item at cell t with cells `others` (bit set) occupied, in table d.

        pick: which of the usable grasps to route from, one per arm branch.
        shift: the item only has to reach some other empty cell, or the front. An occupied cell is never reached,
        because its own item blocks it."""
        s, goal, want = d["starts"][t], self.goal, d["out"]
        if shift:
            goal, want = self.goal.copy(), None
            goal[[n for k, n in enumerate(NODE) if k != t]] = 1
        if not len(s):
            return False, 0, None
        a, fa, _ = self.flood(d, s, others, d["carry"], self.carry_open, goal, want=want)
        if not a.any():
            return False, fa, None
        if self.relaxed:
            p = path and self.flood(d, s[a][:1], others, d["carry"], self.carry_open, goal, True, want=want)[2]
            return True, 0, path and (p, (d, p))
        b, fb = self.bare(d, t, s[a], others)
        if not b.any():
            return False, fa | fb, None
        if not path:
            return True, 0, None
        n = s[a][b]
        n = n[np.sort(np.unique(d["key"][n] & 7, return_index=True)[1])]
        if pick >= len(n):
            return False, 0, None
        n = n[pick:pick + 1]
        return True, 0, (self.flood(d, n, others, d["carry"], self.carry_open, goal, True, want=want)[2],
                         self.bare_path(d, t, n[0], others))

    def park(self, t, c, others, d):
        """Routes for moving the item at cell t to the empty cell c in table d: (approach, carry, retreat), or None.

        others: the remaining items. The approach and retreat are listed from the front inwards. Also returns the cells
        that must be empty for these routes, or the items that rule the move out."""
        s, z = d["starts"][t], d["starts"][c]
        if not len(s) or not len(z):
            return None, 0
        if d.get("last", (None,))[0] != (t, others, id(self.goal)):       # the same for every new cell
            d["last"] = (t, others, id(self.goal)), self.bare(d, t, s, others)
        a, fa = d["last"][1]
        if not a.any():
            return None, fa
        b, fb = self.bare(d, c, z, others)
        if not b.any():
            return None, fb
        want, place = np.zeros(d["first"][-1], np.uint8), np.zeros(GX.size, np.uint8)
        want[z[b]] = 1
        place[NODE[c]] = 1
        won, fc, _ = self.flood(d, s[a], others, d["carry"], self.carry_open, place, want=want)
        if not won.any():
            return None, fa | fb | fc
        p = self.flood(d, s[a][won][:1], others, d["carry"], self.carry_open, place, True, want=want)[2]
        ends = [self.bare_path(d, q, k, others) for q, k in ((t, p[0]), (c, p[-1]))]
        need = self.cells_met(d, p, d["carry"]) & ~BIT[t]
        for q, (f, r) in ((t, ends[0]), (c, ends[1])):
            need |= self.cells_met(f, r, f["hand"]) & ~BIT[q]
        return (ends[0], p, ends[1]), need | BIT[c]

    def parks(self, t, c, others):
        """Can the item at t be moved to the empty cell c, with the hand getting out again? Remembered like direct()."""
        others &= ~BIT[t]
        routes, blocks = self.moves.setdefault((t, c), ([], []))
        if any(not u & others for u in routes):
            return True
        if any(u & others == u for u in blocks):
            return False
        met = 0
        for d in self.t:
            r, m = self.park(t, c, others, d)
            if r is not None:
                routes.append(m)
                return True
            met |= m
        blocks.append(met & others)
        return False

    def held(self, t, others):
        """Can the item at t at least be gripped and lifted with `others` in place?"""
        o = np.uint64(others & ~BIT[t])
        return any(len(d["starts"][t]) and bool(((d["mask"][d["starts"][t]] | d["carry"][NODE[t]]) & o == 0).any()) for d in self.t)

    def cells_met(self, d, path, place):
        """Cells that must be empty for a path to stay clear."""
        where = np.searchsorted(d["first"], path, side="right") - 1
        return int(np.bitwise_or.reduce(d["mask"][path] | place[where]))

    def direct(self, t, others, shift=False):
        """Can the item at cell t leave (shift: or move to another empty cell) with `others` (bit set) in place?

        Returns (True, cells that must be empty for the route found) or (False, items that suffice to block t).
        Both answers carry over to other layouts, so they are remembered and tried first."""
        others &= ~BIT[t]
        routes, blocks = self.routes[t + 36 * shift], self.blocks[t + 36 * shift]
        if shift and self.direct(t, others)[0]:
            return self.direct(t, others)
        for u in routes:
            if not u & others:
                return True, u
        for u in blocks:
            if u & others == u:
                return False, u
        met = 0
        for d in self.t:
            ok, m, paths = self.leaves(t, others, d, path=True, shift=shift)
            if ok:
                f, way = paths[1]
                u = (self.cells_met(d, paths[0], d["carry"]) | self.cells_met(f, way, f["hand"])) & ~BIT[t]
                routes.append(u)
                return True, u
            met |= m
        met &= others
        blocks.append(met)
        return False, met


@lru_cache(maxsize=1)
def hands():
    from .extract import Shelf
    from .scenes import inventory
    s = Shelf(inventory("nominal", 1), {"i00": (0, 0)}, carry="mesh")
    return {g["azimuth_deg"]: s.solid(g["open_width"]) for g in s.grasps("i00")}


def load(folder, **kw):
    return Reach(folder, hands(), **kw)
