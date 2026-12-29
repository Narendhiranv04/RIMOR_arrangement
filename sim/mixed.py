"""Items of different widths and heights: arm tables by class, route lists, fewest relocations, search, and execution.

Width classes: thin, middle, fat (footprint radius up to 16.5, 18.6 and 22.63 mm). Each item is rounded up to its class, both where it
stands in the way and where it is carried. The hand is opened as wide as the widest item of the class allows. Height classes: short (up to
115 mm, gripped near the top only) and tall. Every arm configuration must be clear with the shortest, a middle and the tallest item
of the class (harden), at the hand height each needs. Heights in between are assumed, so routes must be confirmed in simulation.

Occupied cells are three 36-bit words in one number: any item, at least middle, fat. A route is a set of bits that must be clear. A
route that is clear for an item stays clear for a thinner one.

  python -m sim.mixed build   --out tabc_8 --front tabj_0.008 --margin 0.008
  python -m sim.mixed harden  --tables tabc_8 --out tabc_8h
  python -m sim.mixed compile --tables tabc_8h --out routes.json
  python -m sim.mixed search  --routes routes.json --inventory mixed0 --arm joint --base e1.json --known s.json --out j.json
  python -m sim.mixed witness --layout L.json --tables tabc_8h --routes routes.json --inventory mixed0 --out w.jsonl

A layout lists the cell of each item in the order of the inventory, so sim.replay runs it with --inventory mixed0.
"""
import argparse
import ctypes as C
import hashlib
import json
import math
import os
import random
import subprocess
import time
from pathlib import Path

import numpy as np

CELLS = [(r, c) for r in range(6) for c in range(6)]
WIDTH = 0.0165, 0.0186, 0.02263                    # footprint radius, upper ends
SHORT, HEIGHTS = 0.115, (0.090, 0.150)              # representative heights
DEST = 30                                           # items are not set down in the back row; uniform layouts lose nothing by it
SPAN = (0.063, 0.115), (0.115, 0.178)               # lowest and highest item of each height class
CEILING = 0.160                                     # the arm's ceiling is 100 mm above this: the lowest of mixed0-2
LEVELS = [(1, "middle"), (1, "top"), (0, "top")]     # (height class, grasp level) of the three table groups
if os.environ.get("MIXED_BINS") == "5":                # narrower height classes: two for items gripped near the top only, three for the others
    SPAN = (0.060, 0.090), (0.090, 0.115), (0.115, 0.137), (0.137, 0.159), (0.159, 0.180)
    HEIGHTS = tuple((a + b) / 2 for a, b in SPAN)
    LEVELS = [(2, "middle"), (2, "top"), (3, "middle"), (3, "top"), (4, "middle"), (4, "top"), (0, "top"), (1, "top")]
NPHI = 72                                           # joint-7 steps, as in sim.arm
OUT, FULL = 36, (1 << 36) - 1
P = lambda a, t: a.ctypes.data_as(C.POINTER(t))
HERE = Path(__file__).parent


def footprint(o):
    return o["size"] * (math.sqrt(2) if o["shape"] == "box" else 1)


def width(o):
    return next(k for k, r in enumerate(WIDTH) if footprint(o) <= r)


def kind(o):
    """Item class: 3 * height class + width class. 0-5, or 0-14 with the narrow height classes."""
    return 3 * sum(o["height"] > a for a, _ in SPAN[1:]) + width(o)


def code(w, c):
    return sum(1 << c + 36 * j for j in range(w + 1))


def closed(o):
    """A set of bits with all that they imply: a fat item is also at least middle, and an item."""
    f = o >> 72
    m = o >> 36 & FULL | f
    return (o & FULL | m) | m << 36 | f << 72


def compiled(name, text, tag, flags=()):
    """A shared library from source text, kept under a name that depends on the text."""
    so = Path(os.environ.get("ARM_BUILD", HERE / "native")) / f"{name}-{hashlib.sha256((text + tag).encode()).hexdigest()[:12]}.so"
    if not so.exists():
        cc = so.with_suffix(f".{os.getpid()}.cc")
        cc.write_text(text)
        tmp = so.with_suffix(f".{os.getpid()}")
        subprocess.run(["g++", "-O3", "-march=native", "-std=c++17", "-shared", "-fPIC", str(cc), *flags, "-o", str(tmp)], check=True)
        tmp.replace(so)
        cc.unlink()
    return C.CDLL(str(so))


# ---- fewest relocations
def supported(k, most=7):
    """The native code keeps plans in fixed buffers (KMAX in mixed.cc)."""
    if not isinstance(k, (int, np.integer)) or not 0 <= k <= most:
        raise ValueError(f"{k!r} relocations: supported are 0 to {most}")
    return int(k)


class Moves:
    """The route lists in native code. at: the item class in each of the 36 cells, -1 for empty."""

    def __init__(self, routes):
        """routes: (item class, cell, new cell or 36, [bit sets that must be clear])."""
        rows = [(k, a, b, u) for k, a, b, us in routes for u in us]
        self.L = compiled("mixed", (HERE / "native" / "mixed.cc").read_text(), "")
        self.L.mixed_model.restype = C.c_void_p
        k, a, b = (np.array([r[i] for r in rows], np.int32) for i in range(3))
        need = np.array([(r[3] & (1 << 64) - 1, r[3] >> 64) for r in rows], np.uint64).reshape(-1, 2)
        self.m = C.c_void_p(self.L.mixed_model(P(k, C.c_int), P(a, C.c_int), P(b, C.c_int), P(need, C.c_uint64), len(rows)))
        self.tests, self.rows = C.c_int64(), rows

    def least(self, at, t, k):
        """(fewest relocations up to k, the moves), or (None, [])."""
        supported(k)
        at, plan = np.array(at, np.int32), np.zeros(16, np.int32)
        r = self.L.mixed_least(self.m, P(at, C.c_int), t, k, P(plan, C.c_int), C.byref(self.tests))
        return (None, []) if r < 0 else (r, plan[:2 * r].reshape(-1, 2).tolist())

    def all(self, at, k):
        """(fewest relocations by cell, k + 1 if more; items that cannot be unloaded; an unloading order)."""
        supported(k)
        at, need, order = np.array(at, np.int32), np.zeros(36, np.int32), np.zeros(36, np.int32)
        stuck = self.L.mixed_all(self.m, P(at, C.c_int), k, P(need, C.c_int), P(order, C.c_int), C.byref(self.tests))
        n = int((at >= 0).sum())
        return need, stuck, order[:n - stuck].tolist()

    def open(self, at, a, b):
        return bool(self.L.mixed_open(self.m, P(np.array(at, np.int32), C.c_int), a, b))


# ---- arm tables
def class_arm(k):
    """The arm model of sim.arm with an item of class k in the hand, standard columns, and the common ceiling."""
    from . import arm
    from .extract import Shelf
    h, w = divmod(k, 3)
    plain = arm.Shelf, arm.library

    def shelf(objs, cells, carry):
        objs = [dict(o, height=0.150) for o in objs]
        objs[0].update(size=WIDTH[w], height=HEIGHTS[h])
        objs[1]["height"] = CEILING
        s = Shelf(objs, cells, carry=carry)
        c = int(s.e._col_ids[0])                           # every column has the standard radius; classes differ by margin
        s.e.model.geom_size[c], s.e.model.geom_rbound[c] = s.e.model.geom_size[s.e._col_ids[1]], s.e.model.geom_rbound[s.e._col_ids[1]]
        return s
    arm.Shelf, arm.library = shelf, poses
    try:
        return arm.Arm()
    finally:
        arm.Shelf, arm.library = plain


def source():
    """What the tables depend on."""
    from . import identity
    text = (HERE / "mixed.py").read_text()
    return dict(identity.source("table"), mixed=identity.sha(text[text.index("# ---- arm tables"):text.index("# ---- questions")].encode()),
                classes=[WIDTH, HEIGHTS, SPAN, CEILING])


def poses():
    """sim/native/arm.cc with one distance per pair compared with three margins, so that a mask holds three words."""
    import mujoco
    text, root, three = (HERE / "native" / "arm.cc").read_text(), Path(mujoco.__file__).parent, "unsigned __int128"
    for old, new in (("static uint64_t cells(World& w, int g, double margin) {\n  uint64_t out = 0;",
                      f"static double WIDE[3];\nextern \"C\" void margins(const double* m) {{ memcpy(WIDE, m, sizeof WIDE); }}\n"
                      f"static {three} cells(World& w, int g, double margin) {{\n  {three} out = 0; margin = WIDE[2];"),
                     ("(x[1]-y[1])*(x[1]-y[1]) < r*r &&\n        mj_geomDistance(w.m, w.d, g, w.cols[c], margin, nullptr) < margin) out |= 1ull << c;",
                      f"(x[1]-y[1])*(x[1]-y[1]) < r*r) {{\n      double d = mj_geomDistance(w.m, w.d, g, w.cols[c], margin, nullptr);\n"
                      f"      for (int j = 0; j < 3; j++) if (d < WIDE[j]) out |= ({three})1 << (c + 36 * j);\n    }}"),
                     ("int32_t* key, float* qs, uint64_t* mask, uint64_t* hand_mask) {", f"int32_t* key, float* qs, {three}* mask, {three}* hand_mask) {{"),
                     ("  uint64_t hand = 0;", f"  {three} hand = 0;"), ("uint64_t m6 = 0;", f"{three} m6 = 0;"), ("uint64_t m35 = 0;", f"{three} m35 = 0;"),
                     ("    uint64_t o = 0;\n    for (int k = 0; k < ng; k++) if (w->fr[k] >= lo", f"    {three} o = 0;\n    for (int k = 0; k < ng; k++) if (w->fr[k] >= lo")):
        assert text.count(old) == 1, "arm.cc has changed: " + old
        text = text.replace(old, new)
    L = compiled("arm3", text, mujoco.__version__, (f"-I{root / 'include'}", str(next(root.glob("libmujoco.so.*"))), f"-Wl,-rpath,{root}"))
    L.world.restype = L.table.restype = C.c_void_p
    return L


def pose3(A, p, R, margins, item=None):
    """sim.arm.Arm.pose with three margins: keys, joints, (n, 3) masks of links 1-6, 3 masks of link 7 and the hand."""
    A.L.margins(P(np.array(margins, float), C.c_double))
    if not hasattr(A, "wide"):
        A.wide = np.zeros((8 * 720 + 1, 2), np.uint64)
    R7, p7 = A.link7(np.asarray(p, float), R)
    G = [np.ascontiguousarray(v) for x, r in A.rel for v in (x @ R7.T + p7, R7 @ r)]
    k, q, _ = A.buf
    n = A.L.pose(C.c_void_p(A.w), P(R7, C.c_double), P(p7, C.c_double), *[P(g, C.c_double) for g in G], NPHI, C.c_double(0), None if item is None else P(np.array(item, float), C.c_double),
                 C.c_double(A.s.TS.STATIC_MARGIN), len(k), P(k, C.c_int32), P(q, C.c_float), P(A.wide[1:], C.c_uint64), P(A.wide, C.c_uint64))
    assert n >= 0 and A.wide.ctypes.data % 16 == 0
    lo, hi, full = A.wide[:n + 1, 0], A.wide[:n + 1, 1], np.uint64(FULL)
    m = np.stack([lo & full, (lo >> np.uint64(36) | hi << np.uint64(28)) & full, hi >> np.uint64(8)], 1)
    return k[:n].copy(), q[:n].copy(), m[1:], m[0]


ARMS = {}


def build(job):
    """One file: item width w, table group g, yaw y. Holds the raised table, the table at grasp height, and one mask per obstacle class.
    A column of radius r within a margin m is the standard column within m + r - 18 mm: only its side is ever the nearest part."""
    from . import identity
    from .arm import AX, AY, STEP
    out, front, margin, g, w, y, made = job
    f, t0 = Path(out) / f"g{g}w{w}y{y:02d}.npz", time.process_time()
    if identity.kept(f, made):
        return f.name, "kept"
    h, level = LEVELS[g]
    A = ARMS.get((h, w)) or ARMS.setdefault((h, w), class_arm(3 * h + w))
    q = sorted((x for x in A.grasps if x["grasp_level"] == level), key=lambda x: x["azimuth_deg"])[y]
    lift, z, zi, base = A.s.TS.CARRY_LIFT, q["position"][2], A.e.obj_pos("i00")[2], A.e.table_z
    at = lambda H: base + (H / 2 if level == "middle" else H - A.s.TS.GRASP_TOP_MARGIN)
    assert abs(at(HEIGHTS[h]) - z) < 1e-6
    margins, res = [margin + r - 0.018 for r in WIDTH], {}
    for name, up in (("", lift), ("flat_", 0.0)):
        K, Q, M, H, first = [], [], [], [], [0]
        for x in AX:
            for yy in AY:
                for v, x3 in zip((K, Q, M, H), pose3(A, (x, yy, z + up), q["R"], margins, (x, yy, zi + up))):
                    v.append(x3)
                first.append(first[-1] + len(K[-1]))
        res.update({name + "first": np.array(first, np.int32), name + "key": np.concatenate(K), name + "q": np.concatenate(Q),
                    name + "mask": np.concatenate(M), name + "hand": np.array(H, np.uint64)})
    low = np.zeros(len(res["key"]), bool)
    for r, c in CELLS:
        x, yy = 0.2325 + 0.075 * r, 0.0375 + 0.075 * (c - 3)
        n = int(np.argmin(abs(AX - x))) * len(AY) + int(np.argmin(abs(AY - yy)))
        s = slice(*res["first"][n:n + 2])
        low[s] = True
        for H in (*SPAN[h], HEIGHTS[h]):
            low[s] &= np.isin(res["key"][s], pose3(A, (x, yy, at(H)), q["R"], margins)[0])
    # front poses joined to the ready pose and the handoff: taken over from the uniform tables at the nearest hand height
    for k in range(32):
        u, j = (np.load(Path(front) / f"{n}{k:02d}.npz") for n in ("t", "front"))
        if float(u["az"]) == q["azimuth_deg"] and str(u["level"]) == ("top" if level == "top" and HEIGHTS[h] > SHORT else "middle"):
            break
    else:
        raise RuntimeError("no uniform table at this yaw and height")
    full = lambda first, key: np.repeat(np.arange(len(first) - 1, dtype=np.int64), np.diff(first)) * NPHI * 8 + key
    a, b = full(u["first"], u["key"]), full(res["first"], res["key"])
    i = np.minimum(np.searchsorted(a, b), len(a) - 1)
    hit = a[i] == b
    identity.savez(f, made, **res, low=low, into=j["into"][i] & hit, outof=j["outof"][i] & hit, az=q["azimuth_deg"], level=level, step=STEP, nphi=NPHI, margin=margin)
    return f.name, len(low), round(time.process_time() - t0, 1)


# ---- questions to the tables
def harden(job):
    """Keep the arm configurations of one file that are also clear with the shortest and the tallest item of the height class, at the
    hand heights these need, on the way as well as at the cell. What they block is joined. Heights in between are not checked."""
    from . import identity
    from .arm import AX, AY
    global HEIGHTS
    src, out, name = job
    t0, z, f = time.process_time(), np.load(Path(src) / name), Path(out) / name
    base = json.loads(str(z["made"]))
    identity.compare(base["source"], json.loads(json.dumps(source())), str(Path(src) / name))
    made = dict(base, middle=identity.sha((Path(src) / name).read_bytes()), ends=ends())
    if identity.kept(f, made):
        return name, "kept"
    g, w, y = int(name[1]), int(name[3]), int(name[5:7])
    h, level = LEVELS[g]
    res, margins, middle = {k: z[k].copy() for k in z.files if k != "made"}, [base["margin"] + r - 0.018 for r in WIDTH], HEIGHTS
    for H in SPAN[h]:
        if (w, H) not in ARMS:                              # the same models with an item of this height
            HEIGHTS = (H,) * len(SPAN)
            ARMS[w, H] = class_arm(3 * h + w)
            HEIGHTS = middle
        A = ARMS[w, H]
        q = next(x for x in A.grasps if x["grasp_level"] == level and x["azimuth_deg"] == float(z["az"]))
        for part, up in (("", A.s.TS.CARRY_LIFT), ("flat_", 0.0)):
            first, key, keep = res[part + "first"], res[part + "key"], np.zeros(len(res[part + "key"]), bool)
            for n in np.flatnonzero(np.diff(first)):
                a, b, (x, yy) = first[n], first[n + 1], (AX[n // len(AY)], AY[n % len(AY)])
                k, _, m, hand = pose3(A, (x, yy, q["position"][2] + up), q["R"], margins, (x, yy, A.e.obj_pos("i00")[2] + up))
                if len(k):
                    i = np.minimum(np.searchsorted(k, key[a:b]), len(k) - 1)
                    keep[a:b] = k[i] == key[a:b]
                    res[part + "mask"][a:b] |= m[i]
                    res[part + "hand"][n] |= hand
            res[part + "first"] = np.r_[0, np.cumsum(keep)].astype(np.int32)[first]
            for c in ("key", "q", "mask") + (("low", "into", "outof") if not part else ()):
                res[part + c] = res[part + c][keep]
    identity.savez(f, made, **res)
    return name, len(z["key"]), len(res["key"]), len(z["flat_key"]), len(res["flat_key"]), round(time.process_time() - t0, 1)


def ends():
    from . import identity
    text = (HERE / "mixed.py").read_text()
    return identity.sha(text[text.index("def harden"):text.index("def ends")].encode())


MEET = """
static bool meet(const Layer& L, const std::vector<int32_t>& s, const std::vector<int32_t>& z, B occupied, const uint8_t* open) {
  Graph& g = *L.g;
  if (g.stamp > 0xffff0000u) { std::fill(g.seen.begin(), g.seen.end(), 0); g.stamp = 0; }
  const uint32_t base = ++g.stamp; g.stamp++;                     // stamps base and base + 1: seen from s, from z
  static std::vector<int32_t> todo[2]; size_t at[2] = {0, 0};
  auto clear = [&](int32_t v) { int c = g.cell[v]; return open[c] && !((g.mask[v] | L.place[c]) & occupied); };
  for (int k = 0; k < 2; k++) {
    todo[k].clear();
    for (int32_t v : k ? z : s) if (v >= 0 && clear(v)) {
      if (k && g.seen[v] == base) return true;
      if (g.seen[v] != base + k) { g.seen[v] = base + k; todo[k].push_back(v); }
    }
  }
  for (int k = 0; at[0] < todo[0].size() && at[1] < todo[1].size(); k ^= 1)
    for (int n = 0; n < 64 && at[k] < todo[k].size(); n++) {
      int32_t v = todo[k][at[k]++];
      for (int e = g.at[v]; e < g.at[v + 1]; e++) {
        int32_t u = g.to[e];
        if (g.seen[u] == base + k) continue;
        if (g.seen[u] == base + (k ^ 1)) return true;
        if (clear(u)) { g.seen[u] = base + k; todo[k].push_back(u); }
      }
    }
  return false;
}

"""


def ways():
    """sim/native/ways.cc with three words per mask instead of one. The item itself is known by its width class. The carry between
    two cells is searched from both ends at once: a no is known as soon as the smaller side is exhausted."""
    text = (HERE / "native" / "ways.cc").read_text()
    for old, new in (("typedef uint64_t B;", "typedef unsigned __int128 B;\nstatic B SELF = 1;"), ("const B me = 1ull << q;", "const B me = SELF << q;"),
                     ('extern "C" int can(', MEET + 'extern "C" int can('),
                     ("  std::vector<uint8_t> want(y.carry.g->n, 0); std::vector<int32_t> v(n);\n  for (int i = 0; i < nz; i++) if (y.b[i]) want[z[i]] = 1;\n",
                      "  std::vector<int32_t> v(n), w;\n  for (int i = 0; i < nz; i++) if (y.b[i]) w.push_back(z[i]);\n"),
                     ("return joined(y, y.carry, v.data(), n, others, 0, y.open_carry, y.node[c], want.data(), true, nullptr);\n}", "return meet(y.carry, v, w, others, y.open_carry);\n}")):
        assert text.count(old) == 1, "ways.cc has changed"
        text = text.replace(old, new)
    text += """
extern "C" int can3(Yaw* y, int t, int c, uint64_t lo, uint64_t hi) { return can(y, t, c, (B)hi << 64 | lo); }
extern "C" void self(int w) { SELF = 1; for (int k = 1; k <= w; k++) SELF |= (B)1 << 36 * k; }
"""
    L = compiled("ways3", text, "")
    L.graph.restype = L.yaw.restype = C.c_void_p
    return L


def words(m):
    """(n, 3) masks as (n, 2) words of the 108-bit number, on a 16-byte boundary."""
    m = m.astype(np.uint64)
    out = np.empty(2 * len(m) + 2, np.uint64)
    out = out[(out.ctypes.data % 16) // 8:][:2 * len(m)].reshape(-1, 2)
    out[:, 0] = m[:, 0] | m[:, 1] << np.uint64(36)
    out[:, 1] = m[:, 1] >> np.uint64(28) | m[:, 2] << np.uint64(8)
    return out


def places(w, margin):
    """Which cells the carried disc of width class w blocks at each grid place, by obstacle class; and the front opening."""
    from .extract import FRONT, HALF_WIDTH, STRIP
    from .reach import BIT, GX, GY, XY
    item = np.zeros((GX.size, 3), np.uint64)
    for j, r in enumerate(WIDTH):
        for k, (x, y) in enumerate(XY):
            item[:, j] |= np.where(np.hypot(GX - x, GY - y).ravel() < WIDTH[w] + r + margin, np.uint64(BIT[k]), np.uint64(0))
    R = WIDTH[w]
    fit = (abs(GY) <= HALF_WIDTH + 1e-9 - R - 0.015) | (GX + R <= FRONT)
    return item, (GX <= STRIP + 1e-9).ravel().astype(np.uint8), (fit & (GX <= 0.685 - R - 0.003)).ravel().astype(np.uint8)


def table(folder, g, w, y, hands, margin):
    """One file as sim.reach describes a table, with three-word masks under mask3, hand3 and carry3."""
    from . import identity
    from .footprint import clearance
    from .reach import GX, GY, NODE, XY
    z = np.load(Path(folder) / f"g{g}w{w}y{y:02d}.npz")
    made = json.loads(str(z["made"]))
    identity.compare(dict(made["source"], ends=made.get("ends")), dict(json.loads(json.dumps(source())), ends=ends()), str(folder))
    assert abs(made["margin"] - margin) < 1e-9
    item, goal, opened = places(w, margin)
    d = dict(first=z["first"], key=z["key"], q=z["q"], mask3=z["mask"], hand3=z["hand"], carry3=z["hand"] | item, low=z["low"], hardware=False,
             az=float(z["az"]), level=str(z["level"]), k=48 * w + 16 * g + y, goal=goal, open=opened, into=z["into"].astype(np.uint8), outof=z["outof"].astype(np.uint8))
    d["in"], d["out"] = d["into"], d["outof"]
    s = [np.arange(d["first"][n], d["first"][n + 1], dtype=np.int32) for n in NODE]
    d["starts"] = [x[d["low"][x]] for x in s]
    d["entry"] = [(clearance(GX, GY, d["az"], [(x, yy, WIDTH[w])], hands[w, d["az"]]) >= 0.001).ravel().astype(np.uint8) for x, yy in XY]
    f = d["flat"] = dict(first=z["flat_first"], key=z["flat_key"], q=z["flat_q"], mask3=z["flat_mask"], hand3=z["flat_hand"], hardware=False, entry=d["entry"], same=[])
    f["in"] = None
    for n, x in zip(NODE, d["starts"]):
        a, b = f["first"][n:n + 2]
        i = np.searchsorted(f["key"][a:b], d["key"][x])
        hit = (i < b - a) & (f["key"][a:b][np.minimum(i, b - a - 1)] == d["key"][x]) if b > a else np.zeros(len(x), bool)
        f["same"].append(dict(zip(x[hit].tolist(), (a + i[hit]).tolist())))
    return d


def hands():
    """(width class, yaw) -> outline of the hand opened for that class."""
    from .extract import Shelf
    out = {}
    for w, r in enumerate(WIDTH):
        s = Shelf([dict(shape="cylinder", size=r, height=0.15, color="blue", id="i00")], {"i00": (0, 0)}, carry="mesh")
        out.update({(w, g["azimuth_deg"]): s.solid(g["open_width"]) for g in s.grasps("i00")})
    return out


class Yaw:
    """can(t, c, occupied): cell t to cell c, or out, for the item class of this table."""

    def __init__(self, d, w):
        from .arm import AX, AY, NPHI
        from .reach import GX, NODE, TAU
        self.L, f = ways(), d["flat"]
        self.L.self(w)
        first = np.r_[0, np.cumsum([len(s) for s in d["starts"]])].astype(np.int32)
        same = np.concatenate([[f["same"][q].get(int(x), -1) for x in s] for q, s in enumerate(d["starts"])]).astype(np.int32)
        self.keep = K = dict(first=first, same=same, start=np.concatenate(d["starts"]).astype(np.int32), entry=np.concatenate(d["entry"]), node=np.array(NODE, np.int32),
                             d=d, **{a + n: words(t[n + "3"]) for a, t in (("", d), ("f", f)) for n in ("mask", "hand")}, carry=words(d["carry3"]))
        graph = lambda t, m: C.c_void_p(self.L.graph(len(AX), len(AY), NPHI, P(t["first"], C.c_int32), P(t["key"], C.c_int32), P(t["q"], C.c_float), P(m, C.c_uint64), C.c_float(TAU), 0))
        u8, i32, u64 = (lambda a: P(a, C.c_uint8)), (lambda a: P(a, C.c_int32)), (lambda a: P(a, C.c_uint64))
        self.y = C.c_void_p(self.L.yaw(graph(d, K["mask"]), graph(f, K["fmask"]), GX.size, 0, u64(K["carry"]), u8(d["open"]), u8(d["goal"]), u8(d["out"]), u64(K["hand"]),
                                       u8(d["in"]), u64(K["fhand"]), u8(K["entry"]), i32(K["node"]), i32(first), i32(K["start"]), i32(same)))

    def can(self, t, c, o):
        return bool(self.L.can3(self.y, t, c, C.c_uint64(o & (1 << 64) - 1), C.c_uint64(o >> 64)))


def smallest(sets):
    keep = []
    for s in sorted(set(sets), key=lambda s: s.bit_count()):
        if not any(k & s == k for k in keep):
            keep.append(s)
    return keep


def routes(works, universe):
    """All smallest sets of bits that must be clear for a yes, as in sim.routes, over 108 bits. Every set of
    occupied bits asked about is complete (a fat item is also at least middle), so every answer is about a real shelf. Returns (sets, questions)."""
    found, spoil, no, n = [], [0], [], 0

    def ask(o):
        nonlocal n
        if any(b & o == b for b in no):                    # adding items never opens a route
            return False
        n += 1
        if works(o):
            return True
        no[:] = [b for b in no if o & b != o] + [o]
        return False
    while True:
        o = next((s for s in spoil if s not in no and ask(s)), None)
        if o is None:
            return found, n
        cells, tight = [c for c in range(36) if universe >> c & 1 and not o >> c + 72 & 1], []
        todo = [cells]
        while todo:                                         # fat items in as many cells as possible, in halves
            part = todo.pop()
            if part and ask(closed(o | sum(code(2, c) for c in part))):
                o = closed(o | sum(code(2, c) for c in part))
            elif len(part) > 1:
                todo += [part[len(part) // 2:], part[:len(part) // 2]]
            else:
                tight += part
        for c in tight:                                     # then the widest that fits in each other cell
            for w in range(2):
                if not o >> c + 36 * w & 1:
                    if not ask(o | code(w, c)):
                        break
                    o |= code(w, c)
        u = universe & ~o
        found.append(u)
        least = [code(next(j for j in range(3) if u >> c + 36 * j & 1), c) for c in range(36) if u >> c + 72 & 1]      # the thinnest item that spoils u
        spoil = smallest([s for s in spoil if s & u] + [s | x for s in spoil if not s & u for x in least])


HANDS = None


def compile_one(job):
    """All smallest routes of one table, for every cell and destination."""
    global HANDS
    folder, margin, g, w, y, only, *dests = job
    HANDS = HANDS or hands()
    t0, d = time.process_time(), table(folder, g, w, y, HANDS, margin)
    Y, out, n = Yaw(d, w), [], 0
    for t in range(36) if only is None else only:
        for c in dests[0] if dests else [OUT, *range(DEST)]:
            if c == t:
                continue
            free = code(2, t) | (code(2, c) if c < OUT else 0)
            r, m = routes(lambda o: Y.can(t, c, o), ((1 << 108) - 1) & ~free)
            n += m
            out += [(t, c, u | (code(2, c) if c < OUT else 0)) for u in r]
    return g, w, y, out, n, round(time.process_time() - t0, 1)


def digest(folder):
    """The contents of a table folder."""
    h = hashlib.sha256()
    for f in sorted(Path(folder).glob("*.npz")):
        h.update(f.name.encode() + hashlib.sha256(f.read_bytes()).digest())
    return h.hexdigest()[:16]


def parts(log, made):
    """What a stopped run has finished: {(height, width, yaw): row}. The first line says what the rows were made from; another origin, or none, is refused.
    A last line cut off in the middle is dropped."""
    if not log.exists():
        log.write_text(json.dumps(made) + "\n")
        return {}
    text = log.read_text()
    if text and not text.endswith("\n"):
        text = text[:text.rfind("\n") + 1]
        log.write_text(text)
    rows = [json.loads(x) for x in text.splitlines()]
    if not rows or not isinstance(rows[0], dict) or rows[0] != json.loads(json.dumps(made)):
        raise ValueError(f"{log} was made from other tables, settings or code, or does not say from which: use another --out")
    return {tuple(r[:3]): r for r in rows[1:]}


def lists(folder, margin, workers, out, dests=(OUT, *range(DEST))):
    """Route lists of all tables, joined by item class. A short item is only ever gripped near its top."""
    from multiprocessing import get_context
    t0, got, cpu, queries, log = time.time(), {}, 0, 0, Path(out).with_suffix(".parts.jsonl")
    made = dict(made=dict(contents=digest(folder), margin=margin, dests=list(dests), source=source(), bins=len(SPAN)))
    done = parts(log, made)
    jobs = [(folder, margin, g, w, y, None, dests) for w in range(3) for g in range(len(LEVELS)) for y in range(16) if (g, w, y) not in done]
    with get_context("spawn").Pool(workers) as pool, log.open("a") as f:
        for r in pool.imap_unordered(compile_one, jobs):
            done[r[:3]] = r
            f.write(json.dumps(r) + "\n"); f.flush()
            print(*r[:3], "routes", len(r[3]), "questions", r[4], "CPU s", r[5], flush=True)
    for (g, w, y), r in sorted(done.items()):
        queries, cpu = queries + r[4], cpu + r[5]
        for t, c, u in r[3]:
            got.setdefault((3 * LEVELS[g][0] + w, t, c), []).append(u)
    rows = [(*k, smallest(v)) for k, v in sorted(got.items())]
    missing = [j[2:5] for j in jobs if (j[2], j[3], j[4]) not in done]
    if missing:
        raise RuntimeError(f"{len(missing)} tables have no result")
    tmp = Path(out).with_suffix(f".{os.getpid()}.tmp")
    tmp.write_text(json.dumps(dict(tables=folder, contents=made["made"]["contents"], margin=margin, bins=len(SPAN), queries=queries, cpu_s=round(cpu), seconds=round(time.time() - t0), source=source(), dests=list(dests), routes=rows)))
    tmp.replace(out)
    print("ways out by class", [sum(len(r[3]) for r in rows if r[0] == k and r[2] == OUT) for k in range(3 * len(SPAN))],
          "between cells", [sum(len(r[3]) for r in rows if r[0] == k and r[2] != OUT) for k in range(3 * len(SPAN))], "questions", queries, "CPU s", round(cpu))


# ---- search over occupancy and assignment. cells[i] is the cell of item i
def score(M, kinds, cells, k=3):
    """(items that cannot be unloaded, worst count, unserved, total; unserved counts k + 1)."""
    at = [-1] * 36
    for i, c in zip(kinds, cells):
        at[c] = i
    need, stuck, order = M.all(at, k)
    n = need[need >= 0]
    return (stuck, int(n.max()), int((n > k).sum()), int(n.sum())), need, order


def climb(M, kinds, cells, evals, rnd, free, enough=None):
    """Local search: swap two items of different classes, or (free) put an item in an empty cell. Equal scores are accepted.
    enough: stop at the first layout that can be loaded and serves every item within this many relocations."""
    cells, n = list(cells), 1
    best = score(M, kinds, cells)[0]
    trace = [(1, best)]
    while n < evals and not (enough is not None and best[0] == 0 and best[1] <= enough):
        new, i = list(cells), rnd.randrange(len(cells))
        if free and rnd.random() < 0.5:
            new[i] = rnd.choice([c for c in range(36) if c not in cells])
        else:
            j = rnd.choice([j for j in range(len(cells)) if kinds[j] != kinds[i]])
            new[i], new[j] = new[j], new[i]
        v, n = score(M, kinds, new)[0], n + 1
        if v <= best:
            if v < best:
                trace.append((n, v))
            cells, best = new, v
    return cells, trace


def greedy(M, objs, kinds, cells):
    """Widest items first, each to the free cell that the fewest ways out of these item classes need empty of its width."""
    left, out = set(cells), {}
    need = lambda c, w: sum(u >> c + 36 * w & 1 for k, a, b, u in M.rows if b == OUT and k in kinds)
    for i in sorted(range(len(objs)), key=lambda i: -footprint(objs[i])):
        out[i] = min(sorted(left), key=lambda c: need(c, kinds[i] % 3))
        left.remove(out[i])
    return [out[i] for i in range(len(objs))]


def begin(arm, seed, M, objs, kinds, known, base):
    """Where a search starts. known: occupied sets of uniform two-move layouts; base: the archived cells in their order."""
    from .scenes import two_aisle, wide_aisle
    rnd, n = random.Random(seed), len(objs)
    if arm in ("random", "assign"):
        return rnd.sample(base, n), rnd
    if arm == "joint":                                   # seeds 0 and 1 from random cells, the others from known uniform layouts
        s = rnd.choice(known) if seed > 1 else None
        return rnd.sample(range(36) if s is None else [c for c in range(36) if s >> c & 1], n), rnd
    cells = [CELLS.index(tuple(c)) for c in (wide_aisle(n) if seed % 2 else two_aisle(n))]
    return greedy(M, objs, kinds, cells), rnd


def search(a):
    from .scenes import inventory
    d, objs = json.load(open(a.routes)), inventory(a.inventory, a.items)
    M, kinds = Moves(d["routes"]), [kind(o) for o in objs]
    base = [CELLS.index(tuple(c)) for c in json.load(open(a.base))["layout"]]
    known = [s for f in a.known for s in json.load(open(f))["layouts"]]
    t0, rows = time.process_time(), []
    for seed in range(*a.seeds):
        t1, tests = time.process_time(), M.tests.value
        cells, rnd = begin(a.arm, seed, M, objs, kinds, known, base)
        first = score(M, kinds, cells)[0]
        cells, trace = (cells, []) if a.arm == "random" else climb(M, kinds, cells, a.evals, rnd, a.arm != "assign", a.enough)
        v, need, order = score(M, kinds, cells)
        rows.append(dict(inventory=a.inventory, arm=a.arm, enough=a.enough, seed=seed, evals=1 if a.arm == "random" else a.evals, start=first, score=v, mean=v[3] / len(objs),
                         counts=[int((need == k).sum()) for k in range(5)], layout=[CELLS[c] for c in cells], unload=[CELLS[c] for c in order],
                         least={"%d,%d" % CELLS[c]: int(need[c]) for c in cells}, trace=trace, states=M.tests.value - tests, cpu_s=round(time.process_time() - t1, 2)))
        if a.arm != "random":
            print({k: rows[-1][k] for k in ("inventory", "arm", "seed", "start", "score", "mean", "counts", "cpu_s")}, flush=True)
    Path(a.out).write_text(json.dumps(rows))
    print(a.inventory, a.arm, "best", min(r["score"] for r in rows), "CPU s", round(time.process_time() - t0, 1))


# ---- execution with the real shapes
def bench(folder, routes, margin, inventory, limit, layout, out=0.03, shuffle=None):
    """The bench of sim.witness, with tables chosen by the class of the item that moves and masks by the classes of the items around it."""
    from . import witness
    from .arm import AX, AY, Arm, library
    from .extract import records
    from .reach import BIT, GX, Reach, bits

    class Tables(Reach):
        def __init__(self, k, outline):
            self.L, self.moves, self.w = LIB, {}, k % 3
            self.relaxed, self.t = False, []
            for g, (h, _) in enumerate(LEVELS):
                if h == k // 3:
                    for y in range(16):
                        d = table(folder, g, self.w, y, outline, margin)
                        for t in (d, d["flat"]):
                            for n in ("mask", "hand", "carry"):
                                if n + "3" in t:
                                    t[n] = np.zeros(len(t[n + "3"]), np.uint64)
                            t["h"] = C.c_void_p(self.L.table(len(AX), len(AY), NPHI, P(t["first"], C.c_int32), P(t["key"], C.c_int32), P(t["q"], C.c_float), P(t["mask"], C.c_uint64)))
                        self.t.append(d)
            self.goal, self.carry_open = self.t[0]["goal"], self.t[0]["open"]

        def occupy(self, at, own):
            """at: width class by cell. own: cells where the moving item stands or will stand."""
            sets = [bits([c for c, w in at.items() if w == j and c not in own] + [c for c in own if j == self.w]) for j in range(3)]
            for d in self.t:
                d.pop("last", None)
                for t in (d, d["flat"]):
                    for n in ("mask", "hand", "carry"):
                        if n in t:
                            t[n][:] = sum(t[n + "3"][:, j] & np.uint64(sets[j]) for j in range(3))

    LIB = library()
    LIB.flood.restype = C.c_int

    class Mixed(witness.Bench):
        mixed = True

        def __init__(self):
            self.arm, self.last, self.placed, self.inventory = Arm(), None, {}, inventory
            self.limit, self.t0, self.exit, self.mix = limit or float("inf"), 0, out, None if shuffle is None else np.random.default_rng(shuffle)
            self.full, self.creep, self.counts, self.grip = None, 0.0, None, 1.0
            self.margin, self.outline, self.tables, self.judge = max(0.005, margin - 0.002), hands(), {}, self
            self.M, self.make = Moves(json.load(open(routes))["routes"]), lambda k: Tables(k, self.outline)
            self.at = [-1] * 36
            for o, c in zip(records(inventory, len(layout)), layout):
                self.at[CELLS.index(tuple(c))] = kind(o)
            self.plain, self.shapes = (self.M, list(self.at), {}), [o["shape"] for o in records(inventory, len(layout))]

        def direct(self, model=None, ways=None, near=1):
            """Handle items only from near the direction they were loaded in. ways: cell number -> yaw; model: sim.direct.Directed. None: no limits."""
            self.M, self.at, self.toward = self.plain
            if ways:
                self.M, self.at = model.use, [k if k < 0 or c not in ways else k + 6 * (ways[c] + 1) for c, k in enumerate(self.at)]
                self.toward = {f"i{k:02d}": [22.5 * ((ways[q] + i) % 16) for i in sorted(range(-near, near + 1), key=abs)]
                               for k, c in enumerate(layout) if (q := CELLS.index(tuple(c))) in ways}

        def plan(self, s, name, cell, others, goal=None, strict=True):
            k, e = kind(s.objs[name]), s.e
            if k not in self.tables:
                self.tables[k] = self.make(k)
            self.R = R = self.tables[k]
            self.goals = (GX <= 0.17).ravel().astype(np.uint8), R.t[0]["goal"]
            at = {CELLS.index(tuple(c[:2])): width(o) for n, o in s.objs.items() if n != name and (c := e.cell_of(n)) and e.obj_pos(n)[0] < 1}
            assert bits(at) == others
            R.occupy(at, [CELLS.index(tuple(c)) for c in (cell, goal) if c is not None])
            yield from super().plan(s, name, cell, others, goal, strict)

        def sequences(self, s, t, k, exact=True):
            """Ways to serve t with exactly k relocations in the class model, in a fixed random order."""
            assert s == sum(BIT[c] for c in range(36) if self.at[c] >= 0)
            rnd = random.Random(t)

            def go(at, k):
                if not k:
                    if self.M.open(at, t, OUT):
                        yield ()
                    return
                steps = [(a, b) for a in range(36) if at[a] >= 0 and a != t for b in range(36) if at[b] < 0]
                rnd.shuffle(steps)
                for a, b in steps:
                    if self.M.open(at, a, b):
                        new = list(at)
                        new[b], new[a] = new[a], -1
                        if self.M.least(new, t, k - 1)[0] is not None:
                            for rest in go(new, k - 1):
                                yield ((CELLS[a], CELLS[b]), *rest)
            yield from go(self.at, k)
    return Mixed()


def start(*args):
    from . import witness
    witness.B = bench(*args)


def request(j):
    from . import witness
    r, steps = witness.job(j)
    return json.loads(json.dumps(r)), steps


def execute(a):
    """The main program of sim.witness with the bench above."""
    from multiprocessing import get_context
    lay, out = json.load(open(a.layout)), Path(a.out)
    cells, traces = [tuple(c) for c in lay["layout"]], out.parent / "witness_traces"
    traces.mkdir(exist_ok=True)
    jobs = [(f"{a.tag}unload{n:02d}", cells, None, n, lay["unload"]) for n in range(len(cells))] if a.unload else []
    hard = sorted(cells, key=lambda c: -lay.get("least", {}).get("{},{}".format(*c), 0))
    jobs += [(f"{a.tag}r{c[0]}c{c[1]}", cells, c, a.moves, None) for c in hard if not a.only or "{},{}".format(*c) == a.only]
    done = {json.loads(x)["key"] for x in out.read_text().splitlines()} if out.exists() else set()
    with get_context("spawn").Pool(a.workers, start, (a.tables, a.routes, a.margin, a.inventory, a.limit, cells, a.exit, a.shuffle)) as pool, out.open("a") as f:
        for r, steps in pool.imap_unordered(request, [j for j in jobs if j[0] not in done]):
            f.write(json.dumps(r) + "\n"); f.flush()
            if steps:
                np.savez_compressed(traces / (r["key"].replace("/", "_") + ".npz"), **{f"{i}_{k:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float32)
                                                                                         for i, plan in enumerate(steps) for k, (ph, v) in enumerate(plan)})
            print(r["key"], "ok" if r["ok"] else "FAIL", r.get("moves"), r.get("seconds"), "" if r["ok"] else str(r.get("tried", r.get("why")))[:600], r.get("error", ""), flush=True)
            if a.stop and not r["ok"]:
                print("stopped at the first miss", flush=True)
                break


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("build", "harden", "compile", "search", "witness"))
    ap.add_argument("--tables"), ap.add_argument("--routes"), ap.add_argument("--out", required=True), ap.add_argument("--front")
    ap.add_argument("--margin", type=float, default=0.008)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--dests", choices=("front", "back", "all"), default="front", help="compile: where items may be set down. front: not in the back row, as in the earlier results")
    ap.add_argument("--only", help="build: group,width,yaw. witness: one target, as row,column")
    ap.add_argument("--inventory"), ap.add_argument("--layout"), ap.add_argument("--base"), ap.add_argument("--known", nargs="*", default=[])
    ap.add_argument("--arm", choices=("random", "assign", "joint", "simple"))
    ap.add_argument("--seeds", type=int, nargs=2, default=(0, 5), help="first and one past the last")
    ap.add_argument("--evals", type=int, default=100_000)
    ap.add_argument("--enough", type=int, help="search: stop at the first layout within this many relocations per item")
    ap.add_argument("--items", type=int, default=20)
    ap.add_argument("--moves", type=int, default=3)
    ap.add_argument("--limit", type=float, default=200, help="witness: CPU seconds per request")
    ap.add_argument("--exit", type=float, default=0.03, help="witness: how far (m) the item's centre goes out before the final swing")
    ap.add_argument("--shuffle", type=int, help="witness: seed for trying grasps and relocations in another order")
    ap.add_argument("--stop", action="store_true", help="witness: give the layout up at the first item that is not served")
    ap.add_argument("--unload", action="store_true"), ap.add_argument("--tag", default="")
    a = ap.parse_args()
    os.nice(15)
    if a.do == "build":
        from multiprocessing import get_context
        from . import identity
        from .arm import library
        Path(a.out).mkdir(parents=True, exist_ok=True)
        library()
        made = dict(source=json.loads(json.dumps(source())), margin=a.margin, front=identity.digest(identity.read(a.front)["front"]))
        jobs = [(a.out, a.front, a.margin, g, w, y, made) for w in range(3) for g in range(len(LEVELS)) for y in range(16)]
        if a.only:
            jobs = [j for j in jobs if "{},{},{}".format(*j[3:6]) == a.only]
        with get_context("spawn").Pool(a.workers) as pool:
            for r in pool.imap_unordered(build, jobs):
                print(*r, flush=True)
    elif a.do == "harden":
        from multiprocessing import get_context
        Path(a.out).mkdir(parents=True, exist_ok=True)
        with get_context("spawn").Pool(a.workers) as pool:
            for r in pool.imap_unordered(harden, [(a.tables, a.out, f"g{g}w{w}y{y:02d}.npz") for w in range(3) for g in range(len(LEVELS)) for y in range(16) if a.only in (None, f"{g},{w},{y}")]):
                print(*r, flush=True)
    elif a.do == "compile":
        lists(a.tables, a.margin, a.workers, a.out, dict(front=(OUT, *range(DEST)), back=tuple(range(DEST, 36)), all=(OUT, *range(36)))[a.dests])
    elif a.do == "search":
        search(a)
    else:
        execute(a)
