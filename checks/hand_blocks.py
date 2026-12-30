"""The blocks of a proof for the hand alone (sim/hand.py), asked again with other code and other squares. Needs NumPy and SciPy, no simulator.

  python checks/hand_blocks.py hand_1_26.json.gz --outline results/hand_outline.json [--sides 365] [--step 1.5]

Each piece of the hand is grown by the item's radius and the clearance as a polygon with many corners inside the true shape, moved to every occupied cell, and squares are shut only
if all four corners lie at least NUM inside one grown piece (it is convex, so the whole square does). The region around the start is labelled by scipy.ndimage.
The proof file itself is for sim.proof to check. Together: no layout of that many items works for the hand alone."""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import label
from scipy.spatial import ConvexHull

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.proof import OUT, read  # noqa: E402

CELL = np.array([(0.2325 + 0.075 * r, -0.1875 + 0.075 * c) for r in range(6) for c in range(6)])
R, BACK, NUM = 0.018, 0.685, 1e-6

ap = argparse.ArgumentParser()
ap.add_argument("proof")
ap.add_argument("--outline", required=True)
ap.add_argument("--sides", type=float)
ap.add_argument("--step", type=float, default=1.5)
ap.add_argument("--margin", type=float, default=5)
ap.add_argument("--clear", type=float, default=3)
a = ap.parse_args()
p, hand, s, t0 = read(a.proof), json.load(open(a.outline)), a.step / 1000, time.time()
for word in (f"gap {hand['gap_mm']} mm", f"{a.margin:g}/{a.clear:g} mm", "hand alone"):
    assert word in p["rule"], (word, p["rule"])
assert ("sides" in p["rule"]) == bool(a.sides) and p["removal"] and all(b == OUT for _, b, _ in p["blocks"])
grow, ring = R + a.margin / 1000, np.arange(256) * 2 * np.pi / 256
gx, gy = np.arange(0.150 - 0.004, 0.669 + 0.004 + s, s), np.arange(-0.354 - 0.004, 0.354 + 0.004 + s, s)      # corners of the squares, somewhat beyond the area of docs/removal.md
X, Y = np.meshgrid(gx, gy, indexing="ij")
bad, most = [], 0
for az in hand["azimuth"]:
    c, d = np.cos(np.radians(az)), np.sin(np.radians(az))
    pieces = [np.array(q) @ [[c, d], [-d, c]] for q in hand["pieces"]]
    shut = lambda inside: inside[:-1, :-1] & inside[1:, :-1] & inside[:-1, 1:] & inside[1:, 1:]
    planes = []
    for q in pieces:                                                           # an item at u is too near if u - (hand position) lies in the grown piece: the hand position then lies in u - piece
        big = (q[:, None] + grow * np.stack([np.cos(ring), np.sin(ring)], 1)[None]).reshape(-1, 2)
        planes.append(ConvexHull(-big).equations)
    near = np.zeros((36, len(gx) - 1, len(gy) - 1), bool)
    for k, u in enumerate(CELL):
        for e in planes:
            inside = np.ones(X.shape, bool)
            for nx, ny, o in e:
                inside &= nx * (X - u[0]) + ny * (Y - u[1]) + o < -NUM
            near[k] |= shut(inside)
    far = max(q[:, 0].max() for q in pieces)
    wall = shut(X + far > BACK - a.clear / 1000 + NUM)
    if a.sides:
        lo, hi, w = min(q[:, 1].min() for q in pieces), max(q[:, 1].max() for q in pieces), (a.sides - a.clear) / 1000
        wall |= shut(Y + hi > w + NUM) | shut(Y + lo < -w - NUM)
    goal = gx[:-1] <= 0.210 + 1e-9
    for t, _, B in p["blocks"]:
        # exactly at the centre
        d0 = -(CELL[B] - CELL[t]) if B else np.zeros((0, 2))
        hit = any((d0 @ e[:, :2].T + e[:, 2] < -NUM).all(1).any() for e in planes) if B else False
        if hit or CELL[t][0] + far > BACK - a.clear / 1000 + NUM:
            continue
        free = ~wall & ~near[B].any(0)
        lab, _ = label(free)
        i, j = (int(np.floor((v - g[0]) / s)) for v, g in zip(CELL[t], (gx, gy)))
        start = {int(x) for x in np.unique(lab[max(0, i - 1):i + 2, max(0, j - 1):j + 2]) if x}
        if start & set(np.unique(lab[goal]).tolist()):
            bad.append((az, t, B))
    print("direction", az, "blocks", len(p["blocks"]), "with a way so far", len(bad), bad[:2], round(time.time() - t0), "s", flush=True)
print("PASS" if not bad else "FAIL")
sys.exit(bool(bad))
