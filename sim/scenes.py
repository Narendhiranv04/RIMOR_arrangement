"""Fixed inventories and two-aisle layouts. Cells are (row, col); row 0 is the front."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "solver"))
from front_extraction import aisle  # noqa: E402

REFERENCE = dict(shape="cylinder", size=0.018, height=0.15, color="blue")


def inventory(kind, n=25):
    """'nominal', or 'mixed<seed>': RIMOR target cylinders, obstacle cylinders and boxes in equal shares."""
    if kind == "nominal":
        items = [dict(REFERENCE) for _ in range(n)]
    else:
        rng = np.random.default_rng(int(kind.removeprefix("mixed")))
        items = []
        for _ in range(25):                          # always draw 25, so smaller n is a prefix
            t = int(rng.integers(3))
            shape, size, height, color = (("cylinder", (0.016, 0.020), (0.12, 0.16), "green"),
                                          ("cylinder", (0.013, 0.018), (0.06, 0.18), "blue"),
                                          ("box", (0.012, 0.016), (0.06, 0.18), "orange"))[t]
            items.append(dict(shape=shape, size=float(rng.uniform(*size)),
                              height=float(rng.uniform(*height)), color=color))
    return [dict(o, id=f"i{k:02d}") for k, o in enumerate(items[:n])]


def two_aisle(n):
    return [divmod(c, 6) for c in aisle(n)]


def wide_aisle(n=20):
    """One two-column aisle in the middle: columns 0, 1, 4 and 5, front rows first."""
    return [(r, c) for r in range(6) for c in (0, 1, 4, 5)][:n]


def scene(kind, n, layout=None):
    """layout: None for two aisles, 'wide', or an explicit list of cells."""
    objs = inventory(kind, n)
    cells = two_aisle(n) if layout is None else wide_aisle(n) if layout == "wide" else [tuple(c) for c in layout]
    return objs, {o["id"]: c for o, c in zip(objs, cells)}
