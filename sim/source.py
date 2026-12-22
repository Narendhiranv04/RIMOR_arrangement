"""Load the pinned RIMOR planner export read-only. Set RIMOR_TEACHER_SNAPSHOT to its folder."""
import os
import sys
from functools import lru_cache
from importlib import import_module
from pathlib import Path

FILES = {"shelf_scene.py": "440ac53766f8", "rrt_connect.py": "01972f63842d", "rrt_star.py": "bc46b48d5e68"}
PROTOCOL = "XARM7_SHELF66_LEVELGRASP_V1:cd7f78f44022"
Q_REF = [-1.345029, -0.632166, 0.221281, 2.024222, 0.267756, 2.629261, 2.210774]


@lru_cache(maxsize=1)
def teacher():
    """(bd_3dt module, shelf_scene module) after checking source hashes and versions."""
    root = os.environ.get("RIMOR_TEACHER_SNAPSHOT")
    if not root:
        raise RuntimeError("Set RIMOR_TEACHER_SNAPSHOT to the pinned planner export")
    sys.path.insert(0, str(Path(root).expanduser().resolve(strict=True) / "code" / "shelf66_v3"))
    A = import_module("bd_shelf").A
    env = A.env()
    if env["source_files"] != FILES or env["protocol"] != PROTOCOL:
        raise RuntimeError("Planner source or protocol differs from the pinned version")
    import mujoco
    import numpy
    if (mujoco.__version__, numpy.__version__) != ("3.16.0", "2.2.6"):
        raise RuntimeError("Needs MuJoCo 3.16.0 and NumPy 2.2.6")
    return A, env["TS"]
