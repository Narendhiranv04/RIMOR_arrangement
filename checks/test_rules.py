"""The answers of sim.fine for "from cell a to cell b" follow the rules of docs/cover.md. Needs the simulator and stored box tables.

  python checks/test_rules.py --folder boxes [--hand empty|planner] [--margin 0.005 --clear 0.003 --depth 6] [--ask 300]

Rule I (empty): yes exactly if the hand gets out of a and out of b, each with some grasp. Rule II with turning (planner): yes at least then, and whenever one grasp
joins a and b. Found necessary on 30 December 2026: a slip had switched the way over the outside off, and only sim.recheck noticed."""
import argparse
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import boxes  # noqa: E402
from sim.fine import Fine, Layers  # noqa: E402

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--folder", required=True)
    ap.add_argument("--hand", choices=boxes.WIDTH, default="empty")
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--clear", type=float, default=0.003)
    ap.add_argument("--depth", type=int, default=6)
    ap.add_argument("--ask", type=int, default=300)
    a = ap.parse_args()
    F = Fine(boxes.bodies(a.hand), 0.00375, 128, a.margin, a.folder, 2, clear=a.clear, depth=a.depth)
    L, inside, rnd, n = Layers([F], front=True), Layers([F]), random.Random(4), [0, 0, 0]
    for _ in range(a.ask):
        x, y, *others = rnd.sample(range(36), rnd.randint(4, 14))
        o = sum(1 << c for c in others)
        both, got = L.ask(x, 36, o) and L.ask(y, 36, o), L.ask(x, y, o)
        want = both if a.hand == "empty" else both or inside.ask(x, y, o)
        assert got == want, (x, y, others, got, want)
        n[0] += got
        n[1] += both
        n[2] += 1
    assert 0 < n[0] < n[2], "all answers are the same: nothing was tested"
    print("PASS %d questions, %d yes, %d over the outside" % (n[2], n[0], n[1]))
