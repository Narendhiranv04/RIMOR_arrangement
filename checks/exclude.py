"""Does a proof file rule out its number of items? Asked again without its conflicts and its tree: only the blocks are read (sim/proof.py says what they are).

  python checks/exclude.py results/proof_16_cylinders.json.gz [--milp]

Only for K = 0, where nothing is left of the relocations: a layout fails if some item t and all cells B of a block (t, out, B) are occupied. This search decides cell by cell and
shares no code with the search or the checker. --milp asks the same of the integer program solver HiGHS in SciPy: the most cells without a complete block."""
import gzip
import json
import sys
import time


def most(edges, cells=36, floor=0):
    """Largest set of cells that contains none of `edges` (bit masks), if it is larger than `floor`; and how many nodes were visited."""
    best, nodes = floor, 0
    todo = [((1 << cells) - 1, 0, edges)]
    while todo:
        free, size, E = todo.pop()                                               # `free` cells are undecided, `size` cells are in; E: what is left of each block
        nodes += 1
        # blocks of one cell close that cell
        while True:
            one = 0
            for e in E:
                if not e & (e - 1):
                    one |= e
            if not one:
                break
            free &= ~one
            E = [e for e in E if not e & one]
        if not E:
            best = max(best, size + free.bit_count())
            continue
        # blocks without a common cell cost one cell each
        E.sort(key=int.bit_count)
        seen = lost = 0
        for e in E:
            if not e & seen:
                seen |= e
                lost += 1
        if size + free.bit_count() - lost <= best:
            continue
        n = [0] * cells
        for e in E:
            w = 1 << 12 - 2 * min(e.bit_count(), 6)
            while e:
                k = e & -e
                n[k.bit_length() - 1] += w
                e ^= k
        c = 1 << max(range(cells), key=n.__getitem__)                            # the cell in the most and shortest blocks: in, or out
        todo.append((free & ~c, size + 1, minimal([e & ~c for e in E])))
        todo.append((free & ~c, size, [e for e in E if not e & c]))
    return best, nodes


def minimal(E):
    out = []
    for e in sorted(set(E), key=int.bit_count):
        if len(out) > 400 or not any(f & e == f for f in out):
            out.append(e)
    return out


if __name__ == "__main__":
    with gzip.open(sys.argv[1], "rt") as f:
        p = json.load(f)
    assert p["moves"] == 0, "for K = 0 only"
    E = minimal([1 << a | sum(1 << c for c in B) for a, b, B in p["blocks"] if b == 36])
    t0 = time.time()
    n, nodes = most(E)
    print("blocks", len(p["blocks"]), "minimal", len(E), "| most cells without a complete block:", n, "| nodes", nodes, round(time.time() - t0, 1), "s")
    if "--milp" in sys.argv:
        import numpy as np
        from scipy.optimize import Bounds, LinearConstraint, milp
        A = np.array([[e >> c & 1 for c in range(36)] for e in E])
        r = milp(-np.ones(36), constraints=LinearConstraint(A, -np.inf, A.sum(1) - 1), integrality=np.ones(36), bounds=Bounds(0, 1))
        print("HiGHS:", r.message, "| most", -r.fun, "| proven bound", -r.mip_dual_bound)
        assert round(-r.mip_dual_bound) == n
    ok = n < p["items"]
    print("PASS" if ok else "FAIL")
    sys.exit(not ok)
