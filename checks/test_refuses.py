"""What the checkers of a proof must refuse, on real proofs. Needs the simulator, a proof under rule I with blocks between two cells and its box tables; about 15 min.

  python checks/test_refuses.py --proof pub/fx5t_1_20.json.gz --folder data/empty [--copies 200]

  tree      numbers in the search changed at random, branches cut out, conflicts swapped: sim.proof must refuse, or the changed proof must still be one (it is then counted)
  blocks    a cell taken out of a block, an invented block between two cells whose way over the outside is open: sim.recheck must find the way
  rules     other clearances, another hand, a proof mixed with one for other conditions
  tables    stored statements of other clearances under the right name
"""
import argparse
import contextlib
import copy
import gzip
import io
import json
import random
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import boxes  # noqa: E402
from sim.fine import Fine, Layers  # noqa: E402
from sim.proof import OUT, Rejected, check, digest, read  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--proof", required=True)
ap.add_argument("--folder", required=True)
ap.add_argument("--copies", type=int, default=100)
a = ap.parse_args()
p, rnd, n = read(a.proof), random.Random(3), dict(refused=0, still_a_proof=0)

# the tree
small = read(Path(__file__).resolve().parents[1] / "results/proof_16_cylinders.json.gz")
for i in range(a.copies):
    q = dict(small, tree=list(small["tree"]))
    t = q["tree"]
    k = rnd.randrange(len(t))
    what = i % 4
    if what == 0:
        t[k] = rnd.choice([x for x in (0, 1, 2, 3, 4, rnd.randrange(840)) if x != t[k]])
    elif what == 1:
        del t[k:k + rnd.randrange(1, 40)]
    elif what == 2:
        t[k], t[k - 1] = t[k - 1], t[k]
        if t == small["tree"]:
            continue
    else:
        j = rnd.randrange(len(t))
        t[k:k + 20], t[j:j + 20] = t[j:j + 20], t[k:k + 20]
    q["digest"] = digest(q)
    try:
        check(q)
        n["still_a_proof"] += 1
    except (Rejected, IndexError):
        n["refused"] += 1
print("changed trees", n, flush=True)
assert n["refused"] > 0.9 * a.copies

# blocks and rules, with the tables
def again(q, *more, keep=()):
    with tempfile.TemporaryDirectory() as d:
        q["digest"] = digest(q)
        with gzip.open(f"{d}/p.json.gz", "wt") as f:
            json.dump(q, f)
        r = subprocess.run([sys.executable, "-m", "sim.recheck", f"{d}/p.json.gz", *keep, "--folder", a.folder, "--depth", "6", "--merged", *more], capture_output=True, text=True)
    return r.returncode, (r.stdout + r.stderr).strip().splitlines()[-1]


B = boxes.bodies("empty")
F = Fine(B, 0.00375, 128, 0.005, a.folder, 2, depth=6)
L = Layers([F], front=True)
bits = lambda s: sum(1 << c for c in s)
fewer = []
for x, y, S in rnd.sample(p["blocks"], 400):
    for c in S:
        r = [z for z in S if z != c]
        if L.ask(x, y, bits(r)):
            fewer.append([x, y, r])
            break
print("blocks that fall when one cell is taken out", len(fewer), "of 400", flush=True)
assert fewer
pairs = []
while len(pairs) < 5:                                                             # both ways to the front are open, by the search's own code
    x, y, *S = rnd.sample(range(36), rnd.randint(8, 14))
    if L.ask(x, OUT, bits(S)) and L.ask(y, OUT, bits(S)):
        pairs.append([x, y, sorted(S)])
del L, F
few = dict({k: v for k, v in p.items()}, blocks=rnd.sample(p["blocks"], 50))
code, last = again(copy.deepcopy(few))
print("true blocks:", code, last, flush=True)
assert code == 0
code, last = again(dict(few, blocks=few["blocks"] + [next(x for x in fewer if x[1] == OUT)]))
print("one cell less, to the front:", code, last, flush=True)
assert code == 1 and last == "FAIL"
code, last = again(dict(few, blocks=few["blocks"] + [next((x for x in fewer if x[1] != OUT), pairs[0])]))
print("one cell less, between two cells:", code, last, flush=True)
assert code == 1 and last == "FAIL"
code, last = again(dict(few, blocks=few["blocks"] + [pairs[1]]))
print("a block that forgets the way over the outside:", code, last, flush=True)
assert code == 1 and last == "FAIL"
for more in (["--margin", "0.006"], ["--clear", "0.005"], ["--hand", "planner"], ["--gap", "4"], ["--off", "1"], ["--stop", "0.5"]):
    code, last = again(copy.deepcopy(few), *more)
    print(*more, code, last, flush=True)
    assert code and "REFUSED" in last
code, last = again(dict(few, rule=few["rule"].replace("5 mm to items", "2 mm to items")))
print("a rule text for 2 mm:", code, last[:100], flush=True)                       # then tables for 2 mm are asked, and they do not hold the blocks or are not there
assert code

# tables
with tempfile.TemporaryDirectory() as d:
    F = Fine(B, 0.00375, 128, 0.005, a.folder, 2, [0], depth=6)
    k, key, _ = F.made[0]
    for f in Path(a.folder).glob(f"o00-{key}*"):
        shutil.copy(f, d)
    G = Fine(B, 0.00375, 128, 0.006, d, 2, [0], depth=6)
    G.keep()
    shutil.move(G.found(0, key, 6, 0.006), G.found(0, key, 6, 0.005))
    try:
        Fine(B, 0.00375, 128, 0.005, d, 2, [0], depth=6)
        raise SystemExit("tables of other clearances were taken")
    except ValueError as e:
        print("other tables under the right name:", str(e)[-40:])
print("PASS")
