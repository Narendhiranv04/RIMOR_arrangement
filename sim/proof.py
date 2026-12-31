"""A proof that no layout of N identical items works within K relocations, and an independent check of it. Plain Python, nothing shared with the search.

  python -m sim.proof check proof.json.gz [--routes strict5.json]          (exit code 0: accepted)
  python -m sim.proof short proof.json.gz --out small.json.gz              the same without the tree, which is most of the file. check then finds a tree again (native/cover.cc) and checks that one

The file holds
  blocks     [a, b, B]: an item cannot get from cell a to b (36: out) while the cells B are occupied. The only statements about geometry.
  conflicts  [t, S]: with the cells S occupied, the item at t cannot leave within K relocations; t = -1: the items in S cannot all be unloaded.
  removal    if true: a relocated item disappears once the hand can get to it (docs/removal.md). Then blocks with b < 36 are not allowed, and none is used
  tree       a search that shows that every set of N cells contains some S. Numbers in the order of a depth-first walk. At each node the cells `have` are in and `open`
             are undecided. A conflict counts only if S lies in have + open; its rest is S without `have`.
               1 i       the rest of conflict i is one cell: it cannot be taken, so it is no longer open
               0         have + open are fewer than N cells: closed
               3 i       conflict i lies in `have`: closed
               2 m i...  the rests of these m conflicts are disjoint and more than |have + open| - N, one cell of each must go: closed
               4 i m v.. branch on the rest {v1..vm} of conflict i: child j has v1..v(j-1) and not vj. The children follow in order
Checked: every block against the route lists if they are given (every way needs one of the cells B), every conflict from the blocks alone (a move that no block rules out
counts as possible), and every node of the tree. Whether the blocks hold for the arm is for sim.fine to say.
"""
import argparse
import gzip
import hashlib
import json
import re
import sys

OUT = 36


def bits(cells):
    return sum(1 << c for c in cells)


class Rejected(Exception):
    pass


def check_blocks(blocks, routes):
    """Every listed way from a to b needs a cell of B to be empty (B may not name a or b)."""
    ways = {(a, b): us for a, b, us in routes}
    for a, b, B in blocks:
        s = bits(B)
        if len(set(B)) != len(B) or s >> a & 1 or b < 36 and s >> b & 1:
            raise Rejected(f"block {a}->{b} names its own cells")
        if any(not (u & ~(1 << a)) & s for u in ways.get((a, b), [])):
            raise Rejected(f"block {a}->{b} {B}: the lists hold a way around it")


def judge(blocks, removal=False):
    """can(a, b, occupied) by the blocks alone, and fails(t, S, K)."""
    no = {}
    for a, b, B in blocks:
        no.setdefault((a, b), []).append(bits(B))
    can = lambda a, b, s: not any(B & s == B for B in no.get((a, b), ()))

    def leaves(t, s, k):
        o = s & ~(1 << t)
        if can(t, OUT, o):
            return True
        if not k:
            return False
        if removal:
            return any(o >> x & 1 and can(x, OUT, s & ~(1 << x)) and leaves(t, s & ~(1 << x), k - 1) for x in range(36))
        for x in range(36):
            if not o >> x & 1 or k == 1 and not can(t, OUT, o & ~(1 << x)):    # with one move left, taking x away altogether must open the way
                continue
            for c in range(36):
                if s >> c & 1:
                    continue
                n = o & ~(1 << x) | 1 << c
                if k == 1 and not can(t, OUT, n):
                    continue
                if can(x, c, s & ~(1 << x)) and (k == 1 or leaves(t, n | 1 << t, k - 1)):
                    return True
        return False

    def fails(t, S, k):
        s = bits(S)
        if len(set(S)) != len(S):
            return False
        if t >= 0:
            return t in S and not leaves(t, s, k)
        return bool(S) and all(not can(x, OUT, s & ~(1 << x)) for x in S)      # none can go first
    return can, fails


def check_tree(tree, conflicts, n, cells=36):
    """Walk the search. Returns how many nodes there are and which conflicts were used how often."""
    C = [bits(S) for _, S in conflicts]
    at, nodes, used, todo = 0, 0, {}, [(0, (1 << cells) - 1)]

    def take():
        nonlocal at
        at += 1
        if at > len(tree):
            raise Rejected("the tree ends early")
        return int(tree[at - 1])

    def rest(i, have, open_):
        if not 0 <= i < len(C) or C[i] & ~(have | open_):
            raise Rejected(f"conflict {i} does not apply here")
        used[i] = used.get(i, 0) + 1
        return C[i] & open_
    while todo:
        have, open_ = todo.pop()
        nodes += 1
        while True:
            what = take()
            if what == 1:
                r = rest(take(), have, open_)
                if r.bit_count() != 1:
                    raise Rejected("not a single cell")
                open_ &= ~r
                continue
            if what == 0:
                if (have | open_).bit_count() >= n:
                    raise Rejected("closed with enough cells left")
            elif what == 3:
                if rest(take(), have, open_):
                    raise Rejected("closed by a conflict that is not complete")
            elif what == 2:
                m, seen = take(), 0
                for _ in range(m):
                    r = rest(take(), have, open_)
                    if r & seen:
                        raise Rejected("the conflicts overlap")
                    seen |= r
                if m <= (have | open_).bit_count() - n:
                    raise Rejected("too few conflicts to close")
            elif what == 4:
                r, m = rest(take(), have, open_), take()
                v = [take() for _ in range(m)]
                if bits(v) != r or r.bit_count() != m or not m:
                    raise Rejected("the branches do not cover the conflict")
                todo += [(have | bits(v[:j]), open_ & ~bits(v[:j + 1])) for j in reversed(range(m))]
            else:
                raise Rejected(f"unknown step {what}")
            break
    if at != len(tree):
        raise Rejected("something follows the end of the tree")
    return nodes, used


def digest(p):
    """With "removal" the text of the rule counts as well. In older files it does not: there only sim.recheck compares it with what it is told."""
    if p.get("removal"):
        return hashlib.sha256(json.dumps([p[k] for k in ("items", "moves", "blocks", "conflicts", "tree")] + ["removal", p.get("rule"), p.get("model")]).encode()).hexdigest()[:16]
    return hashlib.sha256(json.dumps([p[k] for k in ("items", "moves", "blocks", "conflicts", "tree")]).encode()).hexdigest()[:16]


def check(p, routes=None):
    """Raises Rejected, or returns the counts."""
    if p.get("digest") != digest(p):
        raise Rejected("the content does not match its hash")
    if routes is not None:
        check_blocks(p["blocks"], routes)
    removal = bool(p.get("removal"))
    for a, b, B in p["blocks"]:
        if not (0 <= a < 36 and 0 <= b <= 36 and all(0 <= c < 36 for c in B)) or a in B or b in B or removal and b != OUT:
            raise Rejected(f"block {a}->{b} is not valid")
    _, fails = judge(p["blocks"], removal)
    nodes, used = check_tree(p["tree"], p["conflicts"], p["items"])
    for i in used:
        t, S = p["conflicts"][i]
        if not fails(t, S, p["moves"]):
            raise Rejected(f"conflict {i} does not follow from the blocks")
    return dict(items=p["items"], moves=p["moves"], nodes=nodes, conflicts_used=len(used), blocks=len(p["blocks"]), blocks_checked=routes is not None)


def claims(rule):
    """The conditions that a proof speaks about, from its text."""
    get = lambda word, other=None, kind=float: (lambda m: kind(m[1]) if m else other)(re.search(word, rule))
    return dict(margin=get(r"([\d.]+) mm to items"), clear=get(r"([\d.]+) mm to the shelf"), hand=get(r"hand: (\w+)", "planner", str), turn="turning outside" in rule, skip=get(r"left out: (\d+)", 0, int),
                gap=get(r"open ([\d.]+) mm"), off=get(r"up to ([\d.]+) mm off", 0.0), stop=get(r"stops up to ([\d.]+) mm beside", 0.0))


def planted(p):
    """A file without its tree: search for one from the conflicts in the file. It is checked like any other, so nothing depends on how it was found."""
    if p.get("digest") != digest(p):
        raise Rejected("the content does not match its hash")
    from .cover import Cover
    tree = Cover().tree([sum(1 << c for c in S) for _, S in p["conflicts"]], p["items"])
    if tree is None:
        raise Rejected("no tree found from these conflicts")
    p = dict(p, tree=tree.tolist())
    return dict(p, digest=digest(p))


def read(file):
    with gzip.open(file, "rt") as f:
        return json.load(f)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("do", choices=("check", "short"))
    ap.add_argument("file")
    ap.add_argument("--out")
    ap.add_argument("--routes")
    a = ap.parse_args()
    p = read(a.file)
    if a.do == "short":
        check(p)
        p["tree"] = None
        p["digest"] = digest(p)
        with gzip.open(a.out, "wt") as f:
            json.dump(p, f)
        sys.exit()
    try:
        print("accepted:", check(planted(p) if p["tree"] is None else p, json.load(open(a.routes))["routes"] if a.routes else None))
    except Rejected as e:
        print("REJECTED:", e)
        sys.exit(1)
