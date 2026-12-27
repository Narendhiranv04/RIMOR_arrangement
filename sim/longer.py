"""More practice for a frozen arm of sim.arrange, without new paths: every candidate it already has is scored on the first --shelves practice
stockings and one path per item is chosen again. Added after the frozen test (docs/robust_layouts_protocol.md, last section). A starting path takes
part only with the fingers opened wider: in the frozen arms the original came first, and was kept as soon as it had no miss.

  python -m sim.longer --arm arms/mixed100_B --budget 2400 --out longer/mixed100_B
"""
import argparse
import json
import os
import shutil
from pathlib import Path

from .arrange import SCALE, SEEDS, Crew, Purse, choose, improve
from .replay import steps_of
from .shelves import SPLITS, fill, read
from .trials import setup_of

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", type=Path, required=True), ap.add_argument("--budget", type=float, required=True), ap.add_argument("--shelves", type=int, default=24)
    ap.add_argument("--workers", type=int, default=3), ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    name, old = a.arm.name[-1], json.loads((a.arm / "policy.json").read_text())
    S = setup_of(a.arm / "S.json" if name in "CD" else old["base"])
    home, trial = (Path(S["trial"]).parent, Path(S["trial"])) if name in "CD" else (a.arm, a.arm / "shelves")
    a.out.mkdir(parents=True, exist_ok=True)
    if name in "CD":
        shutil.copy(a.arm / "S.json", a.out / "S.json")
    if not (a.out / "shelves").exists():                    # the arm itself stays as it was frozen
        shutil.copytree(trial, a.out / "part"), shutil.copy(home / "rows.jsonl", a.out / "rows.jsonl"), (a.out / "part").rename(a.out / "shelves")
    if not (a.out / "lib").exists():
        shutil.copytree(home / "lib", a.out / "lib_part", ignore=lambda d, names: [n for n in names if n.startswith("a_known.") and "a_wide.npz" in names])
        (a.out / "lib_part").rename(a.out / "lib")
    purse = Purse(a.out / "purse.json", a.budget)
    crew, cells = Crew(S, purse, a.workers), [tuple(c) for c in S["layout"]]
    paths = {c: steps_of(Path(S["loading"]) / f"r{c[0]}c{c[1]}.npz")[-1] for c in cells}
    fill(cells, S["inventory"], [tuple(c) for c in S["unload"]], paths, SPLITS["practice"][SEEDS:SEEDS + a.shelves], a.out / "shelves", 0, square=True, scale=SCALE, run=crew.run)
    shelves = read(a.out / "shelves", "practice")
    improve(S, a.out / "lib", shelves, a.out / "rows.jsonl", purse, crew, (), 0, 0)
    crew.close()
    P, served = choose(S, a.out / "lib", shelves, a.out / "rows.jsonl", (12, a.shelves))
    was = old["policies"][name]
    (a.out / "policy.json").write_text(json.dumps(dict(old, policies={name: P}, practice=served, before=old["practice"], loaded=[sum(x["ok"] for x in shelves.values()), len(shelves)], more=round(purse.spent)), indent=1))
    print(a.out.name, "changed", [t for t in P if (P[t] or {}).get("path") != (was[t] or {}).get("path")], "practice", served, "spent", round(purse.spent), flush=True)
