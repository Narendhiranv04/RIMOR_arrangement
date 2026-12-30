"""Requests from the shelf as the arm itself stocked it. The items are loaded one after the other, come to rest, and every request starts from a copy of that one state.

  python -m sim.settled --run r/mixed120 --inventory mixed120 --moves 2 --routes mixed.json --tables m_b --out r/mixed120/settled

--run: a folder of sim.realise with layout.json and witness_traces. First the stored paths, which were planned for items at the cell centres, are executed as they are. Requests
that miss are planned again from the settled positions, which a robot would have to measure, with the cell layout and the number of relocations unchanged. A new path counts
only if a second, separate execution from the same state also works. Nothing is reset within a request. The hand-over during loading is ideal: each item starts upright in the
hand in front of the shelf.
"""
import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

from . import replay, witness
from .arm import CELLS

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--inventory", default="nominal")
    ap.add_argument("--moves", type=int, required=True)
    ap.add_argument("--routes", help="mixed items: the route lists")
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, default=0.005)
    ap.add_argument("--limit", type=float, default=300, help="CPU seconds for one plan")
    ap.add_argument("--again", type=int, default=2, help="further plans for a request whose new path fails when it is executed a second time")
    ap.add_argument("--exit", type=float, nargs="+", default=[0.06, 0.045, 0.03])
    ap.add_argument("--turn", action="store_true", help="relocated items may also be turned outside (sim.turned)")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    os.nice(15)
    a.out.mkdir(parents=True, exist_ok=True)
    lay, t0 = json.load(open(a.run / "layout.json")), time.process_time()
    cells, tag, old = [tuple(c) for c in lay["layout"]], lay["tag"].replace("/", "_"), a.run / "witness_traces"
    state, rows = a.out / "state.npz", []
    loaded = replay.stock(cells, lay["unload"], old, tag, {}, True, a.inventory, state)
    print("loaded", sum(r["ok"] for r in loaded), "of", len(cells), "largest offset", max(r["off_mm"] for r in loaded), "mm", flush=True)
    (a.out / "load.json").write_text(json.dumps(loaded))
    if not state.exists():
        raise SystemExit("the shelf was not stocked completely; no requests from it")
    if a.routes:
        from .mixed import bench
        witness.B = bench(a.tables, a.routes, a.margin, a.inventory, a.limit, cells)
    else:
        witness.init(a.tables, a.margin, a.moves, None, "nominal", a.limit)
        if a.turn:
            from .turned import Turning
            witness.B = Turning(a.tables, a.margin, a.moves, None, "nominal", a.limit)
    B, z = witness.B, np.load(state)
    B.exit, probe = a.exit, B.shelf(cells).e
    for k in replay.STATE:
        getattr(probe.data, k)[:] = z[k]
    probe.data.time = float(z["time"])
    B.full = replay.capture(probe)
    B.clean = True
    short = lambda x: dict(ok=bool(x["ok"]), relocations=x["relocations"], strict=x["strict"], reasons=x["reasons"][:3], worst_offset_mm=x["worst_offset_mm"],
                           drift_mm=max(s["dense"]["drift_mm"] for s in x["steps"]), contact_mm=max(s["dense"]["contact_mm"] for s in x["steps"]), back_in_mm=x["steps"][-1]["back_in_mm"])
    for n, t in enumerate(cells):
        row = dict(target=t, stored=short(replay.run((cells, t, old / f"{tag}r{t[0]}c{t[1]}.npz", None, a.inventory, state), moves=a.moves)), plans=[])
        for again in range(0 if row["stored"]["ok"] else 1 + a.again):
            B.mix = np.random.default_rng([again, n, 7]) if again else None
            r, steps = witness.job((f"{t[0]}{t[1]}", cells, t, a.moves, None))
            B.mix = None
            if not steps:
                row["plans"].append(dict(ok=False, planned=False, time_limit=bool(r.get("time_limit")), error=r.get("error")))
                break
            file = a.out / f"r{t[0]}c{t[1]}.npz"
            np.savez_compressed(file, **{f"{x}_{y:02d}_{ph}": np.asarray(0.0 if v is None else v, np.float32) for x, plan in enumerate(steps) for y, (ph, v) in enumerate(plan)})
            row["plans"].append(dict(short(replay.run((cells, t, file, None, a.inventory, state), moves=a.moves)), planned=True))
            if row["plans"][-1]["ok"]:
                break
        last = row["plans"][-1] if row["plans"] else row["stored"]
        row.update(ok=last["ok"], strict=bool(last["ok"] and last["strict"]["all"]))
        rows.append(row)
        print(t, "stored", row["stored"]["ok"], "planned again", [p["ok"] for p in row["plans"]], "strict", row["strict"], round(time.process_time() - t0), "s", flush=True)
        (a.out / "requests.json").write_text(json.dumps(rows))
    print("served", sum(r["ok"] for r in rows), "of", len(rows), "| stored paths", sum(r["stored"]["ok"] for r in rows), "| strict", sum(r["strict"] for r in rows), "| CPU s", round(time.process_time() - t0), flush=True)
