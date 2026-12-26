"""What each stored file was made from. A stale or mismatched file is refused, never used silently.

  python -m sim.identity --tables tab_0.005 --margin 0.005 [--hardware] [--note TEXT]     (adopt tables that have no record)

A table folder holds manifest.json with three groups: table (tNN.npz), flat (flat/tNN.npz) and front (frontNN.npz), or null for
a group it does not have. sim.arm and sim.front write their group. Adoption checks what the files show and records the
source as asserted, because old files do not say which source built them.
"""
import argparse
import ast
import hashlib
import json
import os
import zipfile
from pathlib import Path

import numpy as np

HERE, N = Path(__file__).parent, 32
NAMES = dict(table="t{:02d}.npz", flat="flat/t{:02d}.npz", front="front{:02d}.npz")
SETTINGS = "margin", "step", "nphi", "hardware", "item"
# the code that determines each kind of file: whole files, or the named definitions in them
SHELF = {"native/arm.cc": None, "source.py": None}
SOURCES = dict(
    table={**SHELF, "arm.py": ("CELLS", "AX", "AY", "Arm", "build"), "extract.py": ("Shelf.__init__", "Shelf.grasps")},
    front={**SHELF, "front.py": ("job",), "reach.py": ("opening", "Reach.flood"),
           "extract.py": ("FRONT", "STRIP", "RRT_ITERS", "Shelf.__init__", "Shelf.grasps", "Shelf.free", "Shelf._hits")},
    cuts={"native/arm.cc": None, "reach.py": None, "onemove.py": None})
SOURCES["flat"] = SOURCES["table"]
# what a stocked shelf depends on besides the settings in its about.json
SOURCES["load"] = {"source.py": None, "scenes.py": ("REFERENCE", "inventory"), "arm.py": ("CELLS",), "extract.py": ("Shelf.__init__", "records"),
                   "shelves.py": ("variation", "Rig"), "replay.py": ("steps_of", "capture", "make", "stock")}
# what the result of a replayed request depends on, the rules included
SOURCES["replay"] = {"extract.py": None, "source.py": None, "scenes.py": ("REFERENCE", "inventory"), "arm.py": ("CELLS",), "shelves.py": ("Rig",),
                     "replay.py": ("steps_of", "capture", "restore", "fingerprint", "make", "run"), "robust.py": ("CONTACT", "DRIFT", "strict", "reasons")}
CORES = len(os.sched_getaffinity(0))


class Mismatch(RuntimeError):
    """A stored file does not belong to this model, or is missing."""


def sha(*data):
    h = hashlib.sha256()
    for d in data:
        h.update(d if isinstance(d, (bytes, np.ndarray)) else json.dumps(d, sort_keys=True).encode())
    return h.hexdigest()[:16]


def source(kind):
    """{file: hash} of the code behind one kind of file."""
    out = {}
    for name, parts in SOURCES[kind].items():
        text = (HERE / name).read_text()
        if parts:
            found = {}
            for a in ast.parse(text).body:
                for b, pre in [(a, "")] + [(b, a.name + ".") for b in (a.body if isinstance(a, ast.ClassDef) else [])]:
                    names = [b.name] if hasattr(b, "name") else [x.id for t in getattr(b, "targets", []) for x in ast.walk(t) if isinstance(x, ast.Name)]
                    found.update({pre + n: ast.get_source_segment(text, b) for n in names})
            text = "\n".join(found[p] for p in parts)
        out[name] = sha(text.encode())
    return out


def compare(have, want, what):
    bad = [f"{k}: stored {have.get(k)!r}, needed {want.get(k)!r}" for k in sorted(set(have) | set(want)) if have.get(k) != want.get(k)]
    if bad:
        raise Mismatch(f"{what} does not match. " + "; ".join(bad))


def item():
    from .scenes import inventory
    o = inventory("nominal", 1)[0]
    return [o["shape"], o["size"], o["height"]]


def write(file, data):
    """Complete or not at all."""
    tmp = Path(f"{file}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(data, indent=1))
    tmp.replace(file)


def savez(file, made, **arrays):
    tmp = Path(file).with_suffix(f".{os.getpid()}.tmp.npz")
    np.savez(tmp, made=json.dumps(made, sort_keys=True), **arrays)
    tmp.replace(file)


def made(z):
    return json.loads(str(z["made"])) if "made" in z.files else None


def kept(file, want):
    """True if the file is there and was made from `want`; a file made from something else is refused."""
    if not Path(file).exists():
        return False
    have = made(np.load(file))
    if have is None:
        raise Mismatch(f"{file} exists and does not record its source; adopt it or use a new folder")
    compare(have, want, str(file))
    return True


def read(folder):
    f = Path(folder) / "manifest.json"
    if not f.exists():
        raise Mismatch(f"{folder} has no manifest.json; adopt it with: python -m sim.identity --tables {folder} --margin M")
    return json.loads(f.read_text())


def digest(group):
    """The contents alone, so that adopting the same files again changes nothing downstream."""
    return sha(group["files"])


def present(folder, kind):
    """Are the files of a group there? Some but not all is an error."""
    n = sum((Path(folder) / NAMES[kind].format(k)).exists() for k in range(N))
    if n not in (0, N) or kind == "flat" and not n and (Path(folder) / "flat").exists():
        raise Mismatch(f"{folder}: {n} of {N} {kind} files")
    return n > 0


def describe(folder, kind, table=None, adopt=False):
    """The manifest entry of one group, from the files themselves."""
    from .arm import AX, AY, NPHI, STEP
    folder, src, first = Path(folder), source(kind), []
    if not present(folder, kind):
        raise Mismatch(f"{folder}: no {kind} files")
    entry, seen, proved = dict(files={}), [], 0
    for k in range(N):
        f = folder / NAMES[kind].format(k)
        entry["files"][f.name] = sha(f.read_bytes())
        try:
            z = np.load(f)
            m, a = made(z), {n: z[n] for n in z.files if n not in ("made", "q")}
            n = len(z["q"]) if kind != "front" else 0
        except (KeyError, ValueError, zipfile.BadZipFile) as e:
            raise Mismatch(f"{f} is not readable as a {kind} file: {e}")
        if m is not None:
            compare(m["source"], src, f"{f}: source")
            if kind == "front" and m["table"] != table["files"][NAMES["table"].format(k)]:
                raise Mismatch(f"{f} was made from another table")
            proved += 1
        elif not adopt:
            raise Mismatch(f"{f} does not record its source")
        if kind == "front":
            size = int(np.load(folder / NAMES["table"].format(k))["first"][-1])
            if a["into"].shape != (size,) or a["outof"].shape != (size,):
                raise Mismatch(f"{f}: {a['into'].shape}, {a['outof'].shape} flags for a table of {size} configurations")
            continue
        s = a["first"]
        if abs(a["step"] - STEP) > 1e-9 or a["nphi"] != NPHI:
            raise Mismatch(f"{f}: grid {float(a['step'])}, {int(a['nphi'])}; this process uses {STEP}, {NPHI} (ARM_MM, ARM_NPHI)")
        if s.shape != (len(AX) * len(AY) + 1,) or s[0] or (np.diff(s) < 0).any() or a["hand"].shape != (len(s) - 1,) \
                or {n, *(len(a[x]) for x in ("key", "mask", "low"))} != {int(s[-1])}:
            raise Mismatch(f"{f}: array shapes do not fit the grid")
        seen.append([float(a["az"]), str(a["level"])])
        first.append(dict(margin=round(float(a["margin"]), 9), step=STEP, nphi=NPHI, hardware=bool(a["hardware"])))
        compare(first[-1], first[0], f"{f}: settings within the folder")
    if kind != "front":
        if sorted(seen) != sorted([22.5 * i, v] for i in range(16) for v in ("middle", "top")):
            raise Mismatch(f"{folder}: {kind} files do not hold 16 yaws at 2 grasp heights once each: {seen}")
        entry.update(first[0], grasps=seen, item=item())
        if table:
            compare({k: entry[k] for k in (*SETTINGS, "grasps")}, {k: table[k] for k in (*SETTINGS, "grasps")}, f"{folder}: flat against table")
    else:
        entry["table"] = digest(table)
    return dict(entry, source=src, origin="built: every file records its source" if proved == N else
                f"adopted: source asserted, not proved ({proved} of {N} files record it)" + ("; the table behind it is asserted too" if kind == "front" else ""))


def record(folder, kind):
    """Called by the builders when a group is complete."""
    f = Path(folder) / "manifest.json"
    m = dict(table=None, flat=None, front=None) if kind == "table" and not f.exists() else read(folder)
    write(f, dict(m, **{kind: describe(folder, kind, None if kind == "table" else m["table"])}))


def adopt(folder, margin, hardware=False, note=""):
    f = Path(folder) / "manifest.json"
    old = json.loads(f.read_text()) if f.exists() else {}
    t = describe(folder, "table", adopt=True)
    compare(dict(margin=t["margin"], hardware=t["hardware"]), dict(margin=margin, hardware=hardware), f"{folder}: stored tables against the request")
    m = dict(table=t, **{k: describe(folder, k, t, adopt=True) if present(folder, k) else None for k in ("flat", "front")})
    for k, g in old.items():
        if k in NAMES and g:
            compare(g["files"], (m[k] or {"files": {}})["files"], f"{folder}: files of the earlier manifest ({k})")
    write(f, dict(m, note=note))
    return m


def check(folder, margin, only=None, joined=False, flat=None):
    """Refuse a folder that is not what the caller asks for. flat: True needs it, False declines it, None follows the
    manifest, which states whether the folder has it. Returns the manifest and whether flat tables are to be used."""
    from .arm import NPHI, STEP
    folder, m = Path(folder), read(folder)
    if present(folder, "flat") and not m["flat"]:
        raise Mismatch(f"{folder}: flat files are not in the manifest; adopt the folder again")
    flat = m["flat"] is not None if flat is None else flat
    want = dict(margin=round(float(margin), 9), step=STEP, nphi=NPHI, item=item())
    for kind in ["table"] + ["flat"] * bool(flat) + ["front"] * bool(joined):
        g = m[kind]
        if not g:
            raise Mismatch(f"{folder}: {kind} files are required and the folder has none")
        compare(g["source"], source(kind), f"{folder}: source of the {kind} files")
        if kind == "front":
            compare(dict(table=g["table"]), dict(table=digest(m["table"])), f"{folder}: table behind the front files")
        else:
            compare({k: g[k] for k in want}, want, f"{folder}: {kind} files")
        for k in range(N) if only is None else only:
            f = folder / NAMES[kind].format(k)
            if not f.exists():
                raise Mismatch(f"{f} is missing")
            if sha(f.read_bytes()) != g["files"][f.name]:
                raise Mismatch(f"{f} differs from the manifest")
    return m, flat


def threads(total, **parts):
    """One budget per command. Pools and CP-SAT take turns, so each part may use all of it, and none may exceed it."""
    if not 1 <= total <= CORES:
        raise ValueError(f"--threads {total}: expected 1 to {CORES}, the CPUs of this process")
    for name, n in parts.items():
        if not 1 <= n <= total:
            raise ValueError(f"{name} {n}: expected 1 to {total}, the thread budget")
    for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):       # one thread in each spawned worker
        os.environ[v] = "1"


def begin(out, about):
    """Put an UNKNOWN record in place first, so that a killed run cannot leave an older answer or none."""
    out = Path(out)
    if out.exists() and json.loads(out.read_text()).get("status") != "UNKNOWN":
        raise Mismatch(f"{out} holds a finished result; choose another --out")
    write(out, dict(about, status="UNKNOWN", reason="started and not finished"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="adopt existing table files: check them, hash them, record the source as asserted")
    ap.add_argument("--tables", required=True)
    ap.add_argument("--margin", type=float, required=True, help="the clearance the tables are supposed to have")
    ap.add_argument("--hardware", action="store_true", help="the tables are supposed to use the arm's own joint limits")
    ap.add_argument("--note", default="", help="evidence for the asserted source")
    a = ap.parse_args()
    for k, g in adopt(a.tables, a.margin, a.hardware, a.note).items():
        print(k, (g["origin"], digest(g)) if isinstance(g, dict) else g)
