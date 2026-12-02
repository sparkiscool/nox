"""Shared helpers for the Duet mesh tests (T6 protection, T7 downwash, T8 printability).

Spark's repo is READ-ONLY (/home/claude/sparkiscool/noxen). Its tools are run from a scratch copy (NOXEN_COPY, default
/tmp/claude-0/noxen_ro_copy: made here on first use, tools/ topo/ systems/ and the parts' *.py libs, no meshes); every mesh path
in a manifest is made absolute first, so nothing is ever read through or written into the original tree.

A manifest is the repo's system_check format (tools/system_check.py docstring). Duet adds `props`, `propulsion`, `sensors`
(duet/SPEC.md). A baseline that lacks those gets an overlay file (duet/tests/baselines/<name>.overlay.json):
  {"note": ..., "set": {top-level keys}, "parts": {"<id or name>": {keys to set on that part}}, "props_from": "<adapter>"}
"""
import copy, hashlib, json, os, shutil, subprocess, sys

import numpy as np

RO_REPO = os.environ.get("NOXEN_RO", "/home/claude/sparkiscool/noxen")
COPY = os.environ.get("NOXEN_COPY", "/tmp/claude-0/noxen_ro_copy")
DUET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # .../duet
NOX = os.path.dirname(DUET)                                                  # .../nox (this repo)
HERE = os.path.dirname(os.path.abspath(__file__))

DENSITY = {"pctg": 1.23, "petg": 1.27, "tpu": 1.21, "pla": 1.24, "carbon": 1.6}   # g/cm^3 (PCTG 1.23 / TPU 1.21: SPEC; PETG: system_check)
try:                                    # the Duet materials (Spark 2 Dec): PCTG-CF, PCTG, foaming TPU and PLA (duet/lib/materials.py)
    sys.path.insert(0, os.path.dirname(DUET)); from duet.lib import materials as _M
    DENSITY.update({k: v["rho"] for k, v in _M.MAT.items() if k in ("pctg", "pctg_cf", "tpu_foam", "pla_foam")})   # his PETG, TPU kept
except Exception:
    pass
PRINTABLE = ("pctg", "petg", "tpu", "pla", "asa", "abs", "pa", "nylon", "pctg_cf", "tpu_foam", "pla_foam")


def ensure_copy():
    """the scratch copy of the read-only repo's code (never its .git); returns its root"""
    if os.path.exists(os.path.join(COPY, "tools", "system_check.py")):
        return COPY
    os.makedirs(COPY, exist_ok=True)
    for d in ("tools", "topo", "systems"):
        src = os.path.join(RO_REPO, d)
        if os.path.isdir(src) and not os.path.exists(os.path.join(COPY, d)):
            shutil.copytree(src, os.path.join(COPY, d), ignore=shutil.ignore_patterns("__pycache__", "*.stl"))
    pdst = os.path.join(COPY, "parts"); os.makedirs(pdst, exist_ok=True)
    for f in os.listdir(os.path.join(RO_REPO, "parts")):                    # the parts' shared libraries (scout_v5_lib.py, ...)
        if f.endswith(".py"):
            shutil.copy2(os.path.join(RO_REPO, "parts", f), pdst)
    return COPY


def repo_tools():
    """sys.path entries so `import system_check`, `import scout_v5_shape` load from the copy"""
    root = ensure_copy()
    for p in (os.path.join(root, "tools"), root):
        if p not in sys.path:
            sys.path.insert(0, p)
    os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
    return root


def resolve(path, base):
    """a manifest path: absolute, or relative to the manifest, this repo, the read-only repo or the copy"""
    if os.path.isabs(path):
        if os.path.exists(path):
            return path
        raise FileNotFoundError(path)
    for d in (base, NOX, DUET, RO_REPO, COPY, os.getcwd()):
        q = os.path.join(d, path)
        if os.path.exists(q):
            return os.path.abspath(q)
    raise FileNotFoundError(path)


def part_key(p):
    return p.get("id") or p["name"]


def load_manifest(path, overlay=None):
    """manifest dict with every mesh path absolute; overlay: path or dict (see module doc). Returns (manifest, info)."""
    base = os.path.dirname(os.path.abspath(path))
    M = json.load(open(path))
    M = copy.deepcopy(M)
    info = dict(manifest=os.path.abspath(path), overlay=None, overlay_note=None)
    if overlay:
        ov = json.load(open(overlay)) if isinstance(overlay, str) else overlay
        info["overlay"] = overlay if isinstance(overlay, str) else "dict"; info["overlay_note"] = ov.get("note")
        M.update(copy.deepcopy(ov.get("set", {})))
        byk = {}
        for p in M["parts"]:
            byk[p.get("id")] = p; byk[p["name"]] = p
        for k, kv in ov.get("parts", {}).items():
            if k not in byk:
                raise KeyError(f"overlay names part {k!r}, not in the manifest")
            byk[k].update(copy.deepcopy(kv))
        for k, kv in ov.get("parts_match", {}).items():                      # substring of id -> keys
            for p in M["parts"]:
                if k in (p.get("id") or ""):
                    p.update(copy.deepcopy(kv))
        M["parts"] = M["parts"] + copy.deepcopy(ov.get("add_parts", []))
    for p in M["parts"]:
        if "mesh" in p:
            p["mesh"] = resolve(p["mesh"], base)
    return M, info


def file_sha(path, n=16):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()[:n]


def load_mesh(p, posed=True):
    """trimesh of a manifest part: its mesh (or box / cylinder / sphere) in the drone frame when posed (system_check.load_part)"""
    repo_tools()
    import system_check as sc
    if posed:
        return sc.load_part(p, ".")[0]
    q = dict(p); q.pop("pose", None)
    return sc.load_part(q, ".")[0]


def material(p):
    return str(p.get("material") or "").strip().lower()


def is_printed(p):
    """printed: the manifest's own flag wins; else a printable material on a part that is not bought"""
    if "printed" in p:
        return bool(p["printed"])
    return p.get("role") != "bought" and material(p) in PRINTABLE


def is_carbon(p):
    n = (p.get("name") or "").lower()
    return material(p) in ("carbon", "carbon rod", "cf") or "carbon" in n


def fib_dirs(n):
    i = np.arange(n) + 0.5
    z = 1 - 2 * i / n; r = np.sqrt(1 - z * z); a = np.pi * (3 - np.sqrt(5)) * i
    return np.stack([r * np.cos(a), r * np.sin(a), z], 1)


def tagged(value, tag, **kw):
    d = dict(value=value, tag=tag); d.update(kw); return d


def run_py(code_args, cwd=None, timeout=None):
    """run a python3 command (list) with the copy on PYTHONPATH; returns CompletedProcess"""
    root = ensure_copy()
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1",
               PYTHONPATH=os.pathsep.join([os.path.join(root, "tools"), root, os.environ.get("PYTHONPATH", "")]))
    return subprocess.run([sys.executable] + list(code_args), cwd=cwd or root, env=env, capture_output=True, text=True, timeout=timeout)


def to_jsonable(o):
    if isinstance(o, dict):
        return {str(k): to_jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [to_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return to_jsonable(o.tolist())
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, float) and not np.isfinite(o):
        return None if np.isnan(o) else ("inf" if o > 0 else "-inf")
    return o
