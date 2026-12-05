"""Assembly mesh paths written repo-relative (coordinator, 5 Dec: never absolute or worktree paths in a committed assembly).

duet/lib/design.py writes each row's mesh as an absolute path (shared with the Scout, left as is); the Overseer's writers pass
their manifest through `rel(man)` before dumping it. A path inside this checkout becomes relative to its root
("duet/overseer/meshes/core.stl"); a path outside it (a scratch build) stays absolute, since it is never committed.
Readers run from the repo root, so a relative path loads as before.
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KEYS = ("mesh", "mesh_drawn")


def rel_path(p):
    if not isinstance(p, str) or not os.path.isabs(p):
        return p
    ap = os.path.realpath(p)
    root = os.path.realpath(ROOT)
    if os.path.commonpath([ap, root]) != root:
        return p
    return os.path.relpath(ap, root)


def rel(man):
    """rewrite every row's mesh paths in place; returns man"""
    for r in man.get("parts", []):
        for k in KEYS:
            if k in r:
                r[k] = rel_path(r[k])
    return man


def rel_file(path):
    """rewrite an assembly JSON on disk"""
    import json
    man = json.load(open(path))
    json.dump(rel(man), open(path, "w"), indent=1)
    return man
