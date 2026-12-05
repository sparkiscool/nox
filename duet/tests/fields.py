"""T9 sensor fields: rays over each sensor's field from its own centre; what of the drone (parts and prop discs) each ray hits first.
usage: python3 duet/tests/fields.py <assembly.json> '<sensor spec json list>' [out.json]
spec: {"name": part, "ax": optical axis, "hfov"/"vfov" deg (pinhole) or "half" deg (cone), "skip": [parts left out], "front": mm}"""
import json, sys, numpy as np, trimesh
A = json.load(open(sys.argv[1]))
specs = json.loads(sys.argv[2]) if len(sys.argv) > 2 else None
parts = {p["name"]: p for p in A["parts"]}
def load(p):
    m = trimesh.load(p["mesh"], force="mesh")
    if p.get("pose"):
        m.apply_transform(np.asarray(p["pose"], float))
    return m
def scene(skip):
    ms, owner = [], []
    for p in A["parts"]:
        if p["name"] in skip or not p.get("mesh"):
            continue
        try:
            m = load(p)
        except Exception:
            continue
        ms.append(m); owner += [p["name"]] * len(m.faces)
    for k, pr in enumerate(A.get("props", [])):
        d = trimesh.creation.cylinder(radius=pr["r_mm"], height=2 * pr.get("half_t_mm", 4.0), sections=48)
        d.apply_translation(pr["centre"]); ms.append(d); owner += [f"prop {k + 1} disc"] * len(d.faces)
    return trimesh.util.concatenate(ms), np.array(owner)
def basis(ax, up=(0, 0, 1)):
    ax = np.asarray(ax, float); ax /= np.linalg.norm(ax)
    r = np.cross(ax, up); r = r / np.linalg.norm(r) if np.linalg.norm(r) > 1e-6 else np.array([0, 1.0, 0])
    u = np.cross(r, ax); return ax, r, u
def field(name, ax, hfov=None, vfov=None, half=None, skip=(), n=41, front=5.0):
    m = load(parts[name]); c = m.bounding_box.centroid if False else m.centroid
    a, r, u = basis(ax)
    if half is not None:                       # cone: rays on a disc of angles
        th = np.radians(np.linspace(-half, half, n)); X, Y = np.meshgrid(th, th); keep = np.hypot(X, Y) <= np.radians(half)
        dirs = [a * np.cos(np.hypot(x, y)) + np.sin(np.hypot(x, y)) * (r * np.cos(np.arctan2(y, x)) + u * np.sin(np.arctan2(y, x))) for x, y in zip(X[keep], Y[keep])]
    else:                                      # pinhole camera, hfov x vfov
        tx = np.tan(np.radians(hfov / 2)); ty = np.tan(np.radians(vfov / 2))
        X, Y = np.meshgrid(np.linspace(-tx, tx, n), np.linspace(-ty, ty, int(n * ty / tx) | 1))
        dirs = [a + x * r + y * u for x, y in zip(X.ravel(), Y.ravel())]
    D = np.array(dirs); D /= np.linalg.norm(D, axis=1)[:, None]
    S, own = scene(set(skip) | {name})
    O = np.tile(c + a * front, (len(D), 1))
    tri = S.ray.intersects_first(O, D)
    hit = tri >= 0
    who = {}
    for t in tri[hit]:
        who[own[t]] = who.get(own[t], 0) + 1
    role = {}                                  # share of the field by kind of first hit: prop discs, cage (role "cage"), anything else
    for k, v in who.items():
        r = "props" if k.endswith(" disc") else "cage" if parts.get(k, {}).get("role") == "cage" else "other"
        role[r] = role.get(r, 0.0) + 100 * v / len(D)
    return dict(centre=np.round(c, 1).tolist(), axis=np.round(a, 3).tolist(), rays=len(D), blocked_pct=round(100 * hit.mean(), 1),
                by=sorted(((k, round(100 * v / len(D), 1)) for k, v in who.items()), key=lambda x: -x[1])[:8],
                by_role={r: round(role.get(r, 0.0), 1) for r in ("props", "cage", "other")})
if __name__ == "__main__":
    out = {}
    for s in specs:
        out[s["name"]] = field(**s); print(s["name"], json.dumps(out[s["name"]]))
    if len(sys.argv) > 3:
        json.dump(out, open(sys.argv[3], "w"), indent=1)
