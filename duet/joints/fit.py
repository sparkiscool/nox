"""Fit and field check for a geometry candidate of the joint study (duet/joints/field.py GEOM): each new, moved or resized member
drawn as its carbon cylinder (and each moved node's printed parts moved with it) against every part of the V2 assembly in pose,
and the sensor fields (the assembly's openings with a field: the Scout camera; the Overseer L2 and side cameras) cast as rays
(duet/tests/fields.py's cone) with and without the change. Meshes M, positions C, the members' paths E (straight axis lines).

    python3 -m duet.joints.study fit <drone> <geoms>      -> duet/joints/full/<drone>__<geom>__fit.json
"""
import os, json
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
from duet.joints import frames as JF          # noqa: E402
from duet.joints.field import GEOM            # noqa: E402

# the printed body a frame node belongs to, for the parts that hold a member's end
BODY_PART = {"scout": {"head": "head frame", "core": "core"}, "overseer": {"head": "head mount", "core": "core"}}


def _asm(drone):
    A = json.load(open(os.path.join(ROOT, JF.FRAMES[drone][1])))
    for p in A["parts"]:
        m = p.get("mesh")
        if m and "/duet/" in m:
            p["mesh"] = os.path.join(ROOT, "duet", m.split("/duet/", 1)[1])
    return A


def _load(p):
    m = trimesh.load(p["mesh"], force="mesh")
    if p.get("pose"):
        m.apply_transform(np.asarray(p["pose"], float))
    return m


def _cyl(a, b, r):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return trimesh.creation.cylinder(radius=r, segment=[a, b], sections=24)


def _changes(drone, geom):
    """the changed carbon (segments with radius and trims) and the moved nodes of a geometry, from its edit list"""
    F0 = json.load(open(os.path.join(ROOT, JF.FRAMES[drone][0])))
    F1, _, _ = JF.apply(drone, F0, GEOM[drone][geom]["edits"])
    names = F1["node_names"]; key = "nodes" if "nodes" in F1 else "node_xyz"
    X1 = {n: np.asarray(x, float) for n, x in zip(names, F1[key])}
    X0 = {n: np.asarray(x, float) for n, x in zip(F0["node_names"], F0[key])}
    sec = F1["sections"]
    moved = {n: X1[n] - X0[n] for n in X0 if np.linalg.norm(X1[n] - X0[n]) > 1e-6}
    old = {m["name"]: m for m in F0["members"]}
    segs = []
    for m in F1["members"]:
        a, b = names[m["i"]], names[m["j"]]
        o = old.get(m["name"])
        new = o is None or o["section"] != m["section"] or a in moved or b in moved
        if not new:
            continue
        s = sec[m["section"]]
        d = float(s.get("d_out") or (6.0 if "64" in m["section"] else 3.0))
        trims = []
        for e in ("socket_i", "socket_j"):
            k = m.get(e) or {}
            trims.append(float(k.get("depth_mm") or 0.0) + float(k.get("wall_mm") or 0.0) + 1.0)
        segs.append(dict(name=m["name"], a=a, b=b, A=X1[a], B=X1[b], r=d / 2, trims=trims, new=o is None,
                         A0=X0.get(a), B0=X0.get(b)))
    return segs, moved, F1


def fit(drone, geom, n=41, front=5.0):
    A = _asm(drone)
    segs, moved, F1 = _changes(drone, geom)
    parts = [p for p in A["parts"] if p.get("mesh") and os.path.exists(p["mesh"])]
    meshes, base = {}, {}
    for p in parts:
        try:
            m = _load(p)
        except Exception:
            continue
        base[p["name"]] = m
        for nd, dv in moved.items():          # a moved node's printed parts (node, dome, face) move with it
            if p["name"] in (f"node {nd}", f"dome {nd}", f"face {nd}", f"foot {nd}"):
                m = m.copy(); m.apply_translation(dv)
        meshes[p["name"]] = m
    out = dict(drone=drone, geom=geom, moved={k: np.round(v, 2).tolist() for k, v in moved.items()}, members=[], fields={})
    # clearance: points on each changed member's surface, its socket ends trimmed, to every part; a member that was there
    # before is measured in today's pose too (the assembly's own meshes of it and its end nodes read as overlaps in both, so
    # the change, with against base per part, is what a move costs)
    def _clear(A_, B_, r, trims, ms):
        u = B_ - A_; L = float(np.linalg.norm(u)); u = u / L
        t0, t1 = trims[0], L - trims[1]
        if t1 <= t0:
            return L, None
        ts = np.linspace(t0, t1, max(8, int((t1 - t0) / 2)))
        P = A_[None, :] + ts[:, None] * u[None, :]
        return L, {nm: float((-trimesh.proximity.ProximityQuery(m).signed_distance(P)).min()) - r for nm, m in ms.items()}
    for s in segs:
        L, cw = _clear(s["A"], s["B"], s["r"], s["trims"], meshes)
        if cw is None:
            out["members"].append(dict(name=s["name"], length_mm=round(L, 1), note="shorter than its two sockets"))
            continue
        best = sorted((c, nm) for nm, c in cw.items())
        rec = dict(name=s["name"], new=s["new"], length_mm=round(L, 1), dout_mm=2 * s["r"],
                   clear_mm=[(round(c, 1), nm) for c, nm in best[:4]])
        if not s["new"] and s["A0"] is not None:
            _, cb = _clear(s["A0"], s["B0"], s["r"], s["trims"], base)
            if cb:
                rec["clear_base_mm"] = [(round(cb[nm], 1), nm) for _, nm in best[:4]]
                rec["worse_mm"] = [(round(c - cb[nm], 1), nm) for c, nm in best if c < cb[nm] - 0.05 and c < 3.0][:4]
        out["members"].append(rec)
    # fields: the openings with a field (or the Overseer's sensors), rays from each sensor's centroid + front along its axis
    ops = [o for o in A.get("openings", []) if o.get("field") or o["part"] in ("Unitree L2", "camera left", "camera right")]
    extra = [_cyl(s["A"], s["B"], s["r"]) for s in segs]
    for o in ops:
        if o["part"] not in meshes:
            continue
        c = meshes[o["part"]].centroid; a = np.asarray(o["axis"], float); a /= np.linalg.norm(a)
        r = np.cross(a, [0, 0, 1.0]); r = r / np.linalg.norm(r) if np.linalg.norm(r) > 1e-6 else np.array([0, 1.0, 0])
        up = np.cross(r, a)
        half = float(o["half_angle_deg"])
        th = np.radians(np.linspace(-half, half, n)); X, Y = np.meshgrid(th, th); keep = np.hypot(X, Y) <= np.radians(half)
        rr, ph = np.hypot(X[keep], Y[keep]), np.arctan2(Y[keep], X[keep])
        D = a[None, :] * np.cos(rr)[:, None] + np.sin(rr)[:, None] * (r[None, :] * np.cos(ph)[:, None] + up[None, :] * np.sin(ph)[:, None])
        O = np.tile(c + a * front, (len(D), 1))
        res = {}
        for tag, add in (("base", []), ("with", extra)):
            ms, own = [], []
            for nm, m in meshes.items():
                if nm == o["part"]:
                    continue
                if tag == "base" and any(nm in (f"node {nd}", f"dome {nd}", f"face {nd}", f"foot {nd}") for nd in moved):
                    m = _load(next(p for p in parts if p["name"] == nm))
                ms.append(m); own += [nm] * len(m.faces)
            for k, m in enumerate(add):
                ms.append(m); own += [f"new {segs[k]['name']}"] * len(m.faces)
            S = trimesh.util.concatenate(ms); own = np.array(own)
            tri = S.ray.intersects_first(O, D)
            hit = tri >= 0
            who = {}
            for t_ in tri[hit]:
                who[own[t_]] = who.get(own[t_], 0) + 1
            res[tag] = dict(blocked_pct=round(100 * float(hit.mean()), 2),
                            new_pct=round(100 * sum(v for k, v in who.items() if k.startswith("new ")) / len(D), 2))
        out["fields"][o["part"]] = dict(rays=int(len(D)), half_deg=half, **res)
    p = os.path.join(HERE, "full", f"{drone}__{geom}__fit.json")
    os.makedirs(os.path.dirname(p), exist_ok=True)
    json.dump(out, open(p, "w"), indent=1, default=float)
    return out
