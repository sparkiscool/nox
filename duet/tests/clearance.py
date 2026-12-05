"""Prop keep-out (part of T6): the least distance from each part to any prop's swept band, the repo's 12 mm rule (CLR).

python3 duet/tests/clearance.py <assembly.json> [--overlay o.json] [--merge <design>.mesh.json]

The band of each prop is a disc of radius r_mm and half-thickness half_t_mm about its centre (the manifest's `props`, or the
baseline overlay's for Spark's designs). A point's clearance is sqrt(max(d - r, 0)^2 + max(|dz| - half_t, 0)^2), d its
distance from the prop axis and dz its height over the prop plane, so a point beside the disc counts its radial gap and a point
over or under it its vertical gap. Every part's posed surface is sampled (about one point per 2 mm^2, plus its vertices).
Two numbers: the body (every part that is not cage, carbon, a motor or a prop) and the cage (cage nodes, domes, rods). The
motors are left out: each carries its own prop. Tag M (meshes in pose), E where a part is a declared box or cylinder.
--merge adds the two metrics to an existing run_mesh output (its `metrics`), so a baseline does not need its full rerun.
"""
import argparse, json, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mesh_common as mc  # noqa: E402

CLR_RULE = 12.0


def _points(mesh, per_mm2=0.5, cap=150000):
    import trimesh
    n = int(min(cap, max(200, mesh.area * per_mm2)))
    try:
        s, _ = trimesh.sample.sample_surface_even(mesh, n)
    except Exception:
        s, _ = trimesh.sample.sample_surface(mesh, n)
    return np.vstack([np.asarray(mesh.vertices), np.asarray(s)])


def band_clearance(pts, props):
    best, which = np.inf, None
    for k, pr in enumerate(props):
        c = np.asarray(pr["centre"], float); r = float(pr["r_mm"]); ht = float(pr.get("half_t_mm", 4.0))
        q = pts - c
        d = np.hypot(q[:, 0], q[:, 1]); dz = np.abs(q[:, 2])
        cl = np.sqrt(np.maximum(d - r, 0.0) ** 2 + np.maximum(dz - ht, 0.0) ** 2)
        i = int(np.argmin(cl))
        if cl[i] < best:
            best, which = float(cl[i]), dict(prop=k, at=np.round(pts[i], 1).tolist())
    return best, which


def category(p):
    n = (p.get("name") or "").lower()
    if n.startswith("prop") or " prop" in n and "propel" not in n:
        return None
    if n.startswith("motor") and "pod" not in n and "mount" not in n:
        return None
    if p.get("role") == "cage" or mc.is_carbon(p) or "dome" in n or "bumper" in n:
        return "cage"
    return "body"


def run(manifest, overlay=None, log=print):
    t = time.time()
    M, info = mc.load_manifest(manifest, overlay) if isinstance(manifest, str) else (manifest, dict(manifest="dict"))
    props = M.get("props") or []
    if not props:
        return dict(applies=False, note="no props declared")
    rows = []
    for p in M["parts"]:
        cat = category(p)
        if cat is None:
            continue
        try:
            mesh = mc.load_mesh(p)
        except Exception as e:  # a part with no geometry (mass only)
            continue
        if mesh is None or len(getattr(mesh, "faces", [])) == 0:
            continue
        c, w = band_clearance(_points(mesh), props)
        rows.append(dict(part=p["name"], category=cat, clearance_mm=round(c, 2), at=w, tag="M" if "mesh" in p else "E"))
    out = dict(test="T6 prop keep-out", rule_mm=CLR_RULE, manifest=info, seconds=None)
    for cat in ("body", "cage"):
        rs = sorted([r for r in rows if r["category"] == cat], key=lambda r: r["clearance_mm"])
        out[cat] = dict(min_mm=rs[0]["clearance_mm"] if rs else None, part=rs[0]["part"] if rs else None,
                        under_rule=[(r["part"], r["clearance_mm"]) for r in rs if r["clearance_mm"] < CLR_RULE],
                        worst5=[(r["part"], r["clearance_mm"]) for r in rs[:5]])
    out["rows"] = rows
    out["seconds"] = round(time.time() - t, 1)
    if log:
        log(f"  prop keep-out: body {out['body']['min_mm']} mm ({out['body']['part']}), cage {out['cage']['min_mm']} mm "
            f"({out['cage']['part']}); {len(out['body']['under_rule'])} body parts under {CLR_RULE:.0f} ({out['seconds']} s)")
    return mc.to_jsonable(out)


def metrics(cl):
    """headline rows for run_mesh / compare"""
    if not cl or not cl.get("body"):
        return {}
    b, c = cl["body"], cl["cage"]
    return {
        "prop_clearance_body_mm": dict(value=b["min_mm"], tag="M", better="higher", unit="mm (least body part to a swept band; rule 12)",
                                       part=b["part"], under_rule=len(b["under_rule"])),
        "prop_clearance_cage_mm": dict(value=c["min_mm"], tag="M", better="higher", unit="mm (least cage part to a swept band)",
                                       part=c["part"]),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest"); ap.add_argument("--overlay"); ap.add_argument("--merge")
    a = ap.parse_args()
    ov = a.overlay
    if ov is None:
        import run_mesh
        ov = run_mesh.auto_overlay(a.manifest)
    elif ov == "none":
        ov = None
    cl = run(a.manifest, ov)
    print(json.dumps({k: v for k, v in cl.items() if k != "rows"}, indent=1))
    if a.merge:
        R = json.load(open(a.merge))
        R["clearance"] = cl
        R.setdefault("metrics", {}).update(metrics(cl))
        json.dump(R, open(a.merge, "w"), indent=1)
        print(f"merged into {a.merge}")
