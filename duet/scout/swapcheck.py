"""Scout box pass checks on one built assembly (M, meshes as posed):

  drop   the pack's swap: the cartridge, the pack and its plug leave straight down. Their plan outline (convex hull in x, y; the
         snap arms and barbs as drawn, unsqueezed, so the check is conservative) swept down from the cartridge's top plate must
         meet no part but the core (its keepers are the latch). Reports the least plan distance from that outline to any other
         part below the plate (+ clear, - in the path) and which part. Mesh edges are sampled every 1 mm, so a rod crossing
         under the outline counts even with no vertex there. A swap part marked unplug_first (the strap build's XT60 plug, pulled
         down off the core's panel before the strap opens) leaves on its own path, from its own top, checked the same way.
  slide  the strap build (step 14): the pack slides up into the core's tray; the least plan distance from the pack's own outline
         to the core under the tray's ceiling (the corner guides), the slide-in gap. Again for the listing's envelope
         (pack_mount strap env: the largest pack the guides are drawn for), with its drop path and its bottom's height over a
         flat floor.
  feet   it lands on its domes: for every direction within 20 deg of straight down, how far the domes reach past every other
         part (+: a dome touches the ground first). Reports the least margin, its direction and the part that comes closest,
         and the domes that touch a flat floor (within 1 mm of the lowest point).

usage: python3 duet/scout/swapcheck.py <assembly.json> [out.json]
"""
import json, os, sys
import numpy as np, trimesh
from scipy.spatial import ConvexHull


def load(ap):
    root = ap[:ap.rindex("/duet/")] if "/duet/" in ap else ""
    A = json.load(open(ap))
    out = []
    for p in A["parts"]:
        f = p.get("mesh")
        if not f:
            continue
        if not os.path.exists(f) and "/duet/" in f:
            f = root + f[f.rindex("/duet/"):]
        m = trimesh.load(f, force="mesh")
        if p.get("pose"):
            m.apply_transform(np.asarray(p["pose"], float))
        out.append((p, m))
    return A, out


def samples(m, step=1.0):
    V = np.asarray(m.vertices, float); E = m.edges_unique; a, b = V[E[:, 0]], V[E[:, 1]]
    n = np.maximum(1, np.ceil(np.linalg.norm(b - a, axis=1) / step).astype(int))
    pts = [V]
    for k in np.unique(n[n > 1]):
        sel = n == k; t = (np.arange(1, k) / k)[None, :, None]
        pts.append((a[sel][:, None] + (b[sel] - a[sel])[:, None] * t).reshape(-1, 3))
    return np.vstack(pts)


def seg_dist(P, poly):
    """least distance from each 2D point to a closed polygon's edges, and inside (even-odd)"""
    d = np.full(len(P), np.inf); inside = np.zeros(len(P), bool)
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        ab = b - a; t = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1)
        d = np.minimum(d, np.linalg.norm(P - (a + t[:, None] * ab), axis=1))
        cr = (a[1] > P[:, 1]) != (b[1] > P[:, 1])
        xi = a[0] + (P[:, 1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1] + 1e-12)
        inside ^= cr & (P[:, 0] < xi)
    return d, inside


def drop(parts):
    sw = [m for p, m in parts if p.get("swap") and not p.get("unplug_first")]
    bat = [m for p, m in parts if p.get("swap") and p["name"].startswith("battery")][0]
    res = path(parts, sw, float(bat.vertices[:, 2].max()) + 2.5)    # from the cartridge's top plate (over the pack's top)
    # an unplug_first part leaves downward off its mate: nothing at or over its own top can stand in its way (step 16's XT60W
    # pair is mated face to face, the drone side's face on the plug's top; the old +0.5 read that face as in the path)
    first = [dict(path(parts, [m], float(m.vertices[:, 2].max()) - 0.05), name=p["name"])
             for p, m in parts if p.get("swap") and p.get("unplug_first")]
    if first:
        res["unplug_first"] = first
        w = min(first, key=lambda r: r["clear_mm"])
        if w["clear_mm"] < res["clear_mm"]:
            res.update(clear_mm=w["clear_mm"], part=w["part"], at=w["at"])
        res["pass_"] = bool(res["clear_mm"] >= 0.0)
    return res


def envelope(parts, env):
    """the parts with the pack swapped for the listing's envelope: env L x W x H, the same top face and plan centre"""
    out = []
    for p, m in parts:
        if p.get("swap") and p["name"].startswith("battery"):
            lo, hi = m.bounds; c = (lo + hi) / 2
            box = trimesh.creation.box(extents=[env["L"], env["W"], env["H"]])
            box.apply_translation([c[0], c[1], hi[2] - env["H"] / 2])
            m = box
        out.append((p, m))
    return out


def slide(parts):
    """the pack's own outline against the core under its top face (the tray's guides): None when the core holds nothing there"""
    bat = [m for p, m in parts if p.get("swap") and p["name"].startswith("battery")][0]
    poly = bat.vertices[ConvexHull(bat.vertices[:, :2]).vertices][:, :2]
    zt = float(bat.vertices[:, 2].max())
    core = [m for p, m in parts if p["name"] == "core"]
    if not core:
        return None
    S = samples(core[0], 0.5); S = S[S[:, 2] < zt - 0.2]
    if not len(S):
        return None
    d, ins = seg_dist(S[:, :2], poly)
    s = np.where(ins, -d, d); i = int(np.argmin(s))
    return dict(gap_mm=round(float(s[i]), 2), at=S[i].round(1).tolist(), from_z=round(zt, 1), pass_=bool(s[i] >= 0.0))


def path(parts, sw, zcut):
    V = np.vstack([m.vertices for m in sw])
    poly = V[ConvexHull(V[:, :2]).vertices][:, :2]
    best = (np.inf, None, None)
    for p, m in parts:
        if p.get("swap") or p["name"] == "core":
            continue
        S = samples(m); S = S[S[:, 2] < zcut]
        if not len(S):
            continue
        d, ins = seg_dist(S[:, :2], poly)
        s = np.where(ins, -d, d)
        i = int(np.argmin(s))
        if s[i] < best[0]:
            best = (float(s[i]), p["name"], S[i].round(1).tolist())
    return dict(clear_mm=round(best[0], 2), part=best[1], at=best[2], z_from=round(zcut, 1),
                outline=poly.round(1).tolist(), pass_=bool(best[0] >= 0.0))


def feet(parts, cone_deg=20.0, n=400):
    k = np.arange(n) + 0.5; ph = np.arccos(1 - (1 - np.cos(np.radians(cone_deg))) * k / n); th = np.pi * (1 + 5 ** 0.5) * k
    D = np.stack([np.sin(ph) * np.cos(th), np.sin(ph) * np.sin(th), -np.cos(ph)], 1)
    D = np.vstack([[0, 0, -1.0], D])
    domes = [(p, m) for p, m in parts if p["name"].startswith("dome ")]
    other = [(p, m) for p, m in parts if not p["name"].startswith("dome ")]
    hd = np.max(np.vstack([m.vertices for _, m in domes]) @ D.T, axis=0)
    ho = np.full(len(D), -np.inf); who = np.empty(len(D), object)
    for p, m in other:
        h = np.max(m.vertices @ D.T, axis=0); up = h > ho
        ho[up] = h[up]; who[up] = p["name"]
    mg = hd - ho; i = int(np.argmin(mg))
    zlow = min(float(m.vertices[:, 2].min()) for _, m in domes)
    touch = [p["name"][5:] for p, m in domes if m.vertices[:, 2].min() <= zlow + 1.0]
    return dict(margin_mm=round(float(mg[i]), 2), dir=D[i].round(3).tolist(), closest_part=who[i], down_margin_mm=round(float(mg[0]), 2),
                down_closest=who[0], lowest_dome_z=round(zlow, 2), floor_domes=touch, pass_=bool(mg[i] >= 0.0))


def stance(A, parts, tol=0.5):
    """standing on a flat floor, pack in: the parts that touch (within tol of the lowest point), the footprint (the convex hull
    of their touching points), the tip-over angle (atan of the CG's least distance to the footprint's edge over its height
    above the floor)"""
    zf = min(float(m.vertices[:, 2].min()) for _, m in parts)
    pts, feet_ = [], []
    for p, m in parts:
        V = np.asarray(m.vertices, float); t = V[V[:, 2] <= zf + tol]
        if len(t):
            feet_.append(p["name"]); pts.append(t[:, :2])
    P2 = np.vstack(pts); hull = P2[ConvexHull(P2).vertices]
    cg = np.asarray(A["cg"], float); h = float(cg[2] - zf)
    d, ins = seg_dist(cg[None, :2], hull)
    span = hull.max(axis=0) - hull.min(axis=0)
    return dict(floor_z=round(zf, 2), feet_touching=len(feet_), feet=feet_, footprint_mm=span.round(1).tolist(),
                footprint_area_cm2=round(float(ConvexHull(hull).volume) / 100.0, 1), cg_height_mm=round(h, 1),
                cg_to_edge_mm=round(float(d[0]) if ins[0] else -float(d[0]), 1),
                tip_deg=round(float(np.degrees(np.arctan2(d[0] if ins[0] else -d[0], h))), 1))


def contact(A, parts, tol=0.5):
    """for each dome that touches the floor: the floor's angle off its crown and the crush depth at which a sphere's contact
    patch reaches the dome's edge (crown-on law valid up to there)"""
    zf = min(float(m.vertices[:, 2].min()) for _, m in parts)
    out = {}
    for p, m in parts:
        if not p["name"].startswith("dome "):
            continue
        n = p["name"][5:]; g = (A.get("domes") or {}).get(n)
        if not g or float(m.vertices[:, 2].min()) > zf + tol:
            continue
        ax = np.asarray(g["axis"], float)
        a = float(np.degrees(np.arccos(np.clip(-ax[2], -1, 1))))
        mg = g["th"] - a
        out[n] = dict(off_crown_deg=round(a, 1), edge_margin_deg=round(mg, 1),
                      stroke_to_edge_mm=round(g["R"] * (1 - np.cos(np.radians(max(mg, 0.0)))), 2))
    return out


def field(A, parts, name="flow MTF-02P"):
    """the least angle, off a downward sensor's axis, of any part below it (the sensor and the core it sits in left out),
    against the opening's half-angle in the manifest"""
    op = next((o for o in A.get("openings", []) if o["part"] == name), None)
    s = next((m for p, m in parts if p["name"] == name), None)
    if not op or s is None:
        return None
    ax = np.asarray(op["axis"], float); ax /= np.linalg.norm(ax)
    V = np.asarray(s.vertices, float); apex = V.mean(axis=0); apex = apex + ax * float(np.max((V - apex) @ ax))
    best = (np.inf, None)
    for p, m in parts:
        if p["name"] in (name, "core"):
            continue
        S = samples(m, 2.0); w = S - apex; L = np.linalg.norm(w, axis=1); k = (w @ ax) > 2.0
        if not k.any():
            continue
        a = np.degrees(np.arccos(np.clip((w[k] @ ax) / L[k], -1, 1))).min()
        if a < best[0]:
            best = (float(a), p["name"])
    return dict(sensor=name, half_angle_deg=op["half_angle_deg"], least_deg=round(best[0], 1), part=best[1],
                margin_deg=round(best[0] - op["half_angle_deg"], 1), pass_=bool(best[0] >= op["half_angle_deg"]))


if __name__ == "__main__":
    ap = os.path.abspath(sys.argv[1])
    A, parts = load(ap)
    res = dict(drop=drop(parts), feet=feet(parts), stance=stance(A, parts), contact=contact(A, parts), flow_field=field(A, parts))
    if A.get("pack_mount", {}).get("kind") == "velcro strap":
        res["slide"] = slide(parts)
        print(f"slide-in gap {res['slide']['gap_mm'] if res['slide'] else None} mm (the pack to the tray's guides)")
        env = (A["pack_mount"].get("strap") or {}).get("env")
        if env:
            EP = envelope(parts, env)
            eb = [m for p, m in EP if p["name"].startswith("battery")][0]
            res["envelope"] = dict(size_mm=[env["L"], env["W"], env["H"]], src=env.get("src"), slide=slide(EP), drop=drop(EP),
                                   bottom_over_floor_mm=round(float(eb.bounds[0][2]) - res["stance"]["floor_z"], 2),
                                   bottom_z=round(float(eb.bounds[0][2]), 2))
            print(f"listing envelope {env['L']} x {env['W']} x {env['H']}: slide-in gap {res['envelope']['slide']['gap_mm']} mm, "
                  f"drop {res['envelope']['drop']['clear_mm']} mm, bottom {res['envelope']['bottom_over_floor_mm']} mm over a flat floor")
    print(f"stance: {res['stance']['feet_touching']} feet within 0.5 mm, footprint {res['stance']['footprint_mm']} mm, tip-over "
          f"{res['stance']['tip_deg']} deg; contact {res['contact']}; flow field {res['flow_field']}")
    print(f"drop path: {res['drop']['clear_mm']:+.2f} mm in plan ({res['drop']['part']}); feet: domes ahead by "
          f"{res['feet']['margin_mm']:+.2f} mm within 20 deg of down ({res['feet']['closest_part']}), {res['feet']['down_margin_mm']:+.2f} "
          f"straight down; floor domes {res['feet']['floor_domes']}")
    if len(sys.argv) > 2:
        json.dump(res, open(sys.argv[2], "w"), indent=1)
