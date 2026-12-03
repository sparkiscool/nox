"""fill the page's "Scout fit-test coupons" section (content.json "coupons", 3 Dec).

Spark (relayed): "Let's do a coupon for all parts on the scout to make sure our mounting is correct" and "If you don't have certain
parts diamentions say so". The coupons are built by duet/scout/coupons.py (cut from the drawn parts) and listed in
duet/scout/coupons/coupons.json with what each checks, its material, size, grams, the solid check and the source of every part
dimension it depends on (P measured, datasheet, E estimated). This draws a top and a side silhouette of each STL (as printed, z up)
and lists the unconfirmed dimensions first.
"""
import json, os
import numpy as np, trimesh
from shapely.geometry import Polygon
from shapely.ops import unary_union

D = "/home/user/nox/duet/scout/coupons"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
J = json.load(open(f"{D}/coupons.json")) if os.path.exists(f"{D}/coupons.json") else None
items = J if isinstance(J, list) else ((J or {}).get("coupons") or [])
SHARED = "/mnt/project-files/noxen/duet/scout_coupons"


def outline(m, ix, iy):
    """silhouette of a mesh on the (ix, iy) plane: outer rings and holes, simplified to 0.2 mm"""
    tris = m.vertices[m.faces][:, :, [ix, iy]]
    u_, v_ = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    a = np.abs(u_[:, 0] * v_[:, 1] - u_[:, 1] * v_[:, 0])
    polys = [Polygon(t) for t, s in zip(tris, a) if s > 1e-6]
    u = unary_union(polys).simplify(0.2)
    geoms = getattr(u, "geoms", [u])
    out = []
    for g in geoms:
        if g.is_empty or g.area < 0.5:
            continue
        r = lambda ring: [[round(x, 1), round(y, 1)] for x, y in ring.coords]
        out.append(dict(ext=r(g.exterior), holes=[r(h) for h in g.interiors if Polygon(h).area > 0.3]))
    return out


BD = "/home/user/nox/duet/research/bought_dims.json"
LOOK = {(b["part"], b["dimension"]): b for b in (json.load(open(BD))["items"] if os.path.exists(BD) else [])}
found = []                                                       # sizes the listing or datasheet lookup settled
cards, missing = [], []
for it in items:
    f = it.get("file") or ""
    path = f if os.path.isabs(f) else os.path.join(D, os.path.basename(f))
    m = trimesh.load(path, force="mesh") if os.path.exists(path) else None
    dims = it.get("dims") or []
    for d in dims:
        if str(d.get("tag", "")).upper() not in ("P", "SPEC", "D", "DATASHEET", "C") and not d.get("confirmed"):
            key = (d.get("part"), d.get("dimension"))
            lk = LOOK.get(key)
            if lk and lk.get("value_mm") is not None and lk.get("tag") in ("listing", "datasheet"):
                if not any((f["part"], f["dimension"]) == key for f in found):
                    found.append(dict(part=key[0], dimension=key[1], used=d.get("value_mm"), value=lk["value_mm"], tag=lk["tag"]))
                if d.get("value_mm") is None or abs(lk["value_mm"] - d["value_mm"]) <= 0.3:
                    continue                                         # confirmed close enough: off the measure list
            num = (it.get("name") or "").split(" ")[0]
            hit = next((x for x in missing if (x["part"], x["dimension"]) == key), None)
            if hit:                                                          # one row per size, every coupon that uses it
                hit["coupon"] += ", " + (it.get("name") or "")
                continue
            why = d.get("source") or ""
            if d.get("note"):
                why += f' ({d["note"]})'
            missing.append(dict(part=d.get("part"), dimension=d.get("dimension"), value=d.get("value_mm"),
                                why=why, coupon=it.get("name"),
                                looked=((lk.get("found_note") or "not on any listing or maker page found") if lk else None)))
    cards.append(dict(
        file=os.path.basename(path), name=it.get("name"), checks=it.get("checks") or it.get("what"), mates=it.get("mates"),
        material=it.get("material"), size=it.get("size_mm") or it.get("print_size_mm"), grams=it.get("mass_g"),
        solid=it.get("solid") or it.get("solid_check"), confirmed=it.get("confirmed"),
        top=outline(m, 0, 1) if m is not None else [], side=outline(m, 0, 2) if m is not None else []))
C["coupons"] = dict(
    lede=("One small print per mount, cut from the drawn parts, so each bought part, rod and dome can be tried in its seat before "
          "the full parts are printed. Every coupon is drawn and solid-checked. Sizes marked not confirmed are ones I could not "
          "find measured or on a datasheet: measure those first."),
    folder=SHARED, items=cards, missing=missing, found=found,
    looked=("Looked up on 3 Dec in your order emails, the listings and the makers' datasheets. Amazon's order emails since "
            "August name only a category (\"Ordered 1 item: Electronics\"), never the item, so the listings could not be "
            "found there. Your Amazon order history (read 3 Dec) named the pack, camera, servo and XT60 listings; only the pack "
            "listing gives a size, and only the motor bell is settled.") if LOOK else None)
json.dump(C, open(P, "w"), indent=1)
print("coupons:", len(cards), "not confirmed dims:", len(missing))
