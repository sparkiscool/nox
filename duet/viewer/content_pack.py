"""fill the page's "Battery on a velcro strap" block (content.json "pack", 3 Dec).

Spark (relayed): "also for the battgeries lets just make it use a valcro streap and slide in from under".
Reads duet/results/<drone>_pack_mount.json (written by the build: pack box min/max as posed, strap path(s) as 3D points, tray or
rail outlines as top-view polygons, the XT60 position, the feet crowns, the smallest slide-in gap, grams before and after, a line
on swapping by hand), the frame for the faint cage lines, and the ladder row whose step starts "Pack on a velcro strap" for the
cost.
"""
import json, os
R = "/home/user/nox/duet/results"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
ld = lambda f: json.load(open(f)) if os.path.exists(f) else None


def lines(drone):
    F = json.load(open(f"/home/user/nox/duet/{drone}/{drone}_duet.frame.json")); N = F["nodes"]
    return [[round(N[m["i"]][k], 1) for k in range(3)] + [round(N[m["j"]][k], 1) for k in range(3)] for m in F["members"]]


def cost(drone):
    lf = f"/home/user/nox/duet/{drone}/weight_ladder.json"
    if not os.path.exists(lf):
        return None
    L = json.load(open(lf))
    r = [x for x in L if "velcro" in str(x.get("step", "")).lower()]
    if not r:
        return None
    x = r[-1]; i = L.index(x)
    prev = [y for y in L[:i] if str(y.get("kept", "")).startswith("yes")]
    if not prev:
        return None
    p = prev[-1]
    s = (f'{x["mass"] - p["mass"]:+.1f} g, hover {p["hover"]:.2f} to {x["hover"]:.2f} min, worst crash '
         f'{p["crash_min"]:.2f} to {x["crash_min"]:.2f} m/s')
    if x.get("crash_corner") is not None and p.get("crash_corner") is not None:
        s += f', corner {p["crash_corner"]:.2f} to {x["crash_corner"]:.2f} m/s'
    return s


def first(d, *ks):
    for k in ks:
        if d.get(k) is not None:
            return d[k]
    return None


def polys(t):
    """outlines in any nesting (a polygon, a list of them, a dict of either) -> a flat list of polygons"""
    if isinstance(t, dict):
        return [p for v in t.values() for p in polys(v)]
    if t and isinstance(t[0], (list, tuple)) and t[0] and isinstance(t[0][0], (int, float)):
        return [t]
    return [p for v in (t or []) for p in polys(v)]


items = []
for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
    M = ld(f"{R}/{drone}_pack_mount.json")
    if not M:
        continue
    box = first(M, "pack_box", "pack") or {}
    lo, hi = (box.get("min"), box.get("max")) if isinstance(box, dict) else (box[0], box[1])
    straps = first(M, "strap_paths", "straps", "strap_path") or []
    if isinstance(straps, dict):
        straps = list(straps.values())
    if straps and isinstance(straps[0][0], (int, float)):
        straps = [straps]
    trays = polys(first(M, "tray_outlines", "rail_outlines", "tray", "outlines") or [])
    feet = first(M, "feet_crowns", "feet") or []
    if isinstance(feet, dict):
        feet = list(feet.values())
    feet = [f.get("crown", f.get("xyz")) if isinstance(f, dict) else f for f in feet]
    xt = first(M, "xt60", "xt60_position")
    if isinstance(xt, dict):
        xt = next((v for v in xt.values() if isinstance(v, list) and len(v) == 3 and all(isinstance(a, (int, float)) for a in v)), None)
    gap = first(M, "slide_gap_min_mm", "slide_in_gap_mm", "min_gap_mm", "smallest_gap_mm")
    if isinstance(gap, dict):
        gap = gap.get("mm")
    gr = M.get("grams") if isinstance(M.get("grams"), dict) else {}
    g = lambda k: (gr.get(k) or {}).get("pack_hardware") if isinstance(gr.get(k), dict) else gr.get(k)
    items.append(dict(
        name=name, lines=lines(drone), lo=lo, hi=hi, straps=straps, trays=trays, feet=feet,
        xt60=xt, gap=gap,
        before=first(M, "grams_before", "mass_before_g") or g("before"), after=first(M, "grams_after", "mass_after_g") or g("after"),
        swap=first(M, "swap_by_hand", "swap", "note"), cost=cost(drone)))
C["pack"] = dict(
    lede=("The pack now slides up into its seat from underneath and a 20 mm velcro strap holds it, with the XT60 kept on a fixed "
          "plug on the core. Fewer printed parts and nothing to break off, at the price of a hand swap: the box's swap arm can no "
          "longer change a pack on its own unless it learns to work a strap. The straps are still to buy, 20 mm hook-and-loop: one "
          "at least 371 mm long for the Scout (lengthwise round the pack) and two 450 mm long for the Overseer."),
    items=items)
json.dump(C, open(P, "w"), indent=1)
print("pack block:", [(i["name"], i["gap"], i["before"], i["after"]) for i in items])
