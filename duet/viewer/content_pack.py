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
    r = [x for x in L if str(x.get("step", "")).lower().startswith("pack on a velcro strap")]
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


items = []
for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
    M = ld(f"{R}/{drone}_pack_mount.json")
    if not M:
        continue
    box = first(M, "pack_box", "pack") or {}
    lo, hi = (box.get("min"), box.get("max")) if isinstance(box, dict) else (box[0], box[1])
    straps = first(M, "strap_paths", "straps", "strap_path", "strap") or []
    if straps and isinstance(straps[0][0], (int, float)):
        straps = [straps]
    trays = first(M, "tray_outlines", "rail_outlines", "tray", "outlines") or []
    if trays and isinstance(trays[0][0], (int, float)):
        trays = [trays]
    feet = first(M, "feet_crowns", "feet") or []
    feet = [f.get("crown", f.get("xyz")) if isinstance(f, dict) else f for f in feet]
    items.append(dict(
        name=name, lines=lines(drone), lo=lo, hi=hi, straps=straps, trays=trays, feet=feet,
        xt60=first(M, "xt60", "xt60_position"), gap=first(M, "slide_gap_min_mm", "min_gap_mm", "smallest_gap_mm"),
        before=first(M, "grams_before", "mass_before_g"), after=first(M, "grams_after", "mass_after_g"),
        swap=first(M, "swap_by_hand", "swap", "note"), cost=cost(drone)))
C["pack"] = dict(
    lede=("The pack now slides up into its seat from underneath and a 20 mm velcro strap holds it, with the XT60 kept on a fixed "
          "plug on the core. Fewer printed parts and nothing to break off, at the price of a hand swap: the box's swap arm can no "
          "longer change a pack on its own unless it learns to work a strap. The 20 mm strap is on the parts list as still to buy."),
    items=items)
json.dump(C, open(P, "w"), indent=1)
print("pack block:", [(i["name"], i["gap"], i["before"], i["after"]) for i in items])
