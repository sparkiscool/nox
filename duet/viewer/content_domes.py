"""fill the page's "Bumpers: orientation and how deep they sit" block (content.json "domes", 3 Dec).

Spark (relayed): "i also feel like the bumpers stick out too much, no way thats optimal, lets test different orientations to see
whcih is better i think we should make rods shoprter and the numper sink into the nodes more if you know what i mean".
Reads duet/results/<drone>_domes_study.json (written by the build: rows of orientation, recess, shorter rods, mass, hover, size,
how far each dome stands proud, crash speeds, footprint, tip-over, prop margin, sensors, front and side hull outlines; the pick
and its reason).
"""
import json, os
R = "/home/user/nox/duet/results"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
ld = lambda f: json.load(open(f)) if os.path.exists(f) else None


def outl(r, k):
    v = r.get(k)
    if v is None and isinstance(r.get("hull"), dict):
        v = r["hull"].get(k)
    return v or []


items = []
for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
    S = ld(f"{R}/{drone}_domes_study.json")
    if not S:
        continue
    pick = S.get("pick")
    rows = []
    for r in S.get("rows") or []:
        cr = r.get("crash") or [None] * 4
        rows.append(dict(
            key=r.get("key"), name=r.get("label") or r.get("key"), picked=(r.get("key") == pick) or str(r.get("kept", "")).startswith("yes"),
            mass=r.get("mass"), hover=r.get("hover"), size=r.get("size_mm"), proud=r.get("proud_mm"),
            rods=r.get("rods_shortened_mm"), crash=list(cr) + [None] * (4 - len(cr)), footprint=r.get("footprint_mm"),
            tip=r.get("tip_deg"), prop=r.get("prop_margin_mm"), sensors=r.get("sensors_ok"), kept=r.get("kept") or "",
            front=outl(r, "front"), side=outl(r, "side")))
    items.append(dict(name=name, rows=rows, reason=S.get("reason")))
C["domes"] = dict(
    lede=("The bumpers (the foam TPU crush domes on the nodes) against how far they stick out. Each try changes how the domes "
          "point, how deep they sit in their nodes and, with the domes sunk, how far the rods can come in. A dome that stands "
          "proud gives a longer crush on impact; a sunk one makes the drone smaller and lighter. The table says what each buys."),
    items=items)
json.dump(C, open(P, "w"), indent=1)
print("domes block:", [(i["name"], len(i["rows"])) for i in items])
