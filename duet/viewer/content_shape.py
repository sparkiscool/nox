"""fill the page's "Scout shape" section (content.json "shape", 3 Dec).

Spark (relayed): "is scout version final still looks very heavy if we can get rid of that bottom part and have the shape be more
rectangular like the overseer to save weight thats fine too no need for taper unless it saves weight", then "i want the shae to be
justified so nothing is set in stone just whatever is moist friendly towards our goals". Every Scout shape tried is a row of
duet/scout/weight_ladder.json with a "shape" key (built by duet/scout/design.py, measured by the frame and mesh tests, M); its hull
outlines and sensor depths are duet/results/sensors/shape_scout_<key>.json (duet/tests/inside.py, M). The pick and why: LEDE below,
written from duet/scout/WEIGHT.md "Box pass (Spark 3 Dec)".
"""
import json, os
R = "/home/user/nox/duet"
P = f"{R}/viewer/content.json"
C = json.load(open(P))
L = json.load(open(f"{R}/scout/weight_ladder.json"))
# the shapes shown (the ladder holds every try, 61 rows): key -> short name; the rest stay in duet/scout/WEIGHT.md
SHOW = {"keel": "Keel and cone (before)", "box0": "Box, ring at the pack's top", "box": "Box, straight sides",
        "taper": "Box, light taper, flat roof (the shape picked)", "nose136": "Light taper, nose node on the ring",
        "cone": "Light taper with the cone roof", "lowhub": "Light taper with a low hub", "o3_brow26": "A brow over the camera",
        "feet": "Picked shape, bottom domes turned into feet", "domes": "Then the domes sunk half", "strap": "Then the pack on a strap",
        "merged": "Then the short rods merged (final)"}
rows = [r for k in SHOW for r in L if r.get("shape") == k]
CAM, FLOW = "camera Arducam 12MP (metal case)", "flow MTF-02P"
LEDE = os.environ.get("SHAPE_LEDE", "")
items = []
for r in rows:
    f = f"{R}/results/sensors/shape_scout_{r['shape']}.json"
    H = json.load(open(f)) if os.path.exists(f) else None
    s = (H or {}).get("sensors") or {}
    items.append(dict(
        key=r["shape"], name=SHOW[r["shape"]], why=r.get("gates"), kept=str(r.get("kept", "")), picked=r["shape"] == "merged",
        mass=r.get("mass"), hover=r.get("hover"), wash_below=r.get("wash_below"), wash_above=r.get("wash_above"),
        crash=[r.get("crash_min"), r.get("crash_mean"), r.get("crash_corner"), r.get("crash_top")],
        mode=r.get("first_mode_hz"), cage=r.get("cage_mass"), gates=r.get("gates"),
        cam=(s.get(CAM) or {}).get("depth_mm"), flow=(s.get(FLOW) or {}).get("depth_mm"),
        top=(H or {}).get("hull", {}).get("top"), side=(H or {}).get("hull", {}).get("side"),
        front=(H or {}).get("hull", {}).get("front")))
if items and not any(i["picked"] for i in items):
    for i in items:
        i["picked"] = i["key"] == "keel"
C["shape"] = dict(lede=LEDE, items=items)
json.dump(C, open(P, "w"), indent=1)
print("shape:", [(i["key"], i["mass"], i["hover"], i["picked"]) for i in items])
