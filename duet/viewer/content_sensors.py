"""fill the page's "Overseer sensors" block of duet/viewer/content.json (2 Dec, Spark: "the rear camera on the overseer looks
blocked we need to make sure all sensors are correct, also do you think there could be a better setup there where we have the
camera on three sides evenly spaces for more view").

Field check (E): duet/tests/fields.py casts a grid of rays over each sensor's field from its own centre (cameras: 89 x 73 deg
pinhole, the DECXIN 2633V2's landscape field in dimensions.md; L2: its 75 deg half-angle forward cone as the design uses; flow
sensor: a 21 deg half-angle cone, the MTF-02P's 42 deg optical flow field) and counts the share that hits any part of the drone or
a prop disc first. Before: the r4 build; now: the build on the page. Coverage (E): 400 000 random directions; a direction is seen
when it falls inside any camera's 89 x 73 deg frame. No occlusion in the coverage numbers (the field check covers that).
python3 duet/viewer/content_sensors.py <before fields.json> <now fields.json>
"""
import json, sys
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
B = json.load(open(sys.argv[1])); N = json.load(open(sys.argv[2]))


def seen(f):
    if f is None:
        return "not fitted"
    if f["blocked_pct"] <= 0.05:
        return "clear: nothing of the drone in its field"
    who = ", ".join(w for w, _ in f["by"][:3])
    return f"{f['blocked_pct']:.0f} % of its field blocked ({who})"


rows = []
for key, label in (("camera rear", "Rear camera"), ("camera left", "Left camera"), ("camera right", "Right camera"),
                   ("Unitree L2", "L2 lidar"), ("flow MTF-02P", "Flow sensor")):
    rows.append(dict(sensor=label, before=seen(B.get(key)), now=seen(N.get(key))))
L = json.load(open("/home/user/nox/duet/results/sensors/cameras.json"))
C["sensors"] = dict(
    lede=("Every sensor has a ray check over its whole field. First pass: the rear camera looked back through the cage (a third "
          "of its picture was tubes and a node), so it moved to a clear view. Second pass, your ask on 3 Dec: every camera and the "
          "L2 now sit inside the cage's outer skin, so the cage takes a hit first, and no prop is in any field. The price is the "
          "L2's view: 7 % of it is the nose rods, node B7 and its dome (the Before column is the first pass's build)."),
    findings=rows,
    layouts=[dict(l, name=l["name"].replace("all outside the cage", "all inside the cage's outer skin")) for l in L["layouts"]],
    recommendation=L["recommendation"],
)
json.dump(C, open(P, "w"), indent=1)
print("sensors block written:", len(rows), "sensors,", len(L["layouts"]), "layouts")
