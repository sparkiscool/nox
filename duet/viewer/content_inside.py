"""fill the page's "Inside the cage" part of the sensors block (content.json "inside", 3 Dec).

Spark (relayed from the noxen-duet channel): "i want the cameras to be within the cage so during a collision its not the first
thing that hits same thing with the lidar i want it to be as inside the cage as possible without props getting in the scan".
Depth inside the cage hull: duet/tests/inside.py (M). Largest ball that reaches a sensor with no field exemption:
duet/tests/ball_sensor.py (M). Before: duet/results/sensors/inside_<drone>_before.json (the 3 Dec build before this change); now:
inside_<drone>.json (falls back to before when a drone did not change). Cost from the ladder row "sensors inside the cage".
"""
import json, os
R = "/home/user/nox/duet/results"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
S = f"{R}/sensors"
ld = lambda f: json.load(open(f)) if os.path.exists(f) else None

SENS = {"scout": [("camera Arducam 12MP (metal case)", "Camera"), ("flow MTF-02P", "Flow sensor")],
        "overseer": [("Unitree L2", "L2 lidar"), ("camera left", "Left camera"), ("camera right", "Right camera"),
                     ("camera rear", "Rear camera"), ("flow MTF-02P", "Flow sensor")]}


YOURS = {"scout": {"camera Arducam 12MP (metal case)": "camera: Arducam 12MP autofocus USB in its metal case"},
         "overseer": {"camera rear": "camera rear (floor and behind)"}}
CB = ld(f"{S}/crash_before.json") or {}


def head(drone, key):
    H = json.load(open(f"{R}/{drone}_duet.json")).get("headline", {})
    if key not in H:                                                # protection and print numbers live in the mesh results
        H = json.load(open(f"{R}/{drone}_duet.mesh.json")).get("headline", {})
    return (H.get(key) or {}).get("value")


def lines(drone):
    F = json.load(open(f"/home/user/nox/duet/{drone}/{drone}_duet.frame.json")); N = F["nodes"]
    return [[round(N[m["i"]][k], 1) for k in range(3)] + [round(N[m["j"]][k], 1) for k in range(3)] for m in F["members"]]


def axes(drone):
    A = json.load(open(f"/home/user/nox/duet/{drone}/{drone}_duet.assembly.json"))
    return {o["part"]: dict(axis=o["axis"], half=o["half_angle_deg"]) for o in A.get("openings", []) if o.get("part")}


def says(d):
    if d is None:
        return "not measured"
    return f"{d:.0f} mm inside" if d >= 0 else f"{-d:.0f} mm outside"


def ball(b, n):
    x = (b or {}).get(n)
    if not x:
        return None
    return f'{x["r_mm"]:.0f} mm' + (" or more" if x.get("unbounded") else "")


items = []
for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
    B = ld(f"{S}/inside_{drone}_before.json")
    N = ld(f"{S}/inside_{drone}.json") or B
    changed = os.path.exists(f"{S}/inside_{drone}.json")
    bb, bn = ld(f"{S}/ball_{drone}_before.json"), ld(f"{S}/ball_{drone}.json")
    Y = ld(f"{S}/inside_{drone}_yours.json")
    ax = axes(drone)
    rows, pts = [], []
    for part, label in SENS[drone]:
        b = (B["sensors"].get(part) or {}) if B else {}
        n = (N["sensors"].get(part) or {}) if N else {}
        y = ((Y or {}).get("sensors") or {}).get(YOURS[drone].get(part, part)) or {}
        rows.append(dict(sensor=label, yours=says(y.get("depth_mm")), before=says(b.get("depth_mm")), now=says(n.get("depth_mm")),
                         first=("cage first" if (n.get("depth_mm") or -1) >= 3 else "can be hit first"),
                         ball_before=ball(bb, part), ball_now=ball(bn or (bb if not changed else None), part)))
        pts.append(dict(label=label, before=b.get("centre"), now=n.get("centre"), depth=n.get("depth_mm"),
                        depth_before=b.get("depth_mm"), **(ax.get(part) or {})))
    cost = None
    lf = f"/home/user/nox/duet/{drone}/weight_ladder.json"
    if os.path.exists(lf):
        L = json.load(open(lf))
        r = [x for x in L if str(x.get("step", "")).startswith("sensors inside")]
        if not r:                                                    # the Scout's camera went inside with the box shape (Scout shape)
            r = [x for x in L if x.get("shape") == "taper" and str(x.get("kept", "")).startswith("yes")]
        if r:
            x = r[-1]; prev = [y for y in L[:L.index(x)] if str(y.get("kept", "")).startswith("yes")][-1]
            cost = (f'{x["mass"] - prev["mass"]:+.1f} g, hover {prev["hover"]:.2f} to {x["hover"]:.2f} min, worst crash '
                    f'{prev["crash_min"]:.2f} to {x["crash_min"]:.2f} m/s, corner {prev.get("crash_corner", 0):.2f} to '
                    f'{x.get("crash_corner", 0):.2f} m/s')
            extra = []
            for k, txt, fmt in (("T4 decel_g_max_at_3mps", "peak deceleration in a 3 m/s hit", "{:.0f} to {:.0f} g"),
                                ("T3 socket_pullout", "worst socket pull-out ratio", "{:.2f} to {:.2f} (holds under 1)"),
                                ("T5 sensor_first_mode_min_hz", "lidar or camera mount first mode", "{:.1f} to {:.1f} Hz (target 100)")):
                a, b2 = (CB.get(drone, {}).get(k) or {}).get("value"), head(drone, k)
                if a is not None and b2 is not None and abs(a - b2) > 0.02 * max(abs(a), 1e-9):
                    extra.append(f"{txt} " + fmt.format(a, b2))
            if extra:
                cost += "; " + "; ".join(extra)
    items.append(dict(name=name, changed=changed, hull_top=N["hull"]["top"], hull_side=N["hull"]["side"],
                      hull_top_before=B["hull"]["top"], hull_side_before=B["hull"]["side"], lines=lines(drone), sensors=pts,
                      rows=rows, cost=cost))
C["inside"] = dict(
    lede=("Where each camera and the lidar sits against the cage. The outline is the cage's outer skin, domes included: a wall "
          "or a corner coming from any side touches it first, so a sensor drawn inside it by 3 mm or more is never the first "
          "thing hit. The largest ball that can still reach a sensor through a cell says how thin a pole or branch can get "
          "through."),
    items=items,
)
json.dump(C, open(P, "w"), indent=1)
print("inside block:", [(i["name"], [(r["sensor"], r["before"], r["now"]) for r in i["rows"]]) for i in items])
