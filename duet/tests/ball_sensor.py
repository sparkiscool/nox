"""T10b the largest ball that reaches a sensor before any cage member, with no field exemption (Spark 3 Dec: a camera or the
lidar is never the first thing that hits). The T6 ball probe (protection.sphere_probe) run once per sensor, with that sensor the
only target and its field opening removed. Smaller is better: a ball smaller than a cage cell can always come through it, so this
says how big an object (a pole, a branch, a railing) can reach the sensor. M, capped at 120 mm radius.

usage: python3 duet/tests/ball_sensor.py <assembly.json> '<["part", ...]>' [out.json]
"""
import json, os, sys, copy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mesh_common as mc  # noqa: E402
import protection as pt  # noqa: E402

AP = os.path.abspath(sys.argv[1])
names = json.loads(sys.argv[2])
out = sys.argv[3] if len(sys.argv) > 3 else None
M, _ = mc.load_manifest(AP, None)
T6 = pt.t6_manifest(M)
res = {}
for n in names:
    T = copy.deepcopy(T6)
    for p in T["parts"]:
        if p["name"] == n:
            p["role"] = "protected"; p["protect"] = True
        elif p.get("role") == "protected" or p.get("protect"):
            p["role"] = "structure"; p["protect"] = False                  # only this sensor is a target
    T["openings"] = [o for o in T.get("openings", []) if o.get("part") != n]
    sp = pt.sphere_probe(T, log=None)
    if not sp.get("applies"):
        res[n] = None
        continue
    res[n] = dict(r_mm=sp["r_mm"]["value"], unbounded=sp["unbounded"], approach_from=(sp.get("where") or {}).get("approach_from"),
                  seconds=sp["seconds"])
    print(n, f'{res[n]["r_mm"]} mm{" (cap)" if res[n]["unbounded"] else ""}', flush=True)
if out:
    json.dump(res, open(out, "w"), indent=1)
