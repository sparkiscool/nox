"""Domes study (Spark 3 Dec: "i also feel like the bumpers stick out too much ... test different orientations ... make rods
shoprter and the numper sink into the nodes more"): one row per variant build (a shapes.py out dir) into
duet/results/scout_domes_study.json, the page's "Bumpers" block.

Per row (M from the meshes as posed, the frame model's numbers as shapes.py measured them):
  size_mm         the whole drone's extents x, y, z (system_check t6)
  proud_mm        the most any dome's crown stands out past the tube line: the convex hull of the cage node centres, less a
                  3 mm rod's radius (the tubes' outer surface); proud_node_mm the most a crown stands over its node's hub
                  (the dome's sink and hub radius in the build); per_dome both, each dome
  crash           T4 worst / mean / corner / top, m/s; crush_mm each dome's stroke, crown to the hard stop under it
  footprint_mm, tip_deg   the feet on a flat floor, pack in (swapcheck stance)
  prop_margin_mm  how far the cage leads the props in the worst direction (cage first, t6); prop_keepout_mm the cage's least
                  distance to a swept band (the 12 mm rule)
  sensors_ok      camera and flow inside the hull with the cage first, the camera's field cone open, the flow's field clear
  dome_first      domefirst.py: over 4000 hit directions, the share met on a dome's cap (not its rim), all and side-down
  rods_shortened_mm, rod_g_saved  cage carbon, node to node, against the base row
  front, side     the cage hull outlines (inside.py, duet/results/sensors/shape_scout_<key>.json)

usage: python3 duet/scout/domestudy.py <spec.json>   spec {"base": dir, "rows": [{key, dir, label, orientation, recess_frac,
       kept}], "pick": key, "reason": text}
"""
import json, os, sys
import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from duet.scout.swapcheck import load                                  # noqa: E402
from duet.scout.domefirst import domefirst                             # noqa: E402

ROD_R = 3.175 / 2


def cage_len(F):
    N = np.asarray(F["nodes"], float)
    return sum(float(np.linalg.norm(N[m["i"]] - N[m["j"]])) for m in F["members"] if m["role"] == "cage" and m["section"].startswith("c_"))


def rod_g(A):
    return sum(p["mass_g"] for p in A["parts"] if p["name"].startswith("carbon rods: cage"))


def measure(d, key):
    r = json.load(open(f"{d}/row.json"))
    A, parts = load(os.path.abspath(f"{d}/scout_duet.assembly.json"))
    F = json.load(open(f"{d}/scout_duet.frame.json"))
    J = json.load(open(f"{d}/t7.json"))
    t6 = J["t6"]["t6"]
    names, kinds, N = F["node_names"], F["node_kinds"], np.asarray(F["nodes"], float)
    cage = [i for i, k in enumerate(kinds) if k == "cage" and not names[i].startswith("P")]
    hull = trimesh.convex.convex_hull(N[cage])
    per = {}
    for p, m in parts:
        if not p["name"].startswith("dome "):
            continue
        n = p["name"][5:]; g = A["domes"][n]
        out = -trimesh.proximity.signed_distance(hull, np.asarray(m.vertices, float))   # + outside the hull
        per[n] = dict(tube=round(float(out.max()) - ROD_R, 2), node=g.get("proud_node"), sink=g.get("sink", 0.0),
                      crush=g.get("stroke"), axis=g["axis"], th=g["th"], R=g["R"])
    cf = t6["cage_first"]["per_part_min_margin_mm"]
    props = min(v for k, v in cf.items() if k.startswith("prop"))
    sh = json.load(open(os.path.join(ROOT, f"duet/results/sensors/shape_scout_{key}.json")))
    ins = sh["sensors"]
    df = domefirst(A, parts, 4000)
    st = r.get("stance") or {}
    ff = r.get("flow_field") or {}
    sensors_ok = bool(all(v["depth_mm"] > 0 and v["cage_first"] for v in ins.values()) and "field cones open" in t6["summary"]
                      and ff.get("pass_", True))
    return dict(mass=r["mass"], hover=r["hover"], wash=r["wash"], size_mm=t6["extents_mm"]["value"],
                proud_mm=max(v["tube"] for v in per.values()), proud_node_mm=max(v["node"] for v in per.values()),
                crash=[r["crash_min"], r["crash_mean"], r["crash_corner"], r["crash_top"]],
                crash_side_bottom_corner=[r.get("crash_side"), r.get("crash_bottom"), r.get("crash_bottom_corner")],
                crush_mm=[min(v["crush"] for v in per.values()), max(v["crush"] for v in per.values())],
                t3=r["t3_worst"], first_mode_hz=r["first_mode_hz"], camera_hz=r["camera_hz"],
                footprint_mm=st.get("footprint_mm"), tip_deg=st.get("tip_deg"), prop_margin_mm=round(float(props), 2),
                prop_keepout_mm=J["clearance"]["cage"]["min_mm"], cage_first_mm=r["cage_first_mm"], probes_mm=r.get("probe_margin_mm"),
                sensors_ok=sensors_ok, camera_inside_mm=r["camera_inside_mm"], flow_inside_mm=r["flow_inside_mm"],
                camera_ball_mm=r.get("camera_ball_mm"), gates="pass" if r["t6_gates"] and r["t3_worst"] <= 1.0 else "fail",
                dome_first=dict(on_cap_all_pct=df["all"]["on_cap_pct"], on_cap_side_down_pct=df["10 to 50 below"]["on_cap_pct"],
                                on_cap_top_pct=df["top half"]["on_cap_pct"], dome_first_all_pct=df["all"]["dome_first_pct"]),
                cage_mass=r["cage_mass"], per_dome=per, front=sh["hull"]["front"], side=sh["hull"]["side"],
                _len=cage_len(F), _rodg=rod_g(A))


if __name__ == "__main__":
    spec = json.load(open(sys.argv[1]))
    b = measure(spec["base"]["dir"], spec["base"]["key"])
    rows = []
    for s in spec["rows"]:
        x = measure(s["dir"], s["key"])
        row = dict(key=s["key"], label=s["label"], orientation=s["orientation"], recess_frac=s["recess_frac"],
                   rods_shortened_mm=round(b["_len"] - x["_len"], 1), rod_g_saved=round(b["_rodg"] - x["_rodg"], 2), **x, kept=s["kept"])
        row.pop("_len"); row.pop("_rodg")
        rows.append(row)
        print(f"{s['key']:<10} {x['mass']:6.1f} g hov {x['hover']:.2f} size {x['size_mm']} proud {x['proud_mm']:.1f} (node {x['proud_node_mm']:.1f}) "
              f"T4 {'/'.join(f'{c:.2f}' for c in x['crash'])} crush {x['crush_mm']} tip {x['tip_deg']} prop {x['prop_margin_mm']} keepout "
              f"{x['prop_keepout_mm']} sens {x['sensors_ok']} cap {x['dome_first']} T3 {x['t3']} gates {x['gates']} rods -{row['rods_shortened_mm']}")
    out = dict(note=spec.get("note", ""), rows=rows, pick=spec["pick"], reason=spec["reason"])
    json.dump(out, open(os.path.join(ROOT, "duet/results/scout_domes_study.json"), "w"), indent=1)
