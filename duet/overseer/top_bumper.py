"""Top bumper (Spark 3 Dec: "i dont see the point of the top bumper"): what each top dome still does on this build, from the
assembly alone (M): the cage hull (nodes, rods, domes) with and without the top domes, each sensor's depth inside it (inside.py's
measure: cage first needs >= 3), what a flat ceiling from straight above meets first, and the grams.
usage (repo root): python3 -m duet.overseer.top_bumper [assembly.json] [out.json]
  defaults: duet/overseer/overseer_duet.assembly.json, duet/results/overseer_top_bumper_study.json"""
import sys, os, json, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
AP = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(HERE, "overseer_duet.assembly.json"); D = os.path.dirname(AP)
OUTP = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "duet", "results", "overseer_top_bumper_study.json")
A = json.load(open(AP))
rows = {r["name"]: r for r in A["parts"]}


def load(r):
    t = trimesh.load(os.path.join(D, "meshes", os.path.basename(r["mesh"])), force="mesh")
    if r.get("pose"):
        t.apply_transform(np.asarray(r["pose"], float))
    return t


cage = {r["name"]: load(r) for r in A["parts"] if r.get("role") == "cage" and r.get("mesh")}
sensors = {n: load(rows[n]) for n in ("Unitree L2", "camera left", "camera right", "camera rear") if n in rows}
top_domes = sorted(n for n in cage if n.startswith("dome T"))


def depths(drop):
    pts = np.vstack([m.vertices for n, m in cage.items() if n not in drop])
    hull = trimesh.Trimesh(pts).convex_hull
    return {n: round(float(trimesh.proximity.signed_distance(hull, m.vertices).min()), 2) for n, m in sensors.items()}


def top_first(drop):
    """the part a flat ceiling coming straight down meets first, and by how much it leads the next part"""
    tops = sorted(((float(m.vertices[:, 2].max()), n) for n, m in cage.items() if n not in drop), reverse=True)
    s = {n: float(m.vertices[:, 2].max()) for n, m in sensors.items()}
    return dict(first=tops[0][1], z=round(tops[0][0], 1), next=tops[1][1], lead_mm=round(tops[0][0] - tops[1][0], 1),
                sensor_top_z=round(max(s.values()), 1), sensor_below_ceiling_mm=round(tops[0][0] - max(s.values()), 1))


g = {n: rows[n]["mass_g"] for n in top_domes}
var = {"as built (top domes " + ", ".join(t[5:] for t in top_domes) + ")": [],
       "no top domes": top_domes,
       "nose pair only (" + ", ".join(t[5:] for t in top_domes if t[-1] in "07") + ")": [t for t in top_domes if t[-1] not in "07"],
       "rear pair only (" + ", ".join(t[5:] for t in top_domes if t[-1] in "34") + ")": [t for t in top_domes if t[-1] not in "34"]}
out = dict(source=os.path.relpath(AP, D[:D.rindex("/duet/")]) if "/duet/" in D else AP,
           removed_this_pass=dict(domes=["T1", "T2", "T5", "T6"], why="mid-side top domes: under the sensors' line, no sensor's depth "
                                  "rests on them, the top ring nodes take a ceiling touch (NO_DOME, Spark 3 Dec)"),
           top_domes_kept=top_domes, dome_g=g, variants={})
for k, drop in var.items():
    d = depths(set(drop))
    out["variants"][k] = dict(dropped=drop, grams_saved=round(sum(g[n] for n in drop), 1), sensor_depth_mm=d,
                              cage_first_all=all(v >= 3.0 for v in d.values()), ceiling=top_first(set(drop)))
json.dump(out, open(OUTP, "w"), indent=1)
for k, v in out["variants"].items():
    print(k, v["grams_saved"], v["sensor_depth_mm"], v["cage_first_all"], v["ceiling"])
