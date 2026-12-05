"""The Conquest as the viewer shows it (Spark 5 Dec: "Overseer should have V1, V2 Conquest"; the Conquest view shows the
side bumper and whatever core is current).

Writes conquest_view.assembly.json: both side bumpers (the left one's view mesh and its mirror in y) round the core.
The core is core_b once every printed core_b file reads solid check PASS (set CORE = "core_b" then); until then a grey
stand-in, the box core the bumper was sized round. Run: python3 duet/conquest/view.py
"""
import json, os

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
BUMP = os.path.join(HERE, "side_bumper")
OUT = os.path.join(HERE, "view")
CORE = "stand-in"                       # "core_b" once its printed files pass the solid check (hard rule: nothing shown before)
EYE = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
rel = lambda f: os.path.relpath(f, REPO)


def main():
    b = json.load(open(os.path.join(BUMP, "bumper.json")))
    sc = b.get("solid_check") or {}
    bad = [k for k, v in sc.items() if not (isinstance(v, dict) and v.get("passed") is True)]
    assert sc and not bad, f"bumper nodes not PASS: {bad or 'no record'}"
    side_g = 401.4                       # E, NOTES.md: rods 96.8 C, nodes 124.6 M, shocks 140 P, springs 24 E, studs 16 E
    os.makedirs(OUT, exist_ok=True)
    left = os.path.join(BUMP, "meshes", "left_bumper_assembly_view.stl")
    right = os.path.join(OUT, "right_bumper_assembly_view.stl")
    m = trimesh.load(left, force="mesh")
    m.vertices = m.vertices * np.array([1.0, -1.0, 1.0]); m.invert()   # mirror in y, faces turned back outward
    m.export(right)
    parts = [{"name": f"{s} side bumper", "viewer_group": "cage", "group": "cage", "mass_g": side_g, "tag": "E",
              "material": "petg", "printed": True, "pose": EYE, "mesh": rel(f),
              "note": "Carbon shell on printed nodes, floating on eight RC oil shocks."}
             for s, f in (("left", left), ("right", right))]
    title, cg_ref = "Overseer Conquest, side bumpers", [0, 0, 0]
    if CORE == "core_b":
        core = json.load(open(os.path.join(HERE, "core_b", "conquest_core_b.assembly.json")))
        cdir = os.path.join(HERE, "core_b")
        for p in core["parts"]:
            q = dict(p)
            if q.get("mesh") and not os.path.exists(os.path.join(REPO, q["mesh"])) and os.path.exists(os.path.join(cdir, q["mesh"])):
                q["mesh"] = rel(os.path.join(cdir, q["mesh"]))
            parts.append(q)
        title, cg_ref = "Overseer Conquest", core.get("cg_ref") or cg_ref
        props = core.get("props")
    else:
        parts.append({"name": "core stand-in", "viewer_group": "core", "group": "core", "mass_g": None, "tag": "E",
                      "material": "", "printed": False, "pose": EYE, "color": "#9fb0c2", "opacity": 0.35,
                      "mesh": rel(os.path.join(BUMP, "meshes", "core_placeholder.stl")),
                      "note": "Grey stand-in until core B passes its solid check."})
        props = None
    man = {"name": "overseer_conquest", "title": title, "cg_ref": cg_ref, "parts": parts,
           "mass_total_g": round(sum(p.get("mass_g") or 0 for p in parts), 1)}
    if props: man["props"] = props
    fn = os.path.join(HERE, "conquest_view.assembly.json")
    json.dump(man, open(fn, "w"), indent=1)
    print(f"wrote {rel(fn)}: {len(parts)} parts, core {CORE}, {man['mass_total_g']} g")


if __name__ == "__main__":
    main()
