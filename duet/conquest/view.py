"""The Conquest as the viewer shows it: the wheel layout in basic shapes (coordinator, 5 Dec night: "Make the Overseer >
Conquest view show this layout"; the swing-arm side bumper and its press view are superseded). Reworked 5 Dec afternoon:
through-axle wheels right behind the front props, the wheel drive, a box core housing, the stand's pivot bracket.

Writes conquest_view.assembly.json from duet/conquest/layout_wheels/ (layout.py's meshes, in flight pose, stand at its flat
stop): repeated parts (motor, arm, wheel) are one mesh each, posed four or two times. Refuses to write unless every
mesh layout.py wrote reads solid check PASS in results/layout.json (hard rule: nothing shown before). The prop discs are drawn
by the viewer from "props", not as meshes. Run: python3 duet/conquest/layout_wheels/layout.py, then python3 duet/conquest/view.py
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
LAY = os.path.join(HERE, "layout_wheels")
sys.path.insert(0, REPO)
from duet.conquest.layout_wheels import layout as L   # noqa: E402  (constants and the SHOWN table: group, colour, note)

rel = lambda f: os.path.relpath(f, REPO)


def T(x=0.0, y=0.0, z=0.0, rz_deg=0.0):
    """4x4 pose: a turn about z, then a move"""
    c, s = math.cos(math.radians(rz_deg)), math.sin(math.radians(rz_deg))
    return [[round(c, 9), round(-s, 9), 0, x], [round(s, 9), round(c, 9), 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def main():
    res = json.load(open(os.path.join(LAY, "results", "layout.json")))
    sc = res.get("solid_check") or {}
    bad = [k for k in res["meshes"] if not (isinstance(sc.get(k), dict) and sc[k].get("passed") is True)]
    assert res["meshes"] and not bad, f"layout meshes not solid check PASS: {bad}"
    M = {m["name"]: m for m in res["masses"]}
    g = lambda *starts: round(sum(m["g"] for n, m in M.items() if n.startswith(starts)), 1) or None

    def part(name, key, pose, mass_g, tag="E"):
        _names, vg, col, mat, printed, note = L.SHOWN[key]
        return {"name": name, "viewer_group": vg, "group": vg, "mass_g": mass_g, "tag": tag, "material": mat, "printed": printed,
                "pose": pose, "mesh": res["meshes"][key], "note": note, "color": col}

    parts = [part("cage", "cage", T(), g("cage tubes", "cage nodes"), "C/E"),
             part("frame tubes", "frame", T(), g("frame tubes"), "C"),
             part("core housing", "core_housing", T(), g("core housing"), "C/E"),
             part("electronics", "electronics", T(), g("electronics"), "C/E"),
             part("axle", "axle", T(), g("axle"), "C/E"),
             part("FS3 lidar", "fs3", T(), g("FS3"), "P/E"),
             part("battery", "battery", T(), g("battery"), "C"),
             part("tilt stand servo", "stand_servo", T(), g("stand servo"), "E"),
             part("tilt stand pivot", "stand_bracket", T(), g("stand bracket"), "E"),
             part("tilt stand link", "stand_link", T(), g("stand slotted link"), "E"),
             part("tilt stand legs", "stand_legs", T(), g("stand legs"), "C/E"),
             part("omni wheel", "omni", T(), g("omni wheel"), "E")]
    for i, (mx, my) in enumerate(L.PROPS):
        turn = math.degrees(math.atan2(my, mx)) - 45.0          # arm 1's mesh points at (A, A)
        parts += [part(f"motor {i + 1}", "motor", T(mx, my, 0.0),g(f"motor {i + 1} ", f"prop {i + 1} ", f"motor mount {i + 1}"), "C/E"),
                  part(f"arm {i + 1}", "arm", T(rz_deg=turn), g(f"arm {i + 1}"), "C")]
    p = res["params"]
    L.configure(p["wheel_D"] / 2, p["wheel_inner_face_y"])         # the wheel's pose comes from the run's pick
    for s, side in ((1, "left"), (-1, "right")):
        parts += [part(f"wheel {side}", "wheel", T(L.XW, s * L.YW, L.ZW), g(f"wheel {side}"), "E"),
                  part(f"wheel drive {side}", f"wheel_drive_{side}", T(), g(f"wheel motor {side}", f"wheel gears, bearing hub and motor clamp {side}"),
                       "P/E")]
    props = [{"centre": [mx, my, sum(L.Z_PROP) / 2], "axis": [0, 0, 1], "r_mm": L.R, "half_t_mm": (L.Z_PROP[1] - L.Z_PROP[0]) / 2,
              "motor": f"motor {i + 1}"} for i, (mx, my) in enumerate(L.PROPS)]
    man = {"name": "overseer_conquest", "title": "Overseer Conquest, wheel layout", "cg_ref": [0, 0, 0], "parts": parts,
           "props": props, "mass_total_g": round(sum(m["g"] for m in res["masses"]), 1),
           "note": "Basic shapes: layout only, no part designed yet (duet/conquest/layout_wheels/NOTES.md)."}
    fn = os.path.join(HERE, "conquest_view.assembly.json")
    json.dump(man, open(fn, "w"), indent=1)
    print(f"wrote {rel(fn)}: {len(parts)} parts, {man['mass_total_g']} g")


if __name__ == "__main__":
    main()
