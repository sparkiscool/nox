"""Coupons for the joint study's picks (duet/joints/STUDY.md, 4 Dec): the value the Overseer pick rests on that only a test
settles. The Scout pick (a 3 mm tie) rests on the 9 mm pull-out that build.py's pull_rod3_d9_w2 already tests.

python3 duet/coupons/landing_model/build_joints.py   -> the STLs here, pics/<file>.png, coupons_joints.json (sizes, gate)

  pull_rod3_d30_w3    the Overseer pick's ring sockets at B0 / B6 (22.5 -> 30)
  pull_rod3_d40_w3    the ring's 40 mm through-bore in B7 (as a blind 40 mm socket: the same bond length, glued from one end)
  pull_rod3_anchor60  the far end of each d30 / d40 specimen (60 deep: holds while the test end lets go, if pull-out grows
                      with depth)
With build.py's d9 and d13.5 the four depths give the depth law the pick rests on: pull-out growing with the whole depth
(the picked model, no cap) or levelling off near 3 d = 9 mm (shear lag, research rule 25; the 3 d sensitivity puts the
Overseer back under 10 cm whatever the depth).

Same builders, print rules and gate as build.py (PCTG, bore 3.2, every STL through nox/solid_check.py). Tags: C drawn,
E estimate, M mesh.
"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build as B                     # noqa: E402  (this folder's build.py: the builders and the gate)

SETS = [
    ("pull_rod3_d30_w3", lambda: B.socket_vertical(3.2, 30.0, 3.0, 20.0, 12.0, B.CORD), 3,
     "glue pull-out, 3 mm rod, 30 deep, wall 3.0: the Overseer pick's ring sockets at B0 / B6"),
    ("pull_rod3_d40_w3", lambda: B.socket_vertical(3.2, 40.0, 3.0, 20.0, 12.0, B.CORD), 3,
     "glue pull-out over 40 mm: the bond length of the ring's through-bore in B7"),
    ("pull_rod3_anchor60", lambda: B.socket_vertical(3.2, 60.0, 3.0, 20.0, 12.0, B.CORD), 6,
     "the far end of each d30 / d40 specimen (60 deep)"),
]


def main():
    os.makedirs(os.path.join(HERE, "pics"), exist_ok=True)
    rec = []
    for name, mk, n, what in SETS:
        stl = os.path.join(HERE, name + ".stl")
        t = B.G.save(mk(), stl)
        ok, line = B.gate(stl)
        ext = (t.bounds[1] - t.bounds[0]).round(1).tolist()
        g = round(t.volume / 1000 * B.PCTG_RHO, 2)
        lines = [what, f"PCTG, {n} off; {ext[0]} x {ext[1]} x {ext[2]} mm (M); {g} g solid (E); solid_check {'PASS' if ok else 'FAIL'}"]
        B.P.sheet(stl, os.path.join(HERE, "pics", name + ".png"), name + ".stl", lines, col=B.P.COL["pctg"])
        rec.append(dict(name=name, count=n, what=what, size_mm=ext, solid_g=g, gate="PASS" if ok else "FAIL",
                        gate_line=line[:160], watertight=bool(t.is_watertight)))
        print(name, ext, g, "g", "PASS" if ok else "FAIL", flush=True)
    json.dump(rec, open(os.path.join(HERE, "coupons_joints.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
