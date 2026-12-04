"""Coupons for the joint study's picks (duet/joints/STUDY.md, 4 Dec): the values the picks rest on that only a test settles.

python3 duet/coupons/landing_model/build_joints.py   -> the STLs here, pics/<file>.png, coupons_joints.json (sizes, gate)

  pull_rod3_d30_w3      the Overseer pick: glue pull-out of a 3 mm rod over 30 mm (the ring's B0 / B6 sockets 22.5 -> 30, and
                        the 40 mm through-bore in B7). With build.py's d9 and d13.5: does pull-out keep growing with depth
                        (the picked model, no cap) or stop near 3 d (shear lag, research rule 25)?
  pull_rod3_anchor60    the far end of each d30 specimen (60 deep: holds while the 30 mm end lets go, if pull-out is linear)
  bend_tube64_xy_d18    the Scout pick: the boom's core socket as the core prints it (6 x 4 tube lying in the layers, bent so
  bend_tube64_xy_d24    the bearing couple crosses the layers), 18 deep (today) and 24 deep (the pick): does the socket's
                        moment capacity grow as L^2 (the model: x 1.78 from 18 to 24)?

Same builders, print rules and gate as build.py (PCTG, bores 3.2 / 6.2, every STL through nox/solid_check.py). Tags: C drawn,
E estimate.
"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build as B                     # noqa: E402  (this folder's build.py: the builders and the gate)

SETS = [
    ("pull_rod3_d30_w3", lambda: B.socket_vertical(3.2, 30.0, 3.0, 20.0, 12.0, B.CORD), 3,
     "glue pull-out, 3 mm rod, 30 deep, wall 3.0 (the Overseer pick's ring sockets at B0 / B6; with d9 and d13.5 the depth law)"),
    ("pull_rod3_anchor60", lambda: B.socket_vertical(3.2, 60.0, 3.0, 20.0, 12.0, B.CORD), 3,
     "the far end of each d30 specimen (60 deep)"),
    ("bend_tube64_xy_d18", lambda: B.bend_xy(6.2, 18.0, 3.1, w=28.0, hb=18.0), 3,
     "the Scout boom's core socket today: 6 x 4 tube, 18 deep, wall 3.1, lying in the layers (as the core prints it)"),
    ("bend_tube64_xy_d24", lambda: B.bend_xy(6.2, 24.0, 3.1, w=28.0, hb=18.0), 3,
     "the Scout pick: the same socket 24 deep (the model's moment capacity x 1.78)"),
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
                        gate_line=os.path.basename(line)[:160], watertight=bool(t.is_watertight)))
        print(name, ext, g, "g", "PASS" if ok else "FAIL", flush=True)
    json.dump(rec, open(os.path.join(HERE, "coupons_joints.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
