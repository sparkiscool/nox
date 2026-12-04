"""Rod-room field check for a node: how much of each sensor field lies in the node's room, its fixed bodies and, given result
meshes (<part>_drone.stl, drone frame), in each run's part. Every room and result number must read 0.
  Scout: the camera's 30 deg cone and the flow sensor's 20 deg cone, exactly as duet/scout/topo_prep.py keeps them out; their
  poses come from the Scout's design (duet.scout.design.balanced(), about 3 min).
  Overseer: every opening of the assembly but the pack's (the L2 75 deg, the cameras 55 deg, the flow sensor 40 deg), each a cone
  from its part's box centre + 10 along its axis, 300 long, as duet/overseer/topo_prep.py and duet/lib/node_room.py keep them out;
  read from the prep's build folder (--build: its assembly and part meshes, no rebuild).
    python3 duet/tools/node_room_fields.py scout B1 --pass rodroom [--mesh runs/duet_scout_topo/B1/rodroom_g100/B1_drone.stl ...]
    python3 duet/tools/node_room_fields.py overseer B1 --pass rodroom --build /tmp/rr_overseer_build [--mesh ...]"""
import os, sys, json, argparse
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drone", choices=["scout", "overseer"])
    ap.add_argument("--build", default="/tmp/rr_overseer_build", help="the Overseer prep's build folder")
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="rodroom")
    ap.add_argument("--mesh", nargs="*", default=[])
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    import trimesh
    from duet.lib import geom as G
    from duet.scout import topo_prep as TP
    import manifold3d as mf
    to = lambda t: mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))  # noqa: E731
    sd = os.path.join(ROOT, f"duet/{a.drone}/topo", a.pas, a.part)
    js = json.load(open(os.path.join(sd, "setup.json")))
    R = np.asarray(js["R_drone_to_print"], float)
    T = np.eye(4); T[:3, :3] = R

    def ld(p):
        t = trimesh.load(p, force="mesh"); return to(t)
    env, drawn, cuts = (ld(os.path.join(sd, f)) for f in ("env.stl", "drawn.stl", "cuts.stl"))
    room = env - drawn - cuts
    fixed = drawn - cuts
    if a.drone == "scout":
        DS, D, props, p = TP.build_system()
        CAM = p["CAM"]; x1, z0 = p["CORE"]["x1"], p["CORE"]["z0"]
        fields = {"camera field (30 deg)": TP.cone([CAM["x1"] - CAM["L"] / 2, 0, CAM["zc"]], [1, 0, 0], 30.0, 300.0),
                  "flow field (20 deg)": TP.cone([x1 + 17.5, 0, z0 - 10.0], [0, 0, -1], 20.0, 200.0)}
    else:
        A = json.load(open(os.path.join(a.build, "overseer_duet.assembly.json")))
        mesh = {q["name"]: q.get("mesh") for q in A["parts"]}
        fields = {}
        for o in A["openings"]:
            if o["part"].startswith("battery") or not mesh.get(o["part"]):
                continue
            ax = np.asarray(o["axis"], float); ax /= np.linalg.norm(ax)
            lo, hi = trimesh.load(mesh[o["part"]], force="mesh").bounds
            h = min(o["half_angle_deg"], 80.0)
            fields[f"{o['part'].replace('Unitree ', '')} field ({h:g} deg)"] = TP.cone((lo + hi) / 2 + ax * 10.0, ax, h, 300.0)
    out = {}
    for nm, f in fields.items():
        fp = f.transform(T[:3, :].tolist())                    # drone -> print, the setup's frame
        r = dict(room_in_field_mm3=round((room ^ fp).volume(), 2), fixed_in_field_mm3=round((fixed ^ fp).volume(), 2),
                 env_in_field_mm3=round((env ^ fp).volume(), 2))
        for m in a.mesh:
            r[os.path.relpath(m, ROOT)] = round((ld(os.path.join(ROOT, m)) ^ f).volume(), 2)   # *_drone.stl: drone frame
        out[nm] = r
    print(json.dumps(out, indent=1))
    o = a.out or os.path.join(ROOT, f"duet/{a.drone}/topo", a.pas, f"rod_room_{a.part}" + ("_runs" if a.drone == "overseer" else "") + ".json")
    json.dump(dict(part=a.part, fields=out, note="every room and result number must read 0 (duet/lib/node_room.py)"), open(o, "w"), indent=1)


if __name__ == "__main__":
    main()
