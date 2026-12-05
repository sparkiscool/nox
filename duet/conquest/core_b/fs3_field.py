"""The front lidar's field (Tianmu FS3, Spark 5 Dec): 180 x 135 deg about its forward axis (az +-90, el +-67.5, E from Tianmu's
spec). Rays leave its optical centre (3 mm behind the placeholder's face, E) on an equal-area grid (uniform in azimuth and in
sin elevation) and the first drone part each ray meets is counted by part. Blocked share = the solid-angle share whose first hit is
a drone part (the FS3 itself left out). The side bumper shells (another worker's) are not in this assembly: check them too.

    python3 -m duet.conquest.core_b.fs3_field  -> results/fs3_field.json
"""
import json, math, os
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))


def main(n_az=120, n_el=80):
    A = json.load(open(os.path.join(HERE, "conquest_core_b.assembly.json")))
    fs = [p for p in A["parts"] if p["name"].startswith("Tianmu FS3")][0]
    lid = A["openings"][1]
    meshes, owner = [], []
    for p in A["parts"]:
        if p is fs or not p.get("mesh"):
            continue
        m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh")
        if p.get("pose"):
            m.apply_transform(np.array(p["pose"]))
        meshes.append(m); owner += [p["name"]] * len(m.faces)
    big = trimesh.util.concatenate(meshes)
    fm = trimesh.load(os.path.join(ROOT, fs["mesh"]), force="mesh"); fm.apply_transform(np.array(fs["pose"]))
    face_x = fm.bounds[1, 0]
    o = np.array([face_x - 3.0, 0.0, (fm.bounds[0, 2] + fm.bounds[1, 2]) / 2])
    haz, hel = lid["fov_deg"][0] / 2, lid["fov_deg"][1] / 2
    az = np.radians(np.linspace(-haz, haz, n_az))
    sel = np.linspace(-math.sin(math.radians(hel)), math.sin(math.radians(hel)), n_el)
    AZ, SE = np.meshgrid(az, sel); EL = np.arcsin(SE)
    D = np.c_[(np.cos(EL) * np.cos(AZ)).ravel(), (np.cos(EL) * np.sin(AZ)).ravel(), np.sin(EL).ravel()]
    O = np.repeat(o[None], len(D), 0)
    tri = big.ray.intersects_first(O, D)
    hit = tri >= 0
    by = {}
    for t in tri[hit]:
        by[owner[t]] = by.get(owner[t], 0) + 1
    out = dict(sensor=fs["name"], optical_centre=np.round(o, 1).tolist(), fov_deg=lid["fov_deg"], rays=int(len(D)),
               blocked_pct=round(100.0 * hit.mean(), 2), by_part={k: round(100.0 * v / len(D), 2) for k, v in sorted(by.items(), key=lambda kv: -kv[1])},
               tag="M on C / E placeholder", note="side bumper shells not included (duet/conquest/side_bumper/)")
    json.dump(out, open(os.path.join(HERE, "results/fs3_field.json"), "w"), indent=1)
    print(json.dumps(out))


if __name__ == "__main__":
    main()
