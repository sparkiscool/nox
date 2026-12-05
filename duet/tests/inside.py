"""T10 sensors inside the cage (Spark 3 Dec: "i want the cameras to be within the cage so during a collision its not the first
thing that hits same thing with the lidar i want it to be as inside the cage as possible without props getting in the scan").

For each sensor part: how far its outermost point sits inside the convex hull of the cage (every role "cage" part: nodes, rods,
domes). A flat wall coming from any direction meets the hull first, so a sensor whose every point is d mm inside the hull is
reached only after the cage gives d mm (d >= 3: cage first, the repo's DEFAULT margin). Negative d: the sensor pokes out of the
hull by that much and is first contact from some direction. Also: the hull's outline seen from above, from the side and from the front, and each
sensor's centre, for the page's drawing. M (meshes as posed in the assembly).

usage: python3 duet/tests/inside.py <assembly.json> '<["sensor part", ...]>' [out.json]
"""
import json, os, sys
import numpy as np, trimesh
from scipy.spatial import ConvexHull

AP = os.path.abspath(sys.argv[1])
ROOT = AP[:AP.rindex("/duet/")]               # the repo (or worktree) the assembly lives in
A = json.load(open(AP))
names = json.loads(sys.argv[2])
out = sys.argv[3] if len(sys.argv) > 3 else None


def mesh(p):
    f = p.get("mesh")
    if not f or isinstance(p.get("pose"), dict):                    # a primitive part or a named pose: the shared loader
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import mesh_common as mc
        cwd = os.getcwd(); os.chdir(ROOT)
        try:
            return mc.load_mesh(p)
        except Exception:
            return None
        finally:
            os.chdir(cwd)
    if not os.path.exists(f) and "/duet/" in f:                     # meshes recorded with another worktree's path
        f = ROOT + f[f.rindex("/duet/"):]
    m = trimesh.load(f, force="mesh")
    if p.get("pose"):
        m.apply_transform(np.asarray(p["pose"], float))
    return m


parts = {p["name"]: p for p in A["parts"]}
cage = [m for m in (mesh(p) for p in A["parts"] if p.get("role") == "cage") if m is not None]
pts = np.vstack([m.vertices for m in cage])
hull = trimesh.Trimesh(pts).convex_hull


def outline(ix, iy):
    h = ConvexHull(hull.vertices[:, [ix, iy]])
    return [[round(float(hull.vertices[i, ix]), 1), round(float(hull.vertices[i, iy]), 1)] for i in h.vertices]


res = dict(hull=dict(top=outline(0, 1), side=outline(0, 2), front=outline(1, 2), volume_L=round(hull.volume / 1e6, 3)), sensors={})
for n in names:
    p = parts.get(n)
    m = mesh(p) if p else None
    if m is None:
        res["sensors"][n] = None
        continue
    v = m.vertices
    d = trimesh.proximity.signed_distance(hull, v)                  # + inside, - outside
    i = int(np.argmin(d))
    c = m.centroid
    res["sensors"][n] = dict(depth_mm=round(float(d[i]), 2), outermost=[round(float(x), 1) for x in v[i]],
                             centre=[round(float(x), 1) for x in c], cage_first=bool(d[i] >= 3.0),
                             outside_share=round(float((d < 0).mean()), 3))
txt = json.dumps(res, indent=1)
if out:
    open(out, "w").write(txt)
for n, s in res["sensors"].items():
    print(n, "missing" if s is None else f'{s["depth_mm"]:+.1f} mm inside the cage hull ({"cage first" if s["cage_first"] else "FIRST CONTACT"})')
