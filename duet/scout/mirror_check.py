"""Left-right mirror check of a drone-frame mesh (Hard rule: perfect left-right mirror symmetry of nodes and cage).

  python3 duet/scout/mirror_check.py <mesh.stl> [--samples 20000]        # drone frame: the mirror plane is y = 0

Reads the mesh's surface distance to its own y-mirror: max, p95 and mean over surface samples (M), and the y offset of its
volume centroid. A centre-line part passes at max <= 0.5 mm (DEFAULT, pass 4).
"""
import sys, json, argparse
import numpy as np
import trimesh


def mirror_offset(t, n=20000, seed=0):
    m = t.copy()
    m.apply_transform(np.diag([1.0, -1.0, 1.0, 1.0]))
    m.invert()                                   # the mirror flips the winding back
    pts, _ = trimesh.sample.sample_surface_even(t, n, seed=seed) if hasattr(trimesh.sample, "sample_surface_even") else \
        trimesh.sample.sample_surface(t, n)
    pq = trimesh.proximity.ProximityQuery(m)
    _, d, _ = pq.on_surface(pts)
    pts2, _ = trimesh.sample.sample_surface(m, n)
    _, d2, _ = trimesh.proximity.ProximityQuery(t).on_surface(pts2)
    d = np.r_[d, d2]
    return dict(max_mm=round(float(d.max()), 3), p95_mm=round(float(np.percentile(d, 95)), 3), mean_mm=round(float(d.mean()), 3),
                cg_y_mm=round(float(t.center_mass[1]), 3), vol_mm3=round(float(t.volume), 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mesh")
    ap.add_argument("--samples", type=int, default=20000)
    a = ap.parse_args()
    t = trimesh.load(a.mesh, force="mesh")
    print(json.dumps(dict(mesh=a.mesh, **mirror_offset(t, a.samples))))


if __name__ == "__main__":
    main()
