"""Surface quality of a built part: bump height on its free (generated) skin, one number per mesh (lower = smoother).

    python -m topo.surface_quality --part parts/<name> part.stl [more.stl ...]

The mesh is low-passed twice with Taubin's filter (no shrink): 3 passes drop the triangle facet noise, 60 more also
iron out lumps a few mm across. Each vertex's bump is how far the first sits off the second along the normal; the
score is the area-weighted RMS in micrometres. Given the part, the surface within 1.5 mm + h/2 of a drawn body, a cut
or the envelope is left out (flat on purpose), so only the surface the engine shaped counts.
"""
import sys
import numpy as np
import trimesh
from scipy import ndimage as ndi


def lumpiness(mesh, part=None, passes=60, pre=3, edge_mm=1.5, lump_um=20.0):
    """bump height on the free generated surface, in micrometres RMS (lower = smoother).

    The mesh is low-passed twice with Taubin's lambda|mu filter (no shrink): `pre` passes drop the facet noise of the
    triangles, `passes` passes also iron out lumps a few mm across. The bump height of each vertex is how far the first
    sits off the second along the normal. Only the free surface counts: vertices more than edge_mm + h/2 from the
    drawn interfaces, the cuts and the envelope (those are flat on purpose). Checked on the L-bracket against renders:
    it ranks dimpled > smooth the same way the eye does, where a mean-curvature version did not."""
    import trimesh
    m = mesh
    v = np.asarray(m.vertices)
    keep = np.ones(len(v), bool)
    if part is not None:
        fixed = (part.solid | part.void).reshape(part.shape)
        d = ndi.distance_transform_edt(~fixed) * part.h
        idx = np.clip(np.floor((v - np.asarray(part.origin)) / part.h).astype(int), 0, np.array(part.shape) - 1)
        keep = d[idx[:, 0], idx[:, 1], idx[:, 2]] > edge_mm + 0.5 * part.h
    fine = m.copy()
    trimesh.smoothing.filter_taubin(fine, lamb=0.5, nu=0.53, iterations=pre)
    coarse = fine.copy()
    trimesh.smoothing.filter_taubin(coarse, lamb=0.5, nu=0.53, iterations=passes)
    bump = np.einsum("ij,ij->i", np.asarray(fine.vertices) - np.asarray(coarse.vertices), np.asarray(coarse.vertex_normals))
    A = np.zeros(len(v))
    np.add.at(A, np.asarray(m.faces).ravel(), np.repeat(np.asarray(m.area_faces) / 3.0, 3))
    w = A * keep
    w = w / w.sum()
    return dict(lumpiness=round(float(1000 * np.sqrt((w * bump ** 2).sum())), 1),
                lumpy_pct=round(float(100 * w[np.abs(bump) * 1000 > lump_um].sum()), 2), area_mm2=round(float((A * keep).sum())))


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("meshes", nargs="+")
    ap.add_argument("--part", help="part folder: leave its drawn interfaces and cuts out")
    a = ap.parse_args()
    part = None
    if a.part:
        import topo.run as R
        spec = R.load_part_dir(a.part)
        part = spec["setup"](spec["h"])
    for fn in a.meshes:
        print(fn, lumpiness(trimesh.load(fn, force="mesh"), part), flush=True)
