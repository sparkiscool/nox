"""Scout-local dome geometry: solid, seat, inner_shells, profile_points, as duet/lib/domes.py had them at c48079d (the
materials commit 55ccf4f dropped them from the lib, which this worker does not edit). Mass and law stay in duet/lib/domes.py."""
import numpy as np
import manifold3d as mf
from duet.lib import domegeo as DG

FOOT = DG.FOOT


def solid(R, th, r_s, seg=72):
    """the dome in its own frame (axis +z, node centre at the origin): crown up, 45 deg chamfer to a 2 mm foot ring, 45 deg
    cone pocket over the node's boss"""
    p, _ = DG.profile(R, th, r_s)
    prof = [(float(x), float(z)) for x, z in p]                 # (rho, z): crown on the axis, round to the foot, pocket apex
    prof = [(max(x, 0.0), z) for x, z in prof]
    return mf.Manifold.revolve(mf.CrossSection([prof[::-1]]), seg, 360.0)


def seat(th, r_s, t=2.2, seg=72, root="cone"):
    """the PCTG seat in the dome's frame: the 45 deg cone boss the pocket sits on, plus the flat ring under the dome's foot
    (t thick, >= 2.0 so no wall is under the 2.0 minimum), on a 45 deg cone root that runs into the node's hub (no flat disc
    at the node centre: its underside met the socket collars edge-on and left sealed slivers, 2 Dec). The bores are cut after
    (the node builder cuts every socket)"""
    s = DG.shape(1.0e3, th, r_s)                                 # zb, xb, apex depend on th and r_s only
    zb, xb, ap = s["zb"], s["xb"], s["apex"]
    xf = xb + FOOT
    zr = max(zb - t, 0.5)
    xr = xb if zr < zb - 0.5 else xf
    if root == "sphere":                                        # a sphere about the node centre: every socket collar leaves it
        bot = [(xr * np.sin(a), -xr * np.cos(a)) for a in np.linspace(0.0, np.pi / 2, 13)]    # square on, so none grazes it
    else:
        bot = [(0.0, -xr), (xr, 0.0)]
    prof = bot + [(xb, zr), (xf, zr), (xf, zb), (xb, zb), (0.0, ap)]
    if xr == xf:                                                # a thin seat: the ring is the whole boss height
        prof = bot + [(xf, zb), (xb, zb), (0.0, ap)]
    cs = mf.CrossSection([prof])
    if cs.area() < 0 or mf.Manifold.revolve(cs, 8, 360.0).volume() <= 0:
        cs = mf.CrossSection([prof[::-1]])
    return mf.Manifold.revolve(cs, seg, 360.0)


def inner_shells(m, where=False, min_mm3=0.01):
    """volumes (mm3) of a solid's sealed inward-facing shells (the gate's inner_shells rule): slivers where two surfaces graze.
    Shells under min_mm3 are a boolean's folded zero-volume faces, which the part writer drops (design._drop_null_shells)"""
    import io, trimesh
    from duet.lib import geom as G
    t = trimesh.load(io.BytesIO(G.to_trimesh(m).export(file_type="stl")), file_type="stl", force="mesh")   # as the file is read
    out = [(round(float(-b.volume), 3), np.round(b.centroid, 2).tolist()) for b in t.split(only_watertight=False) if b.is_watertight and -b.volume >= min_mm3]
    return out if where else [v for v, _ in out]


def profile_points(R, th, r_s, n_phi=24):
    """points round the dome's underside (foot ring and chamfer), dome frame: for the clearance check against socket collars"""
    p, _ = DG.profile(R, th, r_s)
    under = [p[-3], p[-2]]                                          # chamfer top end is p[-4]: chamfer from p[-3] (foot outer) up
    chamfer = [p[-4] * (1 - a) + p[-3] * a for a in np.linspace(0, 1, 6)]
    pts2 = np.array(list(under) + chamfer + [p[-1]])
    out = []
    for x, z in pts2:
        for ph in np.linspace(0, 2 * np.pi, n_phi, endpoint=False):
            out.append((x * np.cos(ph), x * np.sin(ph), z))
    return np.array(out)


def sealed_voids(m, pitch=0.25, min_mm3=0.5):
    """the solid gate's sealed-void rule on a solid (the read-only repo's tools/solid_check.py, as the Duet tests run it):
    inside by ray parity along z on cell centres at the gate's pitch, holes filled, face connectivity; returns each void of
    min_mm3 or more as (mm3, centre). A pocket the outside reaches only through a crack under a cell fails there although the
    mesh is one closed shell (3 Dec: a sunk seat's ring under two socket necks, node B1)"""
    import io, trimesh
    from scipy import ndimage as ndi
    from duet.lib import geom as G
    t = trimesh.load(io.BytesIO(G.to_trimesh(m).export(file_type="stl")), file_type="stl", force="mesh")   # as the file is read
    lo = t.bounds[0] - 2 * pitch; hi = t.bounds[1] + 2 * pitch
    shape = tuple(int(np.ceil((hi[k] - lo[k]) / pitch)) for k in range(3))
    xs, ys, zs = (lo[k] + (np.arange(shape[k]) + 0.5) * pitch for k in range(3))
    XX, YY = np.meshgrid(xs, ys, indexing="ij")
    org = np.stack([XX.ravel(), YY.ravel(), np.full(XX.size, zs[0] - 5.0)], 1)
    V = np.zeros((len(org), len(zs)), bool)
    for c0 in range(0, len(org), 20000):
        o = org[c0:c0 + 20000]
        loc, ray, _ = t.ray.intersects_location(o, np.tile([0, 0, 1.0], (len(o), 1)), multiple_hits=True)
        if not len(ray):
            continue
        order = np.argsort(ray, kind="stable"); ray = ray[order] + c0; z = loc[order][:, 2]
        st = np.r_[0, np.where(np.diff(ray))[0] + 1, len(ray)]
        for a, b in zip(st[:-1], st[1:]):
            zz = np.sort(z[a:b]); zz = zz[np.r_[True, np.diff(zz) > 1e-6]]
            for p_, q_ in zip(zz[0::2], zz[1::2]):
                V[ray[a], (zs > p_) & (zs < q_)] = True
    V = V.reshape(shape)
    sv = ndi.binary_fill_holes(V) & ~V
    lab, n = ndi.label(sv, ndi.generate_binary_structure(3, 1))
    if not n:
        return []
    vol = np.bincount(lab.ravel())[1:] * pitch ** 3
    return [(round(float(vol[k]), 2), np.round(lo + (np.array(ndi.center_of_mass(lab == k + 1)) + 0.5) * pitch, 1).tolist())
            for k in np.where(vol >= min_mm3)[0]]
