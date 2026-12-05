"""Gyroid-filled TPU 95A crush domes (the domes study, 2 Dec: noxen/duet/domes/README.md): the printable shape as a solid, its
PCTG seat on the node, its mass and its crush law for the frame model. dome_model.py and domegeo.py are that study's files."""
import numpy as np
import manifold3d as mf
from duet.lib import dome_model as DM, domegeo as DG

FOOT = DG.FOOT


def skin(walls):
    """solid skin (mm) the mass counts: one wall plus top shells 0.45, two walls 0.85 (the study's numbers)"""
    return 0.85 if walls >= 2 else 0.45


def shape(R, th, r_s):
    return DG.shape(R, th, r_s)


def mass(R, th, r_s, rho, walls=1, wall_rho=DM.WALL_SOLID):
    """grams; wall_rho the printed TPU's density (1.20 TPU 95A or unfoamed, down to 0.55 for foaming TPU fully foamed)"""
    return float(DG.mass(R, th, r_s, rho, skin=skin(walls), wall_rho=wall_rho))


def law(R, th, r_s, rho, n=12, wall_rho=DM.WALL_SOLID):
    """[(mm, N), ...] at impact rate, the last point the stop (the frame model's CurveLaw)"""
    return [list(p) for p in DM.thin(DG.law(R, th, r_s, rho, wall_rho=wall_rho), n)]


def foam_equivalent(R, th, r_s, rho0, walls=1, walls_rho=(1.20, 1.0, 0.85, 0.70, 0.55)):
    """the same dome printed from foaming TPU at each foaming setting (printed wall density), with the gyroid infill that keeps
    the TPU 95A dome's plateau force (so the frame model sees the same crush law up to densification): [dict(wall_rho, rho,
    mass_g, eps_d)] (E: the foamed-wall law is fitted to one estimate, duet/lib/dome_model.py)"""
    out = []
    for wr in walls_rho:
        rho = rho0 * (DM.WALL_SOLID / wr) ** (DM.N_PLATEAU / 2.0 + 1.0)
        if rho > 1.0:
            out.append(dict(wall_rho=wr, rho=None, mass_g=None, eps_d=None)); continue
        out.append(dict(wall_rho=wr, rho=round(rho, 3), mass_g=round(mass(R, th, r_s, rho, walls, wall_rho=wr), 2),
                        eps_d=round(DM.eps_d(rho, wr), 3)))
    return out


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
