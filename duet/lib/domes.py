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


def mass(R, th, r_s, rho, walls=1):
    return float(DG.mass(R, th, r_s, rho, skin=skin(walls)))


def law(R, th, r_s, rho, n=12):
    """[(mm, N), ...] at impact rate, the last point the stop (the frame model's CurveLaw)"""
    return [list(p) for p in DM.thin(DG.law(R, th, r_s, rho), n)]


def solid(R, th, r_s, seg=72):
    """the dome in its own frame (axis +z, node centre at the origin): crown up, 45 deg chamfer to a 2 mm foot ring, 45 deg
    cone pocket over the node's boss"""
    p, _ = DG.profile(R, th, r_s)
    prof = [(float(x), float(z)) for x, z in p]                 # (rho, z): crown on the axis, round to the foot, pocket apex
    prof = [(max(x, 0.0), z) for x, z in prof]
    return mf.Manifold.revolve(mf.CrossSection([prof[::-1]]), seg, 360.0)


def seat(th, r_s, t=1.6, seg=72):
    """the PCTG seat in the dome's frame: the 45 deg cone boss the pocket sits on, from the node centre out, plus the flat
    ring under the dome's foot (t thick). The bores are cut after (the node builder cuts every socket)"""
    s = DG.shape(1.0e3, th, r_s)                                 # zb, xb, apex depend on th and r_s only
    zb, xb, ap = s["zb"], s["xb"], s["apex"]
    xf = xb + FOOT
    prof = [(0.0, 0.0), (xf, 0.0), (xf, zb), (xb, zb), (0.0, ap)]
    if zb - t > 0.5:
        prof = [(0.0, 0.0), (xb, 0.0), (xb, zb - t), (xf, zb - t), (xf, zb), (xb, zb), (0.0, ap)]
    cs = mf.CrossSection([prof])
    if cs.area() < 0 or mf.Manifold.revolve(cs, 8, 360.0).volume() <= 0:
        cs = mf.CrossSection([prof[::-1]])
    return mf.Manifold.revolve(cs, seg, 360.0)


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
