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
