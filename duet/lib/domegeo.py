"""printable dome (crown up, no supports): sphere R centred on the node, underside a 45 deg chamfer down to a 2 mm flat foot
ring round the pocket, node pocket a 45 deg cone over a matching PCTG cone boss. Profile (rho, z) revolved about the axis."""
import numpy as np
from duet.lib import dome_model as DM
FOOT = 2.0

def profile(R, th, r_s, foot=FOOT, n=40):
    t = np.radians(th); zb = r_s * np.cos(t); xb = r_s * np.sin(t); ap = zb + xb
    xf = xb + foot                                            # foot outer edge; chamfer rises 45 deg outward from it
    s = (-(xf + zb) + np.sqrt((xf + zb) ** 2 - 2 * (xf * xf + zb * zb - R * R))) / 2
    cx, cz = xf + s, zb + s                                   # where the chamfer meets the sphere
    phi = np.arctan2(cx, cz)
    sph = [(R * np.sin(a), R * np.cos(a)) for a in np.linspace(0, phi, n)]
    pts = sph + [(xf, zb), (xb, zb), (0.0, ap)]
    return np.array(pts), dict(zb=zb, xb=xb, apex=ap, cover_deg=float(np.degrees(phi)), H_axial=R - ap)

def revolve_VA(p):
    """volume and surface area of a closed (rho, z) polygon revolved about z (Pappus); the axis edge adds no area"""
    V = A = 0.0
    q = np.vstack([p, p[:1]])
    for (r0, z0), (r1, z1) in zip(q[:-1], q[1:]):
        V += np.pi * (r0 * r0 + r0 * r1 + r1 * r1) * (z0 - z1) / 3      # signed frustum slices
        if r0 > 1e-9 or r1 > 1e-9:
            A += np.pi * (r0 + r1) * np.hypot(r1 - r0, z1 - z0)
    return abs(V), A

def shape(R, th, r_s):
    p, info = profile(R, th, r_s); V, A = revolve_VA(p); info.update(V=V, A=A); return info

def mass(R, th, r_s, rho, skin=0.85, wall_rho=DM.WALL_SOLID):
    s = shape(R, th, r_s); v_skin = s['A'] * skin
    return wall_rho * 1e-3 * (v_skin + rho * (s['V'] - v_skin))

def law(R, th, r_s, rho, rate=DM.RATE, wall_rho=DM.WALL_SOLID):
    """gyroid crush law with the pocket radius half way between the sphere r_s and the cone apex (E)"""
    s = shape(R, th, r_s); r_eff = 0.5 * (r_s + s['apex'])
    c, _, _ = DM.lattice(R, min(th, s['cover_deg']), r_eff, rho, rate=rate, wall_rho=wall_rho)
    return c

if __name__ == '__main__':
    for nm, (R, th, rs) in dict(scoutR15=(15, 60, 7.7), scoutR17=(17.5, 60, 7.7), scoutR20=(20, 60, 7.7), ovR28=(28, 70, 12), ovR31=(31, 70, 12), ovR35=(35, 70, 12)).items():
        s = shape(R, th, rs)
        print(nm, {k: round(float(v), 1) for k, v in s.items()}, 'mass 12/16/20/25 %:', [round(float(mass(R, th, rs, r)), 2) for r in (0.12, 0.16, 0.2, 0.25)],
              '| sector model 20 %:', round(DM.lattice(R, th, rs, 0.2, t_skin=0.85)[1], 2))
