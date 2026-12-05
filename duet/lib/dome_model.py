"""Crush-dome force models (domes thread, 2 Dec 2026). Units: mm, N, g, MPa. Every number here is E (estimate) until the
coupon test in DROP_TEST.md replaces it.

A dome is a spherical sector centred on its cage node: outer radius R, half-angle th (deg), seated on the node's PCTG seat of
radius r_s. A flat wall pushes it a depth w along any direction inside its cone (a sphere: the push passes through the node).

Concepts
  lattice  sector filled with TPU 95A gyroid of relative density rho, a solid skin t_skin (1 wall + top shells), printed crown
           up. Each bit of core under the contact disc crushes by its local depth: F(w) = int sigma(eps(r)) 2 pi r dr, with
           eps(r) = (w - r^2 / 2R) / (R - r_s). Foam law: linear to eps_y, plateau with mild hardening to eps_d, then
           densification. Rises roughly linearly with w (the contact disc grows), so energy ~ F_max w / 2.
  shell    hollow TPU 95A shell, wall t: Reissner's linear start k = 2.31 E t^2 / (R sqrt(1 - nu^2)), then Pogorelov's
           mirror buckling F = 1.93 E t^2.5 sqrt(w) / R (nu 0.45; research_mechanics.md). Thin-shell theory: R/t < 10 is
           outside it, so treat as +-50 %.
Material (research_materials.md): TPU 95A density 1.20 g/cm3; gyroid plateau 0.27 MPa at 20 % infill (PMC8540301, 0.24-0.30),
scaled as rho^2 (Gibson-Ashby, bending-dominated); densification eps_d = 1 - 1.4 rho; impact-rate factor RATE 1.5 on every
stress (estimate from +25-30 % per 150x rate; the coupon test calibrates). Modulus E 15 MPa at impact rate (Bambu TPU 95A TDS
9.2 MPa XY quasi-static; other 95A filaments 26-67 MPa).
"""
import numpy as np

RHO_TPU = 1.20e-3          # g/mm3
RATE = 1.5                 # impact / quasi-static stress ratio (E)
SIG20 = 0.27               # MPa, TPU 95A gyroid 20 % plateau, quasi-static (measured range 0.24-0.30)
E_IMPACT = 15.0            # MPa, TPU 95A at impact rate (E)
NU = 0.45
# foaming TPU (Spark 2 Dec, relayed: domes in foaming TPU). Printed hotter it foams: 0.55 g/cm3 and about 65A at 220 C and 57 %
# flow, unfoamed about 1.2 g/cm3 and 92A at 190 C (meas, CNC Kitchen; duet/research/print_materials.md). wall_rho is the
# printed wall's density in g/cm3: 1.20 is TPU 95A (every law below exactly as before). A foamed wall is softer: the lattice
# constant scales as (wall_rho / 1.2) ** 1.34, fitted so a fully printed 0.55 foam has the research's 0.5 MPa plateau (E,
# no measured crush data for printed foaming TPU exists); E at impact scales as (wall_rho / 1.2) ** 0.98 (7 MPa at 0.55, E).
WALL_SOLID = 1.20
N_PLATEAU, N_MOD = 1.34, 0.98


def rel(rho, wall_rho=WALL_SOLID):
    """the core's density relative to solid TPU: infill fraction x the wall's foam fraction"""
    return rho * wall_rho / WALL_SOLID


def sigma_pl(rho, rate=RATE, wall_rho=WALL_SOLID):
    """gyroid plateau stress (MPa)"""
    return rate * SIG20 * (wall_rho / WALL_SOLID) ** N_PLATEAU * (rel(rho, wall_rho) / 0.20) ** 2


def eps_d(rho, wall_rho=WALL_SOLID):
    return min(0.75, 1.0 - 1.4 * rel(rho, wall_rho))


def foam_stress(eps, rho, rate=RATE, wall_rho=WALL_SOLID):
    """lattice stress vs local strain: linear to 0.04, plateau rising 25 % to eps_d, then densification"""
    s, ed = sigma_pl(rho, rate, wall_rho), eps_d(rho, wall_rho)
    eps = np.asarray(eps, float)
    out = np.where(eps < 0.04, s * eps / 0.04, s * (1 + 0.25 * (eps - 0.04) / (ed - 0.04)))
    dens = s * 1.25 * np.exp(np.clip(8.0 * (eps - ed) / (1 - ed), 0, 50))
    return np.where(eps > ed, dens, out)


def sector_area(R, th):
    return 2 * np.pi * R ** 2 * (1 - np.cos(np.radians(th)))


def sector_volume(R, r_s, th):
    return 2.0 / 3.0 * np.pi * (1 - np.cos(np.radians(th))) * (R ** 3 - r_s ** 3)


def lattice(R, th, r_s, rho, t_skin=0.6, rate=RATE, n=400, wall_rho=WALL_SOLID):
    """(curve [(w, F)], mass g, info) for a gyroid-filled dome; the curve ends where the crown's core is 90 % crushed"""
    H = R - r_s
    w_end = 0.9 * H
    ws = np.linspace(0.0, w_end, 60)[1:]
    F = []
    for w in ws:
        a = np.sqrt(max(0.0, min(2 * R * w - w * w, (R * np.sin(np.radians(th))) ** 2)))
        r = np.linspace(0, a, n)
        eps = (w - r ** 2 / (2 * R)) / H
        sig = foam_stress(np.clip(eps, 0, 0.99), rho, rate, wall_rho)
        F.append(float(np.trapezoid(sig * 2 * np.pi * r, r)))
    rw = wall_rho * 1e-3
    m_core = rw * rho * sector_volume(R - t_skin, r_s, th)
    m_skin = rw * t_skin * sector_area(R, th)
    return list(zip(ws.tolist(), F)), m_core + m_skin, dict(core_g=m_core, skin_g=m_skin, H=H, sigma_pl=sigma_pl(rho, rate, wall_rho))


def shell(R, th, t, E=None, r_hub=8.0, win=0.0, wall_rho=WALL_SOLID):
    """(curve, mass) for a hollow shell: Reissner start, Pogorelov after; stroke until the crown meets the hub"""
    if E is None:
        E = E_IMPACT * (wall_rho / WALL_SOLID) ** N_MOD
    k = 2.31 * E * t ** 2 / (R * np.sqrt(1 - NU ** 2))
    c = 1.93 * E * t ** 2.5 / R
    w_end = min(2 * R * (1 - np.cos(np.radians(th))), R - r_hub - 2 * t)
    ws = np.linspace(0, w_end, 60)[1:]
    F = [(1 - win) * min(k * w, c * np.sqrt(w)) if k * w < c * np.sqrt(w) else (1 - win) * c * np.sqrt(w) for w in ws]
    m = wall_rho * 1e-3 * t * sector_area(R - t / 2, th) * (1 - win)
    return list(zip(ws.tolist(), F)), m


def energy(curve, F_cap=None):
    """J absorbed up to F_cap (or the curve's end)"""
    E, w0, f0 = 0.0, 0.0, 0.0
    for w, f in curve:
        if F_cap is not None and f > F_cap:
            if f > f0:
                w1 = w0 + (F_cap - f0) * (w - w0) / (f - f0); E += 0.5 * (f0 + F_cap) * (w1 - w0)
            break
        E += 0.5 * (f0 + f) * (w - w0); w0, f0 = w, f
    return E / 1000.0


def thin(curve, n=10):
    """a short curve for the frame model: n points, strictly rising"""
    c = np.array(curve)
    idx = np.unique(np.linspace(0, len(c) - 1, n).astype(int))
    out, last = [], 0.0
    for w, f in c[idx]:
        f = max(f, last + 0.5); out.append((round(float(w), 3), round(float(f), 2))); last = f
    return out


if __name__ == '__main__':
    print('Scout current (ri 7.5 ro 12.5, 30 % gyroid, 5 mm):')
    c, m, i = lattice(12.5, 60, 7.7, 0.30, t_skin=0.4)
    print('  mass %.2f g' % m, 'F at 1/2/3/4 mm', [round(f) for w, f in c if abs(w - round(w)) < 0.04][:5], 'E to end %.2f J' % energy(c))
    for nm, (R, t, th, win) in dict(T=(31, 2.4, 70, 0.5), B=(31, 3.0, 70, 0.3), K=(33, 2.4, 70, 0.0)).items():
        c, m = shell(R, th, t, win=win, r_hub=10.0)
        print(f'Overseer current shell {nm}: mass {m:.2f} g  F(10) {np.interp(10, *zip(*c)):.0f} N  F(end) {c[-1][1]:.0f} N at {c[-1][0]:.1f}  E {energy(c):.2f} J')
