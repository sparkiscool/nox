"""Spring candidates for the sprung cage sections (Spark 5 Dec, "bouncy armor").

Writes duet/research/springs_candidates.json and duet/research/springs_energy.png.
Method and sources: duet/research/springs.md. Run: python3 duet/research/springs_calc.py
Units: MPa, GPa, g/cm3, J, g, mm. Energy per gram u in J/g.
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
G0 = 9.81

# Landing target (Spark, DEFAULT): 30 cm drop, any tilt to 30 deg. Masses M (duet/results/*_duet*.json T4).
V = math.sqrt(2 * G0 * 0.30)  # 2.43 m/s
DRONES = {"scout": 768.6, "overseer": 2346.9}
# One-point first hit at 30 deg tilt: m_eff / m from both V2 frame models (F, springs.md 2):
# Scout median 0.24, max 0.46; Overseer median 0.24, max 0.37. Design share per section 0.5 (E).
TILT_SHARE = 0.5
# Separate side sections (Spark 5 Dec): a sideways hit at the 1.5 m/s speed cap; a hit through the CG puts all of
# 0.5 m v^2 into one section (C), so each side section is sized for the whole of it.
V_SIDE = 1.5


def wahl(c):
    return (4 * c - 1) / (4 * c - 4) + 0.615 / c


# Helical geometry efficiency: 1/Kw^2 at index C, times active / total coils.
C_REF, NA_REF = 8.0, 8.0
ETA_HELIX = 1 / wahl(C_REF) ** 2 * NA_REF / (NA_REF + 2)

# Each candidate: how u is computed, its numbers and tags. kind:
#  torsion  u = tau^2 / (4 G rho) * eta        (helical spring wire, torsion bar)
#  bending  u = E eps^2 / (k rho)  or sigma^2 / (k E rho)   (k = geometry factor)
#  strain   u = 0.5 sigma eps / rho (elastomer, secant)
#  measured u given directly
C = []


def add(**kw):
    C.append(kw)


# --- metal coils (helical compression, C 8, Na 8, squared and ground) ---
add(id="mw_helix", name="Music wire helical coil", family="metal coil", type="helical compression",
    material="music wire ASTM A228, d 0.5-1.5 mm", kind="torsion", G=81.7, E=203.4, rho=7.85,
    uts=2211.0, uts_rule="Sut = 2211 / d^0.145 MPa (d mm, P Shigley)", frac_static=0.45, frac_fat=0.36,
    frac_note="static 45 % of Sut unpreset (P), 60-70 % preset; 1e5 cycles 36 % unpeened, 42 % peened (P)",
    eta=ETA_HELIX, buy="Lee Spring LC series, Century, McMaster 9657K / 1986K stock", printable=False,
    zeta="0.001-0.005 (E): needs a damper", tags="G E rho Sut fractions P; eta C")
add(id="crsi_helix", name="Chrome-silicon helical coil", family="metal coil", type="helical compression",
    material="Cr-Si ASTM A401, d >= 1.6 mm", kind="torsion", G=77.2, E=203.4, rho=7.85,
    uts=1876.0, uts_rule="Sut = 1974 / d^0.108 MPa (P Shigley); 1876 at d 1.6", frac_static=0.50,
    frac_fat=0.42, frac_note="static 50 % (P, hardened and tempered); 1e5 42 % unpeened (P for A230/A232, E for A401)",
    eta=ETA_HELIX, buy="stock only from d 1.6 mm (Lee LC-CS, Century)", printable=False,
    zeta="0.001-0.005 (E)", tags="P except A401 fatigue row E")
add(id="ph177_helix", name="17-7 PH helical coil", family="metal coil", type="helical compression",
    material="17-7 PH CH900, d 0.5-1.5 mm", kind="torsion", G=75.8, E=203.4, rho=7.81,
    uts=2000.0, uts_rule="230-343 ksi = 1586-2365 MPa (P Lee); 2000 mid (E)", frac_static=0.45,
    frac_fat=0.36, frac_note="austenitic stainless 35 % static unpreset (P); 17-7 taken as music wire 45 % (E); 1e5 36 % (P, 302 row)",
    eta=ETA_HELIX, buy="Lee Spring LC-S (17-7 on request), McMaster stainless", printable=False,
    zeta="0.001-0.005 (E)", tags="G P (Lee 11.0 Mpsi); Sut mid E")
add(id="ss302_helix", name="302 stainless helical coil", family="metal coil", type="helical compression",
    material="302 / 304 ASTM A313, d 1 mm", kind="torsion", G=69.0, E=193.0, rho=7.92,
    uts=1867.0, uts_rule="Sut = 1867 / d^0.146 MPa (P Shigley)", frac_static=0.35, frac_fat=0.36,
    frac_note="static 35 % unpreset (P); 1e5 36 % (P); static governs", eta=ETA_HELIX,
    buy="Lee Spring LC-S, McMaster", printable=False, zeta="0.001-0.005 (E)", tags="P")
add(id="tibc_helix", name="Titanium beta-C helical coil", family="metal coil", type="helical compression",
    material="Ti-3Al-8V-6Cr-4Mo-4Zr aged", kind="torsion", G=40.0, E=103.0, rho=4.82,
    uts=1380.0, uts_rule="aged 1241-1620 MPa, production springs 1241-1379 (P Boyer 1984)",
    frac_static=0.50, frac_fat=0.40,
    frac_note="springs ran 1e6 cycles at 818 MPa max, R 0.53 (P); R 0 at 1e5 taken 40 % (E); static 50 % (E)",
    eta=ETA_HELIX, buy="custom only (no stock small Ti springs found); about 10-30 x steel cost (E)",
    printable=False, zeta="0.001-0.005 (E)", tags="Sut P; G E (< 41.4 P for Ti-13-11-3); rho E")
add(id="ti64_helix", name="Ti-6Al-4V helical coil", family="metal coil", type="helical compression",
    material="Ti-6Al-4V STA", kind="torsion", G=44.0, E=114.0, rho=4.43, uts=1100.0,
    uts_rule="STA about 1100 MPa (E)", frac_static=0.40, frac_fat=0.30,
    frac_note="not a spring alloy: lower strength than beta-C (E)", eta=ETA_HELIX, buy="custom",
    printable=False, zeta="0.001-0.005 (E)", tags="E")
add(id="mw_conical", name="Music wire conical coil", family="metal coil", type="conical compression",
    material="music wire A228", kind="torsion", G=81.7, E=203.4, rho=7.85, uts=2211.0,
    uts_rule="as music wire", frac_static=0.45, frac_fat=0.36, frac_note="as music wire",
    eta=ETA_HELIX * 0.75, buy="Lee Spring LCC conical series, Century", printable=False,
    zeta="0.001-0.005 (E)", tags="geometry factor 0.75 of cylindrical (E: big coils carry the peak stress); solid height about 1-2 d (telescoping)")
add(id="wave_177", name="Crest-to-crest wave spring", family="metal coil", type="wave (flat wire)",
    material="17-7 PH flat wire", kind="bending", k=18.0, E=203.4, rho=7.81, sigma_static=1400.0,
    sigma_fat=950.0, eta_extra=0.9,
    frac_note="bending of flat wire between crests (1/18); sigma 0.7 / 0.5 of a 2000 MPa flat wire (E)",
    buy="Smalley C / SSB crest-to-crest stock", printable=False, zeta="0.005-0.02 (E, crest rubbing)",
    tags="E; P only that it works in bending and is shorter than a coil for the same load (ASME 2016)")
add(id="belleville", name="Belleville disc stack", family="metal coil", type="disc spring stack",
    material="51CrV4 (DIN 2093)", kind="bending", k=12.0, E=206.0, rho=7.85, sigma_static=1400.0,
    sigma_fat=1000.0, eta_extra=1.0, frac_note="geometry factor 1/12 (E); a few tenths of a mm per disc",
    buy="Schnorr, Lee Spring, McMaster disc springs", printable=False, zeta="0.02-0.1 stacked in parallel (E, friction)",
    tags="E")
# --- composites ---
add(id="cf_rod_euler", name="3 mm carbon rod, Euler (post-buckled)", family="composite", type="buckled column, pinned ends",
    material="pultruded UD carbon 3.0 mm (the cage rod)", kind="bending", k=16.0, E=130.0, rho=1.55,
    eps_static=0.010, eps_fat=0.0075,
    frac_note="strain 1.0 % static, 0.75 % for 1e4-1e5 (E: 0.55 x 1.3-1.5 % failure, the CFRP sustained-plus-cyclic limit, research rule 16); geometry 1/16 for a sine bow (C)",
    buy="already stocked (DragonPlate 3 mm rod, 11.4 g/m)", printable=False,
    zeta="0.005-0.02 (E); flat force plateau, so less rebound per stroke",
    tags="E 130 P (research rule 13); geometry C; Klaptocz 2013 measured 1.5 J in a 0.9 g rod at 1.8 % (P)")
add(id="cf_rod_cant", name="3 mm carbon rod, cantilever / bow", family="composite", type="bending leaf, round",
    material="pultruded UD carbon 3.0 mm", kind="bending", k=24.0, E=130.0, rho=1.55, eps_static=0.010,
    eps_fat=0.0075, frac_note="tip-loaded cantilever or centre-loaded bow, round section 1/24 (C)",
    buy="already stocked", printable=False, zeta="0.005-0.02 (E)", tags="as above")
add(id="cf_strip_taper", name="Carbon strip leaf, tapered", family="composite", type="bending leaf, rectangular, tapered width",
    material="pultruded UD carbon strip (e.g. 1 x 6 mm)", kind="bending", k=9.0, E=120.0, rho=1.55,
    eps_static=0.010, eps_fat=0.0075,
    frac_note="ideal constant-stress leaf 1/6, uniform strip 1/18; 1/9 taken for a printed-clamp taper (E)",
    buy="pultruded carbon strip, RC and kite suppliers (DragonPlate, Rock West, Easy Composites) (E)",
    printable=False, zeta="0.005-0.02; 0.05-0.15 if two leaves rub (E)", tags="E")
add(id="gf_rod_cant", name="Glass rod, cantilever / bow", family="composite", type="bending leaf, round",
    material="pultruded UD E-glass rod 3 mm", kind="bending", k=24.0, E=40.0, rho=2.0, eps_static=0.018,
    eps_fat=0.012, frac_note="glass loses about 10 % of strength a decade in fatigue (E); 1.2 % for 1e5 (E)",
    buy="fibreglass rod, kite and tent-pole stock", printable=False, zeta="0.01-0.02 (E)", tags="E")
add(id="gfrp_helix", name="Composite helical coil (GFRP / CFRP)", family="composite", type="helical compression",
    material="glass or carbon / epoxy, +-45 wrap", kind="measured", u_static=None, u_fat=None,
    ratio_to="crsi_helix", ratio=1.69,
    frac_note="Audi / Sogefi GFRP coil 1.6 kg vs 2.7 kg steel for the same spring (P 2014): 1.69 x the steel coil per gram",
    buy="not sold in drone sizes; hand-wound only", printable=False, zeta="0.01-0.03 (E)",
    tags="ratio P (car spring); applied to the Cr-Si row E")
# --- printed ---
add(id="petg_flex", name="Printed PCTG / PETG flexure", family="printed rigid", type="serpentine or leaf flexure",
    material="PCTG / PETG, 2.0 mm walls", kind="bending", k=18.0, E=1.8, rho=1.23, sigma_static=25.0,
    sigma_fat=20.0, frac_note="flat PETG 1e5 cycles at 58 % of UTS (P), less across layers; creep cap 10 MPa sustained (rule 8)",
    buy="print", printable=True, zeta="0.02-0.04 (E)", tags="E from P")
add(id="petg_helix", name="Printed PCTG / PETG helical coil", family="printed rigid", type="helical compression",
    material="PCTG / PETG, wire >= 2.0 mm", kind="torsion", G=0.65, E=1.8, rho=1.23, uts=44.0,
    uts_rule="44 MPa XY (P rule 2)", frac_static=0.33, frac_fat=0.27,
    frac_note="shear allowable about 0.58 x tensile allowable (E); layer seams run across the wire (E)",
    eta=ETA_HELIX, buy="print", printable=True, zeta="0.02-0.04 (E)", tags="E")
add(id="tpu_block", name="TPU 95A block in compression", family="elastomer", type="compression pad / column",
    material="printed TPU 95A, solid", kind="strain", E_MPa=40.0, rho=1.21, eps_static=0.30, eps_fat=0.20,
    frac_note="E 26-67 MPa, 40 used (research rule 34); linear to about 30 % (P); 20 % for long life (E)",
    buy="print (allowed: feet, skids, strips)", printable=True, zeta="0.05-0.11 (E: 30-50 % loss a cycle)",
    tags="E from P")
add(id="tpu_strap", name="TPU 95A strap in tension", family="elastomer", type="tension band",
    material="printed TPU 95A, lines along the strap", kind="strain_sigma", sigma_static=8.6, eps_static=0.55,
    sigma_fat=6.0, eps_fat=0.25, rho=1.22,
    frac_note="yield 8.6 MPa at 55 % (P Ultimaker TPU 95A); 25 % strain at about 6 MPa for long life (E)",
    buy="print (a 'strip')", printable=True, zeta="0.05-0.11 (E)", tags="E from P")
add(id="tpu_honeycomb", name="TPU 95A honeycomb (today's bumper)", family="elastomer", type="cellular crusher",
    material="printed TPU 95A honeycomb", kind="measured", u_static=0.91, u_fat=0.60,
    frac_note="0.91 J/g, recovers after 3 cycles (P Bustihan 2025, quasi-static); 0.6 for repeat use (E)",
    buy="print (today's feet)", printable=True, zeta="0.1-0.2 (E: high hysteresis at densification)",
    tags="P / E")
add(id="latex_band", name="Natural rubber / latex band", family="elastomer", type="tension band",
    material="natural rubber (latex tube, bungee, rubber motor strip)", kind="measured", u_static=3.0, u_fat=1.0,
    frac_note="rubber motor strip 12.3 J/g near break (P, Model Aviation 2017); 3 J/g at about 300 % (E); 1 J/g at 150-200 % for 1e4-1e5 cycles (E); bungee gear cords replaced at 5 years (P AC 43.13-1B)",
    buy="latex tubing, bungee cord, rubber motor strip", printable=False,
    zeta="0.03-0.1 (E)", tags="E from P")
add(id="sorbothane", name="Sorbothane pad (damper, not a spring)", family="elastomer", type="viscoelastic pad",
    material="Sorbothane 50-70 Shore 00", kind="measured", u_static=0.15, u_fat=0.1,
    frac_note="absorbs up to 94.7 % of shock energy (P); stores little (E)", buy="Sorbothane sheet",
    printable=False, zeta="about 0.4 (E from the 94.7 % P)", tags="E")


def u_of(c, which):
    k = c["kind"]
    if k == "torsion":
        tau = c["uts"] * (c["frac_static"] if which == "static" else c["frac_fat"])
        return (tau * 1e6) ** 2 / (4 * c["G"] * 1e9 * c["rho"] * 1e3) * c["eta"] / 1000.0
    if k == "bending":
        if "eps_static" in c:
            eps = c["eps_static"] if which == "static" else c["eps_fat"]
            return c["E"] * 1e9 * eps ** 2 / (c["k"] * c["rho"] * 1e3) / 1000.0
        s = c["sigma_static"] if which == "static" else c["sigma_fat"]
        return (s * 1e6) ** 2 / (c["k"] * c["E"] * 1e9 * c["rho"] * 1e3) * c.get("eta_extra", 1.0) / 1000.0
    if k == "strain":
        eps = c["eps_static"] if which == "static" else c["eps_fat"]
        return 0.5 * c["E_MPa"] * 1e6 * eps ** 2 / (c["rho"] * 1e3) / 1000.0
    if k == "strain_sigma":
        s, e = (c["sigma_static"], c["eps_static"]) if which == "static" else (c["sigma_fat"], c["eps_fat"])
        return 0.5 * s * 1e6 * e / (c["rho"] * 1e3) / 1000.0
    if k == "measured":
        if c.get("ratio_to"):
            ref = next(x for x in C if x["id"] == c["ratio_to"])
            return u_of(ref, which) * c["ratio"]
        return c["u_static"] if which == "static" else c["u_fat"]
    raise ValueError(k)


def geometry_examples(cases, x=15.0):
    """Sizing rules for the non-coil shortlist and one example per drone and case at travel x (fatigue values)."""
    out = {}
    d, Er, eps, c3 = 3.0, 130e3, 0.0075, 1.5        # rod: mm, MPa
    I = math.pi * d ** 4 / 64
    ex = {}
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            L = math.sqrt(3 * c3 * x / eps)
            F = eps * Er * I / (L * c3)
            e_rod = 0.5 * F * x / 1000
            n = ev / e_rod
            ex[dn][cn] = dict(L_mm=round(L, 1), F_per_rod_N=round(F, 1), J_per_rod=round(e_rod, 3), rods=round(n, 2),
                              rod_g=round(n * L * 0.0113, 2), peak_N=round(n * F, 1))
    out["cf_rod_cant"] = dict(rule="tip-loaded cantilever, 3 mm rod: L = sqrt(3 c x / eps), F = eps E I / (L c), J per rod = F x / 2; rods = E / J per rod (c 1.5 mm, eps 0.75 %, E 130 GPa)", example=ex)
    ex = {}
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            L = (x * math.pi ** 2 * d ** 2 / eps ** 2) ** (1 / 3)
            cc = x / L
            EI = Er * I
            P = math.pi ** 2 * EI / L ** 2
            e_rod = EI * cc / L * (math.pi ** 2 + 0.5 * 8.09 * cc) / 1000
            n = ev / e_rod
            ex[dn][cn] = dict(L_mm=round(L, 1), plateau_N_per_rod=round(P, 1), J_per_rod=round(e_rod, 3), rods=round(n, 2),
                              rod_g=round(n * L * 0.0113, 2), plateau_N=round(n * P, 1))
    out["cf_rod_euler"] = dict(rule="pinned-pinned buckled rod (Klaptocz 2013): end travel x = c L, eps = pi d sqrt(c) / L, so L = (x pi^2 d^2 / eps^2)^(1/3); plateau P = pi^2 E I / L^2; J per rod = (E I c / L)(pi^2 + 4.05 c); ends must rotate", example=ex)
    ex = {}
    t, Es, epss = 1.0, 120e3, 0.0075
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            L = math.sqrt(x * t / epss)
            sig = Es * epss
            # constant-stress triangle: U = sig^2 V / (6 E), V = b0 t L / 2 -> b0 for energy ev
            b0 = ev * 1000 * 6 * Es / sig ** 2 / (t * L / 2)
            F = sig * b0 * t ** 2 / (6 * L)
            ex[dn][cn] = dict(t_mm=t, L_mm=round(L, 1), root_width_mm=round(b0, 1), peak_N=round(F, 1),
                              leaf_g_ideal=round(b0 * t * L / 2 * 1.55e-3, 2))
    out["cf_strip_taper"] = dict(rule="constant-stress cantilever leaf (triangle in plan), thickness t: L = sqrt(x t / eps), root width b0 = 6 E U / (sigma^2 t L / 2), F = sigma b0 t^2 / (6 L); a real clamp and tip pad lose about a third (1/9 used in u)", example=ex)
    ex = {}
    Et, et = 40.0, 0.20
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            h = x / et
            A = 2 * ev * 1000 / (Et * et ** 2 * h)
            ex[dn][cn] = dict(height_mm=round(h, 1), area_mm2=round(A, 1), side_mm=round(math.sqrt(A), 1),
                              mass_g=round(A * h * 1.21e-3, 2), peak_N=round(Et * et * A, 1))
    out["tpu_block"] = dict(rule="solid TPU 95A column: h = x / eps (eps 0.20), A = 2 U / (E eps^2 h), E 40 MPa; slender columns buckle above h / side about 3, so use a stack of short pads with rigid washers or a tube guide", example=ex)
    ex = {}
    sf, ef = 6.0, 0.25
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            L = x / ef
            A = 2 * ev * 1000 / (sf * ef * L)
            ex[dn][cn] = dict(length_mm=round(L, 1), area_mm2=round(A, 1), as_2mm_thick_width_mm=round(A / 2.0, 1),
                              mass_g=round(A * L * 1.22e-3, 2), peak_N=round(sf * A, 1))
    out["tpu_strap"] = dict(rule="TPU 95A strap stretched by the stroke: L = x / eps (eps 0.25), A = 2 U / (sigma eps L), sigma 6 MPa; needs a lever, a wrap round a pin or a hanging layout so landing pulls it", example=ex)
    ex = {}
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            ex[dn][cn] = dict(band_g=round(ev / 1.0, 2), length_mm_at_150pct=round(x / 1.5, 1))
    ex = {}
    sp, crush, eta_c = 1.5, 0.5, 0.7
    for dn, cs in cases.items():
        ex[dn] = {}
        for cn, ev in cs.items():
            h = x / crush
            A = ev * 1000 / (sp * x * eta_c)
            ex[dn][cn] = dict(pad_height_mm=round(h, 1), area_mm2=round(A, 1), side_mm=round(math.sqrt(A), 1),
                              mass_g_at_0p6Jg=round(ev / 0.6, 2), plateau_N=round(sp * A, 1))
    out["tpu_honeycomb"] = dict(rule="TPU 95A honeycomb pad: height h = x / 0.5 (crush to half, short of densification, E), plateau about 1.5 MPa (cage research rule 21), area A = U / (sigma_p x 0.7) (0.7 = fill of the force curve, E); hardens at the end of stroke, so it is progressive", example=ex)
    out["latex_band"] = dict(rule="rubber band in tension at 150-200 % strain: mass = U / 1.0 J/g (E), length = x / 1.5; force curve rises, set by the band count", example=ex)
    return out


def helix_best(E_j, x_mm, c):
    """Lightest set of n identical helical springs in parallel (n 1-4, index C 5-12, Na >= 3) storing E_j over x_mm."""
    best = None
    for n in (1, 2, 3, 4):
        for C in range(5, 13):
            s = helix_design(E_j / n, x_mm, c, C=float(C))
            if s["Na"] < 3:
                continue
            tot = n * s["mass_g"]
            if best is None or tot < best["total_mass_g"]:
                best = dict(s, n_parallel=n, C=C, total_mass_g=round(tot, 2),
                            total_rate_N_per_mm=round(n * s["rate_N_per_mm"], 2))
    return best


def helix_design(E_j, x_mm, c, C=8.0, which="fat"):
    """Smallest helical spring storing E_j over travel x_mm at the allowable stress (linear rate).
    Returns d, D, Na, rate, peak force, solid and free length, mass. Music-wire Sut from its rule."""
    F = 2 * E_j * 1000 / x_mm                       # N
    frac = c["frac_fat"] if which == "fat" else c["frac_static"]
    kw = wahl(C)
    d = 1.0
    for _ in range(30):                              # Sut depends on d for the drawn wires
        sut = c["uts"]
        if c["id"].startswith("mw"):
            sut = 2211.0 / d ** 0.145
        elif c["id"] == "crsi_helix":
            sut = 1974.0 / d ** 0.108
        elif c["id"] == "ss302_helix":
            sut = 1867.0 / d ** 0.146
        tau = frac * sut
        d = math.sqrt(kw * 8 * F * C / (math.pi * tau))
    D = C * d
    Na = c["G"] * 1000 * d * x_mm / (8 * F * C ** 3)
    Nt = Na + 2
    solid = Nt * d
    free = solid + x_mm * 1.15
    mass = c["rho"] / 1000 * math.pi ** 2 * d ** 2 * D * Nt / 4
    return dict(d_mm=round(d, 2), D_mm=round(D, 1), Na=round(Na, 1), rate_N_per_mm=round(F / x_mm, 2),
                peak_N=round(F, 1), solid_mm=round(solid, 1), free_mm=round(free, 1), mass_g=round(mass, 2),
                free_over_D=round(free / D, 1))


def main():
    e_tot = {k: 0.5 * m / 1000 * V ** 2 for k, m in DRONES.items()}
    cases = {}
    for k in DRONES:
        cases[k] = {"flat_over_8": e_tot[k] / 8, "flat_over_3": e_tot[k] / 3, "tilt_first_hit": TILT_SHARE * e_tot[k],
                    "side_hit_1p5": 0.5 * DRONES[k] / 1000 * V_SIDE ** 2}
    rows = []
    for c in C:
        us = u_of(c, "static")
        uf = min(u_of(c, "fat"), us)   # a fatigue value never beats the one-off limit
        r = {kk: vv for kk, vv in c.items() if kk not in ("kind",)}
        r["u_static_J_per_g"] = round(us, 3)
        r["u_fatigue_J_per_g"] = round(uf, 3)
        r["spring_mass_g"] = {d: {cn: round(ev / uf, 1) for cn, ev in cases[d].items()} for d in DRONES}
        r["per_drone_g_4x_tilt"] = {d: round(4 * cases[d]["tilt_first_hit"] / uf, 1) for d in DRONES}
        rows.append(r)
    rows.sort(key=lambda r: -r["u_fatigue_J_per_g"])

    shortlist = ["tpu_strap", "tpu_honeycomb", "latex_band", "cf_strip_taper", "cf_rod_euler", "cf_rod_cant", "tibc_helix", "mw_helix"]
    geo = geometry_examples(cases)
    for r in rows:
        if r["id"] in geo:
            r["geometry_rule"] = geo[r["id"]]["rule"]
            r["example_x15"] = geo[r["id"]]["example"]
    travel = [5, 10, 15, 20]
    rates = {d: {cn: {str(x): {"rate_N_per_mm": round(2 * ev * 1000 / x ** 2, 2), "peak_N": round(2 * ev * 1000 / x, 1)}
                      for x in travel} for cn, ev in cases[d].items()} for d in DRONES}
    designs = {}
    for cid in ("mw_helix", "ph177_helix", "tibc_helix"):
        c = next(x for x in C if x["id"] == cid)
        designs[cid] = {d: {cn: {str(x): helix_best(ev, x, c) for x in (10, 15, 20)} for cn, ev in cases[d].items()}
                        for d in DRONES}
    catalog = []
    # Lee Spring stock parts (P: their product pages, 5 Dec 2026); mass and energies C from the listed geometry.
    for pn, mat, od, d, free, solid, nt, na, rate, fsolid, rho, sut, frac in [
            ("LC 038C 05 M", "music wire", 6.10, 0.965, 14.3, 7.75, 7.93, 5.93, 11.21, 71.17, 7.85, 2211 / 0.965 ** 0.145, 0.36),
            ("LC 042D 18 M", "music wire", 7.62, 1.067, 57.15, 25.27, 22.91, 20.91, 2.277, 72.51, 7.85, 2211 / 1.067 ** 0.145, 0.36),
            ("LC 063G 01 S", "stainless A313", 12.19, 1.60, 12.7, 7.65, 4.61, 2.61, 18.23, 107.46, 7.92, 1867 / 1.6 ** 0.146, 0.36)]:
        D = od - d
        mass = rho / 1000 * math.pi ** 2 * d ** 2 * D * nt / 4
        e_solid = 0.5 * fsolid * (free - solid) / 1000
        kw = wahl(D / d)
        tau_solid = kw * 8 * fsolid * D / (math.pi * d ** 3)
        e_fat = e_solid * min(1.0, frac * sut / tau_solid) ** 2
        catalog.append(dict(part=pn, material=mat, od_mm=od, wire_mm=d, free_mm=free, solid_mm=solid, rate_N_per_mm=rate,
                            load_at_solid_N=fsolid, travel_to_solid_mm=round(free - solid, 2), mass_g_C=round(mass, 2),
                            energy_to_solid_J_C=round(e_solid, 3), tau_at_solid_over_Sut=round(tau_solid / sut, 2),
                            energy_1e5_J_C=round(e_fat, 3), J_per_g_to_solid=round(e_solid / mass, 3),
                            J_per_g_1e5=round(e_fat / mass, 3), price_1_usd=8.31 if pn != "LC 038C 05 M" else 8.04,
                            source="leespring.com product page (P)"))
    out = {
        "what":"Spring candidates for the sprung cage sections (bouncy armor); method and sources in springs.md",
        "units": "J, g, mm, N, MPa, GPa, g/cm3",
        "landing": {"drop_m": 0.30, "v_m_s": round(V, 3), "tilt_deg_max": 30, "tag": "Spark DEFAULT",
                    "mass_g": DRONES, "mass_tag": "M (duet/results scout_duet.json, overseer_duet_topo.json T4)",
                    "E_total_J": {k: round(v, 3) for k, v in e_tot.items()},
                    "E_extra_note": "a spring that strokes x also takes m g x: +5 % at 15 mm (C)",
                    "section_energy_J": {d: {cn: round(v, 3) for cn, v in cases[d].items()} for d in DRONES},
                    "side_hit_note": "side_hit_1p5: a sideways hit at the 1.5 m/s cap through the CG, all of 0.5 m v^2 into one side section (C)",
                    "tilt_share_note": "first one-point hit at 30 deg carries m_eff/m: Scout median 0.24 max 0.46, Overseer median 0.24 max 0.37 (F, V2 frames); 0.5 of E taken per section (E) also covers the slap's second hit"},
        "rates_linear": rates,
        "rate_rule": "linear spring: k = 2 E / x^2, peak F = 2 E / x; mass = E / u_fatigue",
        "helix_rule": {"F": "2 E / x", "d": "sqrt(Kw 8 F C / (pi tau_allow))", "D": "C d", "Na": "G d x / (8 F C^3)",
                       "solid": "(Na + 2) d", "free": "solid + 1.15 x", "mass": "rho pi^2 d^2 D (Na + 2) / 4",
                       "Kw": "(4C - 1)/(4C - 4) + 0.615/C", "buckling": "stable unguided if free / D < 5.26 (fixed ends) (P Shigley); else a guide pin"},
        "helix_designs_fatigue_1e5": designs,
        "catalog_examples": catalog,
        "damping_target": {"zeta": [0.2, 0.4], "rebound_hop_cm_from_30cm": {"0.1": 16.0, "0.2": 8.3, "0.3": 4.2, "0.4": 1.9},
                           "rule": "e = exp(-zeta pi / sqrt(1 - zeta^2)); hop = e^2 x 30 cm (C, thrust ignored)"},
        "shortlist": shortlist,
        "candidates": rows,
    }
    with open(os.path.join(HERE, "springs_candidates.json"), "w") as f:
        json.dump(out, f, indent=1)
    draw(rows, shortlist)
    for r in rows:
        print("%-40s %-14s static %.3f  fat %.3f  scout tilt %6.1f g  overseer tilt %6.1f g" % (
            r["name"], r["family"], r["u_static_J_per_g"], r["u_fatigue_J_per_g"],
            r["spring_mass_g"]["scout"]["tilt_first_hit"], r["spring_mass_g"]["overseer"]["tilt_first_hit"]))
    print(json.dumps({k: {cn: round(v, 3) for cn, v in cases[k].items()} for k in cases}))
    for cid, dd in designs.items():
        for dn in DRONES:
            for cn in ("flat_over_8", "tilt_first_hit"):
                print(cid, dn, cn, "x15", dd[dn][cn]["15"])
    for cat in catalog:
        print(cat)


def draw(rows, shortlist):
    from PIL import Image, ImageDraw, ImageFont
    fam_col = {"elastomer": (214, 96, 77), "composite": (44, 123, 182), "metal coil": (110, 110, 120),
               "printed rigid": (230, 171, 2)}
    W, rowh, left, top = 1500, 34, 470, 110
    H = top + rowh * len(rows) + 90
    im = Image.new("RGB", (W, H), "white")
    dr = ImageDraw.Draw(im)
    fdir = "/usr/share/fonts/truetype/dejavu/"
    f = ImageFont.truetype(fdir + "DejaVuSans.ttf", 18)
    fb = ImageFont.truetype(fdir + "DejaVuSans-Bold.ttf", 24)
    fs = ImageFont.truetype(fdir + "DejaVuSans.ttf", 15)
    dr.text((30, 25), "Energy each spring stores per gram (J/g): solid bar 1e5 landings, light bar one-off limit",
            font=fb, fill=(20, 20, 20))
    umax = 3.0
    plot_w = W - left - 60
    sx = lambda u: left + min(u, umax) / umax * plot_w
    for t in [0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0]:
        x = sx(t)
        dr.line([(x, top - 8), (x, top + rowh * len(rows))], fill=(225, 225, 225))
        dr.text((x - 12, top + rowh * len(rows) + 8), "%.1f" % t, font=fs, fill=(90, 90, 90))
    dr.text((left + plot_w // 2 - 40, top + rowh * len(rows) + 32), "J per gram of spring", font=fs, fill=(90, 90, 90))
    for i, r in enumerate(rows):
        y = top + i * rowh
        col = fam_col[r["family"]]
        light = tuple(int(c + (255 - c) * 0.6) for c in col)
        us, uf = r["u_static_J_per_g"], r["u_fatigue_J_per_g"]
        dr.rectangle([sx(0), y + 6, sx(us), y + rowh - 6], fill=light)
        dr.rectangle([sx(0), y + 6, sx(uf), y + rowh - 6], fill=col)
        label = r["name"] + ("  *" if r["id"] in shortlist else "")
        dr.text((30, y + 7), label, font=f, fill=(30, 30, 30))
        dr.text((sx(us) + 8, y + 8), "%.2f" % uf, font=fs, fill=(60, 60, 60))
    lx, ly = 30, 70
    for name, col in fam_col.items():
        dr.rectangle([lx, ly + 3, lx + 16, ly + 19], fill=col)
        dr.text((lx + 22, ly), name, font=fs, fill=(40, 40, 40))
        lx += 170
    dr.text((lx + 20, ly), "* shortlist", font=fs, fill=(40, 40, 40))
    im.save(os.path.join(HERE, "springs_energy.png"))


if __name__ == "__main__":
    main()
