"""The Conquest core: prop spacing, open and ducted (Spark 4 / 5 Dec). Every number E; sources in NOTES.md.

1. Open props side by side (tip gap / D from overlap to 0.5 D; square X, H, and X with alternate props staggered up for overlap).
   Per prop, the induced power factor kappa at equal thrust:
     overlap  the momentum shared-area model (Stepniewski, Leishman's tandem overlap): kappa_mom = sqrt(1 / (1 - sum m_j / 2)),
              m_j the share of the disc overlapped by neighbour j, scaled 0.65 (fits the coaxial end: 1.27 against Brazinskas
              et al. 2016's measured 22 to 27 % loss; the bare model gives 1.41)
     tips     + 3 % per neighbour at gap <= 0 (Brazinskas 2016: 3 % at d/D 0.95 to 1.0 with 0.05 D stagger), falling e-fold
              every 0.02 D of gap (Shukla & Komerath 2018: no noticeable change in figure of merit from 0.05 to 0.25 D at Re 80k)
   Thrust loss at equal power 1 - kappa^(-2/3); hover power change at equal thrust kappa - 1.
   Optimum: hover time against the gap with the size-driven mass (arms and the side bumpers' length) added.
2. Ducts round each prop (ring guard to a shrouded duct with lip and diffuser), tip clearance 1 to 5 mm, packed 2 x 2 with shared
   walls. Thrust at equal power against the open prop:
     G = 1 + ((2 sigma)^(1/3) - 1) e_lip e_tip e_depth e_pack - visc
   sigma the diffuser's exit / disc area (momentum theory, Pereira 2008 ch. 2); e_lip from Taylor 1958 and Parlett 1955 (in
   Pereira 2008: no lip falls below the open prop, best at 6 to 13 % Dt), calibrated so lip 9 %, diffuser 15 %, tip 1.5 % R gives
   the ideal sigma 1 gain (Hrishikeshavan et al. 2011 measured +40 % power loading there); e_tip 1 up to 1.2 % R (Pereira's
   guideline), then e-fold every 4 % R (Mort 1966: 0.3 to 2.0 % Dt cost 20 % of static thrust; Hubbard 1950 harsher); e_depth
   (h / 0.25 D)^0.5 below 0.25 D; e_pack: where a neighbour's wall is closer than two lip radii the lips cannot both be drawn,
   half the lip's benefit kept there (the inflow there comes from above and needs little turning, E); visc 1 % per 0.25 D of
   wetted depth (E). Duct mass: one PCTG skin at the 2.0 floor (inner wall, quarter-round lip, diffuser cone), no bands.

    python3 -m duet.conquest.core_b.aero  -> duet/conquest/core_b/results/aero.json
"""
import json, math, os
import numpy as np

from duet.tests import propulsion as PR

HERE = os.path.dirname(os.path.abspath(__file__))
D, R = 254.0, 127.0                       # 1045 prop (C)
RHO_PCTG = 1.21e-3                        # g / mm3 (duet/lib/materials.py)
WALL = 2.0                                # the print floor (Spark's rule)
SHARED = 4.0                              # two skins touching at a junction (geom.py, DEFAULT)
AUW_BASE = float(os.environ.get("CB_AUW_BASE", 1700.0))   # g, the core without ducts (E; design.py passes its own sum)
WASH_OPEN = 0.004                         # open props: only the arms in the wash (E, design.py's blockage)
TAB = PR.load_tables()["tables"]["x2216_880_1045"]
GAPS = [-0.25, -0.15, -0.10, -0.05, 0.0, 0.02, 0.05, 0.10, 0.15, 0.25, 0.35, 0.50]


def overlap_share(x):
    """share of one disc overlapped by another at centre distance x D"""
    if x >= 1.0:
        return 0.0
    return (2 / math.pi) * (math.acos(x) - x * math.sqrt(1 - x * x))


def kappa(neigh):
    """per-prop induced power factor from its neighbours' centre distances (in D)"""
    m = sum(overlap_share(x) for x in neigh)
    k = 1 + 0.65 * (math.sqrt(1.0 / max(1e-6, 1 - m / 2)) - 1)
    for x in neigh:
        g = x - 1.0
        k += 0.03 * (1.0 if g <= 0 else math.exp(-g / 0.02))
    return k


def hover(auw, cage=1.0, kap=1.0):
    """the V2 page's hover method (duet/tests/propulsion.py, X2216 880 / 1045, 4S 5200, avionics 24 W); kap scales motor power"""
    h = PR.hover(TAB, auw, 4, cage, 24.0, 14.8, 76.96, 0.8, 880)
    return 0.8 * 76.96 / (4 * h["W_per_motor"] * kap + 24.0) * 60.0


def open_table():
    rows = []
    for g in GAPS:
        x = 1.0 + g
        lays = ([("X staggered (alternate props 0.05 D up)", [x, x, x * math.sqrt(2)])] if g < 0 else
                [("X (square)", [x, x, x * math.sqrt(2)]), ("H (side pairs, 0.5 D fore-aft gap)", [x, 1.5, math.hypot(x, 1.5)])])
        for lay, neigh in lays:
            k = kappa(neigh)
            rows.append(dict(gap_D=g, gap_mm=round(g * D, 1), layout=lay, kappa=round(k, 4),
                             thrust_loss_pct=round(100 * (1 - k ** (-2 / 3)), 2), hover_power_pct=round(100 * (k - 1), 2),
                             span_mm=round(D * x + D, 1) if lay.startswith("X") else round(D * x + D, 1),
                             fore_aft_mm=round(D * x + D, 1) if lay.startswith("X") else round(2.5 * D, 1), tag="E"))
    return rows


def open_optimum():
    """hover against the gap, square X: interaction, plus size-driven mass (four 6 x 4 arms at 0.106 g/mm x 1.3 for sockets,
    and the two side bumpers' length, 0.6 g per mm of span each, E)"""
    out = []
    for g in np.round(np.arange(-0.10, 0.505, 0.01), 3):
        x = 1 + float(g)
        k = kappa([x, x, x * math.sqrt(2)])
        extra = 4 * 0.106 * 1.3 * (D * x / math.sqrt(2) - D / math.sqrt(2)) + 2 * 0.6 * (D * x - D)
        out.append(dict(gap_D=float(g), gap_mm=round(float(g) * D, 1), kappa=round(k, 4), extra_g=round(extra, 1),
                        hover_min=round(hover(AUW_BASE + extra, 1 / (1 - WASH_OPEN), k), 3)))
    best = max(out, key=lambda r: r["hover_min"])
    return out, best


# ---------------------------------------------------------------- ducts
DUCTS = [  # name, depth h, lip radius, diffuser length, diffuser half angle (mm, deg)
    ("ring guard", 15.0, 0.0, 0.0, 0.0),
    ("ring guard, rounded top", 15.0, 4.0, 0.0, 0.0),
    ("short duct", 38.0, 8.0, 0.0, 0.0),
    ("short duct, lip 0.06 D", 38.0, 15.0, 0.0, 0.0),
    ("mid duct", 64.0, 15.0, 20.0, 5.0),
    ("mid duct, lip 0.09 D", 64.0, 23.0, 20.0, 5.0),
    ("shrouded duct", 90.0, 23.0, 50.0, 7.0),
    ("long diffuser duct (Pereira's best shape)", 127.0, 33.0, 90.0, 10.0),
]
TIPS = [1.0, 1.5, 2.0, 3.0, 5.0]


def e_lip(rl):
    return float(np.interp(rl / D, [0.0, 0.0313, 0.0625, 0.09, 0.13], [-0.6, 0.0, 0.85, 1.0, 1.0]))


def e_tip(c):
    d = c / R
    return 1.0 if d <= 0.012 else math.exp(-(d - 0.012) / 0.04)


def lip_lost_share(Ri, rl, s, wall=WALL):
    """share of a duct's rim where a neighbour's outer wall (2 x 2 at centre spacing s) is closer than two lip radii"""
    if rl <= 0:
        return 0.0
    Ro = Ri + wall
    th = np.linspace(0, 2 * np.pi, 720, endpoint=False)
    P = np.c_[Ro * np.cos(th), Ro * np.sin(th)]
    lost = np.zeros(len(th), bool)
    for c in ((s, 0.0), (0.0, s), (s, s)):
        lost |= (np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) - Ro) < 2 * rl
    return float(lost.mean())


def duct_mass(Ri, h, rl, Ld, th):
    inner = 2 * math.pi * Ri * (h - Ld)
    lip = (math.pi / 2) * rl * 2 * math.pi * (Ri + rl * (1 - 2 / math.pi))
    Re = Ri + Ld * math.tan(math.radians(th))
    cone = math.pi * (Ri + Re) * math.hypot(Ld, Re - Ri) if Ld > 0 else 0.0
    return (inner + lip + cone) * WALL * RHO_PCTG                          # no bands (geom.py BAND): the lip stiffens


def duct_G(h, rl, Ld, th, c, s):
    sig = (1 + 2 * Ld * math.tan(math.radians(th)) / D) ** 2
    Gi = (2 * sig) ** (1 / 3)
    ed = min(1.0, (h / D) / 0.25) ** 0.5
    phi = lip_lost_share(R + c, rl, s)
    el = e_lip(rl) * (1 - phi) + 0.5 * e_lip(rl) * phi
    visc = 0.01 * (h / D) / 0.25
    return 1 + (Gi - 1) * el * e_tip(c) * ed - visc, dict(sigma=round(sig, 3), lip_lost_share=round(phi, 3))


def ring_hardpoint(h, rl, F=711.0, Ri=129.0):
    """711 N into the duct ring alone (no carbon behind it): in-plane ring moment 0.318 F R (Roark: a thin ring under two
    opposed radial loads), section the skin's radial wall plus the lip's radial depth, PCTG 35.9 MPa"""
    M = 0.318 * F * Ri
    t_rad = WALL + rl
    Z = (h * WALL ** 2 + 2.0 * t_rad ** 2) / 6.0
    return round(M / Z / 35.9, 2)


def duct_table(base=AUW_BASE):
    rows = []
    for name, h, rl, Ld, th in DUCTS:
        for c in TIPS:
            s = 2 * (R + c) + SHARED
            G, extra = duct_G(h, rl, Ld, th, c, s)
            m = duct_mass(R + c, h, rl, Ld, th)
            auw = base + 4 * m
            rows.append(dict(duct=name, depth_mm=h, lip_r_mm=rl, diffuser_mm=Ld, diffuser_deg=th, tip_mm=c,
                             tip_pct_R=round(100 * c / R, 2), spacing_mm=round(s, 1), tip_to_tip_mm=round(s - D, 1),
                             thrust_at_equal_power=round(G, 3), thrust_change_pct=round(100 * (G - 1), 1),
                             hover_power_change_pct=round(100 * (G ** -1.5 - 1), 1),
                             mass_per_duct_g=round(m, 1), ducts_g=round(4 * m, 1), auw_g=round(auw, 1),
                             hover_min=round(hover(auw, 1.0 / G), 2), ring_alone_711N_index=ring_hardpoint(h, rl), tag="E", **extra))
    ref = dict(name="open props, 0.05 D gap, no duct", auw_g=base, hover_min=round(hover(base, 1 / (1 - WASH_OPEN), kappa([1.05, 1.05, 1.05 * 2 ** 0.5])), 2))
    return rows, ref


PICK = ("short duct, lip 0.06 D", 38.0, 15.0, 0.0, 0.0)        # DEFAULT (NOTES.md); TIP 2.0


def duct_spacing(base=AUW_BASE, c=2.0):
    """how close the picked duct can sit: extra gap between the ducts' outer walls 0 (shared wall) to 45 mm; the lip comes
    back as the walls part, the side bumpers grow 0.6 g per mm of span each and the junction ties 4 x 0.106 x 1.3 g/mm (E)"""
    name, h, rl, Ld, th = PICK
    out = []
    for e in [0, 2, 5, 10, 15, 20, 30, 45]:
        s = 2 * (R + c) + SHARED + e
        G, extra = duct_G(h, rl, Ld, th, c, s)
        m = duct_mass(R + c, h, rl, Ld, th)
        add = 2 * 0.6 * e + 4 * 0.106 * 1.3 * e
        out.append(dict(extra_gap_mm=e, spacing_mm=round(s, 1), tip_to_tip_mm=round(s - D, 1), thrust_at_equal_power=round(G, 3),
                        lip_lost_share=extra["lip_lost_share"], auw_g=round(base + 4 * m + add, 1),
                        hover_min=round(hover(base + 4 * m + add, 1.0 / G), 3)))
    return out


def tolerance_stack():
    """the radial tip clearance a printed duct needs (E)"""
    items = [("prop length tolerance (half of +-0.5 tip to tip)", 0.25),
             ("prop blade in-plane bend at full thrust", 0.2),
             ("motor shaft and bell runout", 0.05),
             ("printed duct roundness (quarters glued on the junctions)", 0.4),
             ("motor seat to duct centre (two printed parts, screwed)", 0.3),
             ("duct and mount flex at full thrust (frame model)", 0.2),
             ("thermal (PCTG 70e-6 / K over 130 mm, 30 K)", 0.27)]
    return dict(items=[dict(what=k, mm=v) for k, v in items], rss_mm=round(math.sqrt(sum(v * v for _, v in items)), 2),
                worst_sum_mm=round(sum(v for _, v in items), 2), pick_mm=2.0,
                note="2.0 DEFAULT (1.6 % R): over the worst-case sum; 1.5 (1.2 % R, Pereira's line) needs trued props and a centring jig")


def main():
    out = dict(tags="every number E; D 254, R 127 (C)", auw_base_g=AUW_BASE)
    out["open"] = open_table()
    curve, best = open_optimum()
    out["open_optimum"] = dict(curve=curve, best=best)
    out["ducts"], out["open_reference"] = duct_table()
    out["tolerance"] = tolerance_stack()
    out["duct_spacing"] = duct_spacing()
    for r in out["duct_spacing"]:
        print("duct spacing", r)
    json.dump(out, open(os.path.join(HERE, "results/aero.json"), "w"), indent=1)
    for r in out["open"]:
        print(f"{r['layout'][:24]:24s} gap {r['gap_D']:+.2f} D ({r['gap_mm']:+6.1f})  loss {r['thrust_loss_pct']:5.2f} %  P {r['hover_power_pct']:+5.2f} %")
    print("open optimum:", best)
    for r in out["ducts"]:
        if r["tip_mm"] in (1.5, 2.0, 3.0):
            print(f"{r['duct'][:30]:30s} tip {r['tip_mm']}  G {r['thrust_at_equal_power']:.3f}  m {r['mass_per_duct_g']:5.1f} g  "
                  f"hover {r['hover_min']:.2f}  lost {r['lip_lost_share']}  ring {r['ring_alone_711N_index']}")
    print("open ref", out["open_reference"], out["tolerance"]["worst_sum_mm"])


if __name__ == "__main__":
    main()
