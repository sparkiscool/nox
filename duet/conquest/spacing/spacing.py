"""The Conquest's open 1045 props: how far apart (Spark 5 Dec: no prop rings, space the props out instead).

Recalibrates core_b/aero.py's tip interaction term against published hover tests (NOTES.md, sources S1 to S8) and finds
the tip to tip gap where the interaction loss is under 1 % of thrust at equal power, for four props in a square (X) and
in an H. Every result number is E (a fitted model on published points); geometry C; published points P, converted E.

Model (per prop, thrust lost at equal power, summed over neighbours):
    l(g) = A exp(-g / lam),  g = that neighbour's tip to tip gap in D
  - A, lam fitted on the published points, each converted to "per neighbour, equal power" (POINTS below).
  - A fixed-rpm thrust drop a becomes an equal-power loss l = 1 - (1 - a)(1 - r a)^(-2/3), r = 0.38 the torque drop per
    unit thrust drop (S4, Comunian et al. 2026: CT -4.77 %, CQ -1.8 % averaged over J); a quad result is split over its two
    adjacent neighbours.
  - lam: Lee et al. 2021 (S3) give the quad's wake tilt 10.8 deg at s/R 0.13 and 4.3 deg at s/R 0.66; loss going as the
    tilt or as 1 - cos(tilt) brackets lam between 0.14 D and 0.29 D; central 0.20 D.
  - Bands: low / central / high = lam 0.14 / 0.20 / 0.29 D, each with the weighted log-mean A of the points (the decay
    length sets the 1 % gap; the points' own scatter is reported apart, point_scatter).
Hover: core_b/aero.py's method (duet/tests/propulsion.py, X2216 880 / 1045, 4S 5200), power at equal thrust
(1 - l)^(-3/2), size-driven mass as aero.py (four 6 x 4 arms 0.106 g/mm x 1.3, two side bumpers 0.6 g per mm of length).

    nice -n 15 python3 -m duet.conquest.spacing.spacing  -> duet/conquest/spacing/spacing.json, pics/spacing.png
"""
import json, math, os
import numpy as np

from duet.tests import propulsion as PR

HERE = os.path.dirname(os.path.abspath(__file__))
D = 254.0                                   # 1045 prop (C)
R_TQ = 1.8 / 4.77                           # S4: torque drop per unit thrust drop (E for hover)
AUW_BASE = float(os.environ.get("SP_AUW_BASE", 1700.0))   # g, the core without ducts at gap 0 (aero.py's base, E)
WASH_OPEN = 0.004                           # aero.py: arms in the wash (E)
TAB = PR.load_tables()["tables"]["x2216_880_1045"]
TARGET = 1.0                                # % thrust at equal power (the coordinator's "negligible")


def eq_loss(a_fixed_rpm):
    """fixed-rpm thrust drop (fraction) -> thrust lost at equal power (fraction)"""
    return 1 - (1 - a_fixed_rpm) * (1 - R_TQ * a_fixed_rpm) ** (-2 / 3)


# published points: (key, label, tip gap / D, what was measured, per-neighbour equal-power loss %, weight in the fit)
def points():
    P = []
    P.append(("S1", "Zhou 2017 pair", 0.05, "fixed rpm thrust drop < 2 % (pair, D 240)", 100 * eq_loss(0.02), 1.0))
    P.append(("S3a", "Lee 2021 pair", 0.065, "fixed rpm thrust drop > 4 % (pair, D 76, Re 34-54k)", 100 * eq_loss(0.04), 1.0))
    P.append(("S3b", "Lee 2021 quad", 0.065, "fixed rpm thrust drop > 8 % (quad), split over 2 neighbours", 100 * eq_loss(0.08) / 2, 1.0))
    P.append(("S4", "Comunian 2026 pair", 10.0 / 300.0, "hover thrust drop ~8 % (pair, D 300); efficiency ~4 %", 100 * eq_loss(0.08), 1.0))
    gap_ph = 350.0 / math.sqrt(2) - 239.0   # Phantom 2: 350 wheelbase (E, maker's figure) and 239 props (S5)
    P.append(("S5a", "Intaratep 2016 pair", gap_ph / 239.0, "thrust -5.8 % vs a scaled single rotor (Phantom II)", 100 * eq_loss(0.058), 0.5))
    P.append(("S5b", "Intaratep 2016 quad", gap_ph / 239.0, "thrust -7.3 % (4 rotors), split over 2", 100 * eq_loss(0.073) / 2, 0.5))
    # S2 Brazinskas 2016: ~3 % system efficiency (power) loss at d/D ~ 1 (gap 0, 0.05 D stagger): thrust at equal power
    P.append(("S2", "Brazinskas 2016", 0.0, "~3 % power loss at d/D 1 (tandem, 0.05 D stagger, 16 in)", 100 * (1 - 1.03 ** (-2 / 3)), 1.0))
    return [dict(key=k, label=l, gap_D=round(g, 4), gap_mm_at_1045=round(g * D, 1), measured=m, per_neighbour_eq_pct=round(v, 2),
                 weight=w, tag="P converted E") for k, l, g, m, v, w in P]


def fit(pts):
    out = {}
    lnA = [math.log(p["per_neighbour_eq_pct"]) + p["gap_D"] / 0.20 for p in pts]
    w = [p["weight"] for p in pts]
    out["central"] = dict(lam_D=0.20, A_pct=round(math.exp(np.average(lnA, weights=w)), 3))
    for k, lam in (("low", 0.14), ("high", 0.29)):
        lnA = [math.log(p["per_neighbour_eq_pct"]) + p["gap_D"] / lam for p in pts]
        out[k] = dict(lam_D=lam, A_pct=round(math.exp(np.average(lnA, weights=w)), 3))
    return out


def scatter(pts):
    a = [p["per_neighbour_eq_pct"] * math.exp(p["gap_D"] / 0.20) for p in pts]
    return dict(A_min_pct=round(min(a), 2), A_max_pct=round(max(a), 2),
                note="the points' own spread round the central fit: about a factor 2 either way on the loss at a small gap")


def l_one(g, band):
    return band["A_pct"] * math.exp(-max(g, 0.0) / band["lam_D"])


def loss_rect(gx, gy, band):
    """per-prop loss (%) for four props on a rectangle: fore-aft gap gx, side gap gy (in D); neighbours add"""
    gd = math.hypot(1 + gx, 1 + gy) - 1
    return l_one(gx, band) + l_one(gy, band) + l_one(gd, band)


def aero_py_loss(g):
    """core_b/aero.py's X square term, for comparison (thrust loss at equal power, %)"""
    from duet.conquest.core_b import aero
    x = 1 + g
    k = aero.kappa([x, x, x * math.sqrt(2)])
    return 100 * (1 - k ** (-2 / 3))


def extra_mass(gx, gy):
    """size-driven mass over gap 0 (aero.py's estimate): arms grow with the half diagonal, the two side bumpers with the
    fore-aft length (E)"""
    d_half_diag = (math.hypot(D * (1 + gx), D * (1 + gy)) - math.hypot(D, D)) / 2
    return 4 * 0.106 * 1.3 * d_half_diag + 2 * 0.6 * (D * gx)


def hover(auw, loss_pct):
    kap = (1 - loss_pct / 100) ** -1.5
    h = PR.hover(TAB, auw, 4, 1 / (1 - WASH_OPEN), 24.0, 14.8, 76.96, 0.8, 880)
    return 0.8 * 76.96 / (4 * h["W_per_motor"] * kap + 24.0) * 60.0


def gap_for(target, band, kind):
    """smallest gap (D) where the per-prop loss <= target: kind X (square) or H (side gap g, fore-aft gap 0.5 D)"""
    for g in np.arange(0.0, 1.5001, 0.0005):
        l = loss_rect(g, g, band) if kind == "X" else loss_rect(0.5, g, band)
        if l <= target:
            return float(g)
    return None


def rect_search(band, target=TARGET):
    """every rectangle (fore-aft gap gx, side gap gy) meeting the target: the smallest-area and the smallest-span ones"""
    best_area = best_span = None
    for gx in np.arange(0.0, 1.2001, 0.005):
        for gy in np.arange(0.0, 1.2001, 0.005):
            if loss_rect(gx, gy, band) > target:
                continue
            L, W = D * (2 + gx), D * (2 + gy)
            r = dict(gap_fore_aft_mm=round(gx * D, 1), gap_side_mm=round(gy * D, 1), length_mm=round(L, 1), width_mm=round(W, 1),
                     area_dm2=round(L * W / 1e4, 2), loss_pct=round(loss_rect(gx, gy, band), 2))
            if best_area is None or L * W < best_area[0]:
                best_area = (L * W, r)
            if best_span is None or max(L, W) < best_span[0] - 1e-9:
                best_span = (max(L, W), r)
    return dict(smallest_area=best_area[1], smallest_longest_side=best_span[1])


def main():
    pts = points()
    bands = fit(pts)
    gaps = [round(float(g), 3) for g in np.arange(0.0, 1.0001, 0.025)]
    curve = []
    for g in gaps:
        row = dict(gap_D=g, gap_mm=round(g * D, 1), centre_spacing_mm=round(D * (1 + g), 1), span_X_mm=round(D * (2 + g), 1),
                   X_loss_pct={k: round(loss_rect(g, g, b), 2) for k, b in bands.items()},
                   H_loss_pct={k: round(loss_rect(0.5, g, b), 2) for k, b in bands.items()},
                   H_width_mm=round(D * (2 + g), 1), H_length_mm=round(D * 2.5, 1),
                   per_neighbour_pct={k: round(l_one(g, b), 2) for k, b in bands.items()},
                   aero_py_X_loss_pct=round(aero_py_loss(g), 2),
                   extra_mass_X_g=round(extra_mass(g, g), 1),
                   hover_X_min={k: round(hover(AUW_BASE + extra_mass(g, g), loss_rect(g, g, b)), 3) for k, b in bands.items()},
                   tag="E (geometry C)")
        curve.append(row)
    picks = {}
    for k, b in bands.items():
        gx = gap_for(TARGET, b, "X"); gh = gap_for(TARGET, b, "H")
        picks[k] = dict(X_gap_mm=round(gx * D, 1), X_span_mm=round(D * (2 + gx), 1),
                        H_side_gap_mm=round(gh * D, 1) if gh is not None else None,
                        H_width_mm=round(D * (2 + gh), 1) if gh is not None else None, H_length_mm=round(2.5 * D, 1),
                        rect=rect_search(b))
    # hover optimum on the central band (fine grid)
    fine = [(float(g), hover(AUW_BASE + extra_mass(g, g), loss_rect(g, g, bands["central"]))) for g in np.arange(0, 0.8001, 0.0025)]
    gbest, hbest = max(fine, key=lambda t: t[1])
    c = bands["central"]
    pick = dict(layout="X square (props on a square, as core_b)", gap_mm=round(math.ceil(picks["central"]["X_gap_mm"] / 5) * 5, 1))
    gp = pick["gap_mm"] / D
    pick.update(gap_D=round(gp, 3), centre_spacing_mm=round(D * (1 + gp), 1), span_mm=round(D * (2 + gp), 1),
                loss_pct=dict(central=round(loss_rect(gp, gp, c), 2), low=round(loss_rect(gp, gp, bands["low"]), 2),
                              high=round(loss_rect(gp, gp, bands["high"]), 2)),
                extra_mass_g=round(extra_mass(gp, gp), 1), hover_min=round(hover(AUW_BASE + extra_mass(gp, gp), loss_rect(gp, gp, c)), 2),
                tag="E", note="central fit, rounded up to 5 mm; the props' tips 1 % rule (coordinator)")
    out = dict(tags="published points P (converted E), fits and losses E, geometry C; D 254", auw_base_g=AUW_BASE,
               target_loss_pct=TARGET, points=pts, bands=bands, curve=curve, gap_for_target=picks,
               hover_optimum_central=dict(gap_mm=round(gbest * D, 1), span_mm=round(D * (2 + gbest), 1),
                                          loss_pct=round(loss_rect(gbest, gbest, c), 2), hover_min=round(float(hbest), 3), tag="E"),
               point_scatter=scatter(pts),
               aero_py_check=dict(gap_D=0.05, aero_py_pct=round(aero_py_loss(0.05), 2),
                                  recalibrated_pct={k: round(loss_rect(0.05, 0.05, b), 2) for k, b in bands.items()}, tag="E"),
               pick=pick)
    json.dump(out, open(os.path.join(HERE, "spacing.json"), "w"), indent=1)
    for p in pts:
        print(p["key"], p["gap_D"], p["per_neighbour_eq_pct"])
    print("bands", bands)
    print("gap for 1 %", json.dumps(picks, indent=0))
    print("hover optimum", out["hover_optimum_central"])
    print("aero.py check", out["aero_py_check"])
    print("pick", pick)
    from duet.conquest.spacing import pic
    pic.draw(out, os.path.join(HERE, "pics", "spacing.png"))


if __name__ == "__main__":
    main()
