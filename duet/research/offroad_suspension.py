"""Long-travel vehicles and landing gear as references for the sprung cage sections (Spark 5 Dec).

Spark: "reference the designs of those crazy cars with insane suspension and can survive massive falls and make the
design super light weight", and on aircraft gear: "I think those are probably some of the most sophisticated
dampening deisgn right".

Writes duet/research/offroad_suspension.json (one entry per lesson or candidate, plus the force-curve study) and
duet/research/offroad_suspension.png (five layouts on a drone corner and the force-curve chart).
Reasons and sources: duet/research/offroad_suspension.md. Run: python3 duet/research/offroad_suspension.py

Tags: P published, C calculated here, E estimate, M repo, DEFAULT a choice made without Spark.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import suspension_layouts as sl  # noqa: E402  (drawing helpers only)

G = 9.81
MASS_G = {"scout": 768.6, "overseer": 2346.9}          # M, springs_calc.py DRONES
E_LAND = {"scout": 2.269, "overseer": 6.929}           # C, springs_candidates.json (30 cm drop, 2.43 m/s)
V_SIDE = 1.5                                           # m/s, the side-hit case (DEFAULT, Spark's speed cap)
H = E_LAND["scout"] / (MASS_G["scout"] / 1000 * G)     # equivalent free drop, 0.301 m
CORNER = 0.5                                           # share of E into the first corner on a 30 deg landing (C, DEFAULT bound)
STROKES = (15.0, 20.0)                                 # mm
WIDTH_MM = {"scout": 292, "overseer": 559}             # M, cage span from the frame models (duet scout/overseer.frame.json)

S = "https://"
SRC = {
    "offroad_com": S + "off-road.com/trucks-4x4/suspension-savvy-18800.html",
    "wiki_trophy": S + "en.wikipedia.org/wiki/Trophy_truck",
    "hagerty_stt": S + "www.hagerty.com/media/?p=197684",
    "accutune": S + "accutuneoffroad.com/byass-shocks-part-i/",
    "radflo": S + "www.vividracing.com/off-road-inch-hydraulic-bump-stop-inch-shaft-inch-travel-radflo-suspension-p-152492155.html",
    "firgelli": S + "www.firgelliauto.com/blogs/mechanisms/bump-stop",
    "holley": S + "www.holley.com/blog/post/off-road_springs_and_shocks_smart_setups_for_great_performance/",
    "monsterjam": S + "www.monsterjam.com/wp-content/uploads/2023/12/Monster-Jam-Monster-Shocks-ENGLISH.pdf",
    "wiki_monster": S + "en.wikipedia.org/wiki/Monster_truck",
    "dakar_t1": S + "www.motorsport.com/dakar/news/the-technical-and-regulatory-battle-of-the-dakar-2022/7057880/",
    "ultra4": S + "drivingline.com/articles/no-limits-the-differences-in-4400-class-suspension",
    "udr": S + "www.bigsquidrc.com/traxxas-unlimited-desert-racer-review/",
    "xmaxx": S + "traxxas.com/x-maxx-77096-4",
    "wolejsza": S + "yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-article-BSW4-0021-0014/c/Wolejsza_state_PIL_181_2005.pdf",
    "metering_pin": S + "patents.google.com/patent/US2655232A/en",
    "far23_725": S + "www.govinfo.gov/content/pkg/CFR-2010-title14-vol1/pdf/CFR-2010-title14-vol1-sec23-725.pdf",
    "wiki_oleo": S + "en.wikipedia.org/wiki/Oleo_strut",
    "currey": S + "www.globalspec.com/reference/21949/203279/chapter-5-shock-absorber-design",
    "bell_1973": S + "patents.google.com/patent/US3716208",
    "bingelis": S + "www.eaa.org/eaa/aircraft-building/BuilderResources/while-youre-building/building-articles/landing-gear-wheels-and-brakes/spring-steel-landing-gears",
    "aopa_bungee": S + "www.aopa.org/news-and-media/all-news/2007/february/01/airframe-and-powerplant-(2)",
    "mooney": S + "planeandpilotmag.com/where-the-rubber-meets-the-load/",
    "bates2019": S + "research-information.bris.ac.uk/ws/files/183973872/1_s2.0_S0264127518308256_main.pdf",
    "covestro": S + "solutions.covestro.com/it/highlights/articles/theme/product-technology/mechanical-properties-tpu",
    "injora": S + "toytooth.com/products/injora-53mm-6g-each-shocks-absorber-oil-threaded-damper-for-trx4m-trx4mt-1-18-rc-crawler-upgradered",
}


# ---------------------------------------------------------------- force-curve study (C)
# One corner pad has force F(x) over its stroke s. Two landing cases share the same pad:
#   corner: the first corner of a 30 deg landing takes CORNER x E and may use the whole stroke;
#   flat:   four corners share E, so each takes E / 4 and stops wherever its curve has stored E / 4.
# The amplitude is set so the corner case uses exactly the full stroke. Peak g = total force / (m g).
def shapes():
    def lin(u):
        return u

    def pre(p):
        return lambda u: p + (1 - p) * u

    def plateau(u):
        return min(u / 0.1, 1.0)

    def honeycomb(u):            # E: ramp, gently rising plateau, densification
        if u < 0.05:
            return u / 0.05
        if u < 0.8:
            return 1.0 + 0.15 * (u - 0.05) / 0.75
        return 1.15 + 2.35 * ((u - 0.8) / 0.2) ** 2

    def two_step_ideal(u):       # 1 : 4 at 80 % of the stroke (the optimum below)
        return 1.0 if u < 0.8 else 4.0

    two_step_tpu = make_two_step(*TPU_STEP)

    return {
        "linear": ("Linear spring (coil, carbon leaf, band)", lin),
        "preload_50": ("Linear, preloaded to half its peak", pre(0.5)),
        "plateau": ("One flat plateau (friction, Euler rod, ideal oleo)", plateau),
        "honeycomb": ("TPU honeycomb alone (plateau then densification, E)", honeycomb),
        "two_step_ideal": ("Two flat steps 1 : 4 at 80 % (ideal)", two_step_ideal),
        "two_step_tpu": ("Honeycomb main + TPU stop at %.0f %%, x %.1f (E shape)" % (TPU_STEP[0] * 100, TPU_STEP[1]), two_step_tpu),
    }


def make_two_step(a, r):
    """E shape of a TPU two-step pad: 5 % ramp, main plateau rising 15 %, a 5 % ramp onto the stop at a, the stop
    plateau r x the main one rising 15 %."""
    def f(u):
        if u < 0.05:
            return u / 0.05
        if u < a:
            return 1.0 + 0.15 * (u - 0.05) / (a - 0.05)
        if u < a + 0.05:
            return 1.15 + (r - 1.15) * (u - a) / 0.05
        return r * (1 + 0.15 * (u - a - 0.05) / max(1e-6, 0.95 - a))
    return f


def study(fn, n=4000, flat_factor=1.0):
    """flat_factor > 1 asks the flat landing to store that much more than E / 4 a corner (margin for pad spread or an
    uneven flat landing); the reported g is still the force at that point."""
    us = [i / n for i in range(n + 1)]
    fs = [fn(u) for u in us]
    cum = [0.0]
    for i in range(1, len(us)):
        cum.append(cum[-1] + 0.5 * (fs[i] + fs[i - 1]) / n)
    i1 = cum[-1]
    target = min(i1 * 0.999, i1 * 0.25 * flat_factor / CORNER)   # flat per-corner energy relative to the corner's
    k = next(i for i, c in enumerate(cum) if c >= target)
    uc = us[k - 1] + (target - cum[k - 1]) / max(1e-12, cum[k] - cum[k - 1]) * (us[k] - us[k - 1])
    f_flat = max(max(fs[:k]), fn(max(0.0, uc - 1e-9)))
    f_corner = max(fs)
    # A = CORNER E / (s I1); n = A f / (m g); with E = m g H: n = CORNER H f / (s I1)
    out = {"eta_corner": round(i1 / f_corner, 3), "flat_uses_stroke": round(uc, 3)}
    for s in STROKES:
        nc = CORNER * H * f_corner / (s / 1000 * i1)
        nf = 4 * CORNER * H * f_flat / (s / 1000 * i1) / flat_factor
        out["g_%d" % s] = {"corner": round(nc, 1), "flat": round(nf, 1), "design": round(max(nc, nf), 1)}
    return out


def two_step_optimum():
    """Two flat steps per corner: F1 to a s, F2 after. Flat: a s F1 = E/4. Corner: E/4 + (1-a) s F2 = CORNER E.
    n_flat = H / (a s); n_corner = (CORNER - 0.25) H / ((1 - a) s). Equal at a = 1 / (0.75 + CORNER)."""
    a = 1 / (0.75 + CORNER)
    r = (CORNER - 0.25) * a / (0.25 * (1 - a))
    return {"step_at": round(a, 3), "ratio_F2_F1": round(r, 2),
            "g": {int(s): round(H / (a * s / 1000), 1) for s in STROKES},
            "rule": "a = 1 / (0.75 + c), F2 / F1 = (c - 0.25) a / (0.25 (1 - a)), n = (0.75 + c) H / s; c = corner share"}


def dual_rate_linear_best():
    best = None
    for i in range(30, 96):
        uc = i / 100
        for j in range(10, 400, 2):
            k2 = j / 10
            fn = (lambda uc, k2: (lambda u: u if u < uc else uc + k2 * (u - uc)))(uc, k2)
            r = study(fn, 1500)
            if best is None or r["g_15"]["design"] < best[2]["g_15"]["design"]:
                best = (uc, k2, r)
    return {"knee_at": best[0], "k2_over_k1": best[1], **best[2]}


def loads(n_by_stroke):
    return {d: {int(s): round(n_by_stroke[int(s)] * MASS_G[d] / 1000 * G, 0) for s in STROKES} for d in MASS_G}


TPU_STEP = (0.8, 4.0)
PAD_SPREAD = 1.2      # DEFAULT: printed pads may be 20 % weaker than nominal (E); the flat landing must still miss the stop


def optimise_tpu_step():
    """Best stop point a and ratio r for the E TPU shape, then the g if the stop lands 5 % early or late."""
    def robust(fn, n=1500):
        # nominal design g, and the flat landing with pads 20 % weaker than nominal (DEFAULT spread, E)
        return max(study(fn, n)["g_15"]["design"], study(fn, n, PAD_SPREAD)["g_15"]["flat"])

    best = None
    for i in range(60, 93):
        for j in range(15, 81):
            a, r = i / 100, j / 10
            g = robust(make_two_step(a, r))
            if best is None or g < best[2]:
                best = (a, r, g)
    a, r = best[0], best[1]
    sens = {"nominal": study(make_two_step(a, r))["g_15"]["design"],
            "flat_pads_20pc_weak": study(make_two_step(a, r), 4000, PAD_SPREAD)["g_15"]["flat"],
            "stop_5pc_early": study(make_two_step(a - 0.05, r))["g_15"]["design"],
            "stop_5pc_late": study(make_two_step(a + 0.05, r))["g_15"]["design"],
            "ratio_x0p75": study(make_two_step(a, r * 0.75))["g_15"]["design"],
            "ratio_x1p25": study(make_two_step(a, r * 1.25))["g_15"]["design"]}
    return (a, r), sens


def run_study():
    global TPU_STEP
    TPU_STEP, sens = optimise_tpu_step()
    res = {}
    for k, (name, fn) in shapes().items():
        res[k] = {"name": name, **study(fn)}
        res[k]["flat_pads_20pc_weak_g"] = {int(s): study(fn, 4000, PAD_SPREAD)["g_%d" % s]["flat"] for s in STROKES}
    opt = two_step_optimum()
    dr = dual_rate_linear_best()
    res["dual_rate_linear_best"] = {"name": "Dual-rate linear (tender then main), best knee", **dr}
    # Core and attach-node design load = peak g x weight (the chassis is sized for what the suspension lets through).
    node_load = {k: loads({int(s): res[k]["g_%d" % s]["design"] for s in STROKES})
                 for k in ("linear", "plateau", "two_step_ideal", "two_step_tpu")}
    # Reserve energy (FAR 23.727: 1.44 x limit drop energy): the corner then needs 1.44 CORNER E. The two-step pad holds
    # CORNER E, so a crush fuse behind the stop takes the rest at 1.2 x the stop force.
    fuse = {}
    for d in MASS_G:
        ex = (1.44 - 1.0) * CORNER * E_LAND[d]
        for s in STROKES:
            f_stop = res["two_step_tpu"]["g_%d" % s]["corner"] * MASS_G[d] / 1000 * G
            fuse.setdefault(d, {})[int(s)] = {"extra_J": round(ex, 3), "crush_N": round(1.2 * f_stop, 0),
                                              "crush_mm": round(ex / (1.2 * f_stop) * 1000, 2)}
    # Side section at 1.5 m/s on the same two-step rule (one pad takes half, or all share).
    hs = V_SIDE ** 2 / (2 * G)
    side = {int(s): round((0.75 + CORNER) * hs / (s / 1000), 1) for s in STROKES}
    # Our ratios against the vehicles (C from P numbers).
    ratios = {
        "travel_over_width": {"dakar_t1": round(350 / 2300, 3), "traxxas_udr": round(3.5 / 13.57, 3),
                              "scout_20mm": round(20 / WIDTH_MM["scout"], 3), "overseer_20mm": round(20 / WIDTH_MM["overseer"], 3)},
        "drop_over_travel": {"monster_jam_30ft_on_30in": round(30 * 12 / 30, 1), "bell_205a_8fps_on_10p6in": round((8 * 0.3048) ** 2 / (2 * G) / (10.6 * 0.0254), 2),
                             "ours_15mm": round(H * 1000 / 15, 1), "ours_20mm": round(H * 1000 / 20, 1)},
        "peak_g_n_equals_h_over_eta_s": {
            "monster_jam_flat_ground_eta0p8": round(30 * 0.3048 / (0.8 * 30 * 0.0254), 1),
            "bell_205a_eta0p7": round((8 * 0.3048) ** 2 / (2 * G) / (0.7 * 10.6 * 0.0254), 2),
            "ours_15mm_eta0p5": round(H / (0.5 * 0.015), 1), "ours_15mm_eta0p8": round(H / (0.8 * 0.015), 1),
            "ours_20mm_eta0p8": round(H / (0.8 * 0.020), 1)},
        "stroke_for_20g_at_eta0p8_mm": round(H / (0.8 * 20) * 1000, 1),
        "far23_drop_in_to_m_s": [round(math.sqrt(2 * G * x * 0.0254), 2) for x in (9.2, 18.7)],
    }
    return {"H_m": round(H, 4), "corner_share": CORNER, "curves": res, "two_step_optimum": opt,
            "tpu_two_step": {"stop_at": TPU_STEP[0], "ratio": TPU_STEP[1], "g_15_sensitivity": sens},
            "node_design_load_N": node_load, "reserve_fuse": fuse, "side_two_step_g": side, "ratios": ratios,
            "tags": "C (this script) on M masses and E curve shapes; peak g excludes 1 g and thrust; rotation of the "
                    "tilted landing ignored (CG acceleration only)"}


# ---------------------------------------------------------------- entries
LESSONS = []


def lesson(**kw):
    kw.setdefault("kind", "lesson")
    LESSONS.append(kw)


def build_entries(st):
    c = st["curves"]
    o = st["two_step_optimum"]
    r = st["ratios"]
    lesson(id="travel_vs_size", source="off-road and RC", title="How much travel, for what size",
           numbers=["Trophy truck: front 28-30 in, rear 34-36 in (P [1]); 24 / 36 in (P [2]); Spec Trophy Truck 24 / 29 in (P [3]); tyres 39 in or more (P [2])",
                    "Dakar T1+: travel capped at 350 mm, 37 in tyres, 2.3 m wide, 2000 kg minimum (P [10])",
                    "Monster Jam: up to 30 in, 8 nitrogen shocks of about 50 lb each, 30 ft jumps (P [8]); 10,000 lb minimum, four-link (P [9])",
                    "Traxxas UDR 1/7: 13.4 lb, 13.57 in wide, 3.25 / 3.5 in travel (P [12])",
                    "Travel / width: Dakar %.2f, UDR %.2f, Scout %.3f, Overseer %.3f at 20 mm (C)" % (
                        r["travel_over_width"]["dakar_t1"], r["travel_over_width"]["traxxas_udr"],
                        r["travel_over_width"]["scout_20mm"], r["travel_over_width"]["overseer_20mm"]),
                    "Drop / travel: Monster Jam at most %.0f (C, an upper bound: they land on down ramps, E); Bell 205A skid %.1f (C); ours %.0f at 15 mm, %.0f at 20 mm (C)" % (
                        r["drop_over_travel"]["monster_jam_30ft_on_30in"], r["drop_over_travel"]["bell_205a_8fps_on_10p6in"],
                        r["drop_over_travel"]["ours_15mm"], r["drop_over_travel"]["ours_20mm"])],
           carries_over="Nothing in their geometry gives us their travel: we have 2 to 7 times less travel per size and a harsher drop per mm of travel than a monster truck. So the shape of the force curve, not the layout, decides our g.",
           doesnt="Travel of 20 to 40 % of the width would add 60 to 120 mm to the Scout cage (C); the cage-first and box rules cost that twice.",
           sources=["offroad_com", "wiki_trophy", "hagerty_stt", "dakar_t1", "monsterjam", "wiki_monster", "udr"])
    lesson(id="efficiency_and_force_shape", source="aircraft", title="Shock absorber efficiency sets the peak force",
           numbers=["eta = energy absorbed / (peak force x stroke) (P [14] defines it on energy, peak load and stroke)",
                    "Oleo-pneumatic: 0.8 easy, above 0.85 and up to 0.9 with stroke-variable damping; light aircraft 0.8 to 0.9, not below 0.75 (P [14])",
                    "Bell liquid-spring skid: about 70 % at 8 ft/s, about 80 % optimal for comfort, about 90 % achievable (P [18])",
                    "Solid springs (steel, rubber) are less efficient than oleo (P [14], [17]); a linear spring is 0.5 (C)",
                    "Peak g for a free drop h on stroke s: n = h / (eta s) (C). Ours: %.0f g at eta 0.5 and 15 mm, %.0f g at eta 0.8 and 15 mm, %.1f g at eta 0.8 and 20 mm" % (
                        r["peak_g_n_equals_h_over_eta_s"]["ours_15mm_eta0p5"], r["peak_g_n_equals_h_over_eta_s"]["ours_15mm_eta0p8"],
                        r["peak_g_n_equals_h_over_eta_s"]["ours_20mm_eta0p8"])],
           carries_over="Fully. Efficiency is the one lever that does not cost space: going from a linear spring (0.5) to a flat curve (0.8) cuts the peak g by 37 % on the same stroke (C).",
           doesnt="Their 0.8-0.9 comes from oil through an orifice plus a gas spring; we have to get the flat curve from TPU cells, friction or preload.",
           sources=["wolejsza", "bell_1973", "currey"])
    lesson(id="two_cases_two_steps", source="study (C)", title="Our two landings want two flat steps, 1 : 4",
           numbers=["Corner share c = 0.5 of E on the first corner, flat landing E / 4 a corner (C, DEFAULT bound)",
                    "Best curve: flat F1 to %.0f %% of the stroke, then flat F2 = %.0f x F1 (C)" % (o["step_at"] * 100, o["ratio_F2_F1"]),
                    "Then flat and corner both peak at n = 1.25 h / s: %.1f g at 15 mm, %.1f g at 20 mm (C)" % (o["g"][15], o["g"][20]),
                    "Linear corners: %.1f / %.1f g; one plateau: %.1f / %.1f g; honeycomb alone: %.1f / %.1f g; honeycomb + TPU stop: %.1f / %.1f g (C, 15 / 20 mm)" % (
                        c["linear"]["g_15"]["design"], c["linear"]["g_20"]["design"], c["plateau"]["g_15"]["design"], c["plateau"]["g_20"]["design"],
                        c["honeycomb"]["g_15"]["design"], c["honeycomb"]["g_20"]["design"], c["two_step_tpu"]["g_15"]["design"], c["two_step_tpu"]["g_20"]["design"]),
                    "The ideal sits on a knife edge: pads 20 %% weak put the flat landing on the stop, %.0f g (C). Made robust to that (DEFAULT spread), the TPU shape's best stop is at %.0f %% with %.1f x: %.1f / %.1f g, and %.0f-%.0f g for the stop 5 %% early or late or the ratio 25 %% off (C, 15 mm)" % (
                        c["two_step_ideal"]["flat_pads_20pc_weak_g"][15], st["tpu_two_step"]["stop_at"] * 100, st["tpu_two_step"]["ratio"],
                        c["two_step_tpu"]["g_15"]["design"], c["two_step_tpu"]["g_20"]["design"],
                        min(st["tpu_two_step"]["g_15_sensitivity"].values()), max(st["tpu_two_step"]["g_15_sensitivity"].values()))],
           carries_over="This is the off-road main spring plus hydraulic bump stop, and the aircraft two-stage strut: a soft zone the everyday landing uses, a stiff zone only the worst case reaches.",
           doesnt="", sources=[])
    lesson(id="metering_pin", source="aircraft", title="Metering pin: shape the force along the stroke",
           numbers=["A pin through the orifice sets the flow area along the stroke so the load stays nearly constant, for the least load and the least gear weight (P [15], McDonnell, 1953)",
                    "Small orifice first (tyre compresses first), large apertures, then a closing taper (P [15])",
                    "Damping set by position, not speed, so it is tuned for one landing case (P [14])"],
           carries_over="Yes, as geometry: grade the TPU cell walls along the pad height (graded honeycombs: P [22]), or zone the grip of a friction collet along a rod. Our landing is one known case (30 cm), which is exactly what a metering pin is good at.",
           doesnt="Oil, seals and a machined pin at 15 mm of stroke and grams of budget.",
           sources=["metering_pin", "wolejsza", "bates2019"])
    lesson(id="oleo_strut", source="aircraft", title="Oleo strut: a rising spring plus a falling damper sum to a flat force",
           numbers=["Gas spring carries the weight and stiffens as it compresses; oil through an orifice turns the energy to heat and damps rebound (P [16])",
                    "Two-stage struts: the low-pressure chamber works alone for about 50 to 65 % of the stroke, then both (P [14])",
                    "A coil spring stores the hit and gives it back as a bounce; the oleo does not (P [16])"],
           carries_over="The principle: pair an element whose force is highest early (friction, viscous, rate-stiffened TPU) with one that rises late (spring, densifying cells). And: the energy has to leave as heat, or the drone bounces.",
           doesnt="Gas and oil hardware; the smallest RC oil shocks are 6 g each and single-axis (P [25]).",
           sources=["wiki_oleo", "wolejsza", "injora"])
    lesson(id="bypass_zones", source="off-road", title="Bypass shocks: zones along the stroke",
           numbers=["Top-out zone (rebound from internal valving), ride zone (open tubes, soft), bump zone (all oil through the piston, the most damping) (P [4], 2021)",
                    "Not recommended with less than 5 in of up travel (P [4])"],
           carries_over="Zoning along the stroke: a soft ride zone for sag, prop wash and the box funnel, a stiff bump zone at the end, a soft top-out.",
           doesnt="Tubes and check valves at 20 mm; position zones are made in the spring curve (two-step pad) or in a friction rod's grip instead.",
           sources=["accutune"])
    lesson(id="bump_stops", source="off-road", title="Bump stops take the last of the stroke",
           numbers=["Radflo hydraulic bump stop: engages in the last few inches, progressively increases damping, 4.0 in travel, nitrogen 200 psi (P [5])",
                    "Elastomer bump stops are progressive: stiffness rising from k0 to k1 over the first part of the compression; example 50 to 2000 N/mm over 5 mm (P [6], a model)"],
           carries_over="Yes: a stiffer TPU stop in parallel with the main pad, landing at about 80 to 85 % of the stroke. TPU also stiffens at impact rates, which acts like the hydraulic stop's speed term (P [22]).",
           doesnt="The nitrogen and the reset valve.", sources=["radflo", "firgelli", "bates2019"])
    lesson(id="dual_rate_preload_stack", source="off-road", title="Dual-rate springs, preload, and spring stack",
           numbers=["Dual rate: soft primary for ride, stiff secondary for hits; crossover set by height, wire, rate and preload (P [7], ADS 2024)",
                    "Race fronts 12 to 14 in of stroke (P [7])",
                    "Preload 1 to 2 in to ride height; too much and the coils go solid first: spring stack, the hit goes into the mount and breaks it (P [7])",
                    "Preload p of the peak raises a linear spring's efficiency to (1 + p) / 2 (C): 0.75 at p = 0.5, %.1f / %.1f g against %.1f / %.1f g (C, 15 / 20 mm)" % (
                        c["preload_50"]["g_15"]["design"], c["preload_50"]["g_20"]["design"], c["linear"]["g_15"]["design"], c["linear"]["g_20"]["design"]),
                    "Best dual-rate linear (knee at %.0f %%, rate x %.1f): %.1f / %.1f g (C)" % (
                        st["curves"]["dual_rate_linear_best"]["knee_at"] * 100, st["curves"]["dual_rate_linear_best"]["k2_over_k1"],
                        st["curves"]["dual_rate_linear_best"]["g_15"]["design"], st["curves"]["dual_rate_linear_best"]["g_20"]["design"])],
           carries_over="Preload for coil, carbon and band springs (not TPU: compression set, P [23]). The stack rule: the stop ends the stroke, never a coil gone solid or a rod on a node.",
           doesnt="A linear dual rate is beaten by flat steps; use it only where the spring is a coil or a carbon leaf.",
           sources=["holley", "covestro"])
    lesson(id="limit_straps", source="off-road", title="Limit straps and top-out",
           numbers=["Limit straps for serious off-roading (P [1]); Bigfoot #8 (1989): triangulated four-links, bump stops, limit straps, nitrogen shocks (P [9])",
                    "Top-out zone damps full extension (P [4])"],
           carries_over="A TPU strap or a TPU washer on the captive pin, so the section's rebound ends softly and preload is held.",
           doesnt="", sources=["offroad_com", "wiki_monster", "accutune"])
    lesson(id="unsprung_mass", source="off-road", title="Unsprung mass: keep what moves light",
           numbers=["Spec Trophy Truck: wheel and tyre over 125 lb; billet aluminium arms and knuckles (P [3])",
                    "Ultra4: solid axles are much heavier than independent and need lots of damping and tuning (P [11])",
                    "FAR 23.725 counts tyre deflection plus axle travel as the stroke (P [13])",
                    "The moving section's own energy m_u / m of E hits with no spring between: 40 g on the Scout is 5.2 % = 0.12 J (C, E mass)"],
           carries_over="The sprung section is our unsprung mass. Keep it at most 5 % of the drone (DEFAULT), put a thin TPU foot at its contacts (the tyre), and count the foot's deflection as stroke.",
           doesnt="", sources=["hagerty_stt", "ultra4", "far23_725"])
    lesson(id="chassis_after_suspension", source="off-road", title="The chassis is sized for what the suspension lets through",
           numbers=["Trophy truck: 4130 chromoly tube frame (P [2]); Spec Trophy Truck 2 in DOM cell, 1.75 in fore and aft, 1/8 in wall (P [3])",
                    "Spring stack sends the hit into the mount (P [7])",
                    "Attach-node design load = peak g x weight: Scout %d N linear vs %d N TPU two-step at 15 mm; Overseer %d N vs %d N (C)" % (
                        st["node_design_load_N"]["linear"]["scout"][15], st["node_design_load_N"]["two_step_tpu"]["scout"][15],
                        st["node_design_load_N"]["linear"]["overseer"][15], st["node_design_load_N"]["two_step_tpu"]["overseer"][15])],
           carries_over="This is where the weight goes: every node, rod and mount above the springs is sized for the peak force. The two-step curve cuts that force by about %.0f %% against linear springs (C), so the light design is the efficient one, not the one with the lightest spring." % (
               100 * (1 - st["node_design_load_N"]["two_step_tpu"]["scout"][15] / st["node_design_load_N"]["linear"]["scout"][15])),
           doesnt="", sources=["wiki_trophy", "hagerty_stt", "holley"])
    lesson(id="drops_and_g", source="all", title="Drop heights survived and design g",
           numbers=["Monster Jam: 30 ft jumps (P [8]); highest ramp jump 34 ft, 2020 (P [9])",
                    "FAR 23.725 limit drop h = 3.6 (W/S)^0.5 in, 9.2 to 18.7 in (P [13]) = %.2f to %.2f m/s (C); light aircraft 2.12 to 3.05 m/s (P [14])" % tuple(r["far23_drop_in_to_m_s"]),
                    "Reserve energy 1.44 x the limit drop energy, lift factor 1 (FAR 23.727, P [14])",
                    "Bell 205A skid: about 8 ft/s sink, 10.6 in of travel (P [18]) = a %.2f m drop (C), about %.1f g at 70 %% (C)" % (
                        (8 * 0.3048) ** 2 / (2 * G), r["peak_g_n_equals_h_over_eta_s"]["bell_205a_eta0p7"]),
                    "Monster Jam if it landed flat: about %.0f g at eta 0.8 (C); no published design g for desert trucks found" % r["peak_g_n_equals_h_over_eta_s"]["monster_jam_flat_ground_eta0p8"]],
           carries_over="Our 30 cm drop (2.43 m/s) is a light aircraft's certification drop and a Bell 205A's sink rate. Adopt FAR 23's reserve case: 1.44 x E without the core touching (DEFAULT).",
           doesnt="Aircraft assume wing lift carries up to 2/3 of the weight in the drop (P [13]); our thrust over 20 mm of stroke is a small term (C).",
           sources=["monsterjam", "wiki_monster", "far23_725", "wolejsza", "bell_1973"])
    lesson(id="solid_spring_gear", source="aircraft", title="Leaf-spring, rubber-donut and bungee gear",
           numbers=["Spring-steel legs: one-piece, low drag, maintenance-free; 37-40 lb a pair bare; too soft risks a prop strike (P [19], 1979)",
                    "Mooney rubber donut stacks: harden with age, then the hit passes into the wing structure; heavy models fail in 1-2 years, light ones last about 10 (P [21], 2020)",
                    "Bungee rings: hundreds of pounds of force, ounces of weight; AD replacement every 500 h or 3 years; overstress breaks strands (P [20], 2007)",
                    "Solid springs: simpler, more reliable, cheaper; weight penalty negligible on small utility aircraft (P [17])"],
           carries_over="At small size the simple solid spring wins on weight. Our carbon rods are spring-steel legs (light, no damping, bounce); TPU is the rubber donut (ages: print the date on each pad and replace on a schedule); bands are bungees (replace on a schedule).",
           doesnt="", sources=["bingelis", "mooney", "aopa_bungee", "currey"])
    lesson(id="helicopter_skid", source="helicopter", title="Skid gear: elastic for landings, plastic for crashes",
           numbers=["Elastic cross tubes return the energy and bounce; a liquid spring was added for rebound damping (P [18], Bell 1973)",
                    "Then the cross tube yields at a near-constant load for a crash, after the liquid spring bottoms at about 10.6 in (P [18])"],
           carries_over="Two layers of protection: a sprung, damped stroke for every landing, and a cheap part that yields at a set force for the one that goes past it. This is the repo's breaks-in-the-right-order rule with a number on it.",
           doesnt="Yielding metal tubes: carbon breaks instead of yielding; the yielding part is a printed crush insert.",
           sources=["bell_1973"])
    lesson(id="long_arms", source="off-road", title="Long arms and four-links",
           numbers=["A-arms, four-links, radius arms, swing arms (P [1]); long front arms keep the wheel from tucking at full bump (P [3]); four-links on monster trucks (P [9])"],
           carries_over="Motion ratio: a trailing rod with the pad at its middle gives 2 x the pad's stroke at the contact, and its arc follows forward drift.",
           doesnt="They exist to hold a tyre's camber and carry drive and braking; we have no tyre (suspension_layouts.md ranked them low for joints).",
           sources=["offroad_com", "hagerty_stt", "wiki_monster"])

    CANDS = [
        dict(id="two_step_pad", title="Two-step TPU pad: honeycomb main + stiff stop",
             from_="trophy truck coilover + bypass + hydraulic bump stop; two-stage oleo",
             build="At each attach node, a TPU 95A honeycomb main pad and, beside it inside the same cup, a stiffer TPU stop (denser cells or solid ribs) that touches at %.0f %% of the stroke with %.1f x the main pad's force (C, best for the E shape). One print with two cell densities, or two parts." % (
                 st["tpu_two_step"]["stop_at"] * 100, st["tpu_two_step"]["ratio"]),
             curve="flat F1 to the stop, then about %.0f x F1 (ideal: 80 %% and 4 x)" % st["tpu_two_step"]["ratio"],
             g="%.1f / %.1f g ideal, %.1f / %.1f g with an E shape (15 / 20 mm, C)" % (o["g"][15], o["g"][20], c["two_step_tpu"]["g_15"]["design"], c["two_step_tpu"]["g_20"]["design"]),
             mass="About the same TPU as one pad sized for the corner: 7.5 g Scout, 23 g Overseer for 4 corners (springs.md, E)",
             bounce="TPU returns part of it; measure (E: half or less)",
             test="Drop rig, 30 cm flat and 30 deg corner: peak g, stroke used, bounce height; quasi-static and drop force-stroke; 100 landings for drift",
             rank=1, sources=["radflo", "accutune", "wolejsza", "bates2019"]),
        dict(id="graded_cells", title="Graded cells: the printed metering pin",
             from_="metering pin (McDonnell 1953)",
             build="Grade the honeycomb wall thickness along the pad height so each step stays flat: thinner first rows, thicker last rows, to cancel the plateau's rise and the rate stiffening.",
             curve="flatter steps (eta toward 0.85, E)",
             g="toward the ideal two-step numbers",
             mass="same as the pad", bounce="as the pad", test="Print 3 gradings, quasi-static plus drop curves, pick the flattest",
             rank=2, sources=["metering_pin", "bates2019"]),
        dict(id="crush_fuse", title="Crush fuse behind the stop for 1.44 x E",
             from_="Bell plastic-yield cross tube; FAR 23.727 reserve energy",
             build="A single-use PETG honeycomb insert under the stop's seat that crushes at 1.2 x the stop force. It takes the extra 0.44 x corner energy: Scout %.2f J, Overseer %.2f J, in about %.1f mm (C). Replaced in the node after a hard hit." % (
                 st["reserve_fuse"]["scout"][15]["extra_J"], st["reserve_fuse"]["overseer"][15]["extra_J"], st["reserve_fuse"]["scout"][15]["crush_mm"]),
             curve="flat yield after the stop",
             g="same as the pad up to E; the fuse caps the force at 1.2 x for the reserve case",
             mass="under 1 g a corner (E)", bounce="none: it stays crushed",
             test="Crush force spread over 10 prints; the node must survive 1.2 x the stop force",
             rank=3, sources=["bell_1973", "wolejsza"]),
        dict(id="limit_strap", title="Limit strap and soft top-out",
             from_="limit straps; bypass top-out zone",
             build="A TPU strap (or a TPU washer on the captive pin) that ends the rebound softly and holds any preload.",
             curve="only on extension", g="none", mass="under 1 g a corner (E)", bounce="cuts the slap at top-out",
             test="With the pad tests: watch the top-out in slow motion",
             rank=4, sources=["offroad_com", "accutune"]),
        dict(id="zoned_friction_strut", title="Zoned friction strut",
             from_="oleo metering pin; bypass zones",
             build="A ball-ended strut beside the pads: a 3 mm carbon rod sliding in a split PETG or TPU collet, light grip in a ride zone, tight in the bump zone. The pads locate the section; the strut takes only axial load. A TPU strap returns it.",
             curve="flat Coulomb steps (eta about 0.9, E)",
             g="toward the ideal two-step numbers, with almost no bounce",
             mass="about 2 to 3 g a corner with ball ends (E)", bounce="almost none (E)",
             test="Friction repeatability over 100 strokes, wear, return to full extension, a 30 deg hit",
             rank=5, sources=["metering_pin", "accutune", "wiki_oleo"]),
        dict(id="preloaded_band_or_coil", title="Preloaded band or coil (bungee gear)",
             from_="Piper Cub bungee; preload 1-2 in",
             build="A latex or TPU band, or a small stock coil, held at half its peak force by the captive pin. Not for TPU pads (compression set).",
             curve="starts at p F_max, rises linearly",
             g="%.1f / %.1f g at p = 0.5 (C)" % (c["preload_50"]["g_15"]["design"], c["preload_50"]["g_20"]["design"]),
             mass="bands lightest (springs.md); coils heavier", bounce="high: add a TPU stop for damping",
             test="Preload loss after 100 landings and a week in sun; bounce height",
             rank=6, sources=["aopa_bungee", "holley", "covestro"]),
    ]
    for k in CANDS:
        k["kind"] = "candidate"
        k["from"] = k.pop("from_")
        LESSONS.append(k)
    for x in LESSONS:
        x["sources"] = [SRC[s] for s in x.get("sources", [])]


def main():
    st = run_study()
    build_entries(st)
    out = {"what": "lessons from long-travel vehicles and landing gear for the sprung cage sections; reasons in offroad_suspension.md",
           "cases": {"bottom": "30 cm drop, 2.43 m/s, flat (E / 4 a corner) or 30 deg corner first (0.5 E on one corner)",
                     "side": "side section hit at up to 1.5 m/s"},
           "energy_J": {"bottom_total": E_LAND, "tag": "C (springs_candidates.json)"},
           "study": st, "entries": LESSONS}
    with open(os.path.join(HERE, "offroad_suspension.json"), "w") as f:
        json.dump(out, f, indent=1)
    for k, v in st["curves"].items():
        print("%-22s eta %.2f  15 mm %5.1f g  20 mm %5.1f g" % (k, v["eta_corner"], v["g_15"]["design"], v["g_20"]["design"]))
    print("two-step optimum", st["two_step_optimum"])
    print("tpu two-step", st["tpu_two_step"])
    print("node loads", st["node_design_load_N"])
    print("fuse", st["reserve_fuse"])
    print("side", st["side_two_step_g"])
    print("ratios", json.dumps(st["ratios"]))
    draw(st)


# ---------------------------------------------------------------- drawing
GREEN = (60, 140, 60)
DRED = (150, 40, 35)
PETG = (120, 120, 125)


def curve_inset(d, P, fn, x0=345, y0=120, w=150, h=120, label="", ymax=None):
    us = [i / 100 for i in range(101)]
    fs = [fn(u) for u in us]
    ym = ymax or max(fs) * 1.1
    sl.ln(d, P(x0, y0 + h), P(x0 + w, y0 + h), sl.INK, 2)
    sl.ln(d, P(x0, y0), P(x0, y0 + h), sl.INK, 2)
    pts = [P(x0 + u * w, y0 + h - f / ym * h) for u, f in zip(us, fs)]
    d.line(pts, fill=sl.RED, width=3)
    sl.tx(d, P(x0 + w - 44, y0 + h + 4), "stroke", sl.INK)
    sl.tx(d, P(x0 + 4, y0 - 18), "force", sl.INK)
    if label:
        for i, line in enumerate(label.split("\n")):
            sl.tx(d, P(x0 - 6, y0 + h + 26 + 18 * i), line, sl.INK)


def hatch(d, a, b, c=PETG):
    d.rectangle([a, b], outline=c, width=2, fill=(235, 235, 235))
    x0, y0 = a
    x1, y1 = b
    for x in range(int(x0) - int(y1 - y0), int(x1), 7):
        p, q = (max(x, x0), y0 + max(0, x0 - x)), (min(x + (y1 - y0), x1), y0 + min(y1 - y0, x1 - x))
        d.line([p, q], fill=c, width=1)


def cells(d, a, b, n, c=sl.RED, fill=sl.ORANGE):
    d.rounded_rectangle([a, b], radius=4, fill=fill, outline=c, width=2)
    x0, y0 = a
    x1, y1 = b
    for i in range(1, n):
        y = y0 + (y1 - y0) * i / n
        d.line([(x0 + 3, y), (x1 - 3, y)], fill=c, width=1)


def p_two_step(d, P):
    sl.core(d, P, 50, 80, 300, 125)
    cells(d, P(110, 125), P(160, 268), 9)
    cells(d, P(180, 125), P(218, 236), 5, DRED, (215, 110, 90))
    sl.ln(d, P(236, 125), P(236, 275), sl.RED, 3)
    sl.rod(d, [P(60, 275), P(135, 275), P(236, 275), P(300, 275)])
    sl.ln(d, P(199, 240), P(199, 270), sl.INK, 1)
    sl.tx(d, P(206, 244), "gap %.0f %%" % (100 - 100 * TPU_STEP[0]), sl.INK)
    sl.tx(d, P(64, 150), "main", sl.RED)
    sl.tx(d, P(178, 104), "stop", (255, 255, 255))
    sl.tx(d, P(242, 150), "strap", sl.RED)
    d.rounded_rectangle([P(285, 283), P(312, 293)], radius=3, fill=sl.ORANGE)
    sl.ground(d, P, 300, 40, 330)
    sl.arrow(d, P(300, 345), P(300, 310), GREEN)
    sl.tx(d, P(40, 315), "TPU foot = the tyre", sl.INK)


def p_friction(d, P):
    sl.core(d, P, 50, 80, 300, 125)
    hatch(d, P(160, 125), P(198, 168))
    d.line([P(179, 100), P(179, 230)], fill=sl.BLUE, width=4)
    d.line([P(179, 198), P(179, 228)], fill=sl.BLUE, width=9)
    sl.ball(d, P(179, 236))
    sl.rod(d, [P(60, 250), P(179, 250), P(300, 250)])
    sl.pad(d, P(68, 125), P(96, 242))
    sl.pad(d, P(262, 125), P(290, 242))
    sl.ln(d, P(240, 125), P(240, 245), sl.RED, 3)
    sl.tx(d, P(110, 134), "collet", PETG)
    sl.tx(d, P(134, 174), "ride", sl.BLUE)
    sl.tx(d, P(124, 204), "bump", sl.BLUE)
    sl.tx(d, P(184, 178), "return", sl.RED)
    sl.ground(d, P, 290, 40, 330)
    sl.tx(d, P(40, 305), "pads locate; strut only axial", sl.INK)


def p_skid(d, P):
    sl.core(d, P, 140, 80, 220, 125)
    hatch(d, P(140, 125), P(160, 140))
    hatch(d, P(200, 125), P(220, 140))
    d.arc([P(50, 140), P(310, 300)], 180, 360, fill=sl.BLUE, width=5)
    sl.rod(d, [P(50, 220), P(50, 268)])
    sl.rod(d, [P(310, 220), P(310, 268)])
    sl.ground(d, P, 278, 30, 330)
    sl.tx(d, P(110, 170), "carbon bow: elastic", sl.BLUE)
    sl.tx(d, P(228, 122), "fuse", PETG)
    sl.tx(d, P(40, 292), "front view; fuse crushes past 1.44 E", sl.INK)


def p_band(d, P):
    sl.core(d, P, 50, 80, 300, 125)
    sl.ln(d, P(120, 125), P(120, 134), sl.INK, 3)
    sl.ln(d, P(230, 125), P(230, 134), sl.INK, 3)
    sl.pivot(d, P(120, 140))
    sl.pivot(d, P(230, 140))
    d.line([P(120, 134), P(175, 250), P(230, 134)], fill=sl.RED, width=4)
    d.line([P(126, 146), P(175, 238), P(224, 146)], fill=sl.RED, width=2)
    sl.rod(d, [P(60, 250), P(175, 250), P(300, 250)])
    sl.ln(d, P(175, 125), P(175, 244), sl.INK, 2)
    d.rectangle([P(168, 232), P(182, 238)], fill=sl.INK)
    sl.tx(d, P(60, 190), "band at p F", sl.RED)
    sl.ln(d, P(184, 235), P(236, 206), sl.INK, 1)
    sl.tx(d, P(238, 196), "captive pin", sl.INK)
    sl.ground(d, P, 290, 40, 330)
    sl.tx(d, P(40, 305), "replace on a schedule", sl.INK)


def p_arm(d, P):
    sl.core(d, P, 50, 80, 300, 125)
    sl.pivot(d, P(80, 135))
    sl.ln(d, P(80, 135), P(290, 250), sl.BLUE, 5)
    sl.node(d, P(290, 250))
    cells(d, P(170, 125), P(200, 178), 5)
    sl.rod(d, [P(290, 250), P(330, 250)])
    sl.ground(d, P, 290, 40, 320)
    sl.arrow(d, P(150, 318), P(90, 318), GREEN)
    sl.tx(d, P(158, 309), "drift", GREEN)
    sl.tx(d, P(210, 150), "pad: s / 2", sl.RED)
    sl.tx(d, P(220, 268), "contact: s", sl.BLUE)


def p_chart(d, P, st):
    c = st["curves"]
    x0, y0, w, h = 56, 90, 270, 230
    sl.ln(d, P(x0, y0 + h), P(x0 + w, y0 + h), sl.INK, 2)
    sl.ln(d, P(x0, y0), P(x0, y0 + h), sl.INK, 2)
    sh = shapes()
    cols = {"linear": (120, 120, 120), "preload_50": (44, 103, 172), "plateau": (60, 140, 60), "two_step_tpu": sl.RED}
    # Plot force normalised to the same corner energy (equal areas), so heights are comparable.
    ymax = 0
    data = {}
    for k in cols:
        fn = sh[k][1]
        us = [i / 200 for i in range(201)]
        fs = [fn(u) for u in us]
        i1 = sum(fs) / len(fs)
        data[k] = (us, [f / i1 for f in fs])
        ymax = max(ymax, max(f / i1 for f in fs))
    ymax *= 1.05
    for k, (us, fs) in data.items():
        d.line([P(x0 + u * w, y0 + h - f / ymax * h) for u, f in zip(us, fs)], fill=cols[k], width=3)
    sl.tx(d, P(x0 + w - 50, y0 + h + 4), "stroke", sl.INK)
    sl.tx(d, P(x0 - 50, y0 - 22), "force at equal energy", sl.INK)
    ty = 92
    names = {"linear": "linear", "preload_50": "preload 50 %", "plateau": "one plateau", "two_step_tpu": "two-step"}
    sl.tx(d, P(350, ty - 22), "g at 15 / 20 mm", sl.INK)
    for k in cols:
        d.line([P(350, ty + 8), P(374, ty + 8)], fill=cols[k], width=4)
        sl.tx(d, P(380, ty), names[k], cols[k])
        sl.tx(d, P(380, ty + 18), "%.0f / %.0f g" % (c[k]["g_15"]["design"], c[k]["g_20"]["design"]), sl.INK)
        ty += 48
    sl.tx(d, P(60, 350), "corner case uses the whole stroke; flat landing", sl.INK)
    sl.tx(d, P(60, 368), "stops where E / 4 is stored (C)", sl.INK)


def draw(st):
    from PIL import Image, ImageDraw, ImageFont
    fdir = "/usr/share/fonts/truetype/dejavu/"
    ft = ImageFont.truetype(fdir + "DejaVuSans-Bold.ttf", 26)
    fp = ImageFont.truetype(fdir + "DejaVuSans-Bold.ttf", 17)
    fs = ImageFont.truetype(fdir + "DejaVuSans.ttf", 14)
    sl.LBL = fs
    PW, PH, top, cols = 540, 410, 76, 3
    sh = shapes()
    o = st["two_step_optimum"]
    c = st["curves"]
    panels = [
        ("1. Two-step pad + strap", "from: trophy-truck coilover, bump stop, limit strap", p_two_step, sh["two_step_tpu"][1],
         "%.0f / %.0f g\n(15 / 20 mm, C)" % (c["two_step_tpu"]["g_15"]["design"], c["two_step_tpu"]["g_20"]["design"])),
        ("2. Zoned friction strut", "from: oleo metering pin, bypass zones", p_friction,
         lambda u: min(u / 0.04, 1.0) if u < 0.8 else 4.0, "eta ~0.9, no bounce\n(E)"),
        ("3. Bowed skid + crush fuse", "from: Bell skid gear (elastic, then yield)", p_skid,
         lambda u: min(u, 0.75), "fuse: %.1f mm at\n1.2 x stop (C)" % st["reserve_fuse"]["scout"][15]["crush_mm"]),
        ("4. Preloaded band", "from: Piper Cub bungee; preload 1-2 in", p_band, sh["preload_50"][1],
         "%.0f / %.0f g\np = 0.5 (C)" % (c["preload_50"]["g_15"]["design"], c["preload_50"]["g_20"]["design"])),
        ("5. Long arm, pad mid-arm", "from: trophy-truck trailing arm, four-link", p_arm, lambda u: u,
         "contact stroke =\n2 x pad stroke"),
    ]
    rows = 2
    im = Image.new("RGB", (PW * cols, top + PH * rows), "white")
    d = ImageDraw.Draw(im)
    d.text((24, 12), "Long-travel cars and landing gear, mapped onto a drone corner", font=ft, fill=sl.INK)
    d.text((26, 48), "grey = rigid core, blue = sprung cage section (rods and nodes), red / orange = springs and TPU, "
                     "hatched = PETG; insets: force over the stroke", font=fs, fill=(90, 90, 90))
    for k in range(6):
        ox, oy = (k % cols) * PW, top + (k // cols) * PH
        d.rectangle([ox + 6, oy + 6, ox + PW - 6, oy + PH - 6], outline=sl.LGREY, width=2)
        P = (lambda ox, oy: (lambda u, v: (ox + u, oy + v)))(ox, oy)
        if k < 5:
            title, sub, fn, curve, lab = panels[k]
            d.text(P(16, 14), title, font=fp, fill=sl.INK)
            d.text(P(16, 38), sub, font=fs, fill=(90, 90, 90))
            fn(d, P)
            curve_inset(d, P, curve, label=lab)
        else:
            d.text(P(16, 14), "6. Force curve sets the g", font=fp, fill=sl.INK)
            d.text(P(16, 38), "from: shock efficiency, aircraft gear (C)", font=fs, fill=(90, 90, 90))
            p_chart(d, P, st)
    im.save(os.path.join(HERE, "offroad_suspension.png"))


if __name__ == "__main__":
    main()
