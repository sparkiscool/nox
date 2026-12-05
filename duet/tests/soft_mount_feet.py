"""Landing absorbers at the feet (duet/SOFT_MOUNT.md section 5). Spark, 5 Dec: "What if we have bumpers on the bottom with
spring travel section on the bottom let's test different configerations"; "do we really need the bumpers"; "What if we do like a
car suspension and use springs". So each bottom foot is a unit: the frame node, a sprung stroke (a spring, a damper, a travel to
a printed end stop), the bumper (today's TPU foot, a lighter one, or none: a hard pad). Every form runs on the V2 frames with the
joint study's picks on (soft_mount.JPICK), scored like the cage isolators (soft_mount_field.py): the landing model v2.

The field
  spring   none (today: the bumper alone), steel coil (music wire, catalog rates: Lee Spring LC 038C 05 M, LC 042D 18 M,
           Century 3559CS), printed PETG/PCTG flexure (leaf, serpentine, wave), printed TPU 95A spring (bellows / column)
  damper   none, TPU pad, friction (an O-ring drag on the slider: coil legs only), elastomer (Sorbothane or butyl in parallel)
  travel   5, 10, 15, 20 mm (the foot stands lower by it: the stroke extended)
  feet     8 (every bottom node), 6 (corners + sides, or corners + nose and tail), 4 (corners, or the diamond), 3 (nose + rear
           corners); every set left-right mirrored. A bottom node without a foot meets the floor as a bare node (a hard pad)
  bumper   today's foot, a light one (0.6 x its force and mass, E), none (a 1 mm hard pad: the spring alone)
  plus the cage isolators (the head TPU mount, Elios studs) alone and with the best foot units

Two passes. (1) A two-mass pre-screen of the whole grid (the drone's effective mass on its worst foot, the stroke with its
damper and stop, the bumper's law; the frame's failure force at that foot calibrated so today's foot gives the joint study's
height, F/E), ranking by the grams that reach the 30 cm target and keeping the best of each family. (2) The frame model on those:
each dropped from 30 cm on the joint-pick frame's worst cases, the height estimated as 30 / u^2, the rebound after a flat 30 cm
drop, the modes; then run_v2 on the finalists (soft_mount_field.final). Masses E (from the energy each spring stores per gram
at its working stress, plus its guide), every height F.

    python3 duet/tests/soft_mount_feet.py pre                    -> duet/results/soft_mount_feet_pre.json
    python3 duet/tests/soft_mount_feet.py screen <drone+j> [ids]  -> duet/results/soft_mount_feet_<drone>.json
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, copy, time, itertools
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import frame as F                    # noqa: E402
import landing_model as LM           # noqa: E402
import soft_mount as SM              # noqa: E402
import soft_mount_field as SF        # noqa: E402

G0 = 9.81
H_TARGET = 30.0
FEET = ["B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7"]
# every set mirrored left-right (B0/B6, B1/B5, B2/B4 pairs; B3 the tail, B7 the nose on the centre line)
SETS = {"8": FEET, "6s": ["B0", "B1", "B2", "B4", "B5", "B6"], "6n": ["B0", "B2", "B3", "B4", "B6", "B7"],
        "4c": ["B0", "B2", "B4", "B6"], "4d": ["B1", "B3", "B5", "B7"], "3": ["B2", "B4", "B7"]}
# the worst foot of the joint-pick frame (duet/joints/STUDY.md: Scout one foot UB4 at 30 deg, Overseer one foot XB1) and the
# height that frame takes there with today's feet (F, run_v2 with the 30 deg tilts)
CAL = {"scout+j": ("B4", 37.0), "overseer+j": ("B1", 30.9)}
TW = {"scout": 2.5, "overseer": 2.4}         # thrust to weight at full throttle (E, duet/research/propulsion_and_parts.md 5, 7)

# springs: e_mJg the energy stored per gram of spring at its working stress (E), hw the guide or frame per foot (g, E), zeta
# the spring's own damping (E), ratio its rate across the leg over along it
SPRING = {
    "coil": dict(label="steel music wire coil on a printed telescoping guide", e_mJg=170.0, hw={"scout": 2.5, "overseer": 4.0},
                 zeta=0.02, ratio=20.0, travel_max=None,
                 src="Lee Spring LC 038C 05 M: 11.2 N/mm, 6.5 mm to solid, 71 N, 0.74 g; LC 042D 18 M: 2.28 N/mm, 31.9 mm, "
                     "72.5 N, about 3.3 g; Century 3559CS: 16.1 N/mm, 16.5 mm, 267 N, about 15.7 g (P rates and sizes, g E from "
                     "the wire); used to 80 % of the travel: 90 to 220 mJ/g, 170 taken (E)"),
    "petg_leaf": dict(label="printed PCTG leaf (cantilever) flexure", e_mJg=27.0, hw={"scout": 1.0, "overseer": 2.0}, zeta=0.03,
                      ratio=2.0, src="sigma 35 MPa for about 1e4 landings (printed PETG S-N, J. Compos. Sci. 5(3):76: 48 MPa "
                                     "at 1.2e4, 40 at 4.3e4 cycles, R 0.4), E 2.0 GPa (E): sigma^2 / 2E x 1/9 (a cantilever) "
                                     "/ 1.27 g/cm3"),
    "petg_serp": dict(label="printed PCTG serpentine flexure", e_mJg=60.0, hw={"scout": 1.0, "overseer": 2.0}, zeta=0.03,
                      ratio=1.0, src="as the leaf, x 1/4 (beams in near-uniform bending, the turns idle) (E)"),
    "petg_wave": dict(label="printed PCTG wave spring", e_mJg=40.0, hw={"scout": 0.8, "overseer": 1.6}, zeta=0.04, ratio=3.0,
                      src="as the leaf, x 1/6 (curved beams in three-point bending) (E)"),
    "tpu_spring": dict(label="printed TPU 95A bellows or column spring", e_mJg=80.0, hw={"scout": 0.8, "overseer": 1.6},
                       zeta=0.07, ratio=1.0, src="TPU 95A E 9.2 MPa (repo), 20 to 30 % working strain in bending x 1/3 "
                                                 "(E); loss factor PU 0.3 (NPTEL table 14.1), a printed part lower (E)"),
}
# dampers: the damping ratio of the stroke (E, sized for the 0.2 to 0.4 a car runs: Slaski 2011, cars about 0.3 mean, 0.2 for
# comfort, 0.4 for handling) and its grams per foot
DAMPER = {"none": dict(zeta=None, g={"scout": 0.0, "overseer": 0.0}),
          "tpu": dict(zeta=0.10, g={"scout": 0.3, "overseer": 0.6}),
          "friction": dict(zeta=0.25, g={"scout": 0.3, "overseer": 0.6}, only=("coil",)),
          "elast": dict(zeta=0.30, g={"scout": 0.6, "overseer": 1.2})}
BUMPER = {"today": dict(f=1.0, g=1.0), "light": dict(f=0.6, g=0.6), "none": None}
HARD_PAD = dict(curve=[[0.3, 30.0], [1.0, 2500.0]], g={"scout": 0.5, "overseer": 1.0}, reach=4.0)
TRAVEL = (5.0, 10.0, 15.0, 20.0)
K_STOP_LEG = 2000.0          # N/mm: the printed end stop of a leg's stroke (E)


def unit_g(drone, spring, damper, k, s):
    """grams of one sprung stroke (E): the spring sized by the energy it stores at its travel, its guide, the damper"""
    if spring == "none":
        return 0.0
    S = SPRING[spring]; b = SM.base(drone)
    return 0.5 * k * s * s / S["e_mJg"] + S["hw"][b] + DAMPER[damper]["g"][b]


def k_rule(drone, s, n_feet, mult=1.0, m_eff_g=None):
    """the stroke's rate (N/mm) so a 30 cm one-foot landing uses about 80 % of its travel on the worst foot's effective mass"""
    m = (m_eff_g or 400.0) * 1e-3
    E = m * G0 * (H_TARGET / 100.0) * 1e3           # mJ
    return mult * 2.0 * E / (0.8 * s) ** 2


# ------------------------------------------------------------------------------------------------- the frame form
def build(drone, c, data=None):
    """(frame dict, info) for a feet configuration c: set, spring, damper, bumper, s (mm), k (N/mm); optional cage: a
    soft_mount_field candidate's fields for the cage joints (place, type, k, preload)"""
    data = data or SM.load_data(drone)
    d = copy.deepcopy(data); nn = d["node_names"]; b = SM.base(drone)
    kept = set(SETS[c.get("set", "8")])
    for sp in d["springs"]:
        if sp.get("role") != "bumper":
            continue
        fn = nn[int(sp["i"])]
        if fn not in FEET:
            continue
        crown = int(sp["j"])
        bump = None if fn not in kept else BUMPER[c.get("bumper", "today")]
        if bump is not None and bump["f"] == 1.0:
            continue
        ms = [m for m in d["masses"] if int(m["node"]) == crown and m.get("what") == "bumper"]
        if bump is None:            # a bare node (no foot) or the spring alone on a hard pad
            sp["curve"] = [list(p) for p in HARD_PAD["curve"]]; sp["k_rigid"] = HARD_PAD["curve"][-1][1]
            sp["note"] = "hard pad (soft mount feet field)"
            for m in ms:
                m["mass_g"] = HARD_PAD["g"][b] if fn in kept else 0.0
            ci = d["contact_nodes"].index(crown)
            r = np.asarray(d["contact_reach"][ci], float); nr = np.linalg.norm(r)
            if nr > 1e-6:
                d["contact_reach"][ci] = (r * HARD_PAD["reach"] / nr).tolist()
        else:
            sp["curve"] = [[x, f * bump["f"]] for x, f in sp["curve"]]
            sp["note"] = f"today's foot x {bump['f']} force (soft mount feet field, E)"
            for m in ms:
                m["mass_g"] = m["mass_g"] * bump["g"]
    feet = [f for f in FEET if f in kept] if c.get("spring", "none") != "none" else []
    pf = None
    if feet:
        S = SPRING[c["spring"]]; Dm = DAMPER[c.get("damper", "none")]
        k, s = float(c["k"]), float(c["s"])
        zeta = Dm["zeta"] if Dm["zeta"] is not None else S["zeta"]
        g_unit = unit_g(drone, c["spring"], c.get("damper", "none"), k, s)
        pf = dict(k_ax=k, k_lat=k * S["ratio"], k_rot=k * S["ratio"] * 400.0, stroke_ax=s, stroke_lat=max(1.0, s / S["ratio"]),
                  zeta=zeta, mass_g=0.5 * g_unit, lift_mm=s, k_stop=K_STOP_LEG)
    cage = c.get("cage")
    members, group, p = [], None, None
    if cage:
        members, group = SF.placement(data, drone, cage["place"])
        if cage["place"] == "head" and "HT" in nn and group is not None and "HT" not in group:
            group = list(group) + ["HT"]; members = SM.crossing_group(data, group)
        p = SF.spec_fn(cage["type"], cage["k"], cage.get("stroke"), cage.get("preload", 0.0), None, None, cage.get("zeta"))
    if feet or members:
        d2 = SM.with_isolators(d, drone, members=members, feet=feet, p=p, p_feet=pf, tag=c["id"], group=group)
        if feet:          # the guide's fixed half on the frame node (the moving half rides the foot)
            for f in feet:
                d2["masses"].append(dict(node=nn.index(f), mass_g=0.5 * unit_g(drone, c["spring"], c.get("damper", "none"),
                                                                                    float(c["k"]), float(c["s"])), what="leg guide"))
        d = d2
    else:
        d["isolators"] = []
    tot0 = sum(m["mass_g"] for m in data["masses"]) + sum(x["mass_g"] for x in data["rigid_bodies"])
    tot1 = sum(m["mass_g"] for m in d["masses"]) + sum(x["mass_g"] for x in d["rigid_bodies"])
    inf = dict(added_g=round(tot1 - tot0, 1), mass_g=round(tot1, 1), n_feet=len(kept), legs=len(feet),
               unit_g=round(unit_g(drone, c.get("spring", "none"), c.get("damper", "none"), float(c.get("k") or 0),
                                   float(c.get("s") or 0)), 2))
    if feet:
        m_tot = tot1 * 1e-3; kk = float(c["k"]) * 1e3 * len(feet)
        inf["sag_box_mm"] = round(m_tot * G0 / kk * 1e3, 2)                 # sitting in the box on the legs
        inf["leg_hz"] = round(math.sqrt(float(c["k"]) * 1e3 / (pf["mass_g"] * 1e-3)) / (2 * math.pi), 1)   # a leg's own mode
        inf["lift_mm"] = float(c["s"])
    if members:
        inf.update({k: v for k, v in SF.info(data, d, drone, dict(cage, id=c["id"]), members, group).items()
                    if k in ("n_iso", "sag_1g_mm", "f_rigid_body_hz", "K_dir_N_mm", "inside_g")})
        if inf.get("sag_1g_mm") is not None:
            inf["sag_full_mm"] = round(inf["sag_1g_mm"] * TW[SM.base(drone)], 3)
    return d, inf


# ------------------------------------------------------------------------------------------------- the pre-screen
def m_eff(drone, foot):
    """the drone's effective mass (g) at a foot in its one-foot 30 deg case (rigid body: 1/m + (r x n) I^-1 (r x n))"""
    data = SM.load_data(drone); M = SM.model_of(data, drone)
    cs = [c for c in LM.case_set(M) if c["name"].startswith("one foot") and foot in c["name"]]
    c = cs[0] if cs else next(c for c in LM.case_set(M) if c["name"].startswith("one foot"))
    n = -np.asarray(c["d"], float); n /= np.linalg.norm(n)
    nn = data["node_names"]; X = np.asarray(data["nodes"], float); cg = np.asarray(M.cg, float)
    I = np.zeros((3, 3))
    for m in data["masses"]:
        r = X[int(m["node"])] - cg; I += m["mass_g"] * (r @ r * np.eye(3) - np.outer(r, r))
    for bd in data["rigid_bodies"]:
        r = np.asarray(bd["cg"], float) - cg; I += bd["mass_g"] * (r @ r * np.eye(3) - np.outer(r, r))
        if bd.get("I_gmm2"):
            I += np.diag(bd["I_gmm2"])
    p = X[nn.index(foot)] - cg
    rn = np.cross(p, n)
    inv = 1.0 / M.total_mass + rn @ np.linalg.solve(I, rn)
    return 1.0 / inv, M.total_mass, c["name"]


def curve_of(drone, foot="B4"):
    data = SM.load_data(drone); nn = data["node_names"]
    sp = next(s for s in data["springs"] if s.get("role") == "bumper" and nn[int(s["i"])] == foot)
    cv = np.asarray(sp["curve"], float)
    m = next((x["mass_g"] for x in data["masses"] if int(x["node"]) == int(sp["j"]) and x.get("what") == "bumper"), 4.0)
    return cv, m


def sim2(m1, m2, k, s, c, cvx, cvf, v0, kstop=K_STOP_LEG, t_end=0.08, dt=2e-6, slope_cap=2000.0):
    """vectorised two-mass drop (SI inside, mm and N at the edges): m1 the drone's effective mass on the foot, m2 the foot's
    moving mass, a stroke k (N/mm, 0 = rigid) with dashpot c (N s/m) and a stop at s (mm), the bumper's loading law (cvx mm,
    cvf N; unloading linear to half its crush). Returns the peak force into the frame (N), the peak stroke (mm) and the
    restitution of m1 (its speed back up over v0)"""
    shp = np.broadcast(m1, k, v0).shape
    m1 = np.broadcast_to(m1, shp).astype(float); k = np.broadcast_to(k, shp).astype(float) * 1e3
    s = np.broadcast_to(s, shp).astype(float) * 1e-3; c = np.broadcast_to(c, shp).astype(float)
    v0 = np.broadcast_to(v0, shp).astype(float); m2 = np.broadcast_to(m2, shp).astype(float)
    rigid = k <= 0
    x1 = np.zeros(shp); x2 = np.zeros(shp); v1 = v0.copy(); v2 = v0.copy()
    cx = cvx * 1e-3; cf = cvf.copy()
    sl = np.diff(cf) / np.maximum(np.diff(cx), 1e-9); sl = np.minimum(sl, slope_cap * 1e3)       # cap the bottomed slope
    cf = np.concatenate([[cf[0]], cf[0] + np.cumsum(sl * np.diff(cx))])
    xbm = np.zeros(shp); Fbm = np.zeros(shp)
    Fpk = np.zeros(shp); spk = np.zeros(shp); vup = np.zeros(shp)
    ks = kstop * 1e3
    n = int(t_end / dt)
    for _ in range(n):
        xb = np.maximum(x2, 0.0)
        Fl = np.interp(xb, np.r_[0.0, cx], np.r_[0.0, cf], right=cf[-1] + (xb.max() - cx[-1]) * sl[-1] if xb.max() > cx[-1] else cf[-1])
        Fl = np.where(xb > cx[-1], cf[-1] + (xb - cx[-1]) * sl[-1], Fl)
        load = xb >= xbm
        xbm = np.maximum(xbm, xb); Fbm = np.where(load, Fl, Fbm)
        Fu = Fbm * np.clip((xb - 0.5 * xbm) / np.maximum(0.5 * xbm, 1e-9), 0.0, 1.0)
        Fb = np.where(load, Fl, np.minimum(Fl, Fu))
        Fb = np.where(x2 > 0, Fb, 0.0)
        xs = x1 - x2
        Fs = np.where(xs > 0, k * xs + np.maximum(xs - s, 0.0) * ks, 0.0) + np.where(xs > 0, c * (v1 - v2), 0.0)
        Fs = np.maximum(Fs, 0.0)
        # rigid stroke: one body of m1 + m2 on the bumper
        a_r = G0 - Fb / (m1 + m2)
        a1 = np.where(rigid, a_r, G0 - Fs / m1)
        a2 = np.where(rigid, a_r, G0 + (Fs - Fb) / m2)
        v1 += a1 * dt; v2 += a2 * dt
        x1 += v1 * dt; x2 += v2 * dt
        x2 = np.where(rigid, x1, x2); v2 = np.where(rigid, v1, v2)
        Fframe = np.where(rigid, Fb * m1 / (m1 + m2), Fs)
        Fpk = np.maximum(Fpk, Fframe); spk = np.maximum(spk, xs); vup = np.maximum(vup, -v1)
    return Fpk, spk * 1e3, vup / v0


def pre(log=print):
    """the whole grid on both drones (two-mass pre-screen, F/E): per form the safe height (cm) where the frame's force on the
    worst foot reaches the calibrated failure force, the stroke used, the restitution at 30 cm, the grams"""
    out = {}
    hs = np.array([5, 8, 12, 16, 20, 25, 30, 36, 43, 52, 62, 75, 90, 110, 135, 165, 200.0])
    for drone in ("scout+j", "overseer+j"):
        b = SM.base(drone); foot, h_cal = CAL[drone]
        me, mt, cname = m_eff(drone, foot)
        cv, m_b = curve_of(drone, foot)
        cvx, cvf = cv[:, 0], cv[:, 1]
        # calibration: today's foot (no stroke) at the joint study's height gives the frame's failure force at that foot
        Fc, _, _ = sim2(np.array([me * 1e-3]), m_b * 1e-3, 0.0, 1.0, 0.0, cvx, cvf, np.array([math.sqrt(2 * G0 * h_cal / 100)]))
        F_cap = float(Fc[0])
        log(f"{drone}: m_eff {me:.0f} g of {mt:.0f} on {foot} ({cname}); today's foot at {h_cal} cm puts {F_cap:.0f} N into the frame")
        forms = []
        for st, sp, dm, s, mult, bu in itertools.product(SETS, ["none"] + list(SPRING), DAMPER, TRAVEL, (0.5, 1.0, 2.0), BUMPER):
            if sp == "none" and (dm != "none" or s != TRAVEL[0] or mult != 1.0):
                continue
            if dm != "none" and DAMPER[dm].get("only") and sp not in DAMPER[dm]["only"]:
                continue
            if sp == "none" and bu == "none" and st != "8":
                continue
            k = k_rule(drone, s, len(SETS[st]), mult, me) if sp != "none" else 0.0
            forms.append(dict(set=st, spring=sp, damper=dm, s=s if sp != "none" else 0.0, k=round(k, 2), mult=mult, bumper=bu))
        # one vectorised run: forms x heights
        nf = len(forms)
        K = np.array([f["k"] for f in forms])[:, None]; S = np.array([max(f["s"], 1.0) for f in forms])[:, None]
        Bf = np.array([1.0 if f["bumper"] == "today" else 0.6 if f["bumper"] == "light" else 0.0 for f in forms])
        zt = np.array([(DAMPER[f["damper"]]["zeta"] if DAMPER[f["damper"]]["zeta"] is not None else
                        (SPRING[f["spring"]]["zeta"] if f["spring"] != "none" else 0.0)) for f in forms])[:, None]
        m2 = np.array([(m_b * (Bf[q] if Bf[q] > 0 else 0.2) + 0.5 * unit_g(drone, f["spring"], f["damper"], f["k"], f["s"]))
                       for q, f in enumerate(forms)])[:, None] * 1e-3
        Cd = 2 * zt * np.sqrt(K * 1e3 * me * 1e-3)
        V = np.sqrt(2 * G0 * hs / 100)[None, :]
        res = {}
        for bu, fac in (("today", 1.0), ("light", 0.6), ("none", None)):
            sel = np.array([f["bumper"] == bu for f in forms])
            if not sel.any():
                continue
            if fac is None:
                x_, f_ = np.array(HARD_PAD["curve"])[:, 0], np.array(HARD_PAD["curve"])[:, 1]
            else:
                x_, f_ = cvx, cvf * fac
            t = time.time()
            Fp, sp_, e_ = sim2(np.full((sel.sum(), len(hs)), me * 1e-3), m2[sel], K[sel], S[sel], Cd[sel], x_, f_, V)
            log(f"  {drone} bumper {bu}: {sel.sum()} forms x {len(hs)} heights ({time.time() - t:.0f} s)")
            res[bu] = (np.where(sel)[0], Fp, sp_, e_)
        rows = []
        for bu, (ix, Fp, sp_, e_) in res.items():
            for r, q in enumerate(ix):
                f = forms[q]; u = Fp[r] / F_cap
                h = float(LM.ladder_height(list(hs), list(np.maximum(u, 1e-6)))[0]) if np.all(np.diff(u) >= -1e-6) or True else 0.0
                j30 = int(np.argmin(abs(hs - 30.0)))
                g = (unit_g(drone, f["spring"], f["damper"], f["k"], f["s"]) * (len(SETS[f["set"]]) if f["spring"] != "none" else 0)
                     + m_b * ((Bf[q] if Bf[q] > 0 else 0.0) - 1.0) * len(SETS[f["set"]])
                     + (HARD_PAD["g"][b] * len(SETS[f["set"]]) if f["bumper"] == "none" else 0.0)
                     - m_b * (8 - len(SETS[f["set"]])))
                rows.append(dict(f, h_pre_cm=round(h, 1), u30=round(float(u[j30]), 3), stroke30_mm=round(float(sp_[r, j30]), 1),
                                 e30=round(float(e_[r, j30]), 3), g=round(g, 1)))
        out[drone] = dict(m_eff_g=round(me, 1), m_g=round(mt, 1), foot=foot, case=cname, F_cap_N=round(F_cap, 1), heights=hs.tolist(),
                          rows=rows, tag="F/E (two-mass pre-screen, calibrated on the joint study's height)")
        ok = sorted([r for r in rows if r["h_pre_cm"] >= H_TARGET], key=lambda r: r["g"])
        log(f"  {drone}: {len(rows)} forms, {len(ok)} reach {H_TARGET} cm; lightest: " +
            "; ".join(f"{r['set']} {r['spring']} {r['damper']} s{r['s']:g} k{r['k']:g} {r['bumper']} {r['g']:+.1f} g {r['h_pre_cm']} cm" for r in ok[:6]))
    json.dump(out, open(os.path.join(ROOT, "duet/results/soft_mount_feet_pre.json"), "w"), indent=1, default=float)
    return out


# ------------------------------------------------------------------------------------------------- the frame screen
def candidates(drone):
    """the frame-model field: read from the pre-screen's picks (duet/results/soft_mount_feet_picks.json, written by pick())"""
    p = os.path.join(ROOT, "duet/results/soft_mount_feet_picks.json")
    P = json.load(open(p)) if os.path.exists(p) else {}
    return P.get(drone, [])


def screen(drone, ids=None, log=print, rebound_ids=()):
    LM.case_set = SF.case_set_30
    data = SM.load_data(drone)
    res_path = os.path.join(ROOT, f"duet/results/soft_mount_feet_{SM.base(drone)}.json")
    prev = json.load(open(res_path)) if os.path.exists(res_path) else {}
    out = dict(drone=drone, h_target_cm=H_TARGET, tag="F (masses E)", rigid_all=prev.get("rigid_all"), cases=prev.get("cases"),
               rows=prev.get("rows", []))
    done = {r["id"] for r in out["rows"] if "error" not in r}
    out["rows"] = [r for r in out["rows"] if "error" not in r]

    def save():
        json.dump(out, open(res_path, "w"), indent=1, default=float)
    if not out["rigid_all"]:
        M0 = SM.model_of(data, drone); t = time.time()
        rows, _ = SF.drops(M0, drone, LM.case_set(M0), H_TARGET)
        out["rigid_all"] = sorted(rows, key=lambda r: -r["u"])
        log(f"{drone} rigid at {H_TARGET} cm: " + ", ".join(f"{r['case'][:24]} {r['u']:.2f}" for r in out["rigid_all"][:6])
            + f"  ({time.time() - t:.0f} s)")
        save()
    if not out["cases"]:
        worst = []
        for pref in ("tilt20", "tilt30", "one foot", "corner", "flat"):
            w = next((r for r in out["rigid_all"] if r["case"].startswith(pref)), None)
            if w:
                worst.append(w)
        out["cases"] = [r["case"] for r in sorted(worst, key=lambda r: -r["u"])]
        save()
    log(f"{drone} feet screen cases: {out['cases']}")
    for c in candidates(drone):
        if ids and c["id"] not in ids or c["id"] in done:
            continue
        t = time.time()
        try:
            d, inf = build(drone, c, data)
            M = SM.model_of(d, drone)
            SM.rigid_w1(drone)
            cs = SM.cases_by_name(M, out["cases"])
            dr, D = SF.drops(M, drone, cs, H_TARGET)
            vb = SF.vib(M, drone)
            u = max(x["u"] for x in dr); u100 = max(x["u100"] for x in dr)
            row = dict(c, **inf, drops=dr, vib=vb, u_worst=round(u, 3), u100_worst=round(u100, 3),
                       h_est_cm=round(H_TARGET / max(u, 1e-3) ** 2, 1), h100_est_cm=round(H_TARGET / max(u100, 1e-3) ** 2, 1))
            row["v_est_ms"] = round(math.sqrt(2 * G0 * row["h_est_cm"] / 100), 2)
            if c["id"] in rebound_ids or c.get("rebound"):
                row["rebound"] = SM.rebound(M, drone, H_TARGET)
            row["secs"] = round(time.time() - t, 1)
        except Exception:                            # noqa: BLE001
            import traceback
            row = dict(c, error=traceback.format_exc()[-600:])
        out["rows"].append(row); save()
        if "error" in row:
            log(f"{c['id']} ERROR {row['error'][-300:]}")
        else:
            rb = row.get("rebound")
            log(f"{c['id']} {c.get('set')} {c.get('spring')} {c.get('damper')} s{c.get('s')} k{c.get('k')} {c.get('bumper')} "
                f"{('cage ' + c['cage']['place'] + ' ' + c['cage']['type']) if c.get('cage') else ''} {row['added_g']:+.1f} g  u30 "
                + " ".join(f"{x['u']:.2f}" for x in row["drops"]) + f"  h~{row['h_est_cm']} cm ({row['v_est_ms']} m/s), 100: "
                f"{row['h100_est_cm']}" + (f"  bounce {rb['bounce_cm']} cm e {rb['e']}" if rb else "") + f"  ({row['secs']} s)")
    return out


if __name__ == "__main__":
    what = sys.argv[1]
    lg = open(os.path.join(os.environ.get("SM_LOG_DIR", "."), f"soft_mount_feet_{what}.log"), "a")

    def log(s):
        print(s, flush=True); lg.write(s + "\n"); lg.flush()
    if what == "pre":
        pre(log)
    elif what == "screen":
        screen(sys.argv[2], sys.argv[3:] or None, log, rebound_ids=())
