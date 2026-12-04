"""v3 study: every shape x every Bambu Studio infill pattern x density for the four bumpers (Scout and Overseer, feet and
tops), inside today's envelope, scored on energy below each frame's failure force at each case's load angle (v3.py,
v3land.py; method and sources in STUDY.md, "Shape and infill study (4 Dec)").

  caps    today's picks (honeycomb, v2pick.PICK) through v3land: per case the bumper force at the frame's first failure and
          its angle to the bumper's axis (the failure force each candidate is scored against), F
  screen  every shape variant x pattern x density 10-60 %: J below each case's failure force at its angle, the worst case
          against today's pick, J per g, crush efficiency, mass (E)
  frame   the best few per part and today's pick through the frame models (feet: landings; tops: crashes), F

    python3 duet/bumpers/v3study.py caps <drone>
    python3 duet/bumpers/v3study.py screen <drone>
    python3 duet/bumpers/v3study.py frame <drone> <role>
Results: duet/bumpers/runs/v3/.
"""
import json, math, os, re, sys, time
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import numpy as np  # noqa: E402
import warnings  # noqa: E402
warnings.filterwarnings("ignore")

from duet.bumpers import v3 as V3, v2pick as PK  # noqa: E402

OUT = os.path.join(HERE, "runs", "v3")
RHOS = [round(0.10 + 0.05 * i, 2) for i in range(11)]
PATS = [p for p, q in V3.PATTERNS.items() if q["tier"] in (1, 2, 3)]
ENV = {("scout", "B"): (14.85, 11.33), ("scout", "T"): (13.0, 13.0), ("overseer", "B"): (14.0, 21.0), ("overseer", "T"): (13.0, 19.0)}
ROLE = dict(B="foot", T="top")


def today(drone, role, pattern="honeycomb"):
    q = dict(PK.PICK[drone][role]); q.pop("law", None); k = q.pop("kind")
    return V3.spec(drone, k, pattern=pattern, name="today", **q)


# ---------------------------------------------------------------------------------------------------------------- caps
def caps(drone):
    from duet.bumpers import v3land as L3
    sT, sB = today(drone, "T"), today(drone, "B")
    res = {}
    for which in ("landing", "crash"):
        res[which] = L3.run(drone, sT, sB, which)
        print(drone, which, res[which]["summary"], flush=True)
    json.dump(res, open(os.path.join(OUT, f"caps_{drone}.json"), "w"), indent=1, default=float)


def case_caps(drone, role):
    """per case: the most loaded bumper of this role at the frame's failure, its force (the cap) and angle; feet from the
    landings, tops from the crashes (both kinds where that role carries load)"""
    J = json.load(open(os.path.join(OUT, f"caps_{drone}.json")))
    rows = J["landing"]["rows"] if role == "B" else J["crash"]["rows"]
    out = []
    for r in rows:
        touch = re.findall(r"\b[A-Z]([TB]\d)\b", r["case"])
        ft = [f for f in r["feet"] if f["node"].startswith(role) and f["node"] in touch and f["F"] >= 20.0]
        if not ft:                                   # this role is not what the drone lands or hits on in this case
            continue
        f = ft[0]
        out.append(dict(case=r["case"], kind=r["kind"], node=f["node"], cap=min(f["F"], CAP_MAX), th=f["theta"], h_cm=r["h_cm"]))
    return out


CAP_MAX = 5000.0      # N: a bumper past its stop (the frame model's steep rise) reads far over any frame's strength


# ------------------------------------------------------------------------------------------------------------- shapes
def _dome_R_for(drone, a_max, H):
    lo, hi = 8.0, 400.0
    for _ in range(50):
        m = 0.5 * (lo + hi)
        a = V3.V._meet(lambda r: V3.V._sphere(m, H, r), m, V3.RD.R_FLOOR[drone])
        lo, hi = (lo, m) if a > a_max else (m, hi)
    return lo


def _fit_top(make, T):
    """H so the part's crown is at T (a counterbore or an open centre takes the top of a dome away)"""
    H = T
    for _ in range(3):
        s = make(H); t = V3.top(s)
        if abs(t - T) < 0.03:
            return s
        H += T - t
    return make(H)


def shapes(drone, role):
    a, T = ENV[(drone, role)]
    sc = drone == "scout"
    rcb = V3.V.SC["r_cb"] if sc else 0.0
    S = []
    add = lambda nm, s: S.append(dict(s, name=nm))
    add("column", V3.spec(drone, "column", a=a, H=T))
    add("pad (crown 3 lower)", V3.spec(drone, "pad", a=a, H=T - 3))
    add("pad (crown 5 lower)", V3.spec(drone, "pad", a=a, H=T - 5))
    add("dome (flat, full footprint)", _fit_top(lambda H: V3.spec(drone, "dome", R=_dome_R_for(drone, a, H), H=H), T))
    add("dome (round)", _fit_top(lambda H: V3.spec(drone, "dome", R=_dome_R_for(drone, 0.85 * a, H), H=H), T))
    add("spheroid", _fit_top(lambda H: V3.spec(drone, "spheroid", A=a + 4.0, C=0.75 * T, H=H), T))
    add("ring dome", _fit_top(lambda H: V3.spec(drone, "ring", R=_dome_R_for(drone, a, H), H=H, r_in=round(0.45 * a, 2)), T))
    for f in (0.3, 0.55, 0.8):
        add(f"frustum (top {f:.2f} a)", V3.spec(drone, "frustum", a=a, at=round(f * a, 2), H=T))
    for w, t_ in ((0.65, 0.85), (0.8, 0.95)):
        s = V3.spec(drone, "hourglass", a=a, aw=round(w * a, 2), at=round(t_ * a, 2), H=T)
        if V3.overhang_ok(s):
            add(f"hourglass (waist {w:.2f} a)", s)
    if not sc:                         # the Scout's crown is already a tube round its 6.5 counterbore; wider cuts it off the shelf
        for ri in (4.5, 7.0):
            add(f"tube (bore {ri})", V3.spec(drone, "tube", a=a, r_in=ri, H=T))
    for n in (3, 4, 6):
        rp = max(3.0, min((a - rcb) / 2.0 if sc else 0.3 * a, math.pi * (a - 3.0) / n * 0.42))
        rc = a - rp
        add(f"{n} posts", V3.spec(drone, "posts", a=a, n=n, rp=round(rp, 2), rc=round(rc, 2), H=T))
    add("lattice, no wall", V3.spec(drone, "lattice", a=a, H=T))
    add("bellows (wall 1.2)", V3.spec(drone, "bellows", a=a, H=T, wall=1.2))
    add("bellows (wall 2.0)", V3.spec(drone, "bellows", a=a, H=T, wall=2.0))
    for s in S:
        if not V3.one_piece(s):
            print("  not one piece, left out:", drone, role, s["name"], flush=True)
    return [s for s in S if V3.one_piece(s)]


def mass_lin(s):
    """TPU g = m0 + m1 x rho (v3.mass is linear in rho)"""
    b, z = V3.solid(s)
    m_a = V3.mass(dict(s, rho=0.2), (b, z)); m_b = V3.mass(dict(s, rho=0.4), (b, z))
    m1 = (m_b - m_a) / 0.2
    return m_a - 0.2 * m1, m1


def spring_designs(drone, role, cap):
    """curved-beam stacks (QIU04, E): the footprint filled with beams (6 a layer, 2 a wide in all, span 1.6 a, rise 3), beam
    thickness 2 to 3.5, as many layers as the crown height takes over the screw head (layer pitch rise + t + 0.6). TPU 95A
    at impact (E 15 MPa) snaps them at a small share of the frames' failure forces, so the stack is sized to its maximum."""
    a, T = ENV[(drone, role)]
    out = []
    base = (V3.V.SC["head_top"] if drone == "scout" else V3.V.OS["head_top"])
    for t in (2.0, 2.5, 3.0, 3.5):
        l, h, nb = 1.6 * a, 3.0, 6
        b = 2.0 * a / nb
        k = max(1, int((T - base) // (h + t + 0.6)))
        out.append(dict(drone=drone, kind3="spring", name=f"curved beams t{t}", beam=(round(b, 2), t, round(l, 2), h, nb, k), H=T, rho=0.0,
                        pattern="solid"))
    return out


ANG = list(range(0, 65, 5))


def screen_part(drone, role, log=print):
    cs = case_caps(drone, role)
    if not cs:
        return None
    th_need = sorted({min(60, 5 * int(round(c["th"] / 5))) for c in cs})
    base = today(drone, role)
    rows = []
    cand = [("today", base)] + [(s["name"], s) for s in shapes(drone, role)]
    E0 = None
    for nm, s in cand:
        t0 = time.time()
        cols = {th: V3.columns3(s, th) for th in th_need}
        m0, m1 = mass_lin(s)
        pats = ["honeycomb"] if nm == "today" else PATS
        rh = [s["rho"]] if nm == "today" else RHOS
        for p in pats:
            for rho in rh:
                q = dict(s, pattern=p, rho=rho)
                if q["kind3"] == "bellows":
                    q["rho"] = s["rho"]
                    if rho != RHOS[0]:
                        continue
                Ec, Ed = energies(q, cs, th_need, cols)
                g = m0 + m1 * q["rho"]
                r = dict(shape=nm, kind=s["kind3"], pattern=p, rho=q["rho"], g=round(g, 3), E=np.round(Ec, 4).tolist(),
                         Ed=np.round(Ed, 4).tolist(), top=V3.top(s), a=s["a"])
                if nm == "today":
                    E0, E0d = Ec, Ed
                rows.append(r)
        log(f"  {drone} {role} {nm}: {time.time() - t0:.1f}s", flush=True)
    for s in spring_designs(drone, role, float(np.median([c["cap"] for c in cs]))):
        cu = V3.with_stop(V3.spring_law(s))
        Ec = np.array([V3.energy_to(cu, c["cap"])[0] for c in cs])
        rows.append(dict(shape=s["name"], kind="spring", pattern="solid TPU beams", rho=1.0, g=round(V3.mass(s), 3), E=np.round(Ec, 4).tolist(),
                         Ed=np.round(Ec, 4).tolist(), top=s["H"], a=ENV[(drone, role)][0], beam=s["beam"]))
    for r in rows:
        ratio = np.array(r["E"]) / np.maximum(E0, 1e-9)
        ratio_d = np.array(r["Ed"]) / np.maximum(E0d, 1e-9)
        r["ratio_v2rule"] = round(float(ratio.min()), 3)
        r["ratio_densify"] = round(float(ratio_d.min()), 3)
        r["worst_ratio"] = round(float(min(ratio.min(), ratio_d.min())), 3)          # robust: the worse of the two overhang rules
        r["worst_J"] = round(float(np.min(r["E"])), 4)
        r["J_per_g"] = round(float(np.min(r["E"])) / r["g"], 4)
        r["mean_ratio"] = round(float(ratio.mean()), 3)
    return dict(drone=drone, role=role, cases=cs, E_today=np.round(E0, 4).tolist(), E_today_densify=np.round(E0d, 4).tolist(), rows=rows,
                angles=th_need)


def energies(q, cs, th_need, cols=None):
    """J below each case's cap at its angle, under the two overhang rules (v3.FREE_DENSIFY 0: v2's, 1: densifying)"""
    out = []
    for fd in (0.0, 1.0):
        V3.FREE_DENSIFY = fd
        try:
            cu = {th: V3.with_stop(V3.law_full(q, th, cols=(cols or {}).get(th))) for th in th_need}
        finally:
            V3.FREE_DENSIFY = 0.0
        out.append(np.array([V3.energy_to(cu[min(60, 5 * int(round(c["th"] / 5)))], c["cap"])[0] for c in cs]))
    return out


def screen(drone, roles=("B", "T")):
    for role in roles:
        R = screen_part(drone, role)
        if R:
            json.dump(R, open(os.path.join(OUT, f"screen_{drone}_{role}.json"), "w"), default=float)
            best = sorted(R["rows"], key=lambda r: -r["worst_ratio"])[:12]
            for r in best:
                print(drone, role, r["shape"], r["pattern"], r["rho"], r["g"], r["worst_ratio"], r["J_per_g"], flush=True)


# -------------------------------------------------------------------------------------------------------------- frame
def frame(drone, role, picks):
    """picks: [(label, spec)] for this role; the other role stays today's honeycomb pick"""
    from duet.bumpers import v3land as L3
    out = []
    for lab, s in picks:
        sT, sB = (s, today(drone, "B")) if role == "T" else (today(drone, "T"), s)
        r = L3.run(drone, sT, sB, "landing" if role == "B" else "crash")
        out.append(dict(label=lab, spec={k: v for k, v in s.items() if not k.startswith("_")}, summary=r["summary"], mass_model_g=r["mass_model_g"],
                        rows=[dict(case=x["case"], kind=x["kind"], h_cm=x["h_cm"], fail=x["fail"], where=x["where"]) for x in r["rows"]]))
        print(drone, role, lab, r["summary"], flush=True)
        if len(out) <= 3:                       # today and the two best: again with the other overhang rule (densifying)
            V3.FREE_DENSIFY = 1.0
            try:
                r2 = L3.run(drone, sT, sB, "landing" if role == "B" else "crash")
            finally:
                V3.FREE_DENSIFY = 0.0
            out[-1]["summary_densify"] = r2["summary"]
            print("   densify:", r2["summary"], flush=True)
    return out


def best_per(rows, key):
    """the best density of each (shape, pattern) by the worst case against today's pick, then the best of each `key`"""
    bp = {}
    for r in rows:
        k = (r["shape"], r["pattern"])
        if k not in bp or (r["worst_ratio"], r["J_per_g"]) > (bp[k]["worst_ratio"], bp[k]["J_per_g"]):
            bp[k] = r
    out = {}
    for r in bp.values():
        k = r[key]
        if k not in out or (r["worst_ratio"], r["J_per_g"]) > (out[k]["worst_ratio"], out[k]["J_per_g"]):
            out[k] = r
    return bp, out


def rank(R, tol=0.03):
    """every (shape, pattern) at its best density, best first: the worst case against today's pick; within tol of the best,
    the lighter (J per g) first"""
    bp, _ = best_per([r for r in R["rows"] if r["shape"] != "today"], "shape")
    L = sorted(bp.values(), key=lambda r: -r["worst_ratio"])
    top = L[0]["worst_ratio"] if L else 0
    near = sorted([r for r in L if r["worst_ratio"] >= top - tol], key=lambda r: -r["J_per_g"])
    return near + [r for r in L if r["worst_ratio"] < top - tol]


def spec_of(drone, role, r):
    """rebuild a screened candidate's spec"""
    for s in shapes(drone, role):
        if s["name"] == r["shape"]:
            return dict(s, pattern=r["pattern"], rho=r["rho"], name=f'{r["shape"]}, {r["pattern"]} {round(100 * r["rho"])} %')
    raise KeyError(r["shape"])


def graded_score(R, q):
    """(robust worst ratio, ratio v2 rule, ratio densify rule, g) for any spec against the screen's caps and today's energies"""
    cs = R["cases"]
    th_need = sorted({min(60, 5 * int(round(c["th"] / 5))) for c in cs})
    Ec, Ed = energies(q, cs, th_need)
    r0 = float((Ec / np.maximum(np.array(R["E_today"]), 1e-9)).min())
    r1 = float((Ed / np.maximum(np.array(R["E_today_densify"]), 1e-9)).min())
    return min(r0, r1), r0, r1, V3.mass(q)


def shortlist(drone, role, k=5):
    """the frame stage's field: the best k by rank (at most two of one shape), the best of today's own shape, and the best
    graded version (a soft top layer over a stiffer core, one height-range modifier) of the two best"""
    R = json.load(open(os.path.join(OUT, f"screen_{drone}_{role}.json")))
    L = rank(R)
    out, per = [], {}
    for r in L:
        if r["kind"] == "spring" or per.get(r["shape"], 0) >= 2:
            continue
        out.append(r); per[r["shape"]] = per.get(r["shape"], 0) + 1
        if len(out) >= k:
            break
    tshape = {"dome": "dome (flat, full footprint)", "column": "column"}[today(drone, role)["kind3"]]
    own = [r for r in L if r["shape"] == tshape]
    if own and own[0] not in out:
        out.append(own[0])
    specs = [("today", today(drone, role))] + [(f"{r['shape']}, {r['pattern']} {round(100 * r['rho'])} %", spec_of(drone, role, r)) for r in out]
    head = V3.V.SC["head_top"] if drone == "scout" else V3.V.OS["head_top"]
    for lab, s in specs[1:3]:
        best = None
        for frac in (0.3, 0.45):
            for soft in (0.6, 0.75):
                for core in (1.0, 1.15):
                    q = {k_: v for k_, v in s.items() if not k_.startswith("_")}
                    q.update(cap=round(frac * (V3.top(s) - head), 1), rho_cap=round(soft * s["rho"] * core, 3), rho=round(min(0.6, s["rho"] * core), 3))
                    e = graded_score(R, q)
                    if best is None or e[0] > best[0][0]:
                        best = (e, q)
        q = best[1]
        q["name"] = lab + f", graded: top {q['cap']} mm at {round(100 * q['rho_cap'])} % over {round(100 * q['rho'])} %"
        specs.append((q["name"], q))
    return specs


def frame_stage(drone, role):
    specs = shortlist(drone, role)
    R = json.load(open(os.path.join(OUT, f"screen_{drone}_{role}.json")))
    res = frame(drone, role, specs)
    for x, (lab, s) in zip(res, specs):
        x["g_tpu"] = round(V3.mass(s), 3)
        sc = graded_score(R, s)
        x["screen_worst_ratio"], x["ratio_v2rule"], x["ratio_densify"] = round(sc[0], 3), round(sc[1], 3), round(sc[2], 3)
    json.dump(res, open(os.path.join(OUT, f"frame_{drone}_{role}.json"), "w"), indent=1, default=float)


def densify_stage(drone, role):
    """the second overhang rule for every finalist that could still be picked (beats today by MARGIN, no more of its load
    over air than FREE_SLACK more than today's) and has not had it yet"""
    from duet.bumpers import v3land as L3
    fp = os.path.join(OUT, f"frame_{drone}_{role}.json")
    X = json.load(open(fp))
    R = json.load(open(os.path.join(OUT, f"screen_{drone}_{role}.json")))
    th = worst_case(R)["th"]
    t = X[0]; ft = V3.free_share(dict(t["spec"]), th, 2.0)
    for x in X[1:]:
        if x.get("summary_densify") or x["summary"]["worst_cm"] < MARGIN * t["summary"]["worst_cm"]:
            continue
        s = dict(x["spec"])
        if V3.free_share(s, th, 2.0) > ft + FREE_SLACK or ratio_uniform(R, s, 1.0) < 1.0:
            continue
        sT, sB = (s, today(drone, "B")) if role == "T" else (today(drone, "T"), s)
        V3.FREE_DENSIFY = 1.0
        try:
            r2 = L3.run(drone, sT, sB, "landing" if role == "B" else "crash")
        finally:
            V3.FREE_DENSIFY = 0.0
        x["summary_densify"] = r2["summary"]
        print(drone, role, x["label"], "densify:", r2["summary"], flush=True)
        json.dump(X, open(fp, "w"), indent=1, default=float)


# ------------------------------------------------------------------------------------------------------------- report
TESTED = {"honeycomb", "grid", "gyroid", "triangles", "cubic", "concentric", "rectilinear"}    # a published TPU test exists
MARGIN = 1.05          # a new pick must beat today's worst case by 5 % in the frame model (F) under both overhang rules
FREE_SLACK = 0.10      # and carry no more than 10 points more of its force on columns over air than today's (the K_FREE rule, E)
PARTS = [("scout", "B"), ("scout", "T"), ("overseer", "B"), ("overseer", "T")]
NAME = {("scout", "B"): "Scout S2 foot", ("scout", "T"): "Scout S2 top", ("overseer", "B"): "Overseer OS1 foot",
        ("overseer", "T"): "Overseer OS1 top"}


def worst_case(R):
    return min(R["cases"], key=lambda c: c["h_cm"])


def shape_name(s):
    """the screen's shape name (names are '<shape>, <pattern> <n> %[, graded ...]', and a shape name may hold a comma)"""
    m = re.match(r"^(.*), ([a-z_0-9]+) \d+ %", s.get("name") or "")
    return m.group(1) if m else s["kind3"]


def label(s):
    sh = shape_name(s)
    lab = f"{sh}, {V3.PATTERNS[s['pattern']]['bambu'].split(' (')[0].lower()}"
    if s.get("cap"):
        lab += f" graded {round(100 * s['rho_cap'])} over {round(100 * s['rho'])} %"
    return lab


def describe(R, x, today_lab=None):
    s = dict(x["spec"]); wc = worst_case(R); th = wc["th"]
    cu = V3.with_stop(V3.law_full(s, th))
    E, w, hit = V3.energy_to(cu, wc["cap"])
    stroke = cu[-2][0]
    sm, sd = x["summary"], x.get("summary_densify") or {}
    key = "worst_cm"
    return dict(label=today_lab or label(s), shape=shape_name(s), spec=s, pattern=s["pattern"], rho=s["rho"], g_tpu=x["g_tpu"], J=round(E, 3),
                J_per_g=round(E / x["g_tpu"], 3), pk_pl=round(V3.peak(s["pattern"], th), 2), theta=round(th, 1), cap_N=round(wc["cap"]),
                crush_at_cap=round(w, 2), stroke=round(stroke, 2), bottoms=bool(w >= stroke - 0.05), worst_cm=sm[key],
                worst_case=sm["worst_case"], worst_cm_densify=sd.get(key), flat_cm=sm.get("flat_cm"), tilt20_min_cm=sm.get("tilt20_min_cm"),
                one_foot30_min_cm=sm.get("one_foot30_min_cm"), crash_min_cm=sm.get("crash_min_cm"), corner_min_cm=sm.get("corner_min_cm"),
                ratio=x["screen_worst_ratio"], ratio_v2rule=x["ratio_v2rule"], ratio_densify=x["ratio_densify"],
                tested=s["pattern"] in TESTED, top=round(V3.top(s), 2), a=s["a"],
                free_share=round(V3.free_share(s, th, max(0.5 * w, 0.5)), 2), ratio_uniform=ratio_uniform(R, s, x["screen_worst_ratio"]),
                land=(dict(worst=sm["worst_cm"], flat=sm.get("flat_cm"), tilt=sm.get("tilt20_min_cm"), one_foot=sm.get("one_foot30_min_cm"),
                           worst_case=sm["worst_case"], worst_where=sm.get("worst_fail"), drops={}, model="v3land, current frame")
                      if sm.get("flat_cm") is not None else None),
                crash=(dict(worst_cm=sm["worst_cm"], worst_case=sm["worst_case"], worst_fail=sm.get("worst_fail"),
                            crash_cm=sm.get("crash_min_cm"), corner_cm=sm.get("corner_min_cm"), model="v3land, current frame")
                       if sm.get("crash_min_cm") is not None else None))


def ratio_uniform(R, s, r0):
    """the screen's robust ratio with this pattern's free-column share set to v2's 0.5 (concentric's 0.2 is E, untested)"""
    P = V3.PATTERNS[s["pattern"]]
    if abs(P["kfree"] - 0.5) < 1e-9:
        return r0
    k0 = P["kfree"]; P["kfree"] = 0.5
    try:
        return round(graded_score(R, dict(s))[0], 3)
    finally:
        P["kfree"] = k0


def choose(rows):
    """(pick, why, candidate): _choose's pick, unless it changes today's pattern. Every pattern's off-axis law is E (no TPU test
    past 0 deg; the prism patterns borrow aluminium's, ARQ23), so a pick that swaps honeycomb (five TPU sources) for a pattern
    with fewer waits for its drop coupon: it is the candidate the coupons test against today's (DEFAULT)"""
    p, why = _choose(rows)
    t = rows[0]
    if p is not t and p["pattern"] != t["pattern"]:
        return t, (f"the model's best, {p['label']} {round(100 * p['rho'])} % ({p['worst_cm']:.1f} against {t['worst_cm']:.1f} cm, F), "
                   f"changes the pattern on an off-axis law with no TPU test; it is the drop coupon to beat first (DEFAULT)"), p
    return p, why, None


def _choose(rows):
    """today stays unless a finalist beats its worst case by MARGIN in the frame model under v2's overhang rule and is no worse
    under the densifying rule (where run) and on the screen's robust ratio; among those within 3 % of the best, the lighter;
    an untested pattern gives way to a tested one within 5 %"""
    t = rows[0]
    ok = [r for r in rows[1:] if r["worst_cm"] >= MARGIN * t["worst_cm"] and r["ratio"] >= 1.0
          and (r["worst_cm_densify"] is None or t["worst_cm_densify"] is None or r["worst_cm_densify"] >= t["worst_cm_densify"])
          and r["free_share"] <= t["free_share"] + FREE_SLACK and r["ratio_uniform"] >= 1.0]
    if not ok:
        return t, "no finalist beats today's by 5 % in the frame model under both overhang rules with no more of its load over air"
    best = max(r["worst_cm"] for r in ok)
    near = sorted([r for r in ok if r["worst_cm"] >= 0.97 * best], key=lambda r: r["g_tpu"])
    p = near[0]
    sound = lambda r: r["tested"] and r["spec"].get("walls", True)
    if not sound(p):
        alt = [r for r in ok if sound(r) and r["worst_cm"] >= 0.95 * p["worst_cm"]]
        if alt:
            why = ("its pattern has no TPU test" if not p["tested"] else
                   "it has no wall or top skin (open cell ends on gravel and grass, not modelled)")
            return min(alt, key=lambda r: r["g_tpu"]), f"{p['label']} models a little lighter but {why}; this one is within 5 %"
    return p, "best worst case in the frame model, beats today's by 5 % or more under both overhang rules"


GATE = os.path.join(OUT, "gate.json")


def _geo_key(s):
    """the drawn body depends on the shape only (pattern and density are slicer settings), the cap modifier on the cap"""
    return json.dumps({k: v for k, v in s.items() if k not in ("pattern", "rho", "rho_cap") and not k.startswith("_")},
                      sort_keys=True, default=str)


def gate_ok(r):
    """the solid check (nox/solid_check.py) on a row's drawn body and cap modifier, cached in runs/v3/gate.json: nothing is a
    pick, a candidate or a coupon file unless it reads PASS (hard rule)"""
    from duet.bumpers import v2build as VB
    s = r["spec"]
    if s.get("kind3") == "spring":
        r["gate"] = "FAIL analytic only (no drawn body)"
        return False
    G0 = json.load(open(GATE)) if os.path.exists(GATE) else {}
    k = _geo_key(s)
    if k not in G0:
        d = os.path.join(OUT, "_gate"); os.makedirs(d, exist_ok=True)
        body, _ = V3.solid(s)
        f = VB.save(body, os.path.join(d, "body.stl")); g, line = VB.gate(f)
        if g == "PASS" and s.get("cap"):
            fc = VB.save(body.trim_by_plane((0.0, 0.0, 1.0), V3.top(s) - s["cap"]), os.path.join(d, "cap.stl"))
            g, line = VB.gate(fc)
        for x in ("body.stl", "cap.stl"):
            if os.path.exists(os.path.join(d, x)):
                os.remove(os.path.join(d, x))
        G0[k] = dict(gate=g, line=line, shape=r.get("shape") or shape_name(s))
        json.dump(G0, open(GATE, "w"), indent=1)
    r["gate"] = G0[k]["gate"] + " " + G0[k]["line"].split(" ", 1)[-1][:160] if G0[k]["gate"] == "FAIL" else "PASS"
    return G0[k]["gate"] == "PASS"


def report():
    from duet.bumpers import v3pics as PX
    parts, screens = [], []
    for drone, role in PARTS:
        R = json.load(open(os.path.join(OUT, f"screen_{drone}_{role}.json")))
        X = json.load(open(os.path.join(OUT, f"frame_{drone}_{role}.json")))
        rows = [describe(R, X[0], "today: " + label(X[0]["spec"]))] + [describe(R, x) for x in X[1:]]
        out_g = []                                     # a pick or candidate that fails the solid check gives way to the next
        while True:
            pick, why, cand = choose([r for r in rows if r not in out_g])
            bad = next((x for x in (pick, cand) if x is not None and x is not rows[0] and not gate_ok(x)), None)
            if bad is None:
                break
            out_g.append(bad)
        if out_g:
            why += ("; " + ", ".join(x["label"] + ("" if " graded " in x["label"] else f" {round(100 * x['rho'])} %") for x in out_g)
                    + " would have led but fail" + ("s" if len(out_g) == 1 else "") + " the solid check as drawn")
        fin = sorted(rows[1:], key=lambda r: -r["worst_cm"])
        nrows = len(R["rows"])
        parts.append(dict(drone=drone, role=role, name=NAME[(drone, role)], today=rows[0], pick=pick, why=why, finalists=fin, candidate=cand,
                          changed=pick is not rows[0], worst_case=worst_case(R), field_rows=nrows, gated_out=[x["label"] for x in out_g]))
        screens.append((NAME[(drone, role)], R))
    json.dump(dict(parts=parts), open(os.path.join(OUT, "report.json"), "w"), indent=1, default=float)
    pictures()
    for p in parts:
        print(p["name"], "changed" if p["changed"] else "kept", p["pick"]["label"], round(100 * p["pick"]["rho"]), p["pick"]["worst_cm"],
              "today", p["today"]["worst_cm"], "|", p["why"])


def pictures():
    """field.png, crush_<drone>.png, sections.png from report.json and the screens"""
    from duet.bumpers import v3pics as PX
    parts = json.load(open(os.path.join(OUT, "report.json")))["parts"]
    screens = [(p["name"], json.load(open(os.path.join(OUT, f"screen_{p['drone']}_{p['role']}.json")))) for p in parts]
    PX.field_chart(screens, os.path.join(OUT, "field.png"))
    nm = lambda r, tag="": f"{r['label']}{'' if ' graded ' in r['label'] else ' ' + str(round(100 * r['rho'])) + ' %'}{tag}"
    for drone in ("scout", "overseer"):
        d = {}
        for p in parts:
            if p["drone"] != drone:
                continue
            R = dict(screens)[p["name"]]
            cands, seen = [(nm(p["today"]), p["today"]["spec"])], {p["today"]["shape"]}
            if p["changed"]:
                cands.append((nm(p["pick"], " (pick)"), p["pick"]["spec"])); seen.add(p["pick"]["shape"])
            if p.get("candidate"):
                cands.append((nm(p["candidate"], " (coupon candidate)"), p["candidate"]["spec"])); seen.add(p["candidate"]["shape"])
            for r in p["finalists"]:
                if len(cands) >= 5:
                    break
                if r["shape"] not in seen:
                    cands.append((nm(r), r["spec"])); seen.add(r["shape"])
            wc = worst_case(R)
            capl = [("worst case", wc["cap"])] + [(c["kind"], c["cap"]) for c in sorted(R["cases"], key=lambda c: c["cap"])[:1]]
            d[p["role"]] = dict(cands=cands, caps=capl, th=wc["th"])
        PX.crush_chart(drone, d, os.path.join(OUT, f"crush_{drone}.png"))
    items = []
    for p in parts:
        items.append((p["name"] + ": today, " + nm(p["today"]).replace("today: ", ""), p["today"]["spec"]))
        if p["changed"]:
            items.append((p["name"] + ": pick, " + nm(p["pick"]), p["pick"]["spec"]))
        if p.get("candidate"):
            items.append((p["name"] + ": coupon candidate, " + nm(p["candidate"]), p["candidate"]["spec"]))
    PX.sections(items, os.path.join(OUT, "sections.png"), "Today, the pick and the coupon candidate, cut through the axis (C); "
                "dark 100 % (solid modifier), light the soft top (cap modifier)")


# ------------------------------------------------------------------------------------------------------------- coupons
HEIGHTS = (5, 10, 15, 20, 25, 30)      # cm, the rig: 1.0 kg flat striker on a guide (print_v2/README.md, Drop)


def drop_crush(s, th, heights=HEIGHTS, m=1.0):
    """[(cm, crush mm or None if it reaches the head, force N)] for a m kg flat striker dropped on the part at th to its axis
    (a wedge of th under the seat block): all the drop energy into the crush along the striker's normal (E)"""
    cu = V3.with_stop(V3.law_full(s, th))
    head = cu[-2][0]
    out = []
    for h in heights:
        need = m * 9.81 * h / 100.0 * 1000.0          # N mm
        E, w0, f0, hit = 0.0, 0.0, 0.0, None
        for w, f in cu:
            dE = 0.5 * (f0 + f) * (w - w0)
            if E + dE >= need:
                fr = (need - E) / dE if dE > 0 else 1.0
                hit = (w0 + fr * (w - w0), f0 + fr * (f - f0)); break
            E += dE; w0, f0 = w, f
        if hit is None or hit[0] > head + 0.05:
            out.append((h, None, None))
        else:
            out.append((h, round(hit[0], 1), round(hit[1])))
    return out, round(head, 1)


def coupons(rep):
    """per part: today's (the control) and the best three other shapes of the frame stage (each with its best pattern and
    density; the pick first if it changed), feet at 0, 15 and 30 deg (wedges), tops at their worst crash angle"""
    out = []
    for p in rep["parts"]:
        if p["role"] != "B" and not p["changed"]:      # a top that stays: no top candidate moves its crash case (report)
            continue
        seen, rows = {p["today"]["shape"]}, [p["today"]]
        pool = ([p["pick"]] if p["changed"] else []) + ([p["candidate"]] if p.get("candidate") else []) + p["finalists"]
        pool = [r for r in pool if r is p["today"] or gate_ok(r)]   # a coupon file must pass the solid check too
        for r in pool:                                 # one a shape first
            if r["shape"] in seen or r in rows:
                continue
            seen.add(r["shape"]); rows.append(r)
            if len(rows) >= 4:
                break
        pairs = {(r["shape"], r["pattern"]) for r in rows}
        for r in pool:                                 # then another pattern on a shape already in
            if len(rows) >= 4:
                break
            if (r["shape"], r["pattern"]) not in pairs:
                pairs.add((r["shape"], r["pattern"])); rows.append(r)
        angs = (0, 15, 30) if p["role"] == "B" else (round(p["worst_case"]["th"]),)
        for r in rows:
            for a in angs:
                tab, head = drop_crush(r["spec"], a)
                out.append(dict(drone=p["drone"], role=p["role"], part=p["name"], label=r["label"], pattern=r["pattern"],
                                rho=r["rho"], th=a, head_mm=head, drops=tab, control=r is p["today"], pick=r["label"] == p["pick"]["label"]))
    return out


PRINT = os.path.join(HERE, "print_v2")


def _slug(s):
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")


def export(s, path_stem, title_lines, pics=None):
    """body, solid modifier and (graded) cap modifier, each through nox/solid_check.py; a picture of the body (v2build's
    sheet). Returns {file: gate line}"""
    from duet.bumpers import v2build as VB, v2pics as P2
    body, zone = V3.solid(s)
    out = {}
    f = VB.save(body, path_stem + ".stl"); fz = VB.save(zone, path_stem + "_solid_modifier.stl")
    files = [f, fz]
    extra = [(VB.tm(zone), P2.COL["zone"])]
    if s.get("cap"):
        cm = body.trim_by_plane((0.0, 0.0, 1.0), V3.top(s) - s["cap"])     # v2.cap_modifier with v3's crown
        fc = VB.save(cm, path_stem + "_cap_modifier.stl"); files.append(fc)
        extra = [(VB.tm(cm), P2.COL["cap"])] + extra
    for x in files:
        out[os.path.relpath(x, ROOT)] = VB.gate(x)
    if pics:
        P2.sheet(f, os.path.join(pics, os.path.basename(path_stem) + ".png"), os.path.basename(f),
                 title_lines + [f"solid check {out[os.path.relpath(f, ROOT)][0]}"], extra=extra)
    return out


V2_KINDS = ("dome", "column", "ring", "spheroid")      # v3 kinds whose solid is v2's (v2build's pictures and checks run on them)


def _part_entry(VB, s, f, fz, fc, g, line, body, zone, x):
    """results.json part record (v2build's keys), numbers from v3 (laws at 0 deg, E) and v3land (F)"""
    V = V3.V
    L = V3.law(s, 0.0)
    return dict(spec={k: v for k, v in s.items() if not k.startswith("_")}, file=os.path.relpath(f, ROOT),
                modifier=os.path.relpath(fz, ROOT), cap_modifier=os.path.relpath(fc, ROOT) if fc else None,
                z_split_C=round(V3.top(s) - s["cap"], 2) if s.get("cap") else None, gate=g, gate_line=line,
                tpu_g_E=round(V3.mass(s, (body, zone)), 2), part_g_E=round(V.part_mass(s, (body, zone)), 2),
                crown_over_floor_C=round(V3.top(s), 2), proud_over_face_edge_C=round(V3.top(s) - V3.RD.H_CUP, 2),
                footprint_r_C=round(s["a"], 2), stroke_to_heads_C=round(V3.with_stop(V3.law_full(s, 0.0))[-2][0], 2),
                law_E=L, peak_N_E=round(L[-2][1], 0), volume_mm3_M=round(body.volume(), 0), modifier_mm3_M=round(zone.volume(), 0),
                size_mm_M=[round(float(v), 1) for v in VB.tm(body).extents],
                landing_cm_F=x.get("land"), crash_cm_F=x.get("crash"), source="duet/bumpers/v3study.py (shape and infill study, 4 Dec)")


def build(rep):
    """print files for every part whose pick changed, as v2build.py makes them (body, solid modifier, cap modifier, the gate,
    a picture, the foot's section on its node face, the foaming alternative's file), into print_v2/<drone>/ and results.json.
    A changed foot's old print file becomes <drone>_foot_alt_tpu.stl (the drop coupon's control and the fallback)."""
    from duet.bumpers import v2build as VB, v2pics as P2, v2pick as PK
    V = V3.V
    fp = os.path.join(PRINT, "results.json")
    res = json.load(open(fp))
    log = []
    for p in rep["parts"]:
        if not p["changed"]:
            continue
        drone, role = p["drone"], p["role"]; rn = ROLE[role]
        s = dict(p["pick"]["spec"])
        if s["kind3"] not in V2_KINDS:
            raise SystemExit(f"{drone} {rn}: {s['kind3']} has no v2 solid; add it to v2build before saving")
        rec = res["drones"][drone]; d = os.path.join(PRINT, drone)
        pics = os.path.join(PRINT, "pics")
        todo = [(rn, s, dict(land=p["pick"].get("land"), crash=p["pick"].get("crash")), "the pick (shape and infill study, 4 Dec)")]
        if role == "B":
            t = dict(p["today"]["spec"])
            todo.append(("foot_alt", t, dict(land=p["today"].get("land")), "the v2 pick, now the drop coupon's control and the fallback"))
        for nm, q, x, what in todo:
            body, zone = V3.solid(q)
            f = VB.save(body, os.path.join(d, f"{drone}_{nm}_tpu.stl"))
            fz = VB.save(zone, os.path.join(d, f"{drone}_{nm}_tpu_solid_modifier.stl"))
            extra = [(VB.tm(zone), P2.COL["zone"])]; fc = None
            cpath = os.path.join(d, f"{drone}_{nm}_tpu_cap_modifier.stl")
            if q.get("cap"):
                cm = body.trim_by_plane((0.0, 0.0, 1.0), V3.top(q) - q["cap"])
                fc = VB.save(cm, cpath); extra = [(VB.tm(cm), P2.COL["cap"])] + extra
            elif os.path.exists(cpath):
                os.remove(cpath)
            g, line = VB.gate(f)
            gz, _ = VB.gate(fz)
            gc = VB.gate(fc)[0] if fc else "PASS"
            if "PASS" != g or gz != "PASS" or gc != "PASS":
                raise SystemExit(f"{f}: solid check {g} / modifier {gz} / cap {gc}: fix the design, not the mesh")
            rec["parts"][nm] = _part_entry(VB, q, f, fz, fc, g, line, body, zone, x)
            rec["files"][os.path.basename(f)] = g
            core = (f"honeycomb {round(100 * q['rho'])} %" + (f", the top {q['cap']:.0f} mm {round(100 * q['rho_cap'])} % (cap modifier)"
                                                              if q.get("cap") else ""))
            lines = [f"{drone.capitalize()} {nm.replace('_', ' ')}: {what}",
                     f"{label(q)}: TPU 95A, {core}, 1 wall, the dark zone 100 % (solid modifier)",
                     f"crown {V3.top(q):.1f} over the floor; footprint r {q['a']:.1f} (C); TPU {V3.mass(q, (body, zone)):.2f} g, as fitted "
                     f"{V.part_mass(q, (body, zone)):.2f} g with the hardware (E); solid check {g}"]
            P2.sheet(f, os.path.join(pics, f"{drone}_{nm}_tpu.png"), os.path.basename(f), lines, extra=extra)
            log.append((os.path.relpath(f, ROOT), g))
            if nm == "foot":
                VB.seat_section(drone, q, os.path.join(pics, f"{drone}_foot_section.png"),
                                f"{drone.capitalize()} foot on its node face, installed, cut through the axis")
                ff = VB.save(body, os.path.join(d, f"{drone}_foot_foam_alt.stl")); gf, lf = VB.gate(ff)
                fo = PK.foam(drone, {k: q[k] for k in ("kind", "H", "rho", "R", "a", "law", "cap", "rho_cap") if q.get(k) is not None})
                rec["parts"]["foot_foam_alt"] = dict(file=os.path.relpath(ff, ROOT), gate=gf, gate_line=lf, **fo)
                rec["files"][os.path.basename(ff)] = gf
                P2.sheet(ff, os.path.join(pics, f"{drone}_foot_foam_alt.png"), os.path.basename(ff),
                         [f"{drone.capitalize()} foot, foaming-TPU alternative: the same solid as {drone}_foot_tpu.stl, printed foamed "
                          f"(wall about {fo['wall_rho']} g/cm3, E)",
                          f"infill raised to {fo['rho']} for the same crush force (E, no measured foam crush data); {fo['part_g']} g as "
                          f"fitted (E)", f"drop coupon first (README): swap only if it beats the TPU 95A foot; solid check {gf}"],
                         col=P2.COL["foam"], extra=[(VB.tm(zone), P2.COL["zone"])])
                log.append((os.path.relpath(ff, ROOT), gf))
        if role == "B":                               # the V2 card's foot rows (content_bumpers.py): the pick and the old pick
            for k, nm in (("B", "foot"), ("B_alt", "foot_alt")):
                e = rec["parts"][nm]
                rec["grams"][k] = e["part_g_E"]; rec["proud"][k] = round(e["proud_over_face_edge_C"], 1); rec["land"][k] = e["landing_cm_F"]
                q = e["spec"]
                rec.setdefault("labels", {})[k] = (f"hex {q['kind3']} r{q['a']:.1f} H{V3.top(q):.1f}, {round(100 * q['rho'])} %"
                                                   if q["kind3"] != "dome" else f"hex-core dome R{q['R']:.0f} H{q['H']:.0f}, "
                                                   f"{round(100 * q['rho'])} %") + (" (the v2 pick)" if k == "B_alt" else "")
            rec["land_note"] = ("The two foot rows are the shape and infill study (4 Dec) on the current frame model (v3land, laws at "
                                "each foot's load angle); the other rows are the v2 study on its branch frame, so compare within a group.")
        rec.setdefault("v3", {})[rn] = dict(pick=p["pick"]["label"], rho=p["pick"]["rho"], why=p["why"], today=p["today"]["label"],
                                            land_or_crash_F=dict(pick=p["pick"].get("land") or p["pick"].get("crash"),
                                                                 today=p["today"].get("land") or p["today"].get("crash")))
    json.dump(res, open(fp, "w"), indent=1, default=float)
    return log


def coupon_files(rep, cps):
    """the drop coupons that are not already print files: print_v2/coupons_v3/<drone>/<shape>_<pattern>_<rho>.stl"""
    done, res = set(), {}
    for c in cps:
        if c["control"] or c["pick"] or (c["drone"], c["role"], c["label"]) in done:      # both already print files
            continue
        done.add((c["drone"], c["role"], c["label"]))
        p = next(q for q in rep["parts"] if q["drone"] == c["drone"] and q["role"] == c["role"])
        r = next(x for x in [p["pick"]] + p["finalists"] if x["label"] == c["label"])
        d = os.path.join(PRINT, "coupons_v3", c["drone"]); os.makedirs(d, exist_ok=True)
        stem = os.path.join(d, f"{c['drone']}_{ROLE[c['role']]}_{_slug(r['shape'])}_{r['pattern']}_{round(100 * r['rho'])}")
        if r["spec"].get("cap"):
            stem += f"_cap{round(100 * r['spec']['rho_cap'])}"
        lines = [f"drop coupon: {NAME[(c['drone'], c['role'])]}, {r['label']}, {round(100 * r['rho'])} % (TPU 95A, 1 wall, crown up)",
                 f"TPU {r['g_tpu']:.2f} g (E); crown {r['top']:.1f} over the floor (C); the dark zone 100 % (solid modifier)"]
        res[c["label"] + f" ({c['drone']} {ROLE[c['role']]})"] = export(r["spec"], stem, lines, pics=os.path.join(PRINT, "pics"))
    return res


# ------------------------------------------------------------------------------------------------------- the card's file
def _pct(v):
    return f"{round(100 * v)} %"


def field_summary(drone, role):
    """per shape its best (pattern, density) and per pattern its best (shape, density), by the screen's robust ratio"""
    R = json.load(open(os.path.join(OUT, f"screen_{drone}_{role}.json")))
    bp, by_shape = best_per([r for r in R["rows"] if r["shape"] != "today"], "shape")
    _, by_pat = best_per([r for r in R["rows"] if r["shape"] != "today"], "pattern")
    return (sorted(by_shape.values(), key=lambda r: -r["worst_ratio"]), sorted(by_pat.values(), key=lambda r: -r["worst_ratio"]),
            len(R["rows"]))


def pickfile():
    """runs/v3/pick.json: report.json's parts, the coupons with their predicted crush, and the card's texts"""
    rep = json.load(open(os.path.join(OUT, "report.json")))
    cps = coupons(rep)
    P = {(p["drone"], p["role"]): p for p in rep["parts"]}
    ch = [p for p in rep["parts"] if p["changed"]]
    kept = [p for p in rep["parts"] if not p["changed"]]

    def short(r):
        lab = r["label"].replace("today: ", "")
        return lab if " graded " in lab else f"{lab} {_pct(r['rho'])}"
    one = ("; ".join(f"{p['name']}: {short(p['pick'])}, was {short(p['today'])} (worst {p['pick']['worst_cm']:.0f} against "
                     f"{p['today']['worst_cm']:.0f} cm, F)" for p in ch)
           + ("; " if ch else "") + ", ".join(p["name"] for p in kept) + (" stay as they are" if kept else "")
           + ". Honeycomb stays the pattern on every part.")
    fs = {k: field_summary(*k) for k in P}
    n_rows = sum(v[2] for v in fs.values())
    best_pat = {f"{k[0]} {k[1]}": v[1][0]["pattern"] for k, v in fs.items()}
    sb, st, ob, ot = P[("scout", "B")], P[("scout", "T")], P[("overseer", "B")], P[("overseer", "T")]
    gy = {k: next(x for x in v[1] if x["pattern"] == "gyroid")["worst_ratio"] for k, v in fs.items()}
    top_best = lambda p: max(r["worst_cm"] for r in p["finalists"])
    c = ob.get("candidate")
    sure = (f"The screen ran {n_rows} rows: about 20 shapes x {len([p for p, q in V3.PATTERNS.items() if q['tier'] in (1, 2, 3)])} "
            "Bambu patterns x densities 10 to 60 % on each part, each scored on the energy it takes before the force reaches the "
            "frame's failure force in every landing or crash case, at that case's load angle (E laws, F caps); the best few went "
            "through the frame model. What the model is sure of: shape matters more than pattern (the spread across shapes is 0.1 "
            "to 1.3 of today, across patterns on one shape about 0.8 to 1.2). Honeycomb is the best pattern on both Scout parts "
            "and within 7 % of the best on the Overseer's. Off axis the honeycomb's buckling peak fades (peak over plateau "
            f"{sb['today']['pk_pl']:.2f} at the feet's {sb['today']['theta']:.0f} deg against 1.5 flat), so it is not harsh in the "
            "cases that break things. Gyroid never leads (best "
            f"{min(gy.values()):.2f} to {max(gy.values()):.2f} of today); rectilinear, locked zag and curved TPU beams are well "
            "under. The Scout foot gains most from a straight column under the full footprint: more crush before the failure "
            f"force at 15 deg ({sb['pick']['J']:.2f} against {sb['today']['J']:.2f} J, E). The tops do not limit their crashes "
            f"(best alternative {top_best(st):.1f} against {st['today']['worst_cm']:.1f} cm Scout, {top_best(ot):.1f} against "
            f"{ot['today']['worst_cm']:.1f} Overseer, F). "
            + (f"On the Overseer foot concentric rings lead ({short(c)}, {c['worst_cm']:.1f} against "
               f"{ob['today']['worst_cm']:.1f} cm one foot first, but {c['flat_cm']:.0f} against {ob['today']['flat_cm']:.0f} flat and "
               f"{c['g_tpu'] - ob['today']['g_tpu']:.1f} g more a foot), on laws no TPU test covers off axis, so it is the coupon to "
               "beat, not the pick. " if c else "")
            + (lambda cc: f"On the Overseer foot concentric rings lead the model ({short(cc)}, {cc['worst_cm']:.1f} against "
               f"{ob['today']['worst_cm']:.1f} cm one foot first, F), but only on concentric's own share for a column over air "
               f"(0.2, E, untested): at v2's 0.5 it falls to {cc['ratio_uniform']:.2f} of today"
               + (f", and the {ob['gated_out'][0].split(',')[0]}, which held there, fails the solid check as drawn (a 1.0 mm "
                  "floor over the plate and knife edges where its bore meets the counterbores)"
                  if ob.get("gated_out") else "") + ". So today's foot stays and a concentric column is a drop coupon. "
               if (cc is not None and not c) else "")(
                next((r for r in ob["finalists"] if r["pattern"] == "concentric" and r.get("gate", "PASS") == "PASS"), None))
            + ("Posts lead the Scout foot screen but carry 0.96 of their load on columns over air, and as drawn their base is "
               "1.0 mm over the shelf and they join it on necks under 2 mm, so they fail the solid check: out until redrawn. "
               if any(r["shape"].startswith(("3 posts", "4 posts", "6 posts")) and r.get("gate", "PASS") != "PASS"
                      for r in sb["finalists"]) else "")
            + "Only the coupons can confirm: each pattern's plateau in TPU 95A off axis (no TPU test exists past 0 deg), how much a "
            "column over air carries (posts, open lattices and concentric lean on it), and the gyroid law's level (it came from "
            "grid data, so it is probably about 20 % high, E).")
    lines = []
    for drone in ("scout", "overseer"):
        cs = [c for c in cps if c["drone"] == drone and c["role"] == "B"]
        labs = []
        for c in cs:
            if c["label"] not in labs:
                labs.append(c["label"])
        def tag(l):
            c = next(c for c in cs if c["label"] == l)
            t = l.replace("today: ", "") + ("" if " graded " in l else " " + _pct(c["rho"]))
            return t + (" (the v2 pick: the control)" if c["control"] else " (the pick)" if c["pick"] else "")
        lines.append(f"{drone.capitalize()} feet: " + "; ".join(tag(l) for l in labs) + ".")
    coup = (["Drop coupons on the rig (seat block on concrete, 1.0 kg striker on a guide, clay over the screw head): each foot "
             "flat, then on a 15 deg and a 30 deg wedge, from 5 to 30 cm."] + lines +
            ["Read the crush from the clay after each drop against the table in the README. A flat crush more than about 1 mm off "
             "at 10 to 15 cm means that pattern's plateau is off: refit its C in duet/bumpers/v3.py and rerun the study. On the "
             "wedges the clay reads the crush at the screw, not along the load: compare the feet with each other there.",
             "Decision: on the 30 deg wedge (the one-foot landing that breaks both frames) the foot that takes the highest drop "
             "without flattening the clay to the head wins; at the same height the deeper crush (the lower force) wins, then the "
             "lighter. A modelled pick that loses to the control on the coupons goes back to the control."])
    note = ("Tags: E crush laws and masses (duet/bumpers/v3.py), F frame model (v3land on the current frame: today's Scout foot "
            "lands 193 cm worst there, the README's 102.7 was the earlier branch frame), C drawn, P published. Method, the full "
            "field and the sources: duet/bumpers/STUDY.md, Shape and infill study (4 Dec).")
    out = dict(one_line="Pick: " + one, sure=sure, coupons_short=coup, note=note, parts=rep["parts"], coupons=cps,
               field={f"{d} {r}": dict(by_shape=[dict(shape=x["shape"], pattern=x["pattern"], rho=x["rho"], ratio=x["worst_ratio"],
                                                    J_per_g=x["J_per_g"], g=x["g"]) for x in v[0]],
                                       by_pattern=[dict(pattern=x["pattern"], shape=x["shape"], rho=x["rho"], ratio=x["worst_ratio"],
                                                        J_per_g=x["J_per_g"], g=x["g"]) for x in v[1]], rows=v[2])
                      for (d, r), v in fs.items()},
               best_pattern=best_pat)
    json.dump(out, open(os.path.join(OUT, "pick.json"), "w"), indent=1, default=float)
    print(out["one_line"])
    return out


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    st = sys.argv[1]
    if st == "report":
        report()
    if st == "caps":
        caps(sys.argv[2])
    elif st == "screen":
        screen(sys.argv[2], tuple(sys.argv[3]) if len(sys.argv) > 3 else ("B", "T"))
    elif st == "frame":
        frame_stage(sys.argv[2], sys.argv[3])
    elif st == "densify":
        densify_stage(sys.argv[2], sys.argv[3])
    elif st == "pick":
        pickfile()
    elif st == "pics":
        pictures()
    elif st == "build":
        rep = json.load(open(os.path.join(OUT, "report.json")))
        for f, g in build(rep):
            print(g, f)
        for k, v in coupon_files(rep, coupons(rep)).items():
            print(k, {f: g[0] for f, g in v.items()})
    elif st == "coupons":
        rep = json.load(open(os.path.join(OUT, "report.json")))
        for k, v in coupon_files(rep, coupons(rep)).items():
            print(k, {f: g[0] for f, g in v.items()})
