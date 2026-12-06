"""Softer feet (6 Dec; duet/overseer/TPU_V2.md, section "Softer feet (6 Dec)").

Spark, 6 Dec: "I think the current tpu feet seems too stiff wouldn't making those softer be better", "I mainly just don't want the
drone to crack at the nodes", "Yes" to a softer-feet test that picks the feet keeping the nodes furthest from cracking, then "And
then get a few options ready for printing". So this round scores every option on the nodes at the design landing, not on the
safe drop height the 5 Dec field ranked by.

  laws            the cheap screen (column model, E): each variant's foot laws, plateau, stroke, energy to 85 % of the stroke,
                  grams, and the first foot's share of a 30 cm one-foot landing (rigid-body m_eff, F) against what it can take:
                  duet/results/tpu2/soft/laws.json
  soft1 id        one variant on the landing model v2 (overseer+j, the top ring bare, the layer rule pinned; tpu2_field.frame_data):
                    the scan: 30 cm onto flat, tilts 10 / 20 / 30 deg at all eight azimuths and one foot first at 30 deg on each
                    of the eight feet (33 drops), each drop's worst node or joint utilisation (every socket's glue pull-out,
                    bearing and moment with the layer rule, the printed bodies' stress, the through-bore glue; CAP_V2), the velcro
                    pack strap's, every foot's crush against its stroke and the force jump;
                    the safe landing height: the worst cases laddered until u reaches 1, then a confirm drop of the others at
                    that height (any check, and the nodes alone);
                    the side and front hits and the skids onto one foot at 1.5 m/s; the bounce from 30 cm.
                  -> TPU2_SAVE/soft/<id>.json
  gh n ids        a GitHub Actions job (duet/gh_runs/overseer_tpu_soft.json): soft1 for each id, n at a time
  collect         every soft/<id>.json under duet/results/tpu2/gh/soft-*/ -> the ranking, the pick and runners-up:
                  duet/results/tpu2/soft/summary.json (printed as a table)

Tags: F frame model (landing model v2), E estimate (laws, grams, durability), C CAD (ride height), P published.
"""
import copy, glob, json, math, os, resource, statistics, subprocess, sys, time
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import warnings  # noqa: E402
warnings.filterwarnings("ignore")
import numpy as np  # noqa: E402

from duet.overseer import tpu2 as T2, tpu2_field as TF  # noqa: E402

OUT = os.path.join(ROOT, "duet", "results", "tpu2", "soft")
SAVE = os.path.abspath(os.environ.get("TPU2_SAVE") or os.path.join(ROOT, "duet", "results", "tpu2"))
H0 = 30.0                     # cm, the design landing (DEFAULT 4 Dec)
TILTS = (10.0, 20.0, 30.0)    # deg, "up to 30 deg", all eight azimuths each
H_CAP = 150.0                 # cm, the ladder's top
HARD_FRAC = 0.85              # DEFAULT: a foot crushed past 85 % of its stroke (to the screw heads) bottoms hard
JUMP, JUMP_MM, JUMP_MIN = 1.5, 2.0, 4.0   # DEFAULT: or its force 1.5 x the force 2 mm less crushed (a steep part of its curve:
                                          # densifying, or just reaching a stop), once crushed past 4 mm (the linear start)
SAFE_MIN = 45.0               # DEFAULT gate: the nodes' safe landing height at least 1.5 x the design landing
TIE = 0.03                    # DEFAULT: node utilisations within 3 % tie; then the higher nodes' safe height, then the lighter
CORNER, SIDE = ("B0", "B6"), ("B1", "B5")
FOOT_TILT = 15.0              # deg, the splayed feet's angle off vertical (ride height C)


# ------------------------------------------------------------------------------------------------ the variants
def S(H=33.0, pattern="honeycomb", kind="column", **k):
    q = dict(kind=kind, a=14.0, H=float(H), pattern=pattern); q.update(k); return q


def one(rho, **k):
    return S(layers=[[0, rho]], **k)


def per_node(main, corner=None, side=None):
    """feet (B2, B3, B4, B7), front corners (B0, B6), sides (B1, B5): mirror pairs, one crown so the rim stays level"""
    at = {}
    for nodes, q in ((CORNER, corner), (SIDE, side)):
        if q is not None and q != main:
            at.update({n: copy.deepcopy(q) for n in nodes})
    return dict(feet=main, feet_at=at) if at else dict(feet=main)


def rho_eq(pattern, rho_hc):
    """the infill that gives this pattern the honeycomb's plateau at rho_hc (duet/bumpers/v3.py plateau law, E), whole percent"""
    from duet.bumpers import v3 as V3
    P, Q = V3.PATTERNS["honeycomb"], V3.PATTERNS[pattern]
    r = 0.20 * (P["C"] / Q["C"] * (rho_hc / 0.20) ** P["n"]) ** (1.0 / Q["n"])
    return round(r, 2)


PATTERNS = [("gyroid", "gyroid"), ("cubic", "cubic"), ("adaptive_cubic", "adaptive cubic"), ("honeycomb3d", "3D honeycomb"),
            ("concentric", "concentric"), ("grid", "grid"), ("triangles", "triangles"), ("trihex", "tri-hexagon"),
            ("crosshatch", "cross hatch"), ("rectilinear", "rectilinear")]


def variants():
    """the softer set round Y01 (Y01 itself is the baseline, its own row in round2.json): ids S01 .."""
    V = []

    def add(fam, label, **kw):
        V.append(dict(id=f"S{len(V) + 1:02d}", family=fam, label=label, **kw))
    # A. one rate, all eight feet alike (crown 33, honeycomb): the softness sweep
    for r in (0.05, 0.08, 0.10, 0.12, 0.15):
        add("one rate", f"all feet {round(100 * r)} %", **per_node(one(r)))
    # B. per node, crown 33, honeycomb: feet / front corners / sides
    for m, c, s, note in ((15, 15, 20, " (Y01 without its stop)"), (15, 15, 17, ""), (12, 12, 15, ""), (12, 12, 17, ""),
                          (10, 12, 15, ""), (12, 15, 17, "")):
        add("per node", f"{m} / {c} / {s} %{note}", **per_node(one(m / 100), one(c / 100), one(s / 100)))
    # C. taller crowns (more stroke)
    for H, m, c, s in ((37, 12, 12, 15), (37, 10, 10, 12), (41, 10, 10, 12), (41, 8, 8, 10)):
        add("crown", f"crown {H}, {m} / {c} / {s} %", **per_node(one(m / 100, H=H), one(c / 100, H=H), one(s / 100, H=H)))
    # D. the other patterns at the 12 / 12 / 15 % honeycomb's plateau (crown 33)
    for p, nm in PATTERNS:
        a, b = rho_eq(p, 0.12), rho_eq(p, 0.15)
        add("pattern", f"{nm} {round(100 * a)} / {round(100 * a)} / {round(100 * b)} %",
            **per_node(one(a, pattern=p), one(a, pattern=p), one(b, pattern=p)))
    # E. graded: a soft top over a firmer base
    add("graded", "10 mm at 10 % over 15 %; sides 10 mm at 12 % over 17 %",
        **per_node(S(layers=[[0, 0.10], [10, 0.15]]), None, S(layers=[[0, 0.12], [10, 0.17]])))
    add("graded", "8 / 12 / 16 % (0, 8, 16 mm); sides 10 / 15 / 20 %",
        **per_node(S(layers=[[0, 0.08], [8, 0.12], [16, 0.16]]), None, S(layers=[[0, 0.10], [8, 0.15], [16, 0.20]])))
    # F. soft with a low stop (a cushion under the soft stroke)
    add("stop", "12 / 12 / 15 %, each a 25 % stop under 20",
        **per_node(one(0.12, stop=[20.0, 0.25, 11.0]), None, one(0.15, stop=[20.0, 0.25, 11.0])))
    add("stop", "crown 37, 10 / 10 / 12 %, each a 25 % stop under 22",
        **per_node(one(0.10, H=37, stop=[22.0, 0.25, 11.0]), None, one(0.12, H=37, stop=[22.0, 0.25, 11.0])))
    # G. walls: none (an open lattice), or the whole foot a thin wall (bellows, the wall smeared as prisms: its % is set by the wall)
    add("walls", "no wall, open top: 12 / 12 / 15 %",
        **per_node(one(0.12, kind="lattice"), None, one(0.15, kind="lattice")))
    add("walls", "bellows wall 0.8", **per_node(S(kind="bellows", wall=0.8, layers=[[0, 0.13]])))
    add("walls", "bellows wall 0.6", **per_node(S(kind="bellows", wall=0.6, layers=[[0, 0.10]])))
    return V


IDS = ["Y01"] + [v["id"] for v in variants()]


def write_rows():
    """the variants into duet/results/tpu2/round2.json (tpu2_field.by_id reads them there)"""
    from duet.overseer import tpu2_rounds as TR
    rows = TR.write(variants())
    print(len(rows), "rows in", TR.P)


def by_id(cid):
    return TF.by_id(cid)


def spec_at(c, n):
    """the part spec of foot n (B0 .. B7) in candidate c"""
    return (c.get("feet_at") or {}).get(n) or c.get("feet") or T2.TODAY["B"]


def foot_info(q):
    """a foot's law and its numbers (E): stroke to the screw heads, first plateau (median force over 10 to 40 % of the stroke),
    knee (tpu2_collect's), energy to 85 % of the stroke, grams"""
    from duet.overseer import tpu2_collect as TC
    p = TF.part(q, "B")
    L = p["law"]; st = float(L[-2][0])
    w = [0.0] + [a for a, _ in L]; f = [0.0] + [b for _, b in L]
    pl = [b for a, b in L[:-1] if 0.1 * st <= a <= 0.4 * st]
    W = np.linspace(0.0, HARD_FRAC * st, 3000)
    E85 = float(np.trapezoid(np.interp(W, w, f), W) / 1000.0)
    return dict(law=L, stroke=round(st, 2), plateau=round(statistics.median(pl) if pl else L[0][1], 1), knee=round(TC.knee(L), 2),
                E85=round(E85, 3), F85=round(float(np.interp(HARD_FRAC * st, w, f)), 1), tpu_g=p["grams"]["tpu"],
                part_g=p["grams"]["part"], top=p["top"])


def law_f(info, c):
    w = [0.0] + [a for a, _ in info["law"]]; f = [0.0] + [b for _, b in info["law"]]
    return float(np.interp(c, w, f))


# ------------------------------------------------------------------------------------------------ the cheap screen (E)
def laws():
    """each variant's three foot types on the column model (E), and a first look at the one-foot landing: the first foot meets
    the ground with the drone's effective mass there (m_eff, rigid-body impact, F) and takes about m_eff g h before the turn
    brings the next feet down; flagged when that is over the foot's energy to 85 % of its stroke"""
    import soft_mount as SM, landing_model as LM, landing_s as LS
    d, _ = TF.frame_data(TF.by_id("Y01"))
    M = SM.model_of(d, TF.DRONE)
    me = {}
    for cs in LS.one_foot(M, 30.0):
        X, n = M.contact_X[cs["touch"][0]], np.asarray(cs["d"], float)
        me[cs["name"].split()[2]] = float(LM.m_eff(M, X, n))
    out = []
    for c in [TF.by_id("Y01")] + variants():
        row = dict(id=c["id"], family=c.get("family"), label=c["label"], feet={})
        for nm, n in (("feet", "B2"), ("corners", "B0"), ("sides", "B1")):
            fi = foot_info(spec_at(c, n)); fi.pop("law")
            e1 = me["X" + n] * 9.81 * H0 / 100.0 / 1000.0          # J (m_eff g h)
            fi.update(m_eff_kg=round(me["X" + n] / 1000.0, 3), E_first_J=round(e1, 3), fits=bool(fi["E85"] >= e1))
            row["feet"][nm] = fi
        out.append(row)
        print(f"{c['id']:4s} {c['label'][:52]:52s} " + "  ".join(
            f"{k} pl {v['plateau']:6.1f} N st {v['stroke']:5.1f} E85 {v['E85']:5.2f} J ({v['E_first_J']:.2f}{'' if v['fits'] else ' X'})"
            for k, v in row["feet"].items()), flush=True)
    os.makedirs(OUT, exist_ok=True)
    J = dict(m_eff_g={k: round(v, 1) for k, v in me.items()}, rows=out, tag="E (laws, grams), F (m_eff)",
             note="E_first_J: m_eff g h at 30 cm, the first foot's share of a one-foot landing; X: over its energy to 85 % stroke")
    json.dump(J, open(os.path.join(OUT, "laws.json"), "w"), indent=1)
    return J


# ------------------------------------------------------------------------------------------------ one variant on the frame (F)
def targets(M):
    import landing_model as LM
    cs = LM.case_set(M, tilt=0.0, foot_tilt=None, corners=False, flat=True)
    for t in TILTS:
        cs += LM.case_set(M, tilt=t, foot_tilt=None, corners=False, flat=False)
    cs += LM.case_set(M, tilt=0.0, foot_tilt=30.0, corners=False, flat=False)
    return cs


def short(name):
    return name.split(" on ")[0][:40]


def one_drop(M, D, cs, h, ctx):
    """one drop: the worst node or joint (members and through-bores, no spring), the strap, all, every foot's crush, force,
    share of its stroke and jump (F)"""
    import soft_mount as SM, landing_model as LM
    caps = ctx["caps"]
    (r1,), H, D = SM.drop(M, TF.DRONE, cs, h, [caps], D=D)
    raw = LM.raw_loads(M, H["f"])
    U = LM.utils(M, caps, raw, H["buck"])
    um = U.max(axis=(0, 2))
    k = int(np.argmax(um))
    un, wn, cn = float(um[k]), M.members[k]["name"], LM.CHECKS[int(np.argmax(U[:, k, :].max(axis=0)))]
    for t in ctx["thr"]:
        net = np.abs(sum(raw["N"][:, kk] * s for kk, e, s in t["ends"])) / t["cap"]
        if float(net.max()) > un:
            un, wn, cn = float(net.max()), t["name"], "through-bore glue"
    us, ws = 0.0, ""
    if any(s["cap"] for s in M.springs):
        su, sw = LM.spring_util(M, np.asarray(H["sd"], float))
        q = int(np.argmax(su)); us, ws = float(su[q]), sw[q]
    sd = np.asarray(H["sd"], float)
    cr = np.linalg.norm(sd[:, :, :3], axis=2)
    feet, hard = [], []
    for q, s in enumerate(D.sp):
        if s["role"] != "bumper":
            continue
        c = float(cr[:, q].max())
        if c < 0.3:
            continue
        nm = M.node_names[s["j"]]
        fi = ctx["feet"].get(nm)
        if fi is None:
            continue
        F = law_f(fi, c)
        frac = c / fi["stroke"]
        jump = F / max(law_f(fi, c - JUMP_MM), 1e-6) if c > JUMP_MIN else 1.0
        feet.append([nm, round(c, 2), round(F, 0), round(frac, 3), round(jump, 2)])
        if frac > HARD_FRAC or jump > JUMP:
            hard.append(dict(foot=nm, crush=round(c, 2), frac=round(frac, 3), jump=round(jump, 2),
                             why=("past 85 % of its stroke" if frac > HARD_FRAC else "a force jump on its curve")))
    feet.sort(key=lambda x: -x[2])
    Fb = H.get("Fb")
    Fb = Fb if Fb is not None and len(Fb) else [0.0]
    top = [(M.members[i]["name"], round(float(um[i]), 3)) for i in np.argsort(-um)[:4]]
    return dict(case=short(cs["name"]), h=round(h, 2), u_node=round(un, 3), check=cn, where=str(wn)[:40],
                u_strap=round(us, 3), u_all=round(float(r1[0]), 3), all_where=str(r1[2])[:40], feet=feet[:5], hard=hard,
                decel_g=round(float(np.max(Fb)) / (M.total_mass * 9.81e-3), 1), members=top), D


def bracket(pts, key):
    lo = [p for p in pts if p[key] < 1.0]; hi = [p for p in pts if p[key] >= 1.0]
    lo_ = max(lo, key=lambda p: p["h"]) if lo else None
    hi_ = min(hi, key=lambda p: p["h"]) if hi else None
    return lo_, hi_


def height(pts, key):
    """the drop height (cm) where key reaches 1 (landing_model.ladder_height on sqrt(h)), with its flag; past the last drop
    capped at 1.25 x it (">cap")"""
    import landing_model as LM
    pp = sorted(pts, key=lambda p: p["h"])
    h, fl = LM.ladder_height([p["h"] for p in pp], [max(p[key], 1e-6) for p in pp])
    if fl == ">" and h > 1.25 * pp[-1]["h"]:
        h, fl = 1.25 * pp[-1]["h"], ">cap"
    return round(float(h), 1), fl


def ladder(M, D, cs, pts, ctx, log, n=4):
    """drops of case cs until the overall utilisation's 1 is bracketed within 12 % (secant in sqrt(h); a plateau foot holds its
    force until it bottoms, so under 1 the next drop goes up at least 15 %, at most 80 %), at most n more"""
    for _ in range(n):
        lo, hi = bracket(pts, "u_all")
        if lo and hi:
            if hi["h"] / lo["h"] <= 1.12:
                break
            v = math.sqrt(lo["h"]) + (1.0 - lo["u_all"]) / max(hi["u_all"] - lo["u_all"], 1e-6) * (math.sqrt(hi["h"]) - math.sqrt(lo["h"]))
            hn = float(np.clip(v * v, 1.04 * lo["h"], hi["h"] / 1.04))
        elif hi:
            hn = float(np.clip(hi["h"] / max(hi["u_all"], 1e-3) ** 2, 4.0, 0.92 * hi["h"]))
        else:
            if lo["h"] >= H_CAP - 0.5:
                break
            hn = float(np.clip(lo["h"] / max(lo["u_all"], 0.05) ** 2, 1.15 * lo["h"], min(1.8 * lo["h"], H_CAP)))
        r, D = one_drop(M, D, cs, hn, ctx)
        pts.append(r)
        log(f"    {r['case']:22s} {hn:6.1f} cm u {r['u_all']:.3f} nodes {r['u_node']:.3f} {r['check']} {r['where'][:24]} "
            f"strap {r['u_strap']:.3f}", flush=True)
    return D


def soft_one(cid, log=print):
    import soft_mount as SM, landing_model as LM, soft_mount_field as SMF
    smoke = os.environ.get("TPU2_SOFT_SMOKE") == "1"          # a local check of the code path: 2 cases, 1 ladder drop, no extras
    c = TF.by_id(cid)
    t0 = time.time()
    d, info = TF.frame_data(c)
    M = SM.model_of(d, TF.DRONE)
    SM.install(TF.DRONE)
    caps = SM.caps_pair(M)[0]
    feet = {}
    for i in range(8):
        feet[f"XB{i}"] = foot_info(spec_at(c, f"B{i}"))
    ctx = dict(caps=caps, thr=SM.through_checks(M, caps), feet=feet)
    log(f"{cid} {c['label']}: {M.total_mass:.1f} g [{time.time() - t0:.0f} s]", flush=True)
    cases = targets(M)
    if smoke:
        cases = [x for x in cases if x["name"].startswith(("tilt20 az135", "one foot XB1"))]
    D = None
    scan = []
    for cs in cases:
        r, D = one_drop(M, D, cs, H0, ctx)
        scan.append(r)
        log(f"  {r['case']:22s} 30 cm nodes {r['u_node']:.3f} {r['check']} {r['where'][:24]:24s} strap {r['u_strap']:.3f} "
            f"feet {r['feet'][:2]} {'HARD' if r['hard'] else ''} [{time.time() - t0:.0f} s]", flush=True)
    # the safe landing height: the three worst cases (any check) and the worst for the nodes laddered, then a confirm drop of
    # every case within 0.6 of the worst at the lowest height found (the order changes once a foot bottoms), any that fails laddered
    byname = {short(x["name"]): x for x in cases}
    order = sorted(scan, key=lambda r: -r["u_all"])
    lad = [r["case"] for r in order[:3]]
    wn = max(scan, key=lambda r: r["u_node"])["case"]
    if wn not in lad:
        lad.append(wn)
    if smoke:
        lad = lad[:1]
    runs = {r["case"]: [r] for r in scan}
    for nm in lad:
        D = ladder(M, D, byname[nm], runs[nm], ctx, log, n=1 if smoke else 4)
    hw = min(height(runs[nm], "u_all")[0] for nm in lad)
    if not smoke:
        top = max(r["u_all"] for r in scan)
        conf = [r["case"] for r in order if r["case"] not in lad and r["u_all"] >= 0.6 * top][:10]
        for nm in conf:
            r, D = one_drop(M, D, byname[nm], hw, ctx)
            runs[nm].append(r)
            log(f"    {nm:22s} {hw:6.1f} cm u {r['u_all']:.3f} nodes {r['u_node']:.3f} {r['where'][:24]} (confirm)", flush=True)
            if r["u_all"] >= 1.0:
                D = ladder(M, D, byname[nm], runs[nm], ctx, log, n=3)
                lad.append(nm)
    hs = {nm: dict(all=height(runs[nm], "u_all"), nodes=height(runs[nm], "u_node"), strap=height(runs[nm], "u_strap"),
                   runs=[(p["h"], p["u_all"], p["u_node"], p["u_strap"], p["where"][:30]) for p in sorted(runs[nm], key=lambda p: p["h"])])
          for nm in runs if len(runs[nm]) > 1}

    def low(key):
        nm = min(hs, key=lambda k: hs[k][key][0])
        return dict(h=hs[nm][key][0], flag=hs[nm][key][1], case=nm)
    # walls and skids at 1.5 m/s, the bounce
    walls, skid, rb = [], [], None
    if not smoke:
        wl = SMF.walls(M, TF.DRONE, TF.V_WALL)
        walls = [dict(dir=w["dir"], u=w["u"], check=w["check"], where=w["where"][:40], v_safe=round(TF.V_WALL / max(w["u"], 1e-3), 2))
                 for w in wl]
        D = None
        for cs in LM.case_set(M, tilt=0.0, foot_tilt=None, flat=False):
            r, D = one_drop(M, D, cs, TF.H_SKID, ctx)
            skid.append(r)
            log(f"  skid {r['case'][:30]:30s} {TF.H_SKID:.1f} cm u {r['u_all']:.3f} nodes {r['u_node']:.3f} {r['where'][:24]}", flush=True)
        rb = SM.rebound(M, TF.DRONE, H0)
    # durability (TPU_V2.md 3, E): the deepest foot crush at the design landing against its knee and stroke
    from duet.overseer import tpu2_collect as TC
    order_cls = ["plateau", "densifying", "bottomed"]
    cls, worst = "plateau", None
    for r in scan:
        for nm, cr, F, frac, jump in r["feet"]:
            fi = feet[nm]
            c_ = "bottomed" if cr >= fi["stroke"] - 0.5 else "densifying" if cr >= fi["knee"] else "plateau"
            if worst is None or (order_cls.index(c_), cr) > (order_cls.index(cls), worst[1]):
                cls, worst = c_, (nm, cr)
    walled = all(spec_at(c, f"B{i}").get("kind", "column") != "lattice" for i in range(8))
    yl = TC.YEAR_LOSS["walled" if walled else "open"]
    land = TC.LIFE[cls][0]
    dur = dict(cls=cls, foot=worst[0] if worst else None, crush_mm=worst[1] if worst else 0.0, landings=int(land), year_loss_pct=yl,
               verdict="pass" if land >= 1000 and yl <= 10.0 else "fail", tag="E")
    wn_ = max(scan, key=lambda r: r["u_node"])
    ws_ = max(scan, key=lambda r: r["u_strap"])
    hard = [dict(case=r["case"], **x) for r in scan for x in r["hard"]]
    fr = max(((r["case"],) + tuple(f) for r in scan for f in r["feet"]), key=lambda x: x[4], default=None)
    Hc = float(spec_at(c, "B2")["H"])
    out = dict(id=cid, family=c.get("family", "baseline"), label=c["label"], spec={k: v for k, v in c.items() if k not in ("id", "family", "label")},
               mass_g=round(float(M.total_mass), 1), info=info,
               feet={nm: {k: v for k, v in fi.items() if k != "law"} for nm, fi in feet.items()},
               node_u30=wn_["u_node"], node_case=wn_["case"], node_where=wn_["where"], node_check=wn_["check"],
               strap_u30=ws_["u_strap"], strap_case=ws_["case"], all_u30=max(r["u_all"] for r in scan),
               stroke_max=dict(case=fr[0], foot=fr[1], crush=fr[2], F=fr[3], frac=fr[4], jump=fr[5]) if fr else None,
               hard=hard, bottomed_hard=bool(hard), scan=scan, heights=hs,
               h_land=low("all"), h_nodes=low("nodes"), h_strap=low("strap"),
               walls=walls, v_side=min((w["v_safe"] for w in walls), default=None), side_ok=all(w["u"] <= 1.0 for w in walls) if walls else None,
               skid=skid, v_skid=round(TF.V_SKID / max(max((r["u_all"] for r in skid), default=0.0), 1e-3), 2) if skid else None,
               skid_ok=all(r["u_all"] <= 1.0 for r in skid) if skid else None,
               rebound=rb, bounce_cm=(rb or {}).get("bounce_cm"), durability=dur,
               crown=Hc, ride_mm_vs_y01=round((Hc - 33.0) * math.cos(math.radians(FOOT_TILT)), 1),
               s=round(time.time() - t0), rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024),
               smoke=smoke, tag="F (grams E, durability E, ride height C)")
    p = os.path.join(SAVE, "soft", f"{cid}.json")
    os.makedirs(os.path.dirname(p), exist_ok=True)
    json.dump(out, open(p, "w"), indent=1, default=float)
    log(f"=> {cid}: nodes {out['node_u30']} at 30 cm ({out['node_case']}, {out['node_where']}), strap {out['strap_u30']}, "
        f"hard {len(hard)}, safe {out['h_land']['h']} cm (nodes {out['h_nodes']['h']}), side {out['v_side']} skid {out['v_skid']} m/s, "
        f"bounce {out['bounce_cm']} cm, {out['mass_g']} g [{out['s']} s]", flush=True)
    return out


# ------------------------------------------------------------------------------------------------ GitHub Actions
def gh_batch(par, ids):
    """one job (4 cores, 16 GB): soft1 for each id, par at a time, one BLAS thread each; a variant already saved is skipped
    (a second attempt resumes); logs in TPU2_SAVE/log"""
    from concurrent.futures import ThreadPoolExecutor
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    os.makedirs(os.path.join(SAVE, "log"), exist_ok=True)

    def run(cid):
        if os.path.exists(os.path.join(SAVE, "soft", f"{cid}.json")):
            print(f"soft1 {cid} already saved", flush=True)
            return 0
        t0 = time.time()
        with open(os.path.join(SAVE, "log", f"soft1_{cid}.log"), "w") as lg:
            rc = subprocess.run([sys.executable, os.path.abspath(__file__), "soft1", cid], stdout=lg, stderr=subprocess.STDOUT,
                                env=env).returncode
        print(f"soft1 {cid} rc {rc} [{time.time() - t0:.0f} s]", flush=True)
        return rc
    with ThreadPoolExecutor(par) as ex:
        res = list(ex.map(run, ids))
    bad = [i for i, r in zip(ids, res) if r]
    print("gh batch done;", len(bad), "with errors", bad, flush=True)
    return 1 if bad else 0


# ------------------------------------------------------------------------------------------------ collect (phase 2)
def collect(glob_pat=None):
    """every variant's result (duet/results/tpu2/gh/soft-*/soft/<id>.json after a git pull), ranked on the nodes (DEFAULT):
    gates: no foot bottoms hard at 30 cm, everything holds at 30 cm (u_all <= 1, the strap included), side hit and skids at
    1.5 m/s, durability, the nodes' safe landing height >= 45 cm; rank by the worst node utilisation at 30 cm (lower = further
    from cracking); within 3 % the higher nodes' safe height, then the lighter. Runners-up: see below"""
    pat = glob_pat or os.path.join(ROOT, "duet", "results", "tpu2", "gh", "soft-*", "soft", "*.json")
    rows = [json.load(open(p)) for p in sorted(glob.glob(pat))]
    rows = [r for r in rows if not r.get("smoke")]
    if not rows:
        print("no results under", pat); return None
    base = next((r for r in rows if r["id"] == "Y01"), None)

    past = lambda r: [x for x in r["hard"] if x["frac"] > HARD_FRAC]

    def gates(r, strict):
        g = dict(no_hard=not (r["bottomed_hard"] if strict else past(r)), holds_30=r["all_u30"] <= 1.0,
                 side=bool(r["side_ok"]), skid=bool(r["skid_ok"]),
                 durability=r["durability"]["verdict"] == "pass", safe=r["h_nodes"]["h"] >= SAFE_MIN)
        g["ok"] = all(g.values())
        return g
    # DEFAULT (6 Dec): the strict rule (no foot past 85 % of its stroke and no force jump > 1.5 over 2 mm) first; when no
    # variant passes it (Y01 included: the honeycomb's densification knee and Y01's stop both read as a jump), hard = past
    # 85 % of the stroke only, and the jumps are reported as "at the knee" (knee_hits). Alternative: keep the strict rule
    # and pick nothing.
    strict = any(gates(r, True)["ok"] for r in rows)
    for r in rows:
        r["gates"] = gates(r, strict)
        r["gates"]["no_hard_strict"] = not r["bottomed_hard"]
        r["knee_hits"] = sum(1 for x in r["hard"] if x["frac"] <= HARD_FRAC)
        r["past_85"] = len(past(r))
        r["margin_vs_y01"] = round(base["node_u30"] / r["node_u30"], 3) if base else None
    ok = sorted([r for r in rows if r["gates"]["ok"]], key=lambda r: r["node_u30"])
    pick, ru = None, []
    if ok:
        best = ok[0]["node_u30"]
        near = [r for r in ok if r["node_u30"] <= (1 + TIE) * best]
        pick = sorted(near, key=lambda r: (-r["h_nodes"]["h"], r["mass_g"]))[0]
        # runners-up (DEFAULT): the other variants that pass every gate and beat Y01's nodes by more than the tie, then the
        # near misses that fail only the 45 cm safe height but load the nodes less than the pick (lower nodes, lower drop)
        ru = [r for r in ok if r is not pick and r["id"] != "Y01" and base and r["node_u30"] * (1 + TIE) < base["node_u30"]]
        near_miss = sorted([r for r in rows if not r["gates"]["ok"] and r["node_u30"] < pick["node_u30"]
                            and [k for k, v in r["gates"].items() if not v and k not in ("ok", "no_hard_strict")] == ["safe"]],
                           key=lambda r: r["node_u30"])
        ru = (ru + near_miss)[:3]
    slim = lambda r: dict(id=r["id"], family=r["family"], label=r["label"], node_u30=r["node_u30"], node_case=r["node_case"],
                          node_where=r["node_where"], margin_vs_y01=r["margin_vs_y01"], strap_u30=r["strap_u30"],
                          all_u30=r["all_u30"], stroke_max=r["stroke_max"], hard=r["hard"][:3], past_85=r["past_85"],
                          knee_hits=r["knee_hits"], h_land=r["h_land"],
                          h_nodes=r["h_nodes"], h_flat=((r.get("heights") or {}).get("flat") or {}).get("nodes", [None])[0],
                          v_side=r["v_side"], v_skid=r["v_skid"], bounce_cm=r["bounce_cm"],
                          mass_g=r["mass_g"], ride_mm_vs_y01=r["ride_mm_vs_y01"], durability=r["durability"], gates=r["gates"],
                          spec=r["spec"])
    J = dict(title="Overseer V2: softer feet (6 Dec)", method="duet/overseer/TPU_V2.md, Softer feet (6 Dec)",
             score="the worst node or joint utilisation over the 30 cm landings (F); lower is further from cracking",
             baseline=slim(base) if base else None, pick=slim(pick) if pick else None, runners_up=[slim(r) for r in ru],
             field=[slim(r) for r in sorted(rows, key=lambda r: r["node_u30"])],
             rule=dict(hard_frac=HARD_FRAC, jump=JUMP, jump_mm=JUMP_MM, safe_min_cm=SAFE_MIN, tie=TIE,
                       no_hard=("strict: past 85 % or a jump" if strict else
                                "fallback DEFAULT: past 85 % of the stroke only (no variant, Y01 included, passed the strict "
                                "rule; the jumps are the honeycomb's densification knee and Y01's stop, reported as knee_hits)")),
             tag="F (grams E)")
    os.makedirs(OUT, exist_ok=True)
    json.dump(J, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=float)
    print(f"{len(rows)} variants; rule {'strict' if strict else 'fallback (past 85 % only)'}; "
          f"pick {pick['id'] if pick else None}; runners-up {[r['id'] for r in ru]}")
    print(f"{'id':4s} {'label':46s} {'nodes30':>7s} {'x Y01':>6s} {'strap':>6s} {'stroke':>6s} {'hard':>4s} {'safe':>6s} "
          f"{'nodes h':>7s} {'side':>5s} {'skid':>5s} {'bounce':>6s} {'g':>7s} ok")
    for r in sorted(rows, key=lambda r: r["node_u30"]):
        sm = r["stroke_max"] or {}
        print(f"{r['id']:4s} {r['label'][:46]:46s} {r['node_u30']:7.3f} {r['margin_vs_y01'] or 0:6.2f} {r['strap_u30']:6.3f} "
              f"{sm.get('frac', 0):6.2f} {len(r['hard']):4d} {r['h_land']['h']:6.1f} {r['h_nodes']['h']:7.1f} "
              f"{r['v_side'] or 0:5.2f} {r['v_skid'] or 0:5.2f} {r['bounce_cm'] or 0:6.2f} {r['mass_g']:7.1f} "
              f"{'ok' if r['gates']['ok'] else ','.join(k for k, v in r['gates'].items() if not v and k != 'no_hard_strict')}")
    return J


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "rows":
        write_rows()
    elif cmd == "laws":
        laws()
    elif cmd == "soft1":
        soft_one(sys.argv[2])
    elif cmd == "gh":                            # python3 duet/overseer/tpu2_soft.py gh <par> <id> ... (TPU2_SAVE=<run folder>)
        sys.exit(gh_batch(int(sys.argv[2]), sys.argv[3:]))
    elif cmd == "collect":
        collect(sys.argv[2] if len(sys.argv) > 2 else None)
