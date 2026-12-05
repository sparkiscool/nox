"""Conquest swing bumper, the finish (5 Dec): reads the flight runs (GitHub Actions, duet/gh_runs/conquest_bumper.json) at both
gaps, scores the layouts, picks one, sizes its springs with real springs, lists the wheel drives, and writes the pick's
hardpoints, press model, printed parts (each solid checked) and pictures.

    python3 duet/conquest/side_bumper/swing.py finish        # after python3 duet/gh_runs/pull.py conquest_bumper

Inputs: swing/gap<G>/runs/<lay>/fly_<lay>.json (swing.py fly). Outputs: swing.json (the comparison, the pick, springs,
drives), swing/gap<G>/hardpoints_needed.json and press_model.json, the same for the DEFAULT gap (105) at the top level,
meshes/swing_gap<G>/*.stl, pics/swing_*.png. Tags: C computed here, E estimate, P a supplier's listed number (sources in
NOTES.md).
"""
import importlib.util, json, math, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CQ = os.path.dirname(HERE)
ROOT = os.path.dirname(os.path.dirname(CQ))
sys.path.insert(0, CQ)
sys.path.insert(0, HERE)
RES = os.environ.get("SWING_RES") or os.path.join(HERE, "swing")
OUTR = os.environ.get("SWING_OUT") or HERE        # where the top-level outputs, meshes and pictures go (a test sets it)
PICS = os.path.join(OUTR, "pics")
MESH = os.path.join(OUTR, "meshes")
LAYS = ("XL", "XH", "LK", "SQ", "TQ", "SW")
GAPS = (30, 105)
GAP_DEFAULT = 105
JOINTS = dict(XL=2, XH=2, LK=10, SQ=4, TQ=4, SW=4)   # pivot joints a side: hinge bearings, or ball ends (two a link) (C)
BODIES = dict(XL=1, XH=1, LK=1, SQ=2, TQ=2, SW=2)    # moving bodies a side (C)
PIN = dict(d=5.0, bush_od=8.0, bush_l=8.0, note="M5 hardened steel pin in two 5 x 8 x 8 mm flanged bronze bushings (E)")
LINK_PLAY = 0.5      # mm a hinge bearing gives under a hit, for the press view (E: bushing clearance and the bracket's bend)
SPRING_G = 3.0       # g a shock's spring weighs over the stock one (E)

# the springs: stock rates near the DRX body (springs.STOCK, each with its page) and the RC springs looked at (P, NOTES.md)
import springs as SP
RC_SPRINGS = [
    dict(name="Pro-Line Pro-Spec short course front springs", k=(3.2 * SP.LBIN, 4.0 * SP.LBIN), fit="ID and length not listed",
         src="S12"),
    dict(name="Hot Racing progressive spring set (soft, medium, firm)", k=None, fit="ID 15.5 mm, free length about 63 mm (P): fits the 14 mm body",
         src="S13"),
    dict(name="Axial SCX24 spring set", k=(0.146 * SP.LBIN, 0.272 * SP.LBIN), fit="for 1/24 shocks", src="S14"),
    dict(name="INJORA DRX stock dual-rate springs (0.9 and 1.0 mm wire)", k=None, fit="the shock's own", src="S10"),
]
# wheels and drives (per wheel; P where sourced, E otherwise)
WHEEL_NOTE = "Pololu 70 x 8 mm wheel with tyre, 14 g, press-fits a 3 mm D shaft (P, S9)"
GEARMOTOR = dict(name="Pololu 75:1 Micro Metal Gearmotor HP 6V", g=9.5, rpm=410.0, stall_kgcm=1.3, src="S11")
GIMBAL = dict(name="2204 260KV gimbal motor", g=26.0, size="28 x 28 x 13 mm", src="S15")


def load_swing(g):
    """swing.py at one gap (its geometry follows the gap at import)"""
    os.environ["SWING_GAP"] = str(g)
    spec = importlib.util.spec_from_file_location(f"swing_g{g}", os.path.join(HERE, "swing.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    m.plan_pick(lambda *a: None)
    return m


def load_runs():
    R = {}
    for g in GAPS:
        for L in LAYS:
            fn = os.path.join(RES, f"gap{g}", "runs", L, f"fly_{L}.json")
            R[(g, L)] = json.load(open(fn)) if os.path.exists(fn) else None
    return R


# ---------------------------------------------------------------- 1. the candidates
def candidate(g, L, J):
    c = dict(gap=g, lay=L, joints=JOINTS[L], bodies=BODIES[L], n_built=(J or {}).get("n_built", 0),
             n_variants=(J or {}).get("n_variants", 0), n_clear=(J or {}).get("n_clear", 0))
    if not J or not J.get("flown"):
        c.update(ok_all=False, n_ok=0, n=12, note=(J or {}).get("note", "no run result"))
        return c
    best = max(J["flown"], key=lambda f: (f["best"]["n_ok"] == f["best"]["n"], f["best"]["n_ok"],
                                          -(f["screen"]["mass_g"] + f["screen"]["bracket_g"]), -f["best"]["g_max"]))
    tune = [t for t in best["tunes"] if t["k"] == best["best"]["k"] and t["c"] == best["best"]["c"]][0]
    rows = {r["case"]: r for r in tune["rows"]}
    k_ok = sorted(t["k"] for t in best["tunes"] if t["c"] == best["best"]["c"] and t["n_ok"] == t["n"])
    sr = best["screen"]
    c.update(v=best["v"], k=best["best"]["k"], c=best["best"]["c"], k_ok=k_ok, F0=best["F0"], n_ok=tune["n_ok"], n=tune["n"],
             ok_all=tune["n_ok"] == tune["n"], g_max=tune["g_max"], use_max=tune["use_max"],
             drop_g=rows.get("drop on wheels", {}).get("g"), drop_use=rows.get("drop on wheels", {}).get("use"),
             side_stroke=rows.get("side centre", {}).get("stroke"), below_stroke=rows.get("below", {}).get("stroke"),
             fall_use=rows.get("side fall", {}).get("use"),
             link_max=max(r["link_F_max"] for r in tune["rows"]), shock_max=max(max(r["shock_F"] or [0.0]) for r in tune["rows"]),
             mass_g=sr["mass_g"], bracket_g=sr["bracket_g"], total_g=round(sr["mass_g"] + sr["bracket_g"], 1),
             blockage=sr["wash"]["blockage_pct"], wash_near=round(min(sr["wash"]["nearest_mm"].values()), 1),
             sweep_mm=sr["sweep_mm"], ground_z=sr["ground_z"], wheel_travel=sr["wheel_travel"],
             failed=[r["case"] for r in tune["rows"] if not r["ok"]], rows=tune["rows"], springs=J.get("springs", []),
             tunes=[dict(k=t["k"], c=t["c"], n_ok=t["n_ok"], g_max=t["g_max"]) for t in best["tunes"]])
    return c


CRIT = (("total_g", "mass a side with its core brackets"), ("blockage", "prop wash blocked"), ("g_max", "worst hit, g at the core"),
        ("drop_g", "the wheel load: 30 cm drop onto the wheels"), ("link_max", "durability: the highest pivot load"),
        ("joints", "simplicity: pivot joints"))


def pick(C):
    """the layouts that pass every case at both gaps, ranked on each criterion at each gap (0 best); the lowest rank sum
    wins, then the lighter (C)"""
    lays = [L for L in LAYS if all(C[(g, L)]["ok_all"] for g in GAPS)]
    note = "every hit case passes at both gaps"
    if not lays:
        lays = [L for L in LAYS if all(C[(g, L)]["n_ok"] for g in GAPS)]
        note = "no layout passes every case at both gaps: ranked among those flown"
    score = {L: 0 for L in lays}
    for g in GAPS:
        for key, _ in CRIT:
            for r, L in enumerate(sorted(lays, key=lambda L: C[(g, L)][key])):
                score[L] += r
    best = min(lays, key=lambda L: (score[L], C[(GAP_DEFAULT, L)]["total_g"]))
    return best, score, note


# ---------------------------------------------------------------- 2. springs
def spring_real(c, shock):
    """a stock spring for the pick's rate: fits the DRX body (ID over 14.6, OD up to 23 with a 15 mm bore seat washer), its
    rate inside the band of rates that passed every case, off coil bind when the shock bottoms, carries the bottoming load.
    The spring's space is eye to eye less END (E). Returns the fits, best first, and the stock springs that do not fit"""
    k_lo, k_hi = min(c["k_ok"]) * 0.85, max(c["k_ok"]) * 1.15
    F0 = max(c["F0"].values())
    S_ext, S_comp = shock["ext"] - SP.END, shock["ext"] - shock["stroke"] - SP.END
    fits, nofit = [], []
    for s in SP.STOCK:
        why = []
        if s["id"] < SP.ID_MIN:
            why.append(f"ID {s['id']:.1f} rubs the 14 mm body")
        if s["od"] > SP.OD_WASHER:
            why.append(f"OD {s['od']:.1f} too fat")
        if not (k_lo <= s["k"] <= k_hi):
            why.append(f"rate {s['k']:.2f} N/mm outside {k_lo:.2f} to {k_hi:.2f}")
        L_rest = s["L0"] - F0 / s["k"]                       # its length holding the preload
        pre = F0
        spacer = S_ext - L_rest
        if spacer < 0:                                       # too long for the space: it holds more preload than asked
            pre = s["k"] * (s["L0"] - S_ext); spacer = 0.0
        if pre > 2.5 * F0:
            why.append(f"too long: {pre:.0f} N preload in the space")
        L_bot = S_ext - spacer - (shock["stroke"] - 1.0)     # its length when the shock sits on its bump limiter
        if s["solid"] > L_bot:
            why.append(f"coil bound at {s['solid']:.0f} mm before the shock bottoms ({L_bot:.0f} mm)")
        F_bot = pre + s["k"] * (shock["stroke"] - 1.0)
        if F_bot > s["F_solid"]:
            why.append(f"{F_bot:.0f} N at the bottom over its {s['F_solid']:.0f} N")
        r = dict(name=s["name"], url=s["url"], k=round(s["k"], 2), L0=round(s["L0"], 1), od=round(s["od"], 1), id=round(s["id"], 1),
                 spacer_mm=round(spacer, 1), preload_N=round(pre, 1), F_bottom_N=round(F_bot, 1),
                 washer=s["od"] > SP.OD_MAX, why=why)
        (nofit if why else fits).append(r)
    fits.sort(key=lambda r: abs(math.log(r["k"] / c["k"])))
    return fits, nofit


def spring_choice(c):
    """the option flown (linear at three preloads, dual rate, bump stops) that passes the most cases with the lowest peak g;
    linear wins a near tie (within 10 % g): one spring, no stop, nothing to tune (C)"""
    S = c["springs"]
    if not S:
        return None
    top = max(S, key=lambda s: (s["n_ok"], -s["g_max"]))
    lin = [s for s in S if s["kind"] == "linear" and s["n_ok"] == top["n_ok"] and s["g_max"] <= 1.1 * top["g_max"]]
    return min(lin, key=lambda s: s["g_max"]) if lin else top


# ---------------------------------------------------------------- 3. wheels and drives
def drives(side_g):
    """drive options for the four wheels (two a side), the grams each adds a side (C from P and E)"""
    v = GEARMOTOR["rpm"] / 60.0 * math.pi * 0.070
    F = GEARMOTOR["stall_kgcm"] * 9.81 / 3.5          # N at the 35 mm tyre radius, at stall
    clamp = 3.0                                        # g, a printed motor clamp in the fork (E)
    drv = 1.0                                          # g a side: half a dual H-bridge board (E)
    return [dict(name="free wheels, pushed by tilting the thrust", add_g=0.0, speed="as the thrust gives", note="lightest; no steering"),
            dict(name=f"one {GEARMOTOR['name']} on each side's rear wheel (skid steer)", add_g=round(GEARMOTOR["g"] + clamp + drv, 1),
                 speed=f"{v:.1f} m/s", note=f"{F:.1f} N a motor at stall (C from P)", default=True),
            dict(name=f"a {GEARMOTOR['name']} on every wheel", add_g=round(2 * (GEARMOTOR["g"] + clamp) + drv, 1),
                 speed=f"{v:.1f} m/s", note=f"{2 * F:.1f} N a side at stall"),
            dict(name=f"a {GIMBAL['name']} in each rear wheel, direct drive", add_g=round(GIMBAL["g"] + 3.0, 1),
                 speed="set by the controller", note="quiet, no gears; needs a gimbal driver (E 3 g)")]


# ---------------------------------------------------------------- 4. the pick's numbers out
def r3(v):
    return [round(float(x), 2) for x in v]


def hardpoints(S, Lm, c):
    """the core's hardpoints for the pick, left side (the right is the mirror in y): the hinge bearings or link ends and the
    shocks' core anchors, with the highest load any flown case put on each, and the bracket each needs from core_b's
    structure (C)"""
    rows = c["rows"]
    out = dict(note="Conquest left side bumper on a swing hinge (5 Dec). core_b frame, mm, x nose, y left, z up; the right side is "
                    "the mirror in y. Loads: the highest any flown case (1.5 m/s hits, 30 cm drops) put on each point, N (C). "
                    "Brackets: the core-side strut from the nearest core_b structure point to the hardpoint (E, to be drawn by the core).",
               gap=S.GAP, layout=c["lay"], hinge=[], links=[], shocks=[], wheels=[])
    for b in Lm["bodies"]:
        legs = b["links"] + b["shocks"]
        nl = len(b["links"])
        if "axis" in b:
            p1, p2 = b["axis"]; ax = (p2 - p1) / np.linalg.norm(p2 - p1)
            for i, (p, sl) in enumerate(((p1, slice(0, 3)), (p2, slice(3, 5)))):
                F = max(float(np.linalg.norm(r["link_F"][sl])) for r in rows if r["body"] == b["name"]) if any(r["body"] == b["name"] for r in rows) else 0.0
                near = S.STRUCT[np.argmin(np.linalg.norm(S.STRUCT - p, axis=1))]
                out["hinge"].append(dict(name=f"{b['name']} bearing {i + 1}", p=r3(p), axis=r3(ax), F_max_N=round(F, 1), pin=PIN["note"],
                                         bracket_from=r3(near), bracket_mm=round(float(np.linalg.norm(near - p)), 1)))
        else:
            for j, l in enumerate(b["links"]):
                F = max((r["link_F"][j] for r in rows if r["body"] == b["name"]), default=0.0)
                near = S.STRUCT[np.argmin(np.linalg.norm(S.STRUCT - l["a"], axis=1))]
                out["links"].append(dict(name=l["name"], core_end=r3(l["a"]), shell_end=r3(l["b"]), F_max_N=round(F, 1),
                                         bracket_from=r3(near), bracket_mm=round(float(np.linalg.norm(near - l["a"])), 1)))
        for j, s in enumerate(b["shocks"]):
            F = max((r["shock_F"][j] for r in rows if r["body"] == b["name"]), default=0.0)
            near = S.STRUCT[np.argmin(np.linalg.norm(S.STRUCT - s["a"], axis=1))]
            out["shocks"].append(dict(name=s["name"], core_anchor=r3(s["a"]), shell_ball=r3(s["b"]),
                                      shock=f"INJORA DRX {s['shock']['ext']:.0f} mm (BZ-05BS), rests topped out", F_max_N=round(F, 1),
                                      F_preload_N=c["F0"].get(s["name"]), bracket_from=r3(near),
                                      bracket_mm=round(float(np.linalg.norm(near - s["a"])), 1),
                                      anchor="M3 ball stud on a boss, wall 3 round it (Hard rules: attachments drawn)"))
        for w in b["wheels"]:
            out["wheels"].append(dict(body=b["name"], hub=r3(w["c"]), axle="along y", wheel=WHEEL_NOTE))
    out["ground_z"] = round(Lm["z_ground"], 1)
    out["wheel_travel_mm"] = round(Lm["wheel_travel"], 1)
    out["bracket_g_E"] = Lm["bracket_g"]
    return out


def body_K(S, b, k, ref):
    """the body's 6x6 stiffness about ref: the hinge links (K_RIGID) and the shocks at rate k, N/mm and N mm/rad (C).
    The preloads are left out: the shell sits on its droop stops until a press beats them"""
    K = np.zeros((6, 6))
    for l in b["links"]:
        J = S.jac(l, ref); K += S.K_RIGID / 1000.0 * np.outer(J, J)
    for s in b["shocks"]:
        J = S.jac(s, ref); K += k * np.outer(J, J)
    return K


def shell_meshes(S, Lm, b, phi=0.0, fine=False):
    """the moving body's parts as meshes, moved by phi about its free motion: rods and arms, nodes, wheels"""
    import trimesh
    T = (lambda p: S.moved_pt(p, b, phi)) if phi else (lambda p: np.asarray(p, float))
    rods, nds, whs = [], [], []
    sec = 10 if fine else 6
    for m in b["mem"]:
        rods.append(trimesh.creation.cylinder(radius=m["d"] / 2 if m["role"] in ("stringer", "rib", "diagonal") else 3.0,
                                              segment=[T(m["p"]), T(m["q"])], sections=sec))
    for k_, p in b["nodes"].items():
        big = isinstance(k_[0], str) and k_[0] in ("brg", "fork")
        n = trimesh.creation.icosphere(subdivisions=1 if fine else 0, radius=9.0 if big else 7.0); n.apply_translation(T(p)); nds.append(n)
    for w in b["wheels"]:
        c = w["c"]
        wm = trimesh.creation.cylinder(radius=S.WHEEL["d"] / 2, segment=[T(c - [0, 4.0, 0]), T(c + [0, 4.0, 0])], sections=28 if fine else 16)
        whs.append(wm)
    return rods, nds, whs


def core_mesh(S, props=True):
    import trimesh
    parts, pr = [], []
    for nm, (c, s) in S.BOXES.items():
        if c[1] - s[1] / 2 > -1 or nm in ("pack", "deck", "fs3", "front_pod", "back", "rear_camera"):
            m = trimesh.creation.box(extents=s); m.apply_translation(c); parts.append(m)
    for (cx, cy) in S.PROPS:
        m = trimesh.creation.cylinder(radius=S.MOTOR_R, height=S.MOTOR_Z[1] - S.MOTOR_Z[0], sections=20)
        m.apply_translation([cx, cy, sum(S.MOTOR_Z) / 2]); parts.append(m)
        if props:
            p = trimesh.creation.cylinder(radius=S.R_PROP, height=1.2, sections=48); p.apply_translation([cx, cy, 1.0]); pr.append(p)
    for x in (-S.SIDE_X, S.SIDE_X):          # the side frames' posts and rails (C, core_b), both sides
        for sy in (1, -1):
            parts.append(trimesh.creation.cylinder(radius=3.0, segment=[[x, sy * S.Y_SIDE, S.SIDE_Z[0]], [x, sy * S.Y_SIDE, S.SIDE_Z[1]]], sections=8))
    for z in S.SIDE_Z:
        for sy in (1, -1):
            parts.append(trimesh.creation.cylinder(radius=3.0, segment=[[-S.SIDE_X, sy * S.Y_SIDE, z], [S.SIDE_X, sy * S.Y_SIDE, z]], sections=8))
    return trimesh.util.concatenate(parts), (trimesh.util.concatenate(pr) if pr else None)


def shell_surface(S, b, offset=3.0):
    """a skin over the shell's outer face (press view raycasts it): the shell's own surface, offset out"""
    import trimesh
    st = [s for s in S.stations() if s is not None]
    s0, s1 = min(st), max(st)
    ss = np.linspace(s0, s1, 40); ts = np.linspace(S.THETA[0], S.THETA[-1], 12)
    V = np.array([S.surface_point(s, t) + offset * S.surface_normal(s, t) for s in ss for t in ts])
    F = []
    for a in range(len(ss) - 1):
        for c_ in range(len(ts) - 1):
            i0 = a * len(ts) + c_; i1 = i0 + len(ts)
            F += [[i0, i1, i1 + 1], [i0, i1 + 1, i0 + 1]]
    m = trimesh.Trimesh(V, np.array(F), process=False)
    if (m.face_normals * np.array([[0, 1.0, 0]])).sum(1).mean() < 0:
        m.invert()
    return m


def press_model(S, Lm, c, spring):
    """the press view's model (duet/viewer/template.html): the shell, the core, the shell's 6x6 stiffness about a point on its
    hinge axis (so the view's rotation about ref is the hinge's own), the shocks and the hinge links with the play that limits
    a press straight along the hinge (C)"""
    import trimesh
    b = [x for x in Lm["bodies"] if x["wheels"]][0] if len(Lm["bodies"]) > 1 else Lm["bodies"][0]
    ref = (b["axis"][0] + b["axis"][1]) / 2 if "axis" in b else b["ref"]
    k = c["k"] if spring is None else spring["k"]
    K = body_K(S, b, k, ref)
    rods, nds, whs = shell_meshes(S, Lm, b)
    sm = trimesh.util.concatenate([shell_surface(S, b)] + rods + nds + whs)
    cm, _ = core_mesh(S, props=False)
    sh = []
    for s in b["shocks"]:
        sh.append(dict(name=s["name"], a=r3(s["a"]), b=r3(s["b"]), J=r3(S.jac(s, ref)), stroke=round(s["sc"], 1), rate=k,
                       preload=c["F0"].get(s["name"]), length=round(s["L"], 1), shock=f"INJORA DRX {s['shock']['ext']:.0f} mm (BZ-05BS)"))
    ln = [dict(name=l["name"], a=r3(l["a"]), b=r3(l["b"]), J=r3(S.jac(l, ref)), stroke=LINK_PLAY, rate=S.K_RIGID / 1000.0)
          for l in b["links"]]
    check = []
    for cs in S.cases(Lm):
        if cs["p"] is None:
            continue
        p = cs["p"]; d = cs["d"]
        w = np.concatenate([d, np.cross(p - ref, d)]) * S.F_PRESS
        q = np.linalg.solve(K + np.eye(6) * 1e-6 * np.trace(K), w)
        ell = [float(-(S.jac(s, ref) @ q)) for s in b["shocks"]]
        check.append(dict(case=cs["name"], p=r3(p), d=r3(d), F=S.F_PRESS, q=[round(float(x), 5) for x in q],
                          shock_mm=[round(e, 2) for e in ell], note="linear, preload not counted"))
    return dict(note=f"Conquest left side bumper on a swing hinge ({c['lay']}: {S.LAYOUTS[c['lay']]}), gap {S.GAP:.0f}. core_b frame, "
                     "mm, x nose, y left, z up. q = (tx, ty, tz, rx, ry, rz) of the shell about ref (a point on the hinge axis), "
                     "mm and rad. K: the hinge's five stiff links and the two shocks' springs, N/mm, N/rad, N mm/rad; the "
                     "preloads (the drone's weight on the wheels times 1.5) are left out. Shock or link length change = J . q. "
                     "A link's stroke is the hinge's play, so a press straight along the hinge barely moves it.",
                shell=dict(v=np.round(sm.vertices, 2).tolist(), f=sm.faces.tolist()),
                core=dict(v=np.round(cm.vertices, 2).tolist(), f=cm.faces.tolist()),
                ref=r3(ref), K=[[round(float(x), 2) for x in row] for row in K], shocks=sh, links=ln, check=check,
                hinge=dict(p1=r3(b["axis"][0]), p2=r3(b["axis"][1])) if "axis" in b else None,
                phi_max_rad=round(float(b["phi_max"]), 4))


# ---------------------------------------------------------------- 5. printed parts
SOCK = {6.0: (8.0, 12.0, 6.2), 3.0: (9.0, 10.0, 3.2)}   # rod: socket bottom from the node centre, depth, bore (C; Hard rules)
HUB_R, BOSS_D, BOSS_L, INSERT_D = 7.0, 12.0, 14.0, 4.2  # hub, ball stud boss (pad 12), its length, M3 heat-set insert (C)
BRG_OD, BRG_L = PIN["bush_od"] + 0.1 + 2 * 3.0, 2 * PIN["bush_l"]   # the bearing boss: wall 3 round the bushings (C)
FORK_IN = 8.0 + 2 * 2.0          # mm between the cheeks: the 8 mm tyre and 2 mm a side (C)
CHEEK = 3.0                      # mm a cheek (C; nothing under 2.0)
MR63 = (6.05, 2.5)               # bearing seat: bore and depth for an MR63 (3 x 6 x 2.5) (C)
GM_BOX = (12.2, 10.2, 24.0)      # mm, the gearmotor pocket: across x, across z, along y (E: the 12 x 10 micro metal gearmotor)


def node_infos(b):
    info = {k: dict(rods=[], legs=[], brg=None) for k in b["nodes"]}
    for m in b["mem"]:
        v = m["q"] - m["p"]; v = v / np.linalg.norm(v)
        info[m["a"]]["rods"].append((v, m["d"])); info[m["b"]]["rods"].append((-v, m["d"]))
    for s in b["shocks"]:
        if s.get("node") in info:
            v = s["a"] - s["b"]; info[s["node"]]["legs"].append(v / np.linalg.norm(v))
    if "axis" in b:
        ax = b["axis"][1] - b["axis"][0]; ax /= np.linalg.norm(ax)
        for k in info:
            if isinstance(k[0], str) and k[0] == "brg":
                info[k]["brg"] = ax
    return info


def node_mesh(inf, sec=24):
    """a printed PETG node: hub, a socket (wall 2.0) for each rod, a 12 mm boss with an M3 insert for each shock's ball stud,
    a bearing boss (wall 3 round two flanged bushings) on a hinge node (C)"""
    import trimesh
    parts = [trimesh.creation.icosphere(subdivisions=3, radius=HUB_R)]
    cuts = []
    for v, d in inf["rods"]:
        s0, dep, bore = SOCK[d]
        parts.append(trimesh.creation.cylinder(radius=bore / 2 + 2.0, segment=[v * 0.0, v * (s0 + dep)], sections=sec))
        cuts.append(trimesh.creation.cylinder(radius=bore / 2, segment=[v * s0, v * (s0 + dep + 2)], sections=sec))
    for v in inf["legs"]:
        parts.append(trimesh.creation.cylinder(radius=BOSS_D / 2, segment=[v * 0.0, v * BOSS_L], sections=sec))
        cuts.append(trimesh.creation.cylinder(radius=INSERT_D / 2, segment=[v * (BOSS_L - 8.0), v * (BOSS_L + 2)], sections=sec))
    if inf["brg"] is not None:
        a = inf["brg"]
        parts.append(trimesh.creation.cylinder(radius=BRG_OD / 2, segment=[-a * BRG_L / 2, a * BRG_L / 2], sections=sec + 8))
        cuts.append(trimesh.creation.cylinder(radius=(PIN["bush_od"] + 0.1) / 2, segment=[-a * (BRG_L / 2 + 1), a * (BRG_L / 2 + 1)], sections=sec + 8))
    body = trimesh.boolean.union(parts, engine="manifold")
    if cuts:
        body = trimesh.boolean.difference([body] + cuts, engine="manifold")
    return body


def fork_mesh(top, hub, driven, socket, sec=24):
    """the wheel fork, printed PETG, in the drone frame (wheel axle along y). A top block whose underside clears the tyre by
    1.5 mm, with a socket for the 6 mm strut (socket) or merged into the node above. Free wheel: two cheeks with MR63 seats on
    the 3 mm D shaft the wheel press-fits on. Driven wheel: one 2.4 mm cheek beside the tyre with a 7 mm hole for the
    gearmotor's nose, the motor in a closed pocket behind it (slid in from inboard, glued, E), a fin from the pocket up to the
    block; the wheel press-fits the motor's own D shaft (C)"""
    import trimesh
    top, hub = np.asarray(top, float), np.asarray(hub, float)
    parts, cuts = [], []
    z0, z1 = top[2] - 4.5, top[2] + 3.5                     # the block: 1.5 mm over the tyre (top is 6 over it)

    def box(x0, x1, y0, y1, za, zb):
        m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, zb - za]); m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (za + zb) / 2])
        return m
    X0, X1 = hub[0] - 7.0, hub[0] + 7.0
    if not driven:
        yo = FORK_IN / 2 + CHEEK / 2
        parts.append(box(X0, X1, hub[1] - yo - CHEEK / 2, hub[1] + yo + CHEEK / 2, z0, z1))
        for sy in (1, -1):
            y = hub[1] + sy * yo
            parts.append(box(X0, X1, y - CHEEK / 2, y + CHEEK / 2, hub[2] - 7.0, z1))
            parts.append(trimesh.creation.cylinder(radius=7.0, segment=[[hub[0], y - CHEEK / 2, hub[2]], [hub[0], y + CHEEK / 2, hub[2]]], sections=sec))
            yin = y - sy * CHEEK / 2
            cuts.append(trimesh.creation.cylinder(radius=MR63[0] / 2, segment=[[hub[0], yin - sy * 0.01, hub[2]], [hub[0], yin + sy * MR63[1], hub[2]]], sections=sec))
            cuts.append(trimesh.creation.cylinder(radius=1.7, segment=[[hub[0], y - 3, hub[2]], [hub[0], y + 3, hub[2]]], sections=sec))
    else:
        gx, gz, gy = GM_BOX
        yc1 = hub[1] - 4.0 - 1.0                            # the cheek's face toward the tyre
        yc0 = yc1 - 2.4                                     # its face toward the motor
        yb0 = yc0 - gy - 2.4                                # the pocket's closed inboard end
        parts.append(box(X0, X1, yb0, hub[1] + 6.0, z0, z1))
        parts.append(box(hub[0] - gx / 2 - 2.4, hub[0] + gx / 2 + 2.4, yc0, yc1, hub[2] - gz / 2 - 2.4, z1))     # the cheek
        parts.append(box(hub[0] - gx / 2 - 2.4, hub[0] + gx / 2 + 2.4, yb0, yc0, hub[2] - gz / 2 - 2.4, hub[2] + gz / 2 + 2.4))
        parts.append(box(hub[0] - 1.5, hub[0] + 1.5, yb0, yc0, hub[2], z1))                                 # the fin
        cuts.append(box(hub[0] - gx / 2, hub[0] + gx / 2, yb0 + 2.4, yc0 + 0.01, hub[2] - gz / 2, hub[2] + gz / 2))
        cuts.append(trimesh.creation.cylinder(radius=3.5, segment=[[hub[0], yc0 - 1, hub[2]], [hub[0], yc1 + 1, hub[2]]], sections=sec))
        cuts.append(trimesh.creation.cylinder(radius=3.0, segment=[[hub[0], yb0 - 1, hub[2]], [hub[0], yb0 + 3.4, hub[2]]], sections=sec))  # wires
    if socket:
        s0, dep, bore = SOCK[6.0]
        parts.append(trimesh.creation.cylinder(radius=bore / 2 + 2.0, segment=[top - [0, 0, 4.5], top + [0, 0, dep]], sections=sec))
        cuts.append(trimesh.creation.cylinder(radius=bore / 2, segment=[top, top + [0, 0, dep + 2]], sections=sec))
    body = trimesh.boolean.union(parts, engine="manifold")
    return trimesh.boolean.difference([body] + cuts, engine="manifold")


def write_meshes(S, Lm, log=print):
    """every printed part of the pick at this gap, left side (the right is its mirror in y), each solid checked"""
    import trimesh
    out = os.path.join(MESH, f"swing_gap{S.GAP:.0f}")
    os.makedirs(out, exist_ok=True)
    files = []
    for b in Lm["bodies"]:
        inf = node_infos(b)
        wheel_of = {w["node"]: w for w in b["wheels"]}
        rear = min((w["c"][0] for w in b["wheels"]), default=0.0)
        for k, p in b["nodes"].items():
            if isinstance(k[0], str) and k[0] == "fork":
                continue
            m = node_mesh(inf[k])
            m.apply_translation(p)
            w = wheel_of.get(k)
            if w is not None and not w.get("fork"):          # a short strut: the fork grows out of the node
                top = np.array([p[0], p[1], w["c"][2] + S.WHEEL["d"] / 2 + 6.0])
                post = trimesh.creation.cylinder(radius=6.0, segment=[top, p], sections=24) if p[2] - top[2] > 1 else None
                fk = fork_mesh(top, w["c"], driven=w["c"][0] == rear, socket=False)
                m = trimesh.boolean.union([m, fk] + ([post] if post is not None else []), engine="manifold")
            nm = "_".join(str(x) for x in (k if isinstance(k, tuple) else (k,))).replace(" ", "")
            fn = os.path.join(out, f"{b['name'].replace(' ', '_')}_node_{nm}.stl"); m.export(fn); files.append(fn)
        for w in b["wheels"]:
            if w.get("fork"):
                top = b["nodes"][w["fork"]]
                fk = fork_mesh(top, w["c"], driven=w["c"][0] == rear, socket=True)
                fn = os.path.join(out, f"{b['name'].replace(' ', '_')}_fork_{'driven' if w['c'][0] == rear else 'free'}.stl")
                fk.export(fn); files.append(fn)
    res = {}
    for fn in files:
        r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), fn], capture_output=True, text=True, cwd=ROOT)
        line = (r.stdout.strip().splitlines() or [""])[-1]
        res[os.path.relpath(fn, ROOT)] = "PASS" if " PASS " in f" {line} " else "FAIL: " + line[-200:]
    n_ok = sum(v == "PASS" for v in res.values())
    log(f"  meshes gap {S.GAP:.0f}: {len(files)} printed files, {n_ok} PASS")
    return res


# ---------------------------------------------------------------- 6. pictures
C_CORE, C_PROP, C_ROD, C_NODE, C_GHOST, C_SHOCK, C_WHEEL, C_ARM = ((170, 174, 182), (228, 232, 240), (52, 52, 60), (232, 140, 40),
                                                                   (214, 214, 220), (205, 45, 45), (40, 40, 44), (40, 110, 190))


def shock_mesh(a, b):
    import trimesh
    v = b - a; L = np.linalg.norm(v); u = v / L
    parts = [trimesh.creation.cylinder(radius=7.0, segment=[a + 4 * u, a + 0.55 * L * u], sections=12),
             trimesh.creation.cylinder(radius=1.6, segment=[a + 0.55 * L * u, b - 4 * u], sections=8)]
    e1 = np.cross(u, [0, 0, 1.0])
    if np.linalg.norm(e1) < 0.1:
        e1 = np.cross(u, [1.0, 0, 0])
    e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    s0, s1 = a + 0.3 * L * u, b - 8 * u; n = 8 * 10
    pts = [s0 + (s1 - s0) * (i / n) + 9.5 * (math.cos(2 * math.pi * i / 10) * e1 + math.sin(2 * math.pi * i / 10) * e2) for i in range(n + 1)]
    for p0, p1 in zip(pts[:-1], pts[1:]):
        parts.append(trimesh.creation.cylinder(radius=0.9, segment=[p0, p1], sections=5))
    return trimesh.util.concatenate(parts)


def scene(S, Lm, phi=None, ghost=False, right=False, fine=True):
    """the bumper's items for render3d: rods dark, nodes orange, arms blue, wheels black, shocks red, brackets grey"""
    import trimesh
    items = []
    for b in Lm["bodies"]:
        ph = 0.0 if phi is None else (phi if np.isscalar(phi) else phi.get(b["name"], 0.0))
        rods, nds, whs = shell_meshes(S, Lm, b, ph, fine=fine)
        roles = [m["role"] for m in b["mem"]]
        for m, r in zip(rods, roles):
            items.append((m, C_GHOST if ghost else (C_ARM if r in ("arm", "strut", "beam") else C_ROD)))
        items += [(m, C_GHOST if ghost else C_NODE) for m in nds]
        items += [(m, C_GHOST if ghost else C_WHEEL) for m in whs]
        if ghost:
            continue
        for s in b["shocks"]:
            items.append((shock_mesh(s["a"], S.moved_pt(s["b"], b, ph) if ph else s["b"]), C_SHOCK))
        for l in b["links"]:
            if "link" in l["name"]:
                items.append((trimesh.creation.cylinder(radius=2.5, segment=[l["a"], S.moved_pt(l["b"], b, ph) if ph else l["b"]], sections=8), C_ARM))
        if "axis" in b:
            p1, p2 = b["axis"]; ax = (p2 - p1) / np.linalg.norm(p2 - p1)
            for p in (p1, p2):
                items.append((trimesh.creation.cylinder(radius=7.0, segment=[p - ax * 8, p + ax * 8], sections=14), (90, 90, 96)))
            items.append((trimesh.creation.cylinder(radius=1.2, segment=[p1, p2], sections=6), (40, 170, 90)))
        for s in b["shocks"]:                      # the core-side brackets to the anchors (E, the core draws them)
            near = S.STRUCT[np.argmin(np.linalg.norm(S.STRUCT - s["a"], axis=1))]
            if np.linalg.norm(near - s["a"]) > 5:
                items.append((trimesh.creation.cylinder(radius=3.0, segment=[near, s["a"]], sections=8), (130, 134, 140)))
        if "axis" in b:
            for p in b["axis"]:
                near = S.STRUCT[np.argmin(np.linalg.norm(S.STRUCT - p, axis=1))]
                items.append((trimesh.creation.cylinder(radius=3.0, segment=[near, p], sections=8), (130, 134, 140)))
    if right:
        M = np.diag([1.0, -1.0, 1.0, 1.0])
        for m, col in list(items):
            mm = m.copy(); mm.apply_transform(M); mm.invert(); items.append((mm, (210, 210, 216)))
    return items


def ground(S, Lm, w=900.0, d=700.0):
    import trimesh
    g = trimesh.creation.box(extents=[w, d, 1.0]); g.apply_translation([0, 0, Lm["z_ground"] - 0.5]); return g


def pictures(G, P, C, pk, log=print):
    """G: {gap: (S, Lm)} for the pick. top, side and iso of the pick (gap 105, gap 30 beside), the candidate sheet, the shell
    swinging up on a wheel load and in on a side hit"""
    from PIL import Image, ImageDraw, ImageFont
    import render3d as R3
    os.makedirs(PICS, exist_ok=True)
    f16, f18 = ImageFont.truetype(R3.FONT, 16), ImageFont.truetype(R3.FONT, 18)
    S, Lm = G[GAP_DEFAULT]
    core_m, props = core_mesh(S)
    base = [(core_m, C_CORE), (props, C_PROP)]
    c = C[(GAP_DEFAULT, pk)]
    b0 = Lm["bodies"][0]
    lab = []
    if "axis" in b0:
        lab.append(((b0["axis"][0] + b0["axis"][1]) / 2, "hinge line (green)", (-60, 70)))
    if b0["shocks"]:
        s = b0["shocks"][0]; lab.append(((s["a"] + s["b"]) / 2, "INJORA DRX shock (2 a side)", (-40, -90)))
    wl = [w for b in Lm["bodies"] for w in b["wheels"]]
    if wl:
        lab.append((max(wl, key=lambda w: w["c"][0])["c"], "wheel on the bumper", (40, 60)))
    img, _ = R3.render(base + scene(S, Lm, right=True), size=(1400, 880), az=58, el=24, labels=lab)
    R3.title(img, f"Conquest side bumper on a swing hinge: {S.LAYOUTS[pk]} (gap {GAP_DEFAULT})",
             f"two shocks a side, the wheels on the bumper; {c['total_g']:.0f} g a side with its core brackets (grey struts); right side in light grey")
    img.save(os.path.join(PICS, "swing_pick_iso.png"), optimize=True)
    img, _ = R3.render(base + scene(S, Lm, right=True), size=(1100, 1000), az=-90, el=89)
    R3.title(img, "From above (nose right, left side up)", "shells, arms and shocks stay out of the prop wash; the tips stand beside the FS3, not in front of it")
    img.save(os.path.join(PICS, "swing_pick_top.png"), optimize=True)
    img, _ = R3.render(base + scene(S, Lm) + [(ground(S, Lm), (236, 236, 236))], size=(1400, 620), az=90, el=0)
    R3.title(img, "From the left side (nose left)", f"wheels on the ground; the core's lowest box {S.CORE_LOW - Lm['z_ground']:.0f} mm off it at rest, "
                                                   f"{S.CLEAR_GROUND:.0f} mm at full bump ({Lm['wheel_travel']:.0f} mm wheel travel)")
    img.save(os.path.join(PICS, "swing_pick_side.png"), optimize=True)
    S3, L3 = G[30]
    core3, props3 = core_mesh(S3)
    img, _ = R3.render([(core3, C_CORE), (props3, C_PROP)] + scene(S3, L3, right=True), size=(1200, 760), az=58, el=24)
    R3.title(img, f"The same layout at gap 30 (motors at +-{S3.PROP_A:.1f})", f"{C[(30, pk)]['total_g']:.0f} g a side with its core brackets")
    img.save(os.path.join(PICS, "swing_pick_iso_gap30.png"), optimize=True)

    def proj(Rv, frame, W, H, p):
        s_, c_ = frame; v = np.asarray(p) @ Rv.T
        return ((v[0] - c_[0]) * s_ + W / 2, -(v[1] - c_[1]) * s_ + H / 2)

    def arrow(dr, a, b, col, w=4, head=13):
        dr.line([a, b], fill=col, width=w)
        v = np.array(b) - np.array(a); n = np.linalg.norm(v)
        if n < 1:
            return
        v /= n; pr = np.array([-v[1], v[0]])
        dr.polygon([tuple(b), tuple(np.array(b) - head * v + 0.5 * head * pr), tuple(np.array(b) - head * v - 0.5 * head * pr)], fill=col)

    # swing up (a wheel load) and in (a side hit): the shell at full travel, rest in grey, the load in blue, the motion in red
    rows = {r["case"]: r for r in c["rows"]}
    wb = [b for b in Lm["bodies"] if b["wheels"]][0]
    w_front = max(wb["wheels"], key=lambda w: w["c"][0])
    for nm, case, txt in (("swing_up.png", "drop on wheels", "Wheel load: the shell swings up on its hinge"),
                          ("swing_in.png", "side centre", "Side hit: the shell swings in on its hinge")):
        r = rows.get(case, {})
        hb = [b for b in Lm["bodies"] if b["name"] == r.get("body")] or [Lm["bodies"][0]]
        hb = wb if case == "drop on wheels" else hb[0]
        phis = {b["name"]: (b["phi_max"] if (b is hb or case == "drop on wheels") else 0.0) for b in Lm["bodies"]}
        if case == "drop on wheels":
            p_load, d_load = w_front["c"] - np.array([0, 0, S.WHEEL["d"] / 2]), np.array([0, 0, 1.0])
        else:
            st = S.stations(); p_load = S.surface_point(st[S.NST // 2] if st[S.NST // 2] is not None else 0.0, 0.0)
            d_load = -S.surface_normal(0.0, 0.0)
        p_mov = S.moved_pt(p_load, hb, phis[hb["name"]])
        items = base + scene(S, Lm, ghost=True) + scene(S, Lm, phi=phis) + [(ground(S, Lm, 520.0, 1200.0), (236, 236, 236))]
        sh = Image.new("RGB", (1540, 760), (255, 255, 255)); dr = ImageDraw.Draw(sh)
        for (az, el, x0, lbl) in ((0.0, 0.0, 0, "from the nose (left side on the right)"), (58.0, 22.0, 780, "from the front left")):
            im, fr = R3.render(items, size=(760, 640), az=az, el=el)
            d2 = ImageDraw.Draw(im); Rv = R3.view_matrix(az, el)
            a0 = proj(Rv, fr, 760, 640, p_load - 120 * d_load); a1 = proj(Rv, fr, 760, 640, p_load - 10 * d_load)
            arrow(d2, a0, a1, (30, 90, 210), 5, 16)
            d2.text((a0[0] + 8, a0[1] - 24), "wheel load" if case == "drop on wheels" else "side hit", fill=(30, 90, 210), font=f16)
            s0, s1 = proj(Rv, fr, 760, 640, p_load), proj(Rv, fr, 760, 640, p_mov)
            if np.hypot(s1[0] - s0[0], s1[1] - s0[1]) > 3:
                arrow(d2, s0, s1, (215, 30, 30), 4, 11)
            sh.paste(im, (x0, 90)); dr.text((x0 + 16, 722), lbl, fill=(110, 110, 110), font=f16)
        travel = float(np.linalg.norm(p_mov - p_load))
        R3.title(sh, txt, f"grey: at rest; dark: at full travel, {math.degrees(hb['phi_max']):.1f} deg about the hinge, {travel:.0f} mm at the "
                          f"{'tyre' if case == 'drop on wheels' else 'hit point'} (red). "
                          + (f"Flown ({case}): {r['turn_deg']:.1f} deg, {100 * r['use']:.0f} % of the stroke, {r['g']:.0f} g at the core"
                             if r else ""))
        sh.save(os.path.join(PICS, nm), optimize=True)
    # the candidate sheet: each layout's best at gap 105, its numbers under it
    cells = []
    for L in LAYS:
        cc = C[(GAP_DEFAULT, L)]
        if cc.get("v") is None:
            cells.append((L, None, cc)); continue
        SL = G["S"][GAP_DEFAULT]
        Lx = SL.build(L, {k: (tuple(v) if isinstance(v, list) else v) for k, v in cc["v"].items()})
        im, _ = R3.render(base + scene(SL, Lx, fine=False), size=(600, 430), az=-58, el=24)
        cells.append((L, im, cc))
    W, H = 3 * 620, 2 * 640 + 100
    sheet = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(sheet)
    for i, (L, im, cc) in enumerate(cells):
        x0, y0 = (i % 3) * 620 + 10, (i // 3) * 640 + 100
        hd = f"{L}: {S.LAYOUTS[L]}" + ("   PICK" if L == pk else "")
        dr.text((x0, y0), hd, fill=(20, 20, 20) if L != pk else (200, 40, 40), font=f18)
        if im is None:
            dr.text((x0, y0 + 40), "nothing built: " + (cc.get("note") or "")[:70], fill=(150, 40, 40), font=f16)
            continue
        sheet.paste(im, (x0, y0 + 26))
        lines = [f"hits {cc['n_ok']}/{cc['n']} at gap 105, {C[(30, L)].get('n_ok', 0)}/{C[(30, L)].get('n', 12)} at gap 30; worst {cc['g_max']:.0f} g",
                 f"{cc['total_g']:.0f} g a side ({cc['bracket_g']:.0f} g core brackets); wash {cc['blockage']:.2f} %",
                 f"drop on wheels {cc['drop_g']:.0f} g; pivot load up to {cc['link_max']:.0f} N; {cc['joints']} pivots"]
        for j, t in enumerate(lines):
            dr.text((x0, y0 + 462 + 22 * j), t, fill=(60, 60, 60), font=f16)
    R3.title(sheet, "Swing bumper layouts, each one's best (gap 105)", "flown on 12 cases (1.5 m/s hits, 30 cm drops) on GitHub runners; "
                                                                     "XH (a high hinge) could not be built")
    sheet.save(os.path.join(PICS, "swing_candidates.png"), optimize=True)
    log("  pictures written")


# ---------------------------------------------------------------- 7. main
def main(log=print):
    R = load_runs()
    C = {(g, L): candidate(g, L, R[(g, L)]) for g in GAPS for L in LAYS}
    pk, score, note = pick(C)
    log(f"pick {pk} ({note}); rank sums {score}")
    G = {"S": {}}
    out = dict(title="Conquest side bumper on a swing hinge (5 Dec)", pick=pk, pick_label=None, pick_note=note, rank_sums=score,
               criteria=[d for _, d in CRIT], gaps={}, candidates=[])
    for (g, L), cc in C.items():
        out["candidates"].append({k: v for k, v in cc.items() if k not in ("rows", "springs")})
    for g in GAPS:
        S = load_swing(g); G["S"][g] = S
        c = C[(g, pk)]
        v = {k: (tuple(x) if isinstance(x, list) else x) for k, x in c["v"].items()}
        Lm = S.build(pk, v)
        G[g] = (S, Lm)
        out["pick_label"] = S.LAYOUTS[pk]
        shock = Lm["bodies"][0]["shocks"][0]["shock"]
        fits, nofit = spring_real(c, shock)
        ch = spring_choice(c)
        real = fits[0] if fits else None
        hp = hardpoints(S, Lm, c)
        pm = press_model(S, Lm, c, None)
        gd = os.path.join(RES, f"gap{g}")
        os.makedirs(gd, exist_ok=True)
        json.dump(hp, open(os.path.join(gd, "hardpoints_needed.json"), "w"), indent=1)
        json.dump(pm, open(os.path.join(gd, "press_model.json"), "w"), separators=(",", ":"))
        if g == GAP_DEFAULT:
            json.dump(hp, open(os.path.join(OUTR, "hardpoints_needed.json"), "w"), indent=1)
            json.dump(pm, open(os.path.join(OUTR, "press_model.json"), "w"), separators=(",", ":"))
        solid = write_meshes(S, Lm, log) if not os.environ.get("SWING_NOMESH") else {}
        side_g = c["total_g"]
        out["gaps"][g] = dict(variant=c["v"], k=c["k"], c=c["c"], k_ok=c["k_ok"], F0=c["F0"], all_cases_pass=c["ok_all"], failed=c["failed"],
                              mass_g=c["mass_g"], bracket_g=c["bracket_g"], total_g=side_g, g_max=c["g_max"], drop_g=c["drop_g"],
                              wheel_travel=c["wheel_travel"], ground_z=c["ground_z"], rows=c["rows"],
                              spring_options=[{k: s[k] for k in ("label", "kind", "k", "n_ok", "n", "g_max", "use_max", "pre") if k in s}
                                              for s in c["springs"]],
                              spring_choice={k: ch[k] for k in ("label", "kind", "k", "n_ok", "n", "g_max", "pre") if k in ch} if ch else None,
                              spring_real=real, spring_fits=fits, spring_nofit=nofit, rc_springs=RC_SPRINGS,
                              shock=f"INJORA DRX {shock['ext']:.0f} mm (BZ-05BS)", drives=drives(side_g), wheel=WHEEL_NOTE,
                              hardpoints=os.path.relpath(os.path.join(gd, "hardpoints_needed.json"), ROOT), solid_check=solid)
        log(f"gap {g}: {pk} {c['v']} k {c['k']} N/mm, {c['n_ok']}/{c['n']} ok, {side_g:.0f} g a side; spring "
            f"{(real or {}).get('name')}; meshes {sum(x == 'PASS' for x in solid.values())}/{len(solid)} PASS")
    pictures(G, None, C, pk, log)
    json.dump(out, open(os.path.join(OUTR, "swing.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    log("swing.json written")
    return out


if __name__ == "__main__":
    main()
