"""Landing and side suspension made of the cage itself: springs against rubber (duet/SOFT_MOUNT.md 5 to 9).

Spark, 5 Dec: "the armor is a part of the cage"; "make the spring just for landing"; "for the spring I want sideways too but
those can be and should be seperate from the bottom"; "Do you think you could make one that uses springs that beats rubber or
no"; "the goal is a drone that can take hits and is light weight". So the drone splits: the rigid part (core, pods, the top of
the cage with its prop ring) and floating sections of the cage itself, each on its own struts: the bottom (what meets the
ground in a landing) and the sides (nose, tail, left, right: what meets a wall in a sideways hit at the flight cap).

The model (reduced, F): the rigid part and every floating section are rigid bodies (masses and inertias from the frame, the
top and side bumpers taken off), joined by struts in 3D: a spring (preload, rate, travel to a printed stop, a damper), a
rubber element (TPU honeycomb with the bumpers' own law, TPU flex, Sorbothane), a link (a bushing's give), a hinge pin. The
floor or a wall is met at a speed; contacts carry the frame's bumper law or a hard pad, friction 0.6. Thousands of cases run at
once (numpy). The rigid part's capacity is calibrated on the frame model (the joint study's landing results, joint picks on):
the peak force into it at one point (F_cap, one foot first at 30 deg) and its peak deceleration (a_cap, a whole-body case).
The rigid frame is then resized for the lower loads (resize(): the frame model, member by member) and every option is scored
as hit tolerance against the whole drone's grams.

    python3 duet/tests/armor_field.py field <drone> <section> [layout ...]   -> duet/results/armor_field_<drone>.json
    python3 duet/tests/armor_field.py resize <drone>                        -> duet/results/armor_resize_<drone>.json
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, time, itertools, copy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import frame as FR                     # noqa: E402
import soft_mount as SM               # noqa: E402
import landing_model as LM            # noqa: E402

G0 = 9.81
H_T = 30.0                              # cm: the landing target (DEFAULT, Spark 4 Dec)
V_SIDE = 1.5                            # m/s: the flight cap, the side-hit target (Spark 4 Dec, E)
DRIFT = 0.5                             # m/s: sideways drift in a landing (DEFAULT, coordinator 5 Dec, E)
K_STOP = 2.0e6                          # N/m: a printed end stop (2000 N/mm, E)
K_TOP = 2.0e6                           # N/m: the seat a preloaded spring rests on (E)
K_LINK = 4.0e5                          # N/m: a link's bushing (400 N/mm, E)
S_LINK = 1.0e-3                         # m: a bushing's give to its stop (E)
K_PIN = 2.0e6                           # N/m: a hinge pin (E)
SLOPE_CAP = 5.0e6                       # N/m: a bottomed bumper's slope (5000 N/mm, E)
TW = {"scout": 2.5, "overseer": 2.4}    # thrust to weight (E, duet/research/propulsion_and_parts.md)
ONEP = {"scout": (180, 225), "overseer": (100, 125)}     # hover 1P, Hz (E)
# the frame model's landing results with the joint picks on (duet/joints/full/*__c0__t30.json): the case that sets F_cap
# (one foot first, 30 deg) and the case that sets a_cap (a deceleration failure: the head tie, the pack strap); and the joint
# picks' own gain (duet/joints/STUDY.md: without them the frames fail at 19.7 and 17.2 cm)
CAL = {"scout": dict(F=("B4", 30.0, 37.0), a=(180.0, 20.0, 53.4), nopick=19.7, pick_g=1.36),
       "overseer": dict(F=("B1", 30.0, 30.9), a=(0.0, 0.0, 55.7), nopick=17.2, pick_g=1.26)}


# =========================================================================================================== springs
SPRING_JSON = os.path.join(ROOT, "duet/research/springs_candidates.json")
MATS = {
    "music_wire": dict(kind="coil", G=79300.0, rho=7.85, tau=800.0, buy=True,
                       src="ASTM A228 music wire: G 79.3 GPa (P, Lee Spring catalog); tau 800 MPa about 0.38 x the 2100 MPa "
                           "tensile of 1 mm wire, unpeened, about 1e5 cycles (E); LC 038C 05 M (d 0.97, OD 6.10, 5.93 active "
                           "coils) sizes to 11.0 N/mm here against 11.21 catalog"),
    "ti_beta_c": dict(kind="coil", G=38600.0, rho=4.82, tau=550.0, buy=False,
                      src="beta titanium spring wire (Ti-3Al-8V-6Cr-4Mo-4Zr): G about 38.6 GPa, 4.82 g/cm3 (P, maker data); "
                          "tau 550 MPa about 0.4 x its 1380 MPa tensile (E); custom wound"),
    "gfrp_coil": dict(kind="coil", G=9000.0, rho=2.0, tau=180.0, buy=False,
                      src="glass-epoxy coil (the composite car springs): G about 9 GPa with a +-45 layup, tau 180 MPa, 2.0 g/cm3 "
                          "(E); custom, none this small on sale"),
    "conical": dict(kind="coil", G=79300.0, rho=7.85, tau=800.0, factor=1.35, buy=True,
                    src="music wire conical (nests to one wire height): about 1.35 x a cylinder's grams for the rate (E)"),
    "wave": dict(kind="flexsteel", E=200000.0, sigma=900.0, rho=7.85, ff=1 / 9.0, buy=True,
                 src="flat-wire steel wave spring: sigma 900 MPa, beams in bending (1/9 of sigma^2/2E) (E)"),
    "carbon3": dict(kind="leaf", E=120000.0, d=3.0, sigma=700.0, gpm=0.011310, buy=True,
                    src="the 3.0 mm pultruded carbon rod (repo: E 120 GPa, strength 1000 MPa); 700 MPa, 0.58 % strain for "
                        "1e4 to 1e5 bends (E)"),
    "carbon2": dict(kind="leaf", E=120000.0, d=2.0, sigma=700.0, gpm=0.005027, buy=True, src="as carbon3, a 2.0 mm rod (E)"),
    "pctg_flex": dict(kind="flex", E=1722.0, t=2.0, sigma=25.0, rho=1.27, buy=True,
                      src="printed PCTG leaf at the 2.0 mm wall: E 1722 MPa (repo), 25 MPa for about 1e5 bends (printed PETG S-N, "
                          "J. Compos. Sci. 5(3):76: 30 MPa at 9.8e4 cycles, R 0.4, less a print margin) (E)"),
    "band": dict(kind="energy", e=400.0, hw=0.3, buy=True,
                 src="a natural rubber band in tension, stretched to 2 x (about 0.4 J/g for 1e4 stretches; latex ages and "
                     "creeps, E) on two printed hooks"),
}
RUBBER = {
    "honey": dict(e=None, z=None, src="TPU 95A honeycomb, the bumpers' own law and grams (duet/bumpers/print_v2, M)"),
    "tpu": dict(e=80.0, z=0.10, src="a solid TPU 95A spring, about 80 mJ/g, loss about 0.1 (E)"),
    "sorbo": dict(e=12.0, z=0.35, src="Sorbothane 50 duro: E about 0.6 MPa, 20 % strain, about 12 mJ/g, loss about 0.6 (E, "
                                       "Sorbothane data sheet)"),
}


def load_mats():
    """spring forms; the research worker's shortlist (duet/research/springs_candidates.json) adds or replaces any form"""
    m = copy.deepcopy(MATS)
    if os.path.exists(SPRING_JSON):
        try:
            J = json.load(open(SPRING_JSON))
            for c in (J.get("candidates") if isinstance(J, dict) else J) or []:
                key = c.get("id") or c.get("name")
                if key and c.get("kind") in ("coil", "leaf", "flex", "flexsteel", "energy"):
                    m[key] = dict(c, src=c.get("src", "duet/research/springs.md"))
        except Exception:                       # noqa: BLE001
            pass
    return m


def size_spring(mat, k, s, P=0.0):
    """the lightest spring of one form for a rate k (N/mm), a travel s (mm) to its stop and a preload P (N)"""
    if k <= 0 or s <= 0:
        return dict(g=0.0, what="none")
    F = P + k * s; dmax = P / k + s
    kind = mat["kind"]
    if kind == "coil":
        best = None
        for C in (4.5, 5, 6, 7, 8, 9, 10, 12, 14):
            Kw = (4 * C - 1) / (4 * C - 4) + 0.615 / C
            d = max(math.sqrt(8 * F * C * Kw / (math.pi * mat["tau"])), 0.15)
            na = mat["G"] * d / (8 * C ** 3 * k)
            if na < 2.0:
                continue
            D = C * d
            g = mat["rho"] * 1e-3 * (math.pi * d * d / 4) * math.pi * D * (na + 2) * mat.get("factor", 1.0)
            if best is None or g < best["g"]:
                best = dict(g=round(g, 3), what=f"d {d:.2f} D {D:.1f} n {na:.1f} free {(na + 2) * d + 1.15 * dmax:.0f} mm")
        return best or dict(g=float("inf"), what="no index fits")
    if kind == "leaf":
        E, d, sg = mat["E"], mat["d"], mat["sigma"]; I = math.pi * d ** 4 / 64; best = None
        for mode, cL, ck, clamp in (("cantilever", 1.5, 3.0, 0.45), ("centre-loaded span", 6.0, 48.0, 0.6)):
            L = math.sqrt(cL * E * d * dmax / sg); k1 = ck * E * I / L ** 3
            n = 1 if k1 >= k else math.ceil(k / k1 - 1e-9)
            if n == 1 and k1 > k:
                L = (ck * E * I / k) ** (1 / 3)
            g = n * (L * mat["gpm"] + clamp)
            if best is None or g < best["g"]:
                best = dict(g=round(g, 3), what=f"{n} x {d:g} mm carbon {mode} {L:.0f} mm")
        return best
    if kind in ("flex", "flexsteel"):
        if kind == "flex":
            E, t, sg = mat["E"], mat["t"], mat["sigma"]
            L = math.sqrt(3 * E * t * dmax / (2 * sg)); k1 = E * t ** 3 / (4 * L ** 3); w = k / k1
            return dict(g=round(mat["rho"] * 1e-3 * w * t * L + 0.3, 3), what=f"PCTG leaf 2.0 x {w:.0f} x {L:.0f} mm")
        U = (P + 0.5 * k * s) * s * 1e-3                                       # J
        e = mat["sigma"] ** 2 / (2 * mat["E"]) * mat["ff"] / mat["rho"]          # J/g
        return dict(g=round(U / e * 1.3 + 0.2, 3), what="steel wave spring")
    if kind == "energy":
        U = (P + 0.5 * k * s) * s
        return dict(g=round(U / mat["e"] + mat.get("hw", 0.3), 3), what=f"{U:.0f} mJ")
    raise KeyError(kind)


def lightest(k, s, P, mats):
    out = {key: size_spring(m, k, s, P) for key, m in mats.items()}
    best = min(out, key=lambda q: out[q]["g"])
    buy = min((q for q in out if mats[q].get("buy", True)), key=lambda q: out[q]["g"])
    return best, buy, out


# dampers: viscous (oil, air or elastomer, the lightest that reaches the damping ratio) or friction (an O-ring on the rod, a
# fraction of the strut's force at its stop); grams per strut, Scout (the Overseer x 2), E
def damper_g(kind, amt, drone):
    sc = 1.0 if drone == "scout" else 2.0
    if kind == "none":
        return 0.0, "none"
    if kind == "fric":
        return 0.25 * sc, "O-ring friction"
    opts = [(0.3 + 1.2 * amt, "elastomer collar", 0.35), (0.9, "air piston with an orifice", 0.4), (2.2, "oil micro shock", 1.0)]
    g, name, _ = min((o for o in opts if amt <= o[2]), key=lambda o: o[0])
    return g * sc, name


# =========================================================================================================== geometry
def _unit(v):
    v = np.asarray(v, float); n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


class Drone:
    """the joint-pick V2 frame, top and side bumpers off (another worker removes them), reduced for the field (mm, g)"""

    def __init__(self, drone, keep_top=False):
        self.key = drone; self.b = SM.base(drone)
        self.data = SM.load_data(drone); self.M = SM.model_of(self.data, drone)
        d, M = self.data, self.M; nn = d["node_names"]; self.nn = nn
        self.X = np.asarray(d["nodes"], float)
        self.mass_node = np.zeros(len(nn))
        for m in d["masses"]:
            self.mass_node[int(m["node"])] += m["mass_g"]
        self.bump = {int(s["i"]): (int(s["j"]), np.asarray(s["curve"], float)) for s in d["springs"] if s.get("role") == "bumper"}
        self.crown_of = {j: i for i, (j, _) in self.bump.items()}
        self.side = SM.side_nodes(d, drone)
        self.cage = [i for i in range(len(nn)) if i not in self.side]
        self.B = [nn.index(f"B{k}") for k in range(8)]
        self.Tn = [i for i in self.cage if nn[i][0] == "T" and nn[i][1:].isdigit()]
        self.top_bumper_g = 0.0
        drop = set()
        if not keep_top:                         # the top and side bumpers: off
            for i, (j, _) in self.bump.items():
                if i not in self.B:
                    self.top_bumper_g += self.mass_node[j]; self.mass_node[j] = 0.0; drop.add(j)
        self.contacts = [c for c in M.contact_nodes if c not in drop]
        self.cX = np.asarray([M.contact_X[M.contact_nodes.index(c)] for c in self.contacts], float)
        bodies = [(b["mass_g"], np.asarray(M.X[mb["master"]], float), np.asarray(mb["I"], float)) for b, mb in zip(d["rigid_bodies"], M.bodies)]
        pts = [(self.mass_node[i], self.X[i]) for i in range(len(nn)) if self.mass_node[i] > 0] + [(b[0], b[1]) for b in bodies]
        self.total = sum(p[0] for p in pts); self.cg = sum(p[0] * p[1] for p in pts) / self.total
        I = np.zeros((3, 3))
        for mi, x in pts:
            r = x - self.cg; I += mi * (r @ r * np.eye(3) - np.outer(r, r))
        for b in bodies:
            I += np.diag(b[2])
        self.I = I
        self.total_today = float(M.total_mass)
        asm = json.load(open(os.path.join(ROOT, SM.FRAMES[self.b][1])))
        self.props = [(np.asarray(p["centre"], float), _unit(p.get("axis", [0, 0, 1])), float(p["r_mm"]), float(p.get("half_t_mm", 4.0)))
                      for p in asm.get("props", [])]
        self.sec = d["sections"]

    def member_g(self, m):
        sec = self.sec[m["section"]]
        L = float(np.linalg.norm(self.X[int(m["i"])] - self.X[int(m["j"])]))
        return L * float(sec.get("g_per_mm", 0.0113)), L, float(sec.get("d_out", 3.0))

    def m_eff(self, p, n):
        r = np.asarray(p) - self.cg; n = _unit(n); rn = np.cross(r, n)
        return 1.0 / (1.0 / self.total + rn @ np.linalg.solve(self.I, rn))


def collar_g(dout):
    """one printed socket collar (E): 3.2 / 6.2 bore, 2 / 3 wall, 9 / 13.5 deep, PCTG"""
    return 1.27e-3 * math.pi / 4 * ((12.2 ** 2 - 6.2 ** 2) * 13.5 if dout >= 5 else (7.2 ** 2 - 3.2 ** 2) * 9.0)


# =========================================================================================================== layouts
SETS = {"8": [0, 1, 2, 3, 4, 5, 6, 7], "6": [0, 1, 2, 4, 5, 6], "4": [0, 2, 4, 6], "4d": [1, 3, 5, 7]}


def body_of(D, pts):
    """mass (g), CG, inertia (g mm2) of point masses [(g, xyz)]"""
    m = sum(p[0] for p in pts); cg = sum(p[0] * np.asarray(p[1], float) for p in pts) / max(m, 1e-9)
    I = np.eye(3) * m * 25.0
    for mi, x in pts:
        r = np.asarray(x, float) - cg; I += mi * (r @ r * np.eye(3) - np.outer(r, r))
    return (m, cg, I)


def crossing(D, S):
    return [k for k, m in enumerate(D.data["members"]) if (int(m["i"]) in S) != (int(m["j"]) in S)]


def removed(D, ks):
    g = 0.0
    for k in ks:
        gm, L, dout = D.member_g(D.data["members"][k]); g += gm + 2 * collar_g(dout)
    return g


def contacts_of(D, owner, hard_nodes=(), bumper="today"):
    """contacts: each bumper crown or bare node, on the body that owns its node; bumper 'today' | 'light' | 'none' on the
    floating ones (a hard pad where none)"""
    out = []
    for q, c in enumerate(D.contacts):
        base = D.crown_of.get(c, c)
        b = owner.get(base, 0)
        if base in D.bump and not (b and bumper == "none"):
            out.append(dict(b=b, p=D.cX[q], law=("bump", D.bump[base][1]), scale=0.6 if (b and bumper == "light") else 1.0,
                            name=D.nn[c]))
        else:
            p = D.cX[q] if base not in D.bump else D.X[base] + (D.cX[q] - D.X[base]) * 0.25
            out.append(dict(b=b, p=p, law=("hard", None), scale=1.0, name=D.nn[base]))
    return out


def bottom_layout(D, lay, n="8", bumper="none", cant=0.0, mr=1.0, law="spring"):
    """the bottom section: what meets the ground in a landing (the bottom ring's nodes and feet).
    lay: 'leg' (each foot on a telescopic stroke), 'link' (each foot on a trailing link, the coil at mid arm), 'rocker' (each
    foot on a pushrod to a rocker and an inboard coil, rising rate), 'strut' (the ring floats on corner coilovers, ball ends,
    canted), 'fourbar' (the ring on parallel links, level, coils), 'skid' (two side skids on carbon cross-tube leaves, the nose
    and tail feet on legs), 'inline' (every rod from the ring slides in a sleeve on a coil: the sprung cage), 'hinge' (the ring
    hinged at the front, coils at the rear: a baseline), 'coil' (the ring on bare coils: a baseline)"""
    nn, X = D.nn, D.X
    sc = 1.0 if D.b == "scout" else 1.8
    end = 0.5 * sc                                                   # one printed ball end or pivot (E)
    pick = [D.B[q] for q in SETS[n]]
    struts, bodies, owner = [], [None], {}
    rem = 0.0; notes = []
    crown = {i: D.bump[i][0] for i in D.B}
    def foot_mass(i):
        return D.mass_node[crown[i]] * {"today": 1.0, "light": 0.6, "none": 0.25}[bumper]
    if lay in ("leg", "link", "rocker"):
        L_arm = 30.0 * sc
        for i in pick:
            cp = D.cX[D.contacts.index(crown[i])]
            mfoot = foot_mass(i) + (0.0113 * L_arm if lay == "link" else 0.0)
            bodies.append(body_of(D, [(mfoot, cp)])); b = len(bodies) - 1; owner[i] = b
            if lay == "leg":
                struts.append(dict(b=b, ap=cp, ar=cp + [0, 0, 30.0], e=[0, 0, 1.0], kind="spring", lat=200.0, slat=1.0, mr=1.0,
                                   hw=(0.42 + 0.2 + 0.0113 * 40) * sc, name=f"leg {nn[i]}"))
            else:
                r = _unit([cp[0] - D.cg[0], cp[1] - D.cg[1], 0]); t = _unit(np.cross([0, 0, 1.0], r))
                piv = cp - L_arm * r                                  # the pivot inboard: a trailing (radial) link
                for sg in (1, -1):
                    struts.append(dict(b=b, ap=piv + sg * 8 * t, ar=piv + sg * 8 * t + [0, 0, 1.0], e=[0, 0, 1.0], kind="pin",
                                       hw=0.35 * sc, name=f"pivot {nn[i]}"))
                m_ = 0.5 if lay == "link" else mr
                struts.append(dict(b=b, ap=cp - 0.5 * L_arm * r, ar=cp - 0.5 * L_arm * r + [0, 0, 30.0], e=[0, 0, 1.0],
                                   kind="spring", lat=0.0, slat=None, mr=m_, prog=(lay == "rocker"),
                                   hw=(0.4 + (1.2 + 0.34 + 0.9 if lay == "rocker" else 0.0)) * sc, name=f"{lay} coil {nn[i]}"))
        notes.append(f"{len(pick)} feet each on its own {lay}")
    else:
        S = set(D.B) | {crown[i] for i in D.B}
        if D.b == "overseer":
            for nm in ("CML", "CMR", "CMB", "NA"):
                pass                                                 # they stay rigid (the low side nodes are side section)
        bodies.append(body_of(D, [(D.mass_node[i], X[i]) for i in D.B] + [(foot_mass(i), D.cX[D.contacts.index(crown[i])]) for i in D.B]))
        for i in D.B:
            owner[i] = 1
        cr = crossing(D, set(D.B))
        L0 = 50.0 * sc
        if lay == "inline":
            for k in cr:
                m = D.data["members"][k]; fi = int(m["i"]) if int(m["i"]) in D.B else int(m["j"]); ri = int(m["j"]) if fi == int(m["i"]) else int(m["i"])
                struts.append(dict(b=1, ap=X[fi], ar=X[ri], e=_unit(X[ri] - X[fi]), kind="spring", lat=1.0, slat=2.0, mr=1.0,
                                   hw=(0.025 * 25 + 0.4) * sc, name=f"sleeve {m['name']}"))
            notes.append(f"{len(cr)} rods from the ring each slide in a sleeve on a coil")
        else:
            rem = removed(D, cr); notes.append(f"{len(cr)} rods from the ring and their collars off ({rem:.1f} g, E)")
            if lay in ("strut", "coil", "fourbar"):
                for i in pick:
                    r = _unit([X[i][0] - D.cg[0], X[i][1] - D.cg[1], 0]); ct = math.radians(cant if lay == "strut" else 0.0)
                    ax = _unit(math.cos(ct) * np.array([0, 0, 1.0]) - math.sin(ct) * r)
                    struts.append(dict(b=1, ap=X[i], ar=X[i] + L0 * ax, e=ax, kind="spring",
                                       lat=(0.5 if lay == "strut" else None), slat=3.0, mr=1.0,
                                       hw=(2 * end + L0 * 0.0113 + 0.6 * L0 * 0.0251) if lay == "strut" else 0.4 * sc,
                                       name=f"{lay} {nn[i]}"))
                if lay == "fourbar":
                    for i in (D.B[0], D.B[2], D.B[4], D.B[6]):
                        r = _unit([X[i][0] - D.cg[0], X[i][1] - D.cg[1], 0]); t = _unit(np.cross([0, 0, 1.0], r))
                        for dz in (0.0, 25.0):
                            p = X[i] + [0, 0, dz]
                            struts.append(dict(b=1, ap=p, ar=p - 60 * r, e=-r, kind="link", lat=0.0, hw=2 * end + 60 * 0.0113, name="link"))
                        struts.append(dict(b=1, ap=X[i], ar=X[i] + 60 * t, e=t, kind="link", lat=0.0, hw=2 * end + 60 * 0.0113, name="toe link"))
            elif lay == "hinge":
                for i in (D.B[0], D.B[6]):
                    struts.append(dict(b=1, ap=X[i], ar=X[i] + [0, 0, 1.0], e=[0, 0, 1.0], kind="pin", hw=2 * end, name=f"hinge {nn[i]}"))
                for i in (D.B[2], D.B[4]):
                    struts.append(dict(b=1, ap=X[i], ar=X[i] + [0, 0, L0], e=[0, 0, 1.0], kind="spring", lat=None, slat=4.0, mr=1.0,
                                       hw=0.4 * sc, name=f"coil {nn[i]}"))
            elif lay == "skid":
                # two skids (B0 B1 B2 | B4 B5 B6), each on a front and a rear carbon cross-tube leaf; B3 and B7 on legs
                bodies = [None]; owner = {}
                for grp in ((0, 1, 2), (4, 5, 6)):
                    ids = [D.B[q] for q in grp]
                    bodies.append(body_of(D, [(D.mass_node[i], X[i]) for i in ids] + [(foot_mass(i), D.cX[D.contacts.index(crown[i])]) for i in ids]
                                          + [(0.0113 * float(np.linalg.norm(X[ids[0]] - X[ids[2]])), 0.5 * (X[ids[0]] + X[ids[2]]))]))
                    b = len(bodies) - 1
                    for i in ids:
                        owner[i] = b
                    for i in (ids[0], ids[2]):
                        struts.append(dict(b=b, ap=X[i], ar=X[i] + [0, 0, L0], e=[0, 0, 1.0], kind="spring", lat=1.0, slat=4.0, mr=1.0,
                                           hw=0.6 * sc, leaf_only=True, name=f"cross tube {nn[i]}"))
                for i in (D.B[3], D.B[7]):
                    cp = D.cX[D.contacts.index(crown[i])]
                    bodies.append(body_of(D, [(foot_mass(i) + D.mass_node[i], cp)])); b = len(bodies) - 1; owner[i] = b
                    struts.append(dict(b=b, ap=cp, ar=cp + [0, 0, 30.0], e=[0, 0, 1.0], kind="spring", lat=200.0, slat=1.0, mr=1.0,
                                       hw=(0.42 + 0.2 + 0.0113 * 40) * sc, name=f"leg {nn[i]}"))
            else:
                raise KeyError(lay)
    for s in struts:
        s["law"] = law if s["kind"] == "spring" else None
    contacts = contacts_of(D, owner, bumper=bumper)
    return dict(section="bottom", lay=lay, kw=dict(n=n, bumper=bumper, cant=cant, mr=mr, law=law), bodies=bodies, struts=struts,
                contacts=contacts, removed_g=rem, owner={D.nn[k]: v for k, v in owner.items()}, notes=notes,
                bumper_dg=_bumper_dg(D, pick if lay in ("leg", "link", "rocker") else D.B, bumper))


def _bumper_dg(D, kept, bumper):
    """grams of the bottom feet against today: feet taken off, lightened or replaced by a hard pad (25 %)"""
    g = 0.0
    for i in D.B:
        m = D.mass_node[D.bump[i][0]]
        if i not in kept:
            g -= 0.75 * m                                     # a bare node keeps a hard pad
        else:
            g -= {"today": 0.0, "light": 0.4, "none": 0.75}[bumper] * m
    return g


def side_layout(D, lay, side, n=2, law="spring", proud=None, split=0.3):
    """one side section (nose +x, tail -x, left +y): the cage's own side, standing proud of the top ring by its travel + 3 mm
    so it meets a wall first, floating on n springs to the rigid part. split: the section's lower edge as a fraction of the
    side's height above the bottom ring (the corner below it stays with the bottom section).
    lay: 'coil' (bare coils, guided), 'strut' (coilovers, ball ends), 'bow' (the side rods bowed out: each rod is a carbon leaf),
    'link' (the section on two trailing links)"""
    nn, X = D.nn, D.X
    sc = 1.0 if D.b == "scout" else 1.8
    dvec = {"nose": np.array([1.0, 0, 0]), "tail": np.array([-1.0, 0, 0]), "left": np.array([0, 1.0, 0])}[side]
    zt = float(np.mean([X[i][2] for i in D.Tn])); zb = float(np.mean([X[i][2] for i in D.B]))
    ext = max(float(D.cX[q] @ dvec) for q in range(len(D.contacts)))
    width = 2 * max(abs(float(X[i] @ np.cross([0, 0, 1.0], dvec))) for i in D.Tn) * 0.7
    z0 = zb + split * (zt - zb); z1 = zt - 0.1 * (zt - zb)
    t = np.cross([0, 0, 1.0], dvec)
    out = ext + (proud if proud is not None else 0.0)
    corners = [out * dvec + sgn * 0.5 * width * t + [0, 0, z] for z in (z0, z1) for sgn in (1, -1)]
    L_rod = (z1 - z0); g_rods = 3 * L_rod * 0.0113 * 1.0 + 2 * width * 0.0113 + 4 * 1.0 * sc
    pts = [(g_rods / 4, c) for c in corners]
    bodies = [None, body_of(D, pts)]
    struts = []
    n_att = [corners[0], corners[1], corners[2], corners[3]][: (4 if n == 4 else 2)] if n != 2 else [0.5 * (corners[0] + corners[1]), 0.5 * (corners[2] + corners[3])]
    for p in n_att:
        if lay in ("coil", "strut"):
            struts.append(dict(b=1, ap=p, ar=p - 40.0 * sc * dvec, e=-dvec, kind="spring", lat=(0.5 if lay == "strut" else None), slat=3.0,
                               mr=1.0, hw=(2 * 0.5 * sc + 40 * sc * 0.0113 + 24 * sc * 0.0251) if lay == "strut" else 0.4 * sc, name="side spring"))
        elif lay == "bow":
            struts.append(dict(b=1, ap=p, ar=p - 40.0 * sc * dvec, e=-dvec, kind="spring", lat=1.0, slat=3.0, mr=1.0, hw=0.3 * sc,
                               leaf_only=True, name="bow rod"))
        elif lay == "link":
            for sg in (1, -1):
                q = p + sg * 10 * np.array([0, 0, 1.0])
                struts.append(dict(b=1, ap=q, ar=q - 30.0 * sc * t, e=-t, kind="link", lat=0.0, hw=2 * 0.5 * sc + 30 * sc * 0.0113, name="side link"))
            struts.append(dict(b=1, ap=p, ar=p - 40.0 * sc * dvec, e=-dvec, kind="spring", lat=0.0, slat=None, mr=1.0, hw=0.4 * sc, name="side coil"))
    for s in struts:
        s["law"] = law if s["kind"] == "spring" else None
    # contacts: the section's four corners (hard), the rest of the drone as it is (rigid part, bottom feet on the rigid part)
    contacts = [dict(b=1, p=c, law=("hard", None), scale=1.0, name=f"{side} corner {q}") for q, c in enumerate(corners)]
    contacts += contacts_of(D, {}, bumper="today")
    return dict(section="side", lay=lay, kw=dict(side=side, n=n, law=law, split=split), bodies=bodies, struts=struts,
                contacts=contacts, removed_g=3 * L_rod * 0.0113, owner={}, notes=[f"{side} section {width:.0f} wide, {L_rod:.0f} tall"],
                bumper_dg=0.0, dvec=dvec.tolist(), corners=[c.tolist() for c in corners], ext=ext, z0=z0)


# =========================================================================================================== solver
HARD = np.array([[0.3, 30.0], [1.0, 2500.0]])


def _curve_tab(cv, scale=1.0):
    x = np.asarray(cv[:, 0], float) * 1e-3; f = np.asarray(cv[:, 1], float) * scale
    sl = np.minimum(np.diff(f) / np.maximum(np.diff(x), 1e-9), SLOPE_CAP)
    f = np.concatenate([[f[0]], f[0] + np.cumsum(sl * np.diff(x))])
    return np.r_[0.0, x], np.r_[0.0, f], float(sl[-1])


def rot_tilt(tilt_deg, az_deg):
    t = math.radians(tilt_deg); a = math.radians(az_deg)
    if t == 0:
        return np.eye(3)
    ax = np.array([math.sin(a), -math.cos(a), 0.0])
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _honey_norm(D):
    """the bottom foot's law, normalised to its travel and its force at 80 % travel (the rubber strut's shape)"""
    cv = D.bump[D.B[0]][1]; x = cv[:, 0] / cv[-1, 0]; f = cv[:, 1] / np.interp(0.8, x, cv[:, 1])
    return np.r_[0.0, x], np.r_[0.0, f]


def simulate(D, L, P, cases, t_end=None):
    """every (parameter set, case) at once. P: dicts with k (N/mm), s (mm), pre (x k s), dk ('none'|'visc'|'fric'), da
    (damping ratio, or the friction fraction of the force at the stop); for a rubber law: F0 (N, its force at 80 % travel),
    s. Cases: dicts with R (body to world), n (the obstacle's normal), v (m/s), grav"""
    nq, nc = len(P), len(cases); N = nq * nc
    qi = np.repeat(np.arange(nq), nc); ci = np.tile(np.arange(nc), nq)
    bods = L["bodies"]
    mfl = sum(b[0] for b in bods[1:]); m0 = D.total - mfl
    cg0 = (D.cg * D.total - sum(b[0] * np.asarray(b[1]) for b in bods[1:])) / m0
    I0 = D.I.copy()
    for (mf, cgf, If) in bods[1:]:
        r = np.asarray(cgf) - D.cg; I0 -= If + mf * (r @ r * np.eye(3) - np.outer(r, r))
    r = cg0 - D.cg; I0 -= m0 * (r @ r * np.eye(3) - np.outer(r, r))
    allb = [(m0, cg0, I0)] + [(b[0], np.asarray(b[1], float), np.asarray(b[2], float)) for b in bods[1:]]
    K = len(allb)
    mk = np.array([b[0] for b in allb]) * 1e-3; cgk = np.array([b[1] for b in allb]) * 1e-3
    Ik = np.array([b[2] for b in allb]) * 1e-9
    for k in range(K):
        w_, V_ = np.linalg.eigh(Ik[k]); Ik[k] = V_ @ np.diag(np.maximum(w_, mk[k] * 2.5e-5)) @ V_.T
    R = np.array([c["R"] for c in cases])[ci]
    Iinv = np.linalg.inv(np.einsum("nij,kjl,nml->nkim", R, Ik, R))
    S = L["struts"]; U = len(S)
    sb = np.array([s["b"] for s in S], int).reshape(-1)
    ap = np.array([s["ap"] for s in S], float).reshape(-1, 3) * 1e-3; ar = np.array([s["ar"] for s in S], float).reshape(-1, 3) * 1e-3
    eb = np.array([_unit(s["e"]) for s in S], float).reshape(-1, 3)
    rp = np.einsum("nij,uj->nui", R, ap - cgk[sb]); rr = np.einsum("nij,uj->nui", R, ap * 0 + ar - cgk[0])
    ew = np.einsum("nij,uj->nui", R, eb)
    kind = np.array([s["kind"] for s in S]) if U else np.zeros(0, str)
    spring = np.array([s["kind"] == "spring" for s in S], bool)
    rub = np.array([str(s.get("law")) in ("honey",) for s in S], bool)
    k_ax = np.zeros((N, U)); s_ax = np.full((N, U), 1.0); pre = np.zeros((N, U)); cdamp = np.zeros((N, U)); fric = np.zeros((N, U))
    k_lat = np.zeros((N, U)); s_lat = np.full((N, U), 1e3); k2 = np.zeros((N, U)); sprog = np.full((N, U), 1e3); F0 = np.zeros((N, U))
    Mtot = D.total * 1e-3
    n_spr = max(1, int(spring.sum()))
    arr = lambda key, dflt=0.0: np.array([p.get(key, dflt) for p in P], float)[qi]       # noqa: E731
    for u, s in enumerate(S):
        if s["kind"] == "link":
            k_ax[:, u] = K_LINK; s_ax[:, u] = S_LINK; k_lat[:, u] = 0.0; continue
        if s["kind"] == "pin":
            k_ax[:, u] = K_PIN; s_ax[:, u] = 1e3; k_lat[:, u] = K_PIN; continue
        mr = s.get("mr", 1.0)
        kk = arr("k") * 1e3; ss = arr("s") * 1e-3
        k_ax[:, u] = kk * mr * mr; s_ax[:, u] = ss / mr
        pre[:, u] = arr("pre") * kk * ss * mr
        F0[:, u] = arr("F0") * mr
        dk = np.array([p.get("dk", "none") for p in P])[qi]; da = arr("da")
        z = np.where(dk == "visc", da, 0.03)
        if s.get("law") == "tpu":
            z = np.maximum(z, RUBBER["tpu"]["z"])
        if s.get("law") == "sorbo":
            z = np.maximum(z, RUBBER["sorbo"]["z"])
        kref = np.where(k_ax[:, u] > 0, k_ax[:, u], np.maximum(F0[:, u] / np.maximum(0.8 * s_ax[:, u], 1e-6), 1.0))
        cdamp[:, u] = 2 * z * np.sqrt(kref * Mtot / n_spr)
        fric[:, u] = np.where(dk == "fric", da, 0.0) * (k_ax[:, u] * s_ax[:, u] + pre[:, u])
        if s.get("prog"):
            k2[:, u] = k_ax[:, u]; sprog[:, u] = 0.5 * s_ax[:, u]
        if s.get("lat") is None:
            k_lat[:, u] = 0.5 * kref; s_lat[:, u] = (s.get("slat") or 4.0) * 1e-3
        else:
            k_lat[:, u] = s["lat"] * 1e3; s_lat[:, u] = (s.get("slat") or 1e3) * 1e-3
    hx, hf = _honey_norm(D)
    rot_lock = 2.0e4 if L["lay"] == "fourbar" else 0.0
    C = L["contacts"]; nC = len(C)
    cb = np.array([c["b"] for c in C], int); pc = np.array([c["p"] for c in C], float) * 1e-3
    rc = np.einsum("nij,cj->nci", R, pc - cgk[cb]); Pw = np.einsum("nij,cj->nci", R, pc)
    laws = [_curve_tab(c["law"][1], c.get("scale", 1.0)) if c["law"][0] == "bump" else _curve_tab(HARD) for c in C]
    nobs = np.array([c["n"] for c in cases], float)[ci]
    h0 = np.min(np.einsum("nci,ni->nc", Pw, nobs), 1)
    v0 = np.array([c["v"] for c in cases], float)[ci]
    gvec = np.where(np.array([c.get("grav", True) for c in cases])[ci][:, None], np.array([0, 0, -G0]), 0.0)
    spd = -np.einsum("ni,ni->n", v0, nobs)
    x = np.zeros((N, K, 3)); v = np.repeat(v0[:, None], K, 1).copy(); th = np.zeros((N, K, 3)); w = np.zeros((N, K, 3))
    mmin = mk[1:].min() if K > 1 else mk[0]
    om = math.sqrt(max(K_STOP, SLOPE_CAP, K_PIN, K_LINK, float(k_lat.max()) if U else 0.0) / mmin)
    dt = min(2.0e-5, 0.5 / om)
    t_end = t_end or (0.11 if D.b == "scout" else 0.15)
    nst = int(t_end / dt)
    Fr = np.zeros((N, max(U, 1))); Fc = np.zeros(N); amax = np.zeros(N); cmx = np.zeros((N, max(U, 1))); hard = np.zeros(N, bool)
    vn_max = np.full(N, -1e9); depth = np.zeros(N); pose = np.zeros((N, max(K - 1, 1), 6)); contacted = np.zeros(N, bool)
    xm = np.zeros((N, nC)); Fm = np.zeros((N, nC)); sxm = np.zeros((N, max(U, 1))); sFm = np.zeros((N, max(U, 1)))
    onehot = np.zeros((U, K)); onehot[np.arange(U), sb] = 1.0
    ch = np.zeros((nC, K)); ch[np.arange(nC), cb] = 1.0
    rig = cb == 0
    is_link = kind == "link"; is_pin = kind == "pin"
    for step in range(nst):
        if U:
            xp = x[:, sb] + np.cross(th[:, sb], rp); vp = v[:, sb] + np.cross(w[:, sb], rp)
            xr = x[:, :1] + np.cross(th[:, :1], rr); vr = v[:, :1] + np.cross(w[:, :1], rr)
            dd = xp - xr; dv = vp - vr
            c = np.einsum("nui,nui->nu", dd, ew); cd = np.einsum("nui,nui->nu", dv, ew)
            dl = dd - c[..., None] * ew; dlv = dv - cd[..., None] * ew
            Fa = np.minimum(K_TOP * c, pre + k_ax * c) + K_STOP * np.maximum(c - s_ax, 0.0) + k2 * np.maximum(c - sprog, 0.0)
            if rub.any():                                          # a rubber honeycomb strut: the bumpers' law, give-back 50 %
                xr_ = np.maximum(c, 0.0) / np.maximum(s_ax, 1e-9)
                Fl_ = F0 * np.interp(np.minimum(xr_, hx[-1]), hx, hf) + K_STOP * np.maximum(c - s_ax, 0.0)
                load = c >= sxm
                sxm = np.maximum(sxm, c); sFm = np.where(load, Fl_, sFm)
                Fu = sFm * np.clip((c - 0.5 * sxm) / np.maximum(0.5 * sxm, 1e-12), 0.0, 1.0)
                Fh = np.where(c > 0, np.where(load, Fl_, np.minimum(Fl_, Fu)), K_TOP * c)
                Fa = np.where(rub[None], Fh, Fa)
            Fa = np.where(is_link[None], k_ax * c + K_STOP * (np.maximum(c - s_ax, 0) + np.minimum(c + s_ax, 0)), Fa)
            Fa = np.where(is_pin[None], K_PIN * c, Fa)
            Fa = Fa + cdamp * cd + fric * np.tanh(cd / 0.02)
            nl = np.linalg.norm(dl, axis=2)
            Fl = (k_lat + K_STOP * np.maximum(nl - s_lat, 0.0) / np.maximum(nl, 1e-12))[..., None] * dl \
                + (0.05 * np.sqrt(np.maximum(k_lat, 1.0) * Mtot / n_spr))[..., None] * dlv
            fp = -(Fa[..., None] * ew) - Fl
        xc = x[:, cb] + np.cross(th[:, cb], rc); vc = v[:, cb] + np.cross(w[:, cb], rc)
        pen = h0[:, None] - np.einsum("nci,ni->nc", Pw + xc, nobs)
        fn = np.zeros((N, nC))
        for q, (lx, lf, sl) in enumerate(laws):
            p_ = np.maximum(pen[:, q], 0.0)
            Fl_ = np.where(p_ > lx[-1], lf[-1] + (p_ - lx[-1]) * sl, np.interp(p_, lx, lf))
            load = p_ >= xm[:, q]
            xm[:, q] = np.maximum(xm[:, q], p_); Fm[:, q] = np.where(load, Fl_, Fm[:, q])
            Fu = Fm[:, q] * np.clip((p_ - 0.5 * xm[:, q]) / np.maximum(0.5 * xm[:, q], 1e-12), 0.0, 1.0)
            fn[:, q] = np.where(pen[:, q] > 0, np.where(load, Fl_, np.minimum(Fl_, Fu)), 0.0)
        vcn = np.einsum("nci,ni->nc", vc, nobs); vt = vc - vcn[..., None] * nobs[:, None]
        vtn = np.linalg.norm(vt, axis=2)
        fc = fn[..., None] * nobs[:, None] - 0.6 * fn[..., None] * vt / np.maximum(vtn, 0.01)[..., None]
        Fb = np.einsum("nci,ck->nki", fc, ch); Tb = np.einsum("nci,ck->nki", np.cross(rc, fc), ch)
        if U:
            Fb += np.einsum("nui,uk->nki", fp, onehot); Fb[:, 0] -= fp.sum(1)
            Tb += np.einsum("nui,uk->nki", np.cross(rp, fp), onehot); Tb[:, 0] -= np.cross(rr, fp).sum(1)
        if rot_lock and K > 1:
            tq = -rot_lock * (th[:, 1:] - th[:, :1]) - 0.1 * math.sqrt(rot_lock * 1e-3) * (w[:, 1:] - w[:, :1])
            Tb[:, 1:] += tq; Tb[:, 0] -= tq.sum(1)
        a = Fb / mk[None, :, None] + gvec[:, None]
        al = np.einsum("nkij,nkj->nki", Iinv, Tb)
        v += a * dt; w += al * dt; x += v * dt; th += w * dt
        if U:
            Fr = np.maximum(Fr, np.linalg.norm(fp, axis=2)); cmx = np.maximum(cmx, c)
            hard |= np.any(((c > s_ax + 2e-4) & spring[None]) | (nl > s_lat + 2e-4), 1)
            if K > 1:
                ratio = np.max(np.where(spring[None], c / np.maximum(s_ax, 1e-9), 0.0), 1)
                deeper = ratio > depth
                if deeper.any():
                    depth = np.maximum(depth, ratio)
                    rel = x[:, 1:] - x[:, :1] - np.cross(th[:, :1], np.einsum("nij,kj->nki", R, cgk[1:] - cgk[0]))
                    pose[deeper] = np.concatenate([rel, th[:, 1:] - th[:, :1]], 2)[deeper]
        if rig.any():
            Fc = np.maximum(Fc, np.max(np.linalg.norm(fc[:, rig], axis=2), 1))
        amax = np.maximum(amax, np.linalg.norm(a[:, 0] - gvec, axis=1) / G0)
        contacted |= np.any(pen > 0, 1)
        vn = np.einsum("ni,ni->n", np.einsum("k,nki->ni", mk, v) / mk.sum(), nobs)
        vn_max = np.where(contacted, np.maximum(vn_max, vn), vn_max)
    return dict(qi=qi, ci=ci, F=np.maximum(Fr.max(1), Fc), a=amax, cmax=cmx, hard=hard,
                e=np.maximum(vn_max, 0.0) / np.maximum(spd, 1e-6), pose=pose, depth=depth, dt=dt, steps=nst)


# =========================================================================================================== cases
def landing_cases(h_cm):
    v = math.sqrt(2 * G0 * h_cm / 100); out = []
    for t, azs in ((30, (0, 30, 60, 90, 120, 150, 180)), (15, (0, 90)), (0, (0,))):
        for az in azs:
            out.append(dict(name=f"drop {h_cm:g} cm tilt{t} az{az}", R=rot_tilt(t, az), n=np.array([0, 0, 1.0]),
                            v=np.array([0, 0, -v]), grav=True, h=h_cm, kind="land"))
    return out


def drift_cases():
    v = math.sqrt(2 * G0 * H_T / 100)
    return [dict(name=f"drift {DRIFT} m/s az{az}", R=rot_tilt(15, az), n=np.array([0, 0, 1.0]),
                 v=np.array([DRIFT * math.cos(math.radians(az)), DRIFT * math.sin(math.radians(az)), -v]), grav=True, h=H_T, kind="land")
            for az in (0, 90, 180)]


def side_cases(side, speeds=(0.75, 1.5, 2.25, 3.0)):
    d = {"nose": np.array([1.0, 0, 0]), "tail": np.array([-1.0, 0, 0]), "left": np.array([0, 1.0, 0])}[side]
    out = []
    for vv in speeds:
        for lab, dd in (("level", d), ("low 30", _unit(d - 0.577 * np.array([0, 0, 1.0]))), ("oblique 30", _unit(d + 0.577 * np.cross([0, 0, 1.0], d)))):
            out.append(dict(name=f"{side} {lab} {vv} m/s", R=np.eye(3), n=-dd, v=vv * dd, grav=False, h=vv, kind="side"))
    return out


# =========================================================================================================== calibration
def calibrate(D, log=print):
    """F_cap (N), a_cap (g) of the rigid part, and the force with no joint picks: today's feet, all on the rigid part"""
    L = dict(lay="rigid", bodies=[None], struts=[], contacts=contacts_of(D, {}, bumper="today"))
    foot, tilt, hF = CAL[D.b]["F"]; X = D.X[D.nn.index(foot)]
    az = math.degrees(math.atan2(X[1] - D.cg[1], X[0] - D.cg[0])) % 360
    azA, tiltA, hA = CAL[D.b]["a"]
    mk = lambda t_, a_, h_: dict(R=rot_tilt(t_, a_), n=np.array([0, 0, 1.0]), v=np.array([0, 0, -math.sqrt(2 * G0 * h_ / 100)]), grav=True)  # noqa: E731
    r = simulate(D, L, [dict(k=0.0, s=1.0)], [mk(tilt, az, hF), mk(tiltA, azA, hA), mk(tilt, az, CAL[D.b]["nopick"])])
    cal = dict(F_cap=float(r["F"][0]), a_cap=float(r["a"][1]), F_nopick=float(r["F"][2]), foot=foot, az=round(az, 1))
    log(f"{D.key}: F_cap {cal['F_cap']:.0f} N (one foot {foot} tilt {tilt:g} at {hF} cm), a_cap {cal['a_cap']:.1f} g "
        f"(tilt {tiltA:g} az {azA:g} at {hA} cm), no joint pick {cal['F_nopick']:.0f} N")
    return cal


def baseline(D, cal, log=print):
    """today's design scored the same way: the feet on the rigid part (with and without the top and side bumpers)"""
    out = {}
    for tag, keep in (("today, all bumpers", True), ("today, top and side bumpers off", False)):
        DD = Drone(D.key, keep_top=keep)
        L = dict(lay="rigid", bodies=[None], struts=[], contacts=contacts_of(DD, {}, bumper="today"))
        cs = [c for h in (20, 30, 45, 70) for c in landing_cases(h)] + drift_cases()
        sides = {s: side_cases(s) for s in ("nose", "tail", "left")}
        allc = cs + [c for s in sides.values() for c in s]
        r = simulate(DD, L, [dict(k=0.0, s=1.0)], allc)
        u = np.maximum(r["F"] / cal["F_cap"], r["a"] / cal["a_cap"])
        res = score(cs, u[:len(cs)], r["hard"][:len(cs)], r["e"][:len(cs)])
        off = len(cs)
        for s, sc_ in sides.items():
            res[f"v_{s}"] = safe_speed(sc_, u[off:off + len(sc_)], r["hard"][off:off + len(sc_)]); off += len(sc_)
        res["v_side"] = min(res[f"v_{s}"] for s in sides)
        res["grams"] = round(DD.total, 1); out[tag] = res
        log(f"{D.key} {tag}: {DD.total:.0f} g, safe drop {res['h_safe']} cm, side {res['v_side']} m/s, e {res['e30']}")
    return out


def _safe(hs, us):
    hs = np.asarray(hs, float); us = np.maximum(np.asarray(us, float), 1e-6)
    if us[0] >= 1.0:
        return float(hs[0] / us[0] ** 2)
    for q in range(1, len(hs)):
        if us[q] >= 1.0:
            a, b = math.log(us[q - 1]), math.log(us[q]); t = -a / (b - a) if b != a else 1.0
            return float(math.exp(math.log(hs[q - 1]) + t * (math.log(hs[q]) - math.log(hs[q - 1]))))
    return float(hs[-1] / us[-1] ** 2)


def score(cs, u, hard, e):
    """landing: safe drop (cm, the worst case over tilts and azimuths), u at 30 cm, rebound e (flat 30 cm)"""
    hs = sorted({c["h"] for c in cs if c["kind"] == "land" and "drift" not in c["name"]})
    uh = []
    for h in hs:
        ix = [i for i, c in enumerate(cs) if c["h"] == h and c["kind"] == "land"]
        uh.append(max(max(u[i], 1.01) if hard[i] else u[i] for i in ix))
    i30 = [i for i, c in enumerate(cs) if c["h"] == H_T]
    flat = next(i for i in i30 if "tilt0" in cs[i]["name"])
    wi = max(i30, key=lambda i: u[i])
    return dict(h_safe=round(_safe(hs, uh), 1), u30=round(float(max(u[i] for i in i30)), 3), hard30=bool(any(hard[i] for i in i30)),
                worst=cs[wi]["name"], e30=round(float(e[flat]), 3), bounce_cm=round(float(e[flat]) ** 2 * H_T, 1))


def safe_speed(cs, u, hard):
    vs = sorted({c["h"] for c in cs})
    uv = [max(max(u[i], 1.01) if hard[i] else u[i] for i, c in enumerate(cs) if c["h"] == v) for v in vs]
    return round(math.sqrt(_safe([v * v for v in vs], uv)), 2)


# =========================================================================================================== the field
def grid(D, L, coarse=True):
    """parameter sets: rate from the energy each spring stores (a 30 cm drop's energy, or a 1.5 m/s side hit's, on the
    effective mass at the first contact, shared by one or two springs, at 80 % of the travel) x a multiplier; travel; preload;
    damper. A rubber law instead takes its force level"""
    side = L["section"] == "side"
    if side:
        dv = np.asarray(L["dvec"]); p = np.asarray(L["corners"][0]); me = D.m_eff(p, -dv) * 1e-3; E = 0.5 * me * V_SIDE ** 2 * 1e3
    else:
        foot = CAL[D.b]["F"][0]; me = D.m_eff(D.cX[D.contacts.index(D.bump[D.nn.index(foot)][0])], [0, 0, -1.0]) * 1e-3
        E = me * G0 * H_T / 100 * 1e3
    share = 1.0 if L["lay"] in ("leg", "link", "rocker") else 2.0
    law = L["kw"].get("law", "spring")
    travels = (5.0, 10.0, 15.0, 20.0) if coarse else (4.0, 6.0, 8.0, 12.0, 16.0, 25.0)
    out = []
    for s in travels:
        if law == "honey" or law in RUBBER:
            for mult in (0.5, 0.7, 1.0, 1.4, 2.0):
                F0 = mult * E / share / (0.8 * s) * 1.0       # a flat plateau of F0 over 80 % travel stores E
                out.append(dict(k=0.0, s=s, F0=round(F0, 2), pre=0.0, dk="none", da=0.0, mult=mult, law=law))
            continue
        k0 = 2 * E / share / (0.8 * s) ** 2
        for mult in ((0.5, 1.0, 2.0) if coarse else (0.35, 0.7, 1.0, 1.4)):
            for pre in ((0.0, 0.5) if coarse else (0.0, 0.25, 0.5, 0.75)):
                for dk, da in (("none", 0.0), ("visc", 0.2), ("visc", 0.4), ("fric", 0.1)) if coarse else \
                        (("none", 0.0), ("visc", 0.1), ("visc", 0.2), ("visc", 0.3), ("visc", 0.5), ("fric", 0.05), ("fric", 0.2)):
                    out.append(dict(k=round(k0 * mult, 3), s=s, pre=pre, dk=dk, da=da, mult=mult, law=law))
    return out


def grams(D, L, p, mats):
    """the section's added grams (E): springs (the lightest form), dampers, hardware, a boss per rigid attach, less the rods
    taken off and the bumper change; returns grams and the spring choice"""
    g = 0.0; spr = [s for s in L["struts"] if s["kind"] == "spring"]
    choice = None
    law = p.get("law", "spring")
    for s in spr:
        if law == "spring":
            Pn = p["pre"] * p["k"] * p["s"]
            m_ = {k_: v_ for k_, v_ in mats.items() if (not s.get("leaf_only") or v_["kind"] == "leaf")}
            best, buy, allf = lightest(p["k"], p["s"], Pn, m_)
            g += allf[best]["g"]; choice = choice or dict(form=best, buy=buy, what=allf[best]["what"], g=allf[best]["g"],
                                                           g_buy=allf[buy]["g"], per={k_: round(v_["g"], 2) for k_, v_ in allf.items()})
        else:
            U = p["F0"] * 0.8 * p["s"]                                     # mJ at the plateau
            if law == "honey":
                cv = D.bump[D.B[0]][1]; e_h = float(np.trapezoid(cv[:, 1], cv[:, 0])) / D.mass_node[D.bump[D.B[0]][0]]
                gg = U / e_h
            else:
                gg = U / RUBBER[law]["e"]
            g += gg + 0.2; choice = choice or dict(form=law, g=round(gg + 0.2, 2), what=f"{law} for {U:.0f} mJ")
        dg, dname = damper_g(p.get("dk", "none"), p.get("da", 0.0), D.b)
        g += dg
    g += sum(s.get("hw", 0.0) for s in L["struts"])
    g += 0.4 * (1.0 if D.b == "scout" else 1.8) * len({tuple(np.round(s["ar"], 0)) for s in L["struts"] if s["kind"] != "pin"})
    g += -L["removed_g"] + L.get("bumper_dg", 0.0)
    return round(g, 1), choice


def modes(D, L, p):
    """each floating body's own modes on its struts (Hz, the rigid part held) and its sag at 1 g and at full thrust (mm)"""
    fz, sag = [], 0.0
    for bi in range(1, len(L["bodies"])):
        mf, cgf, If = L["bodies"][bi]; Kq = np.zeros((6, 6))
        for s in L["struts"]:
            if s["b"] != bi:
                continue
            e = _unit(s["e"]); r = (np.asarray(s["ap"]) - np.asarray(cgf)) * 1e-3
            J = np.hstack([np.eye(3), -np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])])
            if s["kind"] == "link":
                ka, kl = K_LINK, 0.0
            elif s["kind"] == "pin":
                ka, kl = K_PIN, K_PIN
            else:
                mr = s.get("mr", 1.0)
                ka = (p["k"] * 1e3 * mr * mr) if p.get("law", "spring") == "spring" else p["F0"] / (0.3 * p["s"]) * 1e3
                if p.get("pre", 0.0) > 0:
                    ka = K_TOP
                kl = 0.5 * ka if s.get("lat") is None else s["lat"] * 1e3
            Kq += J.T @ (ka * np.outer(e, e) + kl * (np.eye(3) - np.outer(e, e))) @ J
        if L["lay"] == "fourbar":
            Kq[3:, 3:] += np.eye(3) * 2.0e4
        Mq = np.zeros((6, 6)); Mq[:3, :3] = np.eye(3) * mf * 1e-3; Mq[3:, 3:] = np.asarray(If) * 1e-9
        Kq += np.eye(6) * 1e-3
        w2 = np.linalg.eigvals(np.linalg.solve(Mq, Kq)).real
        fz.append(float(np.sqrt(max(np.min(w2), 0)) / (2 * math.pi)))
        try:
            sag = max(sag, abs(np.linalg.solve(Kq, np.r_[0, 0, -mf * 1e-3 * G0, 0, 0, 0])[2]) * 1e3)
        except np.linalg.LinAlgError:
            pass
    return dict(f_min_hz=round(min(fz), 1) if fz else None, sag_1g=round(sag, 3), sag_full=round(sag * TW[D.b], 3))


def clearance(D, L, pose):
    """least gap (mm) of the floating bodies to the props and to the rigid cage, at their deepest pose (dx m, dth rad per body)"""
    gp, gr = 1e9, 1e9
    owner = {D.nn.index(k): v for k, v in L["owner"].items()}
    rigid_pts = [D.X[i] for i in D.cage if i not in owner and i not in D.crown_of and D.mass_node[i] > 0] + [D.X[i] for i in D.side]
    Rp = np.array(rigid_pts)
    for bi in range(1, len(L["bodies"])):
        pts = [D.X[i] for i, b in owner.items() if b == bi] + ([np.asarray(c) for c in L.get("corners", [])] if L["section"] == "side" else [])
        if not pts:
            continue
        P = np.array(pts, float); cg = np.asarray(L["bodies"][bi][1])
        q = np.asarray(pose[bi - 1]); P = P + q[:3] * 1e3 + np.cross(q[3:], P - cg)
        for c, ax, r, ht in D.props:
            rel = P - c; za = rel @ ax; rad = np.linalg.norm(rel - np.outer(za, ax), axis=1)
            da, dr = np.abs(za) - ht, rad - r
            d = np.where((da <= 0) & (dr <= 0), np.maximum(da, dr), np.hypot(np.maximum(da, 0), np.maximum(dr, 0)))
            gp = min(gp, float(d.min()))
        gr = min(gr, float(np.min(np.linalg.norm(P[:, None] - Rp[None], axis=2))))
    return dict(prop_mm=round(gp, 1) if gp < 1e8 else None, rigid_mm=round(gr, 1) if gr < 1e8 else None)


LAYOUTS = {
    "bottom": [dict(lay="leg", n=n, bumper=b) for n in ("8", "6", "4") for b in ("none", "light")]
              + [dict(lay="link", n=n, bumper="none") for n in ("8", "4")] + [dict(lay="rocker", n="8", bumper="none", mr=0.8)]
              + [dict(lay="strut", n=n, cant=c, bumper="none") for n in ("4", "8") for c in (0.0, 30.0)]
              + [dict(lay="fourbar", n="4", bumper="none"), dict(lay="skid", bumper="none"), dict(lay="inline", bumper="none"),
                 dict(lay="hinge", bumper="none"), dict(lay="coil", n="4", bumper="none")]
              # rubber: the same layouts with an elastomer in place of the spring, and today's feet
              + [dict(lay="leg", n="8", bumper="none", law=r) for r in ("honey", "tpu", "sorbo")]
              + [dict(lay="strut", n="8", cant=0.0, bumper="none", law=r) for r in ("honey", "tpu")],
    "side": [dict(lay=l_, side=sd, n=n) for sd in ("nose", "left", "tail") for l_ in ("coil", "strut", "bow", "link") for n in (2, 4)
             if not (l_ == "link" and n == 4)]
            + [dict(lay=l_, side=sd, n=2, law=r) for sd in ("nose", "left", "tail") for l_ in ("coil",) for r in ("honey", "tpu")],
}


def make(D, sec, spec):
    spec = dict(spec)
    if sec == "bottom":
        return bottom_layout(D, **spec)
    lay = spec.pop("lay"); side = spec.pop("side")
    return side_layout(D, lay, side, proud=None, **spec)


def run(D, sec, spec, cal, mats, log=print):
    L = make(D, sec, spec)
    if sec == "bottom":
        cs = [c for h in (20, 30, 45, 70) for c in landing_cases(h)] + drift_cases()
    else:
        cs = side_cases(spec["side"])
    rows = []

    def batch(P):
        chunk = max(1, int(3000 / len(cs)))
        out = []
        for q0 in range(0, len(P), chunk):
            Pq = P[q0:q0 + chunk]
            if sec == "side":                    # each parameter set: the section stands proud by its travel + 3 mm
                for p in Pq:
                    pass
            r = simulate(D, L if sec == "bottom" else None or L, Pq, cs)
            for qq, p in enumerate(Pq):
                sel = np.where(r["qi"] == qq)[0]
                u = np.maximum(r["F"][sel] / cal["F_cap"], r["a"][sel] / cal["a_cap"])
                if sec == "bottom":
                    res = score(cs, u, r["hard"][sel], r["e"][sel])
                    res["tol"] = round(res["h_safe"] / H_T, 3)
                else:
                    res = dict(v_safe=safe_speed(cs, u, r["hard"][sel]))
                    i15 = [i for i, c in enumerate(cs) if c["h"] == V_SIDE]
                    res.update(u15=round(float(max(u[i] for i in i15)), 3), e15=round(float(max(r["e"][sel][i] for i in i15)), 3))
                    res["tol"] = round((res["v_safe"] / V_SIDE) ** 2, 3)
                g, ch = grams(D, L, p, mats)
                dk = int(sel[int(np.argmax(r["depth"][sel]))])
                F30 = [float(r["F"][sel][i]) for i, c in enumerate(cs) if c["h"] in (H_T, V_SIDE)]
                row = dict(p, **res, grams=g, spring=ch, F_peak=round(max(F30), 0), a_peak=round(float(max(r["a"][sel][i] for i, c in enumerate(cs) if c["h"] in (H_T, V_SIDE))), 1),
                           stroke_mm=round(float(r["cmax"][sel].max()) * 1e3, 1), pose=r["pose"][dk].tolist())
                row.update(modes(D, L, p))
                out.append(row)
        return out
    t0 = time.time()
    rows = batch(grid(D, L, coarse=True))
    # refine round the three lightest that reach the target (or the three best)
    ok = sorted([r for r in rows if r["tol"] >= 1.0], key=lambda r: r["grams"])[:3] or sorted(rows, key=lambda r: -r["tol"])[:3]
    fine = []
    for r0 in ok:
        for p in grid(D, L, coarse=False):
            if abs(p["s"] - r0["s"]) <= 6 and abs(math.log(max(p["mult"], 1e-3) / max(r0["mult"], 1e-3))) <= 0.8:
                fine.append(p)
    uniq = {json.dumps(p, sort_keys=True): p for p in fine}
    rows += batch(list(uniq.values()))
    for r in rows:
        r["clear"] = None
    best = sorted(rows, key=lambda r: (r["tol"] < 1.0, r["grams"] if r["tol"] >= 1.0 else -r["tol"]))
    for r in best[:3]:
        r["clear"] = clearance(D, L, r["pose"])
    meta = dict(section=sec, spec=spec, lay=L["lay"], notes=L["notes"], n_struts=len(L["struts"]), removed_g=round(L["removed_g"], 1),
                float_g=round(sum(b[0] for b in L["bodies"][1:]), 1), secs=round(time.time() - t0, 1), n_cases=len(cs), n_rows=len(rows))
    for r in rows:
        r.pop("pose", None) if r not in best[:3] else None
    return meta, rows


def field(drone, sec, only=None, log=print):
    D = Drone(drone); mats = load_mats(); cal = calibrate(D, log)
    path = os.path.join(ROOT, f"duet/results/armor_field_{D.b}.json")
    out = json.load(open(path)) if os.path.exists(path) else {}
    out.update(drone=drone, cal=cal, total_g=round(D.total, 1), total_today_g=round(D.total_today, 1),
               top_bumper_g=round(D.top_bumper_g, 1), tag="F reduced model calibrated on the frame model (joint picks on); grams E")
    if "baseline" not in out:
        out["baseline"] = baseline(D, cal, log)
    out.setdefault("layouts", [])
    done = {json.dumps([x["section"], x["spec"]], sort_keys=True) for x in out["layouts"]}
    for spec in LAYOUTS[sec]:
        if only and spec["lay"] not in only:
            continue
        key = json.dumps([sec, spec], sort_keys=True)
        if key in done:
            continue
        try:
            meta, rows = run(D, sec, spec, cal, mats, log)
        except Exception:                                    # noqa: BLE001
            import traceback
            log(f"{sec} {spec} ERROR {traceback.format_exc()[-700:]}"); continue
        rows.sort(key=lambda r: (r["tol"] < 1.0, r["grams"] if r["tol"] >= 1.0 else -r["tol"]))
        out["layouts"].append(dict(meta, rows=rows[:40]))
        json.dump(out, open(path, "w"), indent=0, default=float)
        b = rows[0]
        log(f"{sec} {spec}: {meta['n_rows']} x {meta['n_cases']} in {meta['secs']} s; best {b['grams']:+.1f} g tol {b['tol']} "
            f"({'h ' + str(b['h_safe']) + ' cm' if sec == 'bottom' else 'v ' + str(b['v_safe']) + ' m/s'}) k {b['k']} s {b['s']} "
            f"pre {b['pre']} {b['dk']} {b['da']} F {b['F_peak']} N e {b.get('e30', b.get('e15'))} f {b['f_min_hz']} Hz "
            f"{(b['spring'] or {}).get('form')} {(b['spring'] or {}).get('what')} clear {b['clear']}")
    return out


# =========================================================================================================== resize
def _inertia_relief(model, Fpt):
    """loads (full dofs) balanced by the drone's own inertia: point loads plus -m (a + alpha x r) on every mass"""
    m_all, cg, I = LM.inertia_cg(model)
    Ft = np.zeros(3); Mt = np.zeros(3)
    for i, f in Fpt.items():
        Ft += f; Mt += np.cross(model.X[i] - cg, f)
    a = Ft / m_all; al = np.linalg.solve(I, Mt)
    F = np.zeros(6 * model.n)
    for i, f in Fpt.items():
        F[6 * i:6 * i + 3] += f
    for i in range(model.n):
        if model.mass[i]:
            F[6 * i:6 * i + 3] -= model.mass[i] * (a + np.cross(al, model.X[i] - cg))
    for b in model.bodies:
        i = b["master"]; F[6 * i:6 * i + 3] -= b["mass"] * (a + np.cross(al, model.X[i] - cg)); F[6 * i + 3:6 * i + 6] -= np.asarray(b["I"]) * al
    return F


def _utils(model, F, caps):
    K, F0 = model.assemble()
    i = model.bodies[0]["master"]
    cons = [(i, e) for e in np.eye(3)] + [(i, e, "r") for e in np.eye(3)]
    u, R = model.solve(F, cons, K, np.zeros_like(F0))
    f = model.member_forces(u)
    U = LM.utils(model, caps, LM.raw_loads(model, f))[0]
    return U.max(1)


def resize(drone, log=print):
    """the rigid part's carbon tubes (6 x 4) that a 3 mm rod can replace once the landing and side loads drop: per tube, the
    load ratio r (against today's at the target) below which the rod holds the landing, the side hit and full thrust (frame
    model, static, inertia relief, CAP_V2), and the grams it saves (tube less rod, two 6 mm collars less two 3 mm)"""
    D = Drone(drone); cal = calibrate(D, log)
    data = D.data; M = SM.model_of(data, drone); caps = LM.Caps(M, LM.capset(**LM.CAP_V2))
    nn = data["node_names"]
    # load patterns at the target: today's foot force at its worst foot (30 cm) and the side hit (1.5 m/s) at the nose node,
    # from the reduced model's rigid baseline; full thrust at the pods
    L = dict(lay="rigid", bodies=[None], struts=[], contacts=contacts_of(D, {}, bumper="today"))
    foot, tilt, _ = CAL[D.b]["F"]; X = D.X[nn.index(foot)]; az = math.degrees(math.atan2(X[1], X[0]))
    r = simulate(D, L, [dict(k=0.0, s=1.0)], [dict(R=rot_tilt(tilt, az), n=np.array([0, 0, 1.0]), v=np.array([0, 0, -math.sqrt(2 * G0 * H_T / 100)]), grav=True)]
                 + side_cases("nose", speeds=(V_SIDE,))[:1] + side_cases("left", speeds=(V_SIDE,))[:1])
    Fl, Fn, Fs = float(r["F"][0]), float(r["F"][1]), float(r["F"][2])
    t = math.radians(tilt); nland = np.array([math.sin(t) * math.cos(math.radians(az)), math.sin(t) * math.sin(math.radians(az)), math.cos(t)])
    nose = max(D.contacts, key=lambda c: M.contact_X[M.contact_nodes.index(c)][0]); left = max(D.contacts, key=lambda c: M.contact_X[M.contact_nodes.index(c)][1])
    pods = [nn.index(p) for p in SM.PODS[D.b]]
    pat = {"landing": {nn.index(foot): Fl * nland}, "side nose": {D.crown_of.get(nose, nose) if False else nose: np.array([-Fn, 0, 0])},
           "side left": {left: np.array([0, -Fs, 0])},
           "thrust": {p: np.array([0, 0, TW[D.b] * D.total * 1e-3 * G0 / 4]) for p in pods}}
    tubes = [k for k, m in enumerate(data["members"]) if float(data["sections"][m["section"]].get("d_out", 0)) >= 5
             and int(m["i"]) in D.side | set(D.Tn) and int(m["j"]) in D.side | set(D.Tn)]
    data3 = copy.deepcopy(data)
    rod = dict(data["sections"]["rod3"]); data3["sections"]["rod3_swap"] = rod
    for k in tubes:
        m = data3["members"][k]; m["section"] = "rod3_swap"
        for e in ("socket_i", "socket_j"):
            if m.get(e):
                m[e] = dict(m[e], bore_mm=3.2, depth_mm=9.0, wall_mm=2.0)
    M3 = SM.model_of(data3, drone); caps3 = LM.Caps(M3, LM.capset(**LM.CAP_V2))
    U = {}
    for name, pt in pat.items():
        U[name] = (_utils(M, _inertia_relief(M, pt), caps), _utils(M3, _inertia_relief(M3, pt), caps3))
    rows = []
    for k in tubes:
        m = data["members"][k]; g6, Lm, dout = D.member_g(m)
        g3 = Lm * float(rod.get("g_per_mm", 0.0113))
        u3 = {n_: float(U[n_][1][k]) for n_ in U}
        r_land = 1.0 / max(u3["landing"], 1e-9); r_side = 1.0 / max(u3["side nose"], u3["side left"], 1e-9)
        rows.append(dict(name=m["name"], L=round(Lm, 0), save_g=round(g6 - g3 + 2 * (collar_g(6) - collar_g(3)), 2),
                         u_today={n_: round(float(U[n_][0][k]), 3) for n_ in U}, u_rod={n_: round(v_, 3) for n_, v_ in u3.items()},
                         r_land=round(r_land, 3), r_side=round(r_side, 3), thrust_ok=u3["thrust"] <= 1.0))
    out = dict(drone=drone, F_land=Fl, F_nose=Fn, F_left=Fs, tubes=rows, n_tubes=len(rows), save_all_g=round(sum(x["save_g"] for x in rows), 1),
               pick=dict(g=CAL[D.b]["pick_g"], F_nopick=cal["F_nopick"], F_cap=cal["F_cap"]),
               tag="F frame model statics (inertia relief, CAP_V2), grams E")
    json.dump(out, open(os.path.join(ROOT, f"duet/results/armor_resize_{D.b}.json"), "w"), indent=1, default=float)
    log(f"{drone}: {len(rows)} rigid tubes, all to 3 mm saves {out['save_all_g']} g; landing {Fl:.0f} N side {Fn:.0f}/{Fs:.0f} N")
    return out


def saving(RZ, r_land, r_side):
    """grams the rigid part sheds at load ratios r (peak force against today's at the target)"""
    return round(sum(t["save_g"] for t in RZ["tubes"] if t["thrust_ok"] and r_land <= t["r_land"] and r_side <= t["r_side"]), 1)


if __name__ == "__main__":
    what = sys.argv[1]; drone = sys.argv[2]
    lg = open(os.path.join(os.environ.get("SM_LOG_DIR", "."), f"armor_{what}_{SM.base(drone)}_{sys.argv[3] if len(sys.argv) > 3 else ''}.log"), "a")

    def log(s):
        print(s, flush=True); lg.write(s + "\n"); lg.flush()
    if what == "field":
        field(drone, sys.argv[3], sys.argv[4:] or None, log)
    elif what == "resize":
        resize(drone, log)
    elif what == "smoke":
        D = Drone(drone); cal = calibrate(D, log); mats = load_mats()
        baseline(D, cal, log)
        for sec, spec in (("bottom", dict(lay="leg", n="8", bumper="none")), ("side", dict(lay="coil", side="nose", n=2))):
            L = make(D, sec, spec)
            cs = (landing_cases(30) if sec == "bottom" else side_cases(spec["side"], (1.5,)))
            P = grid(D, L)[:6]
            t0 = time.time(); r = simulate(D, L, P, cs)
            log(f"{sec} {spec}: {len(P)} x {len(cs)} in {time.time() - t0:.1f} s, dt {r['dt']:.2e}, F {np.round(r['F'][:8])} a {np.round(r['a'][:8], 1)} "
                f"hard {r['hard'][:8]} e {np.round(r['e'][:8], 2)} g {[grams(D, L, p, mats)[0] for p in P[:3]]}")
