"""Sprung armor made of the cage itself: which pieces float, on how few struts, on what springs (duet/SOFT_MOUNT.md).

Spark, 5 Dec: "three pieces of armor two on sides on for bottom to use as little struts as possible"; "the armor is still
made with carbon rods and should not be heavy or block thrust airflow"; "it should bottom out but by then it should be able to
handle what ever load it's at"; the boat-seat four-bar; grommets at the strut ends; "the cage and core now being two seperate
entities" (the soft core mount on the same field); "the goal is a drone that can take hits and is light weight".

The drone is split into rigid bodies (F, reduced): body 0 holds the core (its deceleration is checked); floating pieces are
rod-and-node parts of the cage on struts (guides, coilovers, four-bar arms, hinges, pads). Every strut ends on a rubber bump
stop; bottoming is allowed and only the peak forces count: the peak force into the rigid part at any strut or contact against
F_cap, and the core's deceleration against a_cap, both calibrated on the frame model's landing results with the joint picks on
(armor_field.calibrate). Hit tolerance is the worst of the safe drop (ladder 20 to 70 cm, flat to 30 deg at every azimuth,
drift) over 30 cm and the safe side speed (0.75 to 3 m/s at the nose, tail, left, level, top first, bottom first, glancing)
squared over 1.5 m/s squared: 1.0 meets both targets. It is scored against the whole drone's grams after the quick resize.

    python3 duet/tests/armor_split.py field <drone> <piece>        -> duet/results/armor_split_<drone>.json (pieces)
    python3 duet/tests/armor_split.py splits <drone>               -> the same file (splits, soft core, both, damping study)
    python3 duet/tests/armor_split.py smoke <drone>
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, time, copy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import armor_field as A               # noqa: E402
import soft_mount as SM               # noqa: E402
import landing_model as LM            # noqa: E402

G0, H_T, V_SIDE, DRIFT = A.G0, A.H_T, A.V_SIDE, A.DRIFT
K_STOP = 2.0e6                          # N/m: a bottomed bump stop's last stiffness (E)
K_TOP = 2.0e6                           # N/m: the seat a preloaded spring rests on (E)
K_PIN = 2.0e6                           # N/m: a hinge pin (E)
K_BUSH = 5.0e5                          # N/m: a printed guide bushing on a 3 mm carbon pin, sideways (500 N/mm, E)
K_ARM = 2.0e6                           # N/m: a four-bar arm along its length, carbon rod and two pivots (E)
MU_G = 0.15                             # a printed bushing sliding on carbon (E)
SLOPE_CAP = 5.0e6
SC = {"scout": 1.0, "overseer": 1.8}    # hardware scale with the drone (E)
LS = {"scout": 35.0, "overseer": 55.0}  # strut length (E)
LB = {"scout": 20.0, "overseer": 30.0}  # a guide's bushing spacing (E)
ROD_G = {"scout": 0.00822, "overseer": 0.00848}   # the cage's 3 mm rod, g/mm (M: the frame's c_cage / rod3 sections)
SIG_PIV = 20.0                          # MPa: a printed PETG knuckle's bearing allowable (E)
FACE_D = {"nose": (1.0, 0.0), "left": (0.0, 1.0), "tail": (-1.0, 0.0), "right": (0.0, -1.0)}
RESULTS = os.path.join(ROOT, "duet/results")


def _unit(v):
    v = np.asarray(v, float); n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


# ============================================================================================================ springs
def gent_E(shore_a):
    """Young's modulus (MPa) of a rubber from its Shore A hardness (Gent 1958, E)"""
    return 0.0981 * (56 + 7.62336 * shore_a) / (0.137505 * (254 - 2.54 * shore_a))


def load_forms():
    """spring forms from the research worker's shortlist (duet/research/springs_candidates.json): energy per gram at 1e5
    landings, the law's shape, own damping; plus the hardware each needs (E)"""
    J = json.load(open(os.path.join(ROOT, "duet/research/springs_candidates.json")))
    by = {c["id"]: c for c in J["candidates"]}
    spec = {  # id: (law, family, zeta, hardware g per spring at the Scout's scale, label)
        "mw_helix": ("lin", "spring", 0.003, 0.15, "music wire coil"),
        "tibc_helix": ("lin", "spring", 0.003, 0.15, "titanium beta-C coil (custom)"),
        "cf_strip_taper": ("lin", "spring", 0.01, 0.35, "tapered carbon leaf"),
        "cf_rod_euler": ("plateau", "spring", 0.01, 0.30, "3 mm carbon rod, Euler"),
        "latex_band": ("lin", "rubber", 0.06, 0.40, "latex band"),
        "tpu_block": ("lin", "rubber", 0.08, 0.20, "TPU 95A block"),
        "tpu_honeycomb": ("honey", "rubber", 0.15, 0.20, "TPU 95A honeycomb pad"),
        "sorbothane": ("lin", "rubber", 0.40, 0.20, "Sorbothane pad"),
    }
    out = {}
    for k, (law, fam, z, hw, lab) in spec.items():
        c = by.get(k, {})
        out[k] = dict(u=float(c.get("u_fatigue_J_per_g", 0.1)), law=law, fam=fam, zeta=z, hw=hw, label=lab,
                      buy=c.get("buy", ""), printable=bool(c.get("printable", False)))
    return out


FORMS = load_forms()
FIELD_FORMS = ["mw_helix", "cf_strip_taper", "cf_rod_euler", "tpu_honeycomb", "tpu_block", "latex_band"]
H2H_RUBBER = ["tpu_honeycomb", "tpu_block", "sorbothane", "latex_band"]
H2H_SPRING = ["mw_helix", "cf_strip_taper", "cf_rod_euler"]

# dampers on a spring element (zeta of the piece's travel mode or a friction share of the force at the stop) and their grams
# at the Scout's scale (E)
DAMPERS = {"none": (0.0, 0.0, 0.0, "none"), "elast": (0.25, 0.0, 0.6, "elastomer core inside the coil"),
           "oil": (0.35, 0.0, 2.0, "oil micro shock"), "air": (0.15, 0.0, 0.9, "air piston, orifice"),
           "fric": (0.0, 0.10, 0.25, "O-ring on the guide pin")}
# rubber bump stops at the end of travel: (thickness mm, Shore A, diameter at the Scout's scale mm)
BUMPS = {"b50_4": (4.0, 50.0, 8.0), "b70_3": (3.0, 70.0, 8.0), "b40_6": (6.0, 40.0, 9.0), "b80_3": (3.0, 80.0, 10.0)}
# grommets at both strut ends (Shore A, OD, ID, thickness mm), loss factor (E: silicone, neoprene, nitrile, butyl)
GROMMETS = {"none": None, "g30s": (30.0, 7.0, 3.2, 2.0, 0.10), "g50s": (50.0, 7.0, 3.2, 2.0, 0.20),
            "g70s": (70.0, 7.0, 3.2, 2.0, 0.25), "g50l": (50.0, 10.0, 3.2, 3.0, 0.20), "g40b": (40.0, 10.0, 3.2, 3.0, 0.45)}


def bump_k(b, drone):
    """a bump stop's initial rate (N/m), its solid travel (m) and grams"""
    if not b or b == "none":
        return 0.0, 0.0, 0.0
    tb, sh, D = BUMPS[b]; D = D * math.sqrt(SC[drone])
    E = gent_E(sh); S = D / (4 * tb); Ec = E * (1 + 2 * S * S); A_ = math.pi * D * D / 4
    return Ec * A_ / tb * 1e3, 0.55 * tb * 1e-3, 1.15e-3 * A_ * tb


def grommet_k(g, drone):
    """two grommets in series at a strut's ends: rate (N/m), loss factor, grams"""
    if not g or g == "none":
        return 0.0, 0.0, 0.0
    sh, OD, ID, t, eta = GROMMETS[g]; s_ = math.sqrt(SC[drone]); OD *= s_
    E = gent_E(sh); A_ = math.pi / 4 * (OD ** 2 - ID ** 2); S = A_ / (math.pi * (OD + ID) * t)
    k1 = E * (1 + 2 * S * S) * A_ / t * 1e3
    return k1 / 2, eta, 2 * 1.15e-3 * A_ * t


def spring_g(p, drone):
    """the spring's own grams: the energy at its stop over its energy per gram (research, 1e5 landings), plus its hardware"""
    f = FORMS[p["form"]]
    if f["law"] in ("plateau", "honey"):
        U = p["Fp"] * p["s"] * 1e-3
    else:
        U = (p["pre"] * p["k"] * p["s"] + 0.5 * p["k"] * p["s"] ** 2 + 0.5 * (p.get("dual", 1.0) - 1) * p["k"] * (0.4 * p["s"]) ** 2) * 1e-3
    return U / f["u"] + f["hw"] * SC[drone]


# ============================================================================================================ geometry
class Geo:
    """the cage's parts: top (prop) ring, hub, wall nodes, bottom ring; node print masses; the faces"""

    def __init__(self, D):
        self.D = D; nn, X = D.nn, D.X; b = D.b
        r = np.hypot(X[:, 0], X[:, 1])
        crowns = set(D.crown_of) | {j for j, _ in D.bump.values()}
        self.crowns = crowns
        zt = max(X[i][2] for i in D.cage if i not in crowns)
        self.top = [i for i in D.cage if i not in crowns and abs(X[i][2] - zt) < 6 and r[i] > 60]
        self.hub = [i for i in D.cage if i not in crowns and abs(X[i][2] - zt) < 6 and r[i] <= 60]
        self.Bn = list(D.B)
        self.mid = [i for i in D.cage if i not in crowns and i not in self.top and i not in self.hub and i not in self.Bn]
        self.zt = float(np.mean(X[self.top, 2])); self.zb = float(np.mean(X[self.Bn, 2]))
        # each node's printed mass: its cage mass less half of every rod that meets it (E)
        mem = D.data["members"]; half = np.zeros(len(nn))
        for m in mem:
            g, L, _ = D.member_g(m); half[int(m["i"])] += 0.5 * g; half[int(m["j"])] += 0.5 * g
        cage_m = np.zeros(len(nn))
        for m in D.data["masses"]:
            if m.get("what") == "cage":
                cage_m[int(m["node"])] += m["mass_g"]
        self.node_g = np.maximum(cage_m - half, 0.6 * SC[b])
        self.node_avg = float(np.mean(self.node_g[self.top + self.Bn]))
        self.rod_g = ROD_G[b]
        # rigid outer points (for how far a face section must stand out): the top ring, the props' tips, the pods
        self.props = D.props

    def face_of(self, p):
        a = math.degrees(math.atan2(p[1], p[0])) % 360
        return "nose" if (a < 45 or a >= 315) else "left" if a < 135 else "tail" if a < 225 else "right"

    def extent(self, d, pts=None):
        d = np.asarray([d[0], d[1], 0.0])
        P = [self.D.X[i] for i in self.top] if pts is None else pts
        e = max(float(np.asarray(p) @ d) for p in P)
        for c, ax, r, ht in self.props:
            e = max(e, float(c @ d) + r)
        return e

    def wall_members(self, face=None):
        """the members between the top ring or the wall nodes and the bottom ring (the side wall), by face"""
        D = self.D; out = []
        hi = set(self.top) | set(self.mid); lo = set(self.Bn)
        for k, m in enumerate(D.data["members"]):
            i, j = int(m["i"]), int(m["j"])
            if (i in hi and j in lo) or (j in hi and i in lo) or (i in self.mid and j in hi) or (j in self.mid and i in hi):
                if face is None or self.face_of(0.5 * (D.X[i] + D.X[j])) == face:
                    out.append(k)
        return out

    def links_B(self):
        """the members from the bottom ring to the core and pods"""
        D = self.D; lo = set(self.Bn); sd = D.side
        return [k for k, m in enumerate(D.data["members"]) if (int(m["i"]) in lo and int(m["j"]) in sd) or (int(m["j"]) in lo and int(m["i"]) in sd)]

    def members_g(self, ks):
        g = 0.0
        for k in ks:
            gm, L, dout = self.D.member_g(self.D.data["members"][k]); g += gm + 2 * A.collar_g(dout)
        return g


# ============================================================================================================ pieces
def body_of(pts):
    m = sum(p[0] for p in pts); cg = sum(p[0] * np.asarray(p[1], float) for p in pts) / max(m, 1e-9)
    I = np.eye(3) * m * 25.0
    for mi, x in pts:
        r = np.asarray(x, float) - cg; I += mi * (r @ r * np.eye(3) - np.outer(r, r))
    return (m, cg, I)


def piece_bottom(G, bumper="none", hub=False):
    """the bottom ring with its rods and feet (a hard foot pad, or today's honeycomb foot, light or full)"""
    D = G.D; X = D.X; b = D.b
    pts, rods, contacts = [], [], []
    for q, i in enumerate(G.Bn):
        pts.append((G.node_g[i], X[i]))
        j = G.Bn[(q + 1) % len(G.Bn)]
        rods.append((X[i], X[j]))
        cj = D.bump[i][0]; cp = D.cX[D.contacts.index(cj)]
        fm = D.mass_node[cj] * {"today": 1.0, "light": 0.6, "none": 0.25}[bumper]
        pts.append((fm, cp))
        if bumper == "none":
            contacts.append(dict(p=X[i] + (cp - X[i]) * 0.25, law=("hard", None), name=D.nn[cj]))
        else:
            contacts.append(dict(p=cp, law=("bump", D.bump[i][1]), scale=0.6 if bumper == "light" else 1.0, name=D.nn[cj]))
    rod_g = sum(np.linalg.norm(a - c) for a, c in rods) * G.rod_g
    hubp = None
    if hub:                                   # spokes from the four axis nodes to a hub under the core (rods, along the axes)
        hubp = np.array([D.cg[0], D.cg[1], G.zb + 6.0])
        ax = sorted(G.Bn, key=lambda i: abs(math.atan2(X[i][1], X[i][0]) % (math.pi / 2) - math.pi / 4), reverse=True)[:4]
        for i in ax:
            rods.append((X[i], hubp)); rod_g += np.linalg.norm(X[i] - hubp) * G.rod_g
        pts.append((G.node_avg * 1.5, hubp))
    pts.append((rod_g, np.mean([0.5 * (a + c) for a, c in rods], 0)))
    feet_dg = sum(D.mass_node[D.bump[i][0]] * ({"today": 0.0, "light": -0.4, "none": -0.75}[bumper]) for i in G.Bn)
    # the bottom ring's own rods and nodes were already in the drone; the hub's spokes and node are new
    new_g = (sum(np.linalg.norm(G.D.X[i] - hubp) for i in ax) * G.rod_g + G.node_avg * 1.5) if hub else 0.0
    return dict(name="bottom", e=np.array([0, 0, 1.0]), body=body_of(pts), rods=rods, contacts=contacts, hub=hubp,
                nodes=[X[i] for i in G.Bn], new_g=new_g, feet_dg=feet_dg, span=float(np.ptp(X[G.Bn, 0])),
                remove=G.links_B() + G.wall_members(), keep_nodes=list(G.Bn))


def piece_face(G, face, s_side, z_split, wrap=False):
    """a face section: two rails of 3 mm rods on printed nodes (top at the prop ring's height, bottom at the split), a
    zig-zag between, standing out past every rigid part by its travel + 3 mm; it takes the place of the face's wall rods"""
    D = G.D; X = D.X; b = D.b
    d = np.array([FACE_D[face][0], FACE_D[face][1], 0.0]); t = np.cross([0, 0, 1.0], d)
    o = G.extent(d) + s_side + 3.0
    tops = [X[i] for i in G.top if G.face_of(X[i]) == face or abs(abs(math.degrees(math.atan2(X[i][1], X[i][0]) - math.atan2(d[1], d[0]))) % 360 - 45) < 3]
    tt = [float(p @ t) for p in tops] or [-50.0, 50.0]
    t0, t1 = min(tt), max(tt)
    if wrap:
        t0, t1 = t0 - 10, t1 + 10
    n = 3 if b == "scout" else 4
    zu = G.zt + 4.0
    ts = np.linspace(t0, t1, n)
    up = [o * d + tv * t + [0, 0, zu] for tv in ts]; lo = [o * d + tv * t + [0, 0, z_split] for tv in ts]
    rods = [(up[q], up[q + 1]) for q in range(n - 1)] + [(lo[q], lo[q + 1]) for q in range(n - 1)] + [(up[0], lo[0]), (up[-1], lo[-1])]
    rods += [(up[q], lo[q + 1]) if q % 2 == 0 else (lo[q], up[q + 1]) for q in range(n - 1)]
    rod_g = sum(np.linalg.norm(a - c) for a, c in rods) * G.rod_g
    nodes = up + lo
    pts = [(G.node_avg, p) for p in nodes] + [(rod_g, np.mean(nodes, 0))]
    contacts = [dict(p=p, law=("hard", None), name=f"{face} {q}") for q, p in enumerate(nodes)]
    rem = G.wall_members(face)
    mid_here = [i for i in G.mid if G.face_of(X[i]) == face]
    rem_g = G.members_g(rem)
    new_g = rod_g + G.node_avg * len(nodes) - sum(G.node_g[i] for i in mid_here)
    return dict(name=face, e=-d, body=body_of(pts), rods=rods, contacts=contacts, nodes=nodes, new_g=new_g, feet_dg=0.0,
                span=float(t1 - t0), o=o, d=d, t=t, zu=zu, zl=z_split, remove=rem, mid=mid_here, width_add=s_side + 3.0 + max(0.0, o - s_side - 3.0 - G.extent(d)))


def piece_ring(G, s_side, z_split):
    """the four faces joined at the corners: one body round the drone"""
    fs = [piece_face(G, f, s_side, z_split) for f in ("nose", "left", "tail", "right")]
    pts = [(f["body"][0], f["body"][1]) for f in fs]
    m = sum(p[0] for p in pts); I = sum(f["body"][2] for f in fs)
    cg = sum(p[0] * p[1] for p in pts) / m
    for f in fs:
        r = f["body"][1] - cg; I = I + f["body"][0] * (r @ r * np.eye(3) - np.outer(r, r))
    return dict(name="ring", e=None, body=(m, cg, I), rods=sum((f["rods"] for f in fs), []), contacts=sum((f["contacts"] for f in fs), []),
                nodes=sum((f["nodes"] for f in fs), []), new_g=sum(f["new_g"] for f in fs), feet_dg=0.0, faces=fs,
                remove=sum((f["remove"] for f in fs), []), mid=sum((f["mid"] for f in fs), []), span=max(f["span"] for f in fs))


# ============================================================================================================ struts
def _guide(pc, e, Ls, Lb, group, sc):
    """a telescopic guide: the spring along e at pc, a second bushing Lb further in (it holds the two tilts), keyed"""
    hw = sc * (0.0113 * (Ls + 10) + 1.27e-3 * 30.4 * (Lb + 6) + 0.1 + 0.8)
    perp = _unit(np.cross(e, [1.0, 0, 0]) if abs(e[0]) < 0.9 else np.cross(e, [0, 1.0, 0])); tang = _unit(np.cross(e, perp))
    return [dict(kind="spr", mode="guided", ap=pc, ar=pc + Ls * e, e=e, group=group, hw=hw, guide=True, name="guide"),
            dict(kind="bush", ap=pc + Lb * e, ar=pc + Lb * e, e=e, group=group, hw=0.0, name="bushing"),
            dict(kind="side", ap=pc + 0.5 * Lb * e + 5.0 * perp, ar=pc + 0.5 * Lb * e + 5.0 * perp, e=tang, k=K_BUSH, group=group,
                 hw=0.0, name="key")]


def _coilover(pa, pr, group, sc):
    return dict(kind="spr", mode="ball", ap=pa, ar=pr, e=_unit(pr - pa), group=group,
                hw=sc * (2 * 0.35 + 0.0113 * np.linalg.norm(pr - pa) + 0.8), name="coilover")


def pivot_size(F_side, La, n_knuckles, drone):
    """the narrowest printed knuckle (width b, mm) on a 3 mm pin that takes a sideways load F_side (N) through n knuckles
    at the ends of arms La long: moment F La / n each, bearing 6 M / (d b^2) under SIG_PIV; and its grams"""
    d = 3.0; M = F_side * La / max(n_knuckles, 1)
    b = max(6.0, math.sqrt(6 * M / (d * SIG_PIV)))
    k_th = 1000.0 * d * b ** 3 / 12                                     # N mm / rad: the bushing as an elastic bed (E)
    k_side = n_knuckles * 2 * k_th / La ** 2                            # N/mm at the arm tips (guided both ends)
    g = 1.27e-3 * math.pi / 4 * ((d + 4.0) ** 2 - (d + 0.2) ** 2) * b + 7.85e-3 * math.pi / 4 * d * d * (b + 4)
    return b, k_side, g


def scheme(G, P, name, sc_name=None):
    """struts for a piece: a list of elements and its count. P: the piece"""
    D = G.D; b = D.b; sc = SC[b]; Ls, Lb = LS[b], LB[b]
    e = P["e"]; m, cg, I = P["body"]
    out = []; count = 0; notes = []
    if P["name"] == "bottom":
        ring = P["nodes"]; ctr = P["hub"] if P.get("hub") is not None else np.array([cg[0], cg[1], G.zb])
        long = np.array([1.0, 0, 0]); lat = np.array([0, 1.0, 0])
        span = P["span"]
    else:
        ctr = np.mean(P["nodes"], 0); long = P["t"]; lat = np.array([0, 0, 1.0]); span = P["span"]
        ring = P["nodes"]
    if name == "guide1":
        out += _guide(ctr, e, Ls, Lb, "main", sc); count = 1; notes.append("one keyed telescopic guide at the centre")
    elif name == "guide2":
        for s_ in (-1, 1):
            out += _guide(ctr + s_ * 0.33 * span * long, e, Ls, Lb, "main", sc)
        count = 2; notes.append("two parallel guides")
    elif name == "guide3":
        for a in (0, 120, 240):
            v = math.cos(math.radians(a)) * long + math.sin(math.radians(a)) * (lat if P["name"] == "bottom" else long * 0 + lat)
            out += _guide(ctr + 0.33 * span * v, e, Ls, Lb, "main", sc)
        count = 3; notes.append("three guides")
    elif name == "hinge":
        # a hinge on one edge (the tail edge for the bottom, the top edge for a face), a coilover on the far edge
        if P["name"] == "bottom":
            h0 = ctr - 0.45 * span * long; ax = lat; far = ctr + 0.45 * span * long
        else:
            h0 = np.array([ctr[0], ctr[1], P["zu"]]); ax = long; far = np.array([ctr[0], ctr[1], P["zl"]])
        for s_ in (-1, 1):
            p = h0 + s_ * 0.3 * span * ax
            out.append(dict(kind="pin", ap=p, ar=p, e=e, group="main", hw=sc * 0.9, name="hinge"))
        out.append(_coilover(far, far + Ls * e, "main", sc)); count = 2
        notes.append("a hinge and one coilover")
    elif name in ("boat", "boat2"):
        # Spark's boat-seat pedestal: a parallelogram (upper and lower arm, each a pair of rods on knuckles) keeps the piece
        # level; one coilover across the diagonal. Arms run along a (perpendicular to the travel); the pivots stack along e
        La = 1.2 * Ls; hp = 0.6 * Ls; w_a = (0.25 if P["name"] == "bottom" else 0.2) * span
        a = long if P["name"] == "bottom" else np.array([0, 0, -1.0])
        q = _unit(np.cross(e, a))
        s_nom = 12.0; th0 = math.asin(min(0.9, 0.5 * s_nom / La))
        reps = [ctr] if name == "boat" else [ctr - 0.3 * span * q, ctr + 0.3 * span * q]
        F_side = 0.5 * A.CAL[b]["F"][1] * 0 + 0.5 * 262.0 * (1 if b == "scout" else 2.2)        # 30 deg corner: half the foot force (E)
        bw, k_side, g_piv = pivot_size(F_side / len(reps), La, 4, b)
        for c0 in reps:
            Bl = c0; Bu = c0 + hp * e                                    # the piece's two pivots, stacked along the travel
            arm = La * (math.cos(th0) * a - math.sin(th0) * e)          # at rest the arms lean out; at full travel they lean in
            Al, Au = Bl - arm, Bu - arm
            for (pa, pr) in ((Bl, Al), (Bu, Au)):
                for s_ in (-1, 1):
                    out.append(dict(kind="link", ap=pa + s_ * 0.5 * w_a * q, ar=pr + s_ * 0.5 * w_a * q, group="main",
                                    hw=sc * 0.0113 * La * 0 + G.rod_g * La + 2 * g_piv, name="arm"))
                out.append(dict(kind="side", ap=pa, ar=pa, e=q, k=k_side * 1e3 / 2, group="main", hw=0.0, name="pivot side"))
            # the diagonal coilover: from the rigid upper pivot to the piece's lower pivot (it shortens as the piece rises)
            out.append(_coilover(Bl, Au, "main", sc))
        count = 3 * len(reps)
        notes.append(f"four-bar {len(reps)} x (2 arms of 2 rods, La {La:.0f} hp {hp:.0f}, knuckles {bw:.0f} wide on 3 mm pins, "
                     f"side {k_side:.0f} N/mm) + diagonal coilover; arc shift at 12 mm travel {La * (1 - math.cos(th0)):.1f} mm")
    elif name in ("coilover4", "hexapod"):
        n = 4 if name == "coilover4" else 6
        if P["name"] == "bottom":
            ids = np.linspace(0, len(ring), n, endpoint=False).astype(int)
            pts = [ring[i] for i in ids]
        else:
            pts = [P["nodes"][0], P["nodes"][len(P["nodes"]) // 2 - 1], P["nodes"][len(P["nodes"]) // 2], P["nodes"][-1]]
            if n == 6:
                pts = pts + [0.5 * (pts[0] + pts[1]), 0.5 * (pts[2] + pts[3])]
        for q_, p in enumerate(pts):
            r = _unit((p - ctr) - ((p - ctr) @ e) * e)
            tng = _unit(np.cross(e, r))
            cant = math.radians(30)
            ax = _unit(math.cos(cant) * e + math.sin(cant) * (tng if n == 6 and q_ % 2 else -tng if n == 6 else -r))
            out.append(_coilover(p, p + Ls * ax, "main", sc))
        count = n; notes.append(f"{n} canted coilovers on ball ends")
    elif name == "pads":
        # the research pick: an elastomer pad (or spring) at each attach node, bonded both ends, working in every axis
        pts = ring if P["name"] == "bottom" else [P["nodes"][0], P["nodes"][len(P["nodes"]) // 2 - 1], P["nodes"][len(P["nodes"]) // 2], P["nodes"][-1]]
        for p in pts:
            out.append(dict(kind="spr", mode="pad", ap=p, ar=p + Ls * e, e=e, group="main", lat=0.35, hw=sc * 0.4, name="pad"))
        count = len(pts); notes.append(f"{len(pts)} pads, one at each attach node")
    elif name == "legs8":
        for p in ring:
            out += _guide(p, e, Ls, Lb, "main", sc)
        count = len(ring); notes.append("a guided leg at each node (the ring rides on all)")
    else:
        raise KeyError(name)
    return dict(scheme=name, elems=out, count=count, notes=notes)


SCHEMES = {"bottom": ["guide1", "guide2", "guide3", "hinge", "boat", "coilover4", "hexapod", "pads", "legs8"],
           "face": ["guide1", "guide2", "hinge", "boat", "coilover4", "hexapod", "pads"]}


# ============================================================================================================ the model
def k_local(D, nodes):
    """the cage's own stiffness at bare rigid nodes (N/m, 3 x 3 compliance), frame statics with the core held (F, E)"""
    M = D.M; out = {}
    try:
        K, F0 = M.assemble(); i0 = M.bodies[0]["master"]
        cons = [(i0, e) for e in np.eye(3)] + [(i0, e, "r") for e in np.eye(3)]
        for i in nodes:
            Fs = []
            for e in np.eye(3):
                F = np.zeros(6 * M.n); F[6 * i:6 * i + 3] = e; Fs.append(F)
            sols = M.solve(None, cons, K, np.zeros_like(F0), rhs_list=Fs)
            C = np.array([s[0][i, :3] for s in sols]).T * 1e-3            # m / N
            out[i] = C
    except Exception:                                                     # noqa: BLE001
        for i in nodes:
            out[i] = np.eye(3) / 3.0e5
    return out


def rigid_contacts(D, G, exclude=(), feet=True):
    """the rigid part's own contacts: the bare top ring, hub, wall nodes and pods (the cage's own stiffness), and the feet
    when the bottom ring stays rigid"""
    out = []
    bare = [i for i in G.top + G.hub + G.mid if i not in exclude]
    for nm in ("P0", "P1", "P2", "P3"):
        if nm in D.nn:
            bare.append(D.nn.index(nm))
    if not hasattr(D, "_kloc"):
        D._kloc = k_local(D, sorted(set(G.top + G.hub + G.mid + [D.nn.index(n) for n in ("P0", "P1", "P2", "P3") if n in D.nn])))
    for i in bare:
        out.append(dict(p=D.X[i], law=("lin", D._kloc.get(i, np.eye(3) / 3e5)), name=D.nn[i], b=0))
    if feet:
        for i in G.Bn:
            cj = D.bump[i][0]
            out.append(dict(p=D.cX[D.contacts.index(cj)], law=("bump", D.bump[i][1]), scale=1.0, name=D.nn[cj], b=0))
    return out


def assemble(G, pieces, extra=()):
    """a layout: pieces [(piece, scheme dict, group)] -> bodies, elements (with body indices) and contacts"""
    D = G.D
    L = dict(bodies=[None], elems=[], contacts=[], pieces=[], F_bodies={0}, core=0, remove=[], new_g=0.0, feet_dg=0.0)
    covered_mid = set(); has_bottom = False
    for (P, S, grp) in pieces:
        L["bodies"].append(P["body"]); bi = len(L["bodies"]) - 1
        for el in S["elems"]:
            L["elems"].append(dict(el, b=bi, b0=0, group=grp))
        for c in P["contacts"]:
            L["contacts"].append(dict(c, b=bi))
        L["pieces"].append(dict(name=P["name"], b=bi, scheme=S["scheme"], count=S["count"], group=grp))
        L["remove"] += P["remove"]; L["new_g"] += P["new_g"]; L["feet_dg"] += P["feet_dg"]
        covered_mid |= set(P.get("mid", []))
        has_bottom |= P["name"] == "bottom"
    L["remove"] = sorted(set(L["remove"]))
    L["contacts"] += rigid_contacts(D, G, exclude=covered_mid, feet=not has_bottom)
    L["elems"] += list(extra)
    return L


# ============================================================================================================ dynamics
def simulate(D, L, P, cases, t_end=None, rec=False, long=False):
    """every (parameter set, case) at once. P: [{group: params}], params: form, k (N/mm), s (mm), pre, Fp (N), damper,
    bump, grommet. Returns peaks, rebound, liftoffs, the deepest poses and, with rec, each element's peak reaction"""
    nq, nc = len(P), len(cases); N = nq * nc
    qi = np.repeat(np.arange(nq), nc); ci = np.tile(np.arange(nc), nq)
    bods = L["bodies"]
    mfl = sum(b[0] for b in bods[1:]); m0 = D.total - mfl
    cg0 = (D.cg * D.total - sum(b[0] * np.asarray(b[1]) for b in bods[1:])) / m0
    I0 = D.I.copy()
    for (mf, cgf, If) in bods[1:]:
        r = np.asarray(cgf) - D.cg; I0 = I0 - (If + mf * (r @ r * np.eye(3) - np.outer(r, r)))
    r = cg0 - D.cg; I0 = I0 - m0 * (r @ r * np.eye(3) - np.outer(r, r))
    allb = [(m0, cg0, I0)] + [(b[0], np.asarray(b[1], float), np.asarray(b[2], float)) for b in bods[1:]]
    K = len(allb)
    mk = np.array([b[0] for b in allb]) * 1e-3; cgk = np.array([b[1] for b in allb]) * 1e-3
    Ik = np.array([b[2] for b in allb]) * 1e-9
    for k in range(K):
        w_, V_ = np.linalg.eigh(Ik[k]); Ik[k] = V_ @ np.diag(np.maximum(w_, mk[k] * 2.5e-5)) @ V_.T
    R = np.array([c["R"] for c in cases])[ci]
    Iinv = np.linalg.inv(np.einsum("nij,kjl,nml->nkim", R, Ik, R))
    E = L["elems"]; U = len(E)
    kind = np.array([e["kind"] for e in E] + ["x"])[:U]
    mode = np.array([e.get("mode", "") for e in E] + ["x"])[:U]
    sb = np.array([e["b"] for e in E] + [0], int)[:U]; s0b = np.array([e.get("b0", 0) for e in E] + [0], int)[:U]
    ap = np.array([e["ap"] for e in E] + [[0, 0, 0]], float)[:U] * 1e-3
    ar = np.array([e["ar"] for e in E] + [[0, 0, 0]], float)[:U] * 1e-3
    eb = np.array([_unit(e.get("e", np.asarray(e["ap"]) - np.asarray(e["ar"]))) for e in E] + [[0, 0, 1.0]], float)[:U]
    rp = np.einsum("nij,uj->nui", R, ap - cgk[sb]); rr = np.einsum("nij,uj->nui", R, ar - cgk[s0b])
    v0 = np.einsum("nij,uj->nui", R, ap - ar); L0 = np.linalg.norm(v0, axis=2)
    ew = np.einsum("nij,uj->nui", R, eb)
    is_spr = kind == "spr"; is_bush = kind == "bush"; is_link = kind == "link"; is_side = kind == "side"; is_pin = kind == "pin"
    ball = is_spr & (mode == "ball"); pad = is_spr & (mode == "pad")
    geo = ball | is_link
    # per (row, element) laws
    z_ = lambda: np.zeros((N, U))                                     # noqa: E731
    kax, sax, pre, Fp, cvis, ffr, kb0, sbs, kg, cg_, latr, kel = z_(), np.full((N, U), 1.0), z_(), z_(), z_(), z_(), z_(), z_(), z_(), z_(), z_(), z_()
    lawc = np.zeros((N, U), int)                                      # 0 linear, 1 plateau, 2 honeycomb
    kdu = np.ones((N, U))                                             # a dual-rate stack: x kdu past 60 % of the travel
    Mtot = D.total * 1e-3
    groups = sorted({e["group"] for e in E})
    n_spr_g = {g: max(1, sum(1 for e in E if e["group"] == g and e["kind"] == "spr")) for g in groups}
    m_g = {g: Mtot for g in groups}
    for g in groups:
        bis = {e["b"] for e in E if e["group"] == g}
        m_g[g] = min(Mtot, sum(mk[bi] for bi in bis)) if 0 not in bis else Mtot
        m_g[g] = math.sqrt(m_g[g] * Mtot)                              # between the piece's mass and the drone's (E)
    for u, el in enumerate(E):
        g = el["group"]
        if el["kind"] != "spr":
            continue
        par = [p.get(g) or p.get("main") for p in P]
        get = lambda key, d=0.0: np.array([q.get(key, d) for q in par], float)[qi]   # noqa: E731
        form = [FORMS[q["form"]] for q in par]
        law = np.array([{"lin": 0, "plateau": 1, "honey": 2}[f["law"]] for f in form])[qi]
        lawc[:, u] = law
        kk = get("k") * 1e3; ss = get("s") * 1e-3
        kax[:, u] = kk; sax[:, u] = ss; pre[:, u] = get("pre") * kk * ss; Fp[:, u] = get("Fp"); kdu[:, u] = get("dual", 1.0)
        zf = np.array([f["zeta"] for f in form])[qi]
        dz = np.array([DAMPERS[q.get("damper", "none")][0] for q in par])[qi]
        dfr = np.array([DAMPERS[q.get("damper", "none")][1] for q in par])[qi]
        kref = np.where(law == 0, np.maximum(kk, 1.0), Fp[:, u] / np.maximum(0.15 * ss, 1e-4))
        kref = np.where(pre[:, u] > 0, np.maximum(kref, kk), kref)
        cvis[:, u] = 2 * np.maximum(zf, dz) * np.sqrt(kref * m_g[g] / n_spr_g[g])
        Fstop = np.where(law == 0, pre[:, u] + kk * ss, Fp[:, u])
        ffr[:, u] = dfr * Fstop
        bk = [bump_k(q.get("bump", "b50_4"), D.b) for q in par]
        kb0[:, u] = np.array([x[0] for x in bk])[qi]; sbs[:, u] = np.array([x[1] for x in bk])[qi]
        gk = [grommet_k(q.get("grommet", "none"), D.b) for q in par]
        kg[:, u] = np.array([x[0] for x in gk])[qi]
        eta = np.array([x[1] for x in gk])[qi]
        w_est = np.sqrt(np.maximum(kref, 1.0) * n_spr_g[g] / m_g[g])
        cg_[:, u] = np.where(kg[:, u] > 0, eta * kg[:, u] / np.maximum(w_est, 30.0), 0.0)
        latr[:, u] = el.get("lat", 0.0)
    kside = np.array([e.get("k", 0.0) for e in E] + [0.0])[:U]
    hx, hf = A._honey_norm(D)
    # contacts
    C = L["contacts"]; nC = len(C)
    cb = np.array([c["b"] for c in C], int); pc = np.array([c["p"] for c in C], float) * 1e-3
    rc = np.einsum("nij,cj->nci", R, pc - cgk[cb]); Pw = np.einsum("nij,cj->nci", R, pc)
    nobs = np.array([c["n"] for c in cases], float)[ci]
    hc = np.einsum("nci,ni->nc", Pw, nobs)
    h0 = np.min(hc, 1)
    reach = (hc - h0[:, None]).min(0) < 0.08                          # contacts that can touch in this batch
    keep = np.where(reach)[0]
    C = [C[q] for q in keep]; nC = len(C); cb = cb[keep]; rc = rc[:, keep]; Pw = Pw[:, keep]
    laws = []
    for q, c in enumerate(C):
        if c["law"][0] == "bump":
            laws.append(("t",) + A._curve_tab(c["law"][1], c.get("scale", 1.0)))
        elif c["law"][0] == "hard":
            laws.append(("t",) + A._curve_tab(A.HARD))
        else:
            Cm = c["law"][1]; kn = 1.0 / np.maximum(np.einsum("ni,ij,nj->n", nobs, Cm, nobs), 1e-9)
            laws.append(("k", np.minimum(kn, SLOPE_CAP)))
    v0c = np.array([c["v"] for c in cases], float)[ci]
    grav = np.array([c.get("grav", True) for c in cases])[ci]
    gvec = np.where(grav[:, None], np.array([0, 0, -G0]), 0.0)
    spd = -np.einsum("ni,ni->n", v0c, nobs)
    x = np.zeros((N, K, 3)); v = np.repeat(v0c[:, None], K, 1).copy(); th = np.zeros((N, K, 3)); w = np.zeros((N, K, 3))
    # time step from the stiffest path on the lightest body, its lever included
    om = 0.0; kmax = max(K_STOP, SLOPE_CAP, K_PIN, K_BUSH, K_ARM, float(kb0.max()) * 8 if U else 0.0)
    for k in range(K):
        rho = math.sqrt(max(np.linalg.eigvalsh(Ik[k]).min(), 1e-15) / mk[k])
        lev = max([np.linalg.norm(ap[u] - cgk[k]) for u in range(U) if sb[u] == k] + [np.linalg.norm(ar[u] - cgk[k]) for u in range(U) if s0b[u] == k]
                  + [np.linalg.norm(pc[q] - cgk[k]) for q in range(len(pc)) if L["contacts"][q]["b"] == k] + [0.0])
        om = max(om, math.sqrt(kmax / mk[k]) * max(1.0, lev / rho))
    dt = min(2.0e-5, 0.4 / om)
    t_end = t_end or ((0.45 if D.b == "scout" else 0.55) if long else (0.11 if D.b == "scout" else 0.15))
    nst = int(t_end / dt)
    Fr = np.zeros((N, max(U, 1))); Fc = np.zeros(N); amax = np.zeros(N); cmx = np.zeros((N, max(U, 1)))
    vn_max = np.full(N, -1e9); depth = np.zeros(N); pose = np.zeros((N, max(K - 1, 1), 6)); contacted = np.zeros(N, bool)
    xm = np.zeros((N, nC)); Fm = np.zeros((N, nC)); sxm = np.zeros((N, max(U, 1))); sFm = np.zeros((N, max(U, 1)))
    g_s = np.zeros((N, max(U, 1))); Eg = np.zeros(N); Etot = np.zeros(N); c_prev = np.zeros((N, max(U, 1)))
    bump_on = np.zeros((N, max(U, 1)), bool); Fbump = np.zeros(N); Flat_bush = np.zeros(N)
    incont = np.zeros(N, bool); lift = np.zeros(N, int); bounce = np.zeros(N); t_lift = np.full(N, -1.0)
    Frec = np.zeros((N, max(U, 1), 3)) if rec else None
    onehot = np.zeros((U, K)); onehot[np.arange(U), sb] = 1.0
    onehot0 = np.zeros((U, K)); onehot0[np.arange(U), s0b] = 1.0
    ch = np.zeros((nC, K)); ch[np.arange(nC), cb] = 1.0
    rig = np.isin(cb, list(L.get("F_bodies", {0})))
    core = L.get("core", 0)
    guide_of = {}
    for u, el in enumerate(E):
        if el["kind"] == "bush":
            guide_of[u] = max(q for q in range(u) if E[q].get("guide") and E[q]["b"] == el["b"])
    bush_ix = np.array(list(guide_of.keys()), int); bush_g = np.array(list(guide_of.values()), int)
    diverged = np.zeros(N, bool)
    for step in range(nst):
        t = step * dt
        if U:
            xp = x[:, sb] + np.cross(th[:, sb], rp); vp = v[:, sb] + np.cross(w[:, sb], rp)
            xr = x[:, s0b] + np.cross(th[:, s0b], rr); vr = v[:, s0b] + np.cross(w[:, s0b], rr)
            dd = xp - xr; dv = vp - vr
            # guided, pad, bush, side: along the rigid axis; ball and link: the current line between the ends
            vv = v0 + dd; Ln = np.linalg.norm(vv, axis=2); un = vv / np.maximum(Ln, 1e-9)[..., None]
            c_lin = np.einsum("nui,nui->nu", dd, ew); cd_lin = np.einsum("nui,nui->nu", dv, ew)
            c_geo = L0 - Ln; cd_geo = -np.einsum("nui,nui->nu", dv, un)
            c = np.where(geo[None], c_geo, c_lin); cd = np.where(geo[None], cd_geo, cd_lin)
            back = np.where(geo[None, :, None], un, -ew)                # the direction a compressive force pushes the piece
            dl = dd - c_lin[..., None] * ew; dlv = dv - cd_lin[..., None] * ew
            # the spring law on its own compression cs (the grommets take g of the total in series)
            cs = c - g_s
            def law(cs_):
                F_lin = np.minimum(K_TOP * cs_, pre + kax * cs_ + (kdu - 1) * kax * np.maximum(cs_ - 0.6 * sax, 0.0))
                xpl = np.maximum(cs_, 0.0) / np.maximum(sax, 1e-9)
                F_pl = np.where(cs_ > 0, Fp * np.minimum(xpl / 0.06, 1.0), K_TOP * cs_)
                F_hn = np.where(cs_ > 0, Fp * np.interp(np.minimum(xpl, hx[-1]), hx, hf), K_TOP * cs_)
                F_ = np.where(lawc == 0, F_lin, np.where(lawc == 1, F_pl, F_hn))
                xb = np.maximum(cs_ - sax, 0.0)                         # past the travel: the bump stop, then solid
                Fb_ = np.where(sbs > 0, kb0 * xb / np.maximum(1 - xb / np.maximum(sbs / 0.55 * 0.6, 1e-9), 0.12), 0.0)
                Fb_ = Fb_ + K_STOP * np.maximum(xb - sbs, 0.0)
                return F_ + Fb_, xb > 0
            Fs, onb = law(cs)
            if kg.any():                                                # the grommets: K-V in series, one implicit step
                Fs2, _ = law(cs + 1e-6)
                kl = np.maximum((Fs2 - Fs) / 1e-6, 0.0)
                gd = (Fs - kg * g_s) / np.maximum(kl + kg + cg_ / dt, 1e-9)
                gd = np.where(kg > 0, gd, 0.0)
                g_s = g_s + gd
                cs = c - g_s; Fs, onb = law(cs)
                Eg += np.sum(cg_ * (gd / dt) ** 2 * dt, 1)
            Fs = Fs + cvis * (cd - (gd / dt if kg.any() else 0.0)) + ffr * np.tanh(cd / 0.02)
            if pad.any():                                               # a pad works sideways too (shear, lat x its rate)
                kl_pad = latr * np.maximum(kax, Fp / np.maximum(0.3 * sax, 1e-4))
            Fa = np.where(is_spr[None], Fs, 0.0)
            Fa = np.where(is_link[None], K_ARM * c, Fa)
            Fa = np.where(is_bush[None] | is_side[None] | is_pin[None], 0.0, Fa)
            # sideways: guided springs and bushings (stiff), pads (shear), side (the pivots), pins (all three)
            Fl = np.zeros_like(dd)
            gl = (is_spr & (mode == "guided")) | is_bush
            Fl = Fl + np.where(gl[None, :, None], K_BUSH * dl + 0.02 * math.sqrt(K_BUSH * 0.05) * dlv, 0.0)
            if pad.any():
                Fl = Fl + np.where(pad[None, :, None], kl_pad[..., None] * dl, 0.0)
            Fl = Fl + np.where(is_side[None, :, None], (kside[None] * c_lin)[..., None] * ew, 0.0) - np.where(is_side[None, :, None], 0.0, 0.0)
            Fl = Fl + np.where(is_pin[None, :, None], K_PIN * dd, 0.0)
            # guide friction: mu x the sideways load at its two bushings, against the slide
            if len(bush_ix):
                fl_n = np.linalg.norm(Fl, axis=2)
                fsum = fl_n[:, bush_g] + fl_n[:, bush_ix]
                Fa[:, bush_g] += MU_G * fsum * np.tanh(cd[:, bush_g] / 0.01)
                Flat_bush = np.maximum(Flat_bush, fsum.max(1))
            fp = Fa[..., None] * back - np.where(is_side[None, :, None], (kside[None] * c_lin)[..., None] * ew + 0 * Fl, Fl) * 0 - Fl
            fp = np.where(is_side[None, :, None], -(kside[None] * c_lin)[..., None] * ew, fp)
        xc = x[:, cb] + np.cross(th[:, cb], rc); vc = v[:, cb] + np.cross(w[:, cb], rc)
        pen = h0[:, None] - np.einsum("nci,ni->nc", Pw + xc, nobs)
        fn = np.zeros((N, nC))
        for q, lw in enumerate(laws):
            p_ = np.maximum(pen[:, q], 0.0)
            if lw[0] == "k":
                fn[:, q] = lw[1] * p_
                continue
            _, lx, lf, sl = lw
            Fl_ = np.where(p_ > lx[-1], lf[-1] + (p_ - lx[-1]) * sl, np.interp(p_, lx, lf))
            load = p_ >= xm[:, q]
            xm[:, q] = np.maximum(xm[:, q], p_); Fm[:, q] = np.where(load, Fl_, Fm[:, q])
            Fu = Fm[:, q] * np.clip((p_ - 0.5 * xm[:, q]) / np.maximum(0.5 * xm[:, q], 1e-12), 0.0, 1.0)
            fn[:, q] = np.where(pen[:, q] > 0, np.where(load, Fl_, np.minimum(Fl_, Fu)), 0.0)
        vcn = np.einsum("nci,ni->nc", vc, nobs); vt = vc - vcn[..., None] * nobs[:, None]
        vtn = np.linalg.norm(vt, axis=2)
        fn = fn + np.where(pen > 0, 0.02 * np.sqrt(np.maximum(fn, 0) * 1e3) * np.maximum(-vcn, 0), 0.0)   # contact damping (E)
        fc = fn[..., None] * nobs[:, None] - 0.6 * fn[..., None] * vt / np.maximum(vtn, 0.01)[..., None]
        Fb = np.einsum("nci,ck->nki", fc, ch); Tb = np.einsum("nci,ck->nki", np.cross(rc, fc), ch)
        if U:
            Fb += np.einsum("nui,uk->nki", fp, onehot); Fb -= np.einsum("nui,uk->nki", fp, onehot0)
            Tb += np.einsum("nui,uk->nki", np.cross(rp, fp), onehot); Tb -= np.einsum("nui,uk->nki", np.cross(rr, fp), onehot0)
        a = Fb / mk[None, :, None] + gvec[:, None]
        al = np.einsum("nkij,nkj->nki", Iinv, Tb)
        v += a * dt; w += al * dt; x += v * dt; th += w * dt
        if U:
            fmag = np.linalg.norm(fp, axis=2)
            Fr = np.maximum(Fr, fmag); cmx = np.maximum(cmx, cs)
            bump_on |= onb & is_spr[None]
            Fbump = np.maximum(Fbump, np.max(np.where(onb & is_spr[None], fmag, 0.0), 1))
            if rec:
                upd = fmag >= Fr - 1e-9
                Frec = np.where(upd[..., None], -np.einsum("nji,nuj->nui", R, fp), Frec)      # on the rigid part, body axes
            if K > 1:
                ratio = np.max(np.where(is_spr[None], cs / np.maximum(sax, 1e-9), 0.0), 1)
                deeper = ratio > depth
                if deeper.any():
                    depth = np.maximum(depth, ratio)
                    rel = x[:, 1:] - x[:, :1] - np.cross(th[:, :1], np.einsum("nij,kj->nki", R, cgk[1:] - cgk[0]))
                    pose[deeper] = np.concatenate([rel, th[:, 1:] - th[:, :1]], 2)[deeper]
        if rig.any():
            Fc = np.maximum(Fc, np.max(np.where(rig[None], np.linalg.norm(fc, axis=2), 0.0), 1))
        amax = np.maximum(amax, np.linalg.norm(a[:, core] - gvec, axis=1) / G0)
        anyc = np.any(pen > 0, 1)
        contacted |= anyc
        vn = np.einsum("ni,ni->n", np.einsum("k,nki->ni", mk, v) / mk.sum(), nobs)
        vn_max = np.where(contacted, np.maximum(vn_max, vn), vn_max)
        # lift-offs: the whole drone leaves the floor or the wall after touching (a bounce), its rebound height
        off = contacted & incont & ~anyc
        lift += off & (vn > 0.03)
        bounce = np.where(off & grav, np.maximum(bounce, np.maximum(vn, 0) ** 2 / (2 * G0)), bounce)
        incont = anyc
        if step % 200 == 0:
            bad = ~np.isfinite(x).all((1, 2)) | (np.abs(x).max((1, 2)) > 1.0)
            if bad.any():
                diverged |= bad; x[bad] = 0; v[bad] = 0; th[bad] = 0; w[bad] = 0
    out = dict(qi=qi, ci=ci, F=np.maximum(Fr.max(1), Fc), Fstrut=Fr.max(1), Fcont=Fc, a=amax, cmax=cmx,
               e=np.maximum(vn_max, 0.0) / np.maximum(spd, 1e-6), pose=pose, depth=depth, dt=dt, steps=nst,
               bump=bump_on.any(1), Fbump=Fbump, lift=lift, bounce=bounce * 1e3, Eg=Eg, Fbush=Flat_bush, diverged=diverged)
    out["Etot"] = 0.5 * Mtot * spd ** 2
    if rec:
        out["Frec"] = Frec; out["Fpk"] = Fr
    return out


# ============================================================================================================ cases
def landing_cases(h_cm, azs=(0, 45, 90, 135, 180)):
    v = math.sqrt(2 * G0 * h_cm / 100); out = []
    for t, az_ in ((30, azs), (15, (0,)), (0, (0,))):
        for az in az_:
            out.append(dict(name=f"drop {h_cm:g} cm tilt{t} az{az}", R=A.rot_tilt(t, az), n=np.array([0, 0, 1.0]),
                            v=np.array([0, 0, -v]), grav=True, h=h_cm, kind="land"))
    return out


def drift_cases():
    v = math.sqrt(2 * G0 * H_T / 100)
    return [dict(name=f"drift {DRIFT} m/s az{az}", R=A.rot_tilt(15, az), n=np.array([0, 0, 1.0]),
                 v=np.array([DRIFT * math.cos(math.radians(az)), DRIFT * math.sin(math.radians(az)), -v]), grav=True, h=H_T, kind="land")
            for az in (0, 90)]


def side_cases(face, speeds=(0.75, 1.5, 2.25, 3.0), kinds=("level", "top first", "bottom first", "glancing")):
    d = np.array([FACE_D[face][0], FACE_D[face][1], 0.0]); z = np.array([0, 0, 1.0]); t = np.cross(z, d)
    dirs = {"level": d, "top first": _unit(d + 0.577 * z), "bottom first": _unit(d - 0.577 * z), "glancing": _unit(d + 0.577 * t)}
    return [dict(name=f"{face} {k} {vv} m/s", R=np.eye(3), n=-dirs[k], v=vv * dirs[k], grav=False, h=vv, kind="side", face=face, sub=k)
            for vv in speeds for k in kinds]


def all_side_cases(speeds=(0.75, 1.5, 2.25, 3.0)):
    out = []
    for f in ("nose", "left", "tail"):
        out += side_cases(f, speeds)
    for diag in ((1, 1), (-1, 1)):                                    # the corners between faces
        d = _unit([diag[0], diag[1], 0.0])
        for vv in speeds:
            out.append(dict(name=f"corner {diag} {vv} m/s", R=np.eye(3), n=-d, v=vv * d, grav=False, h=vv, kind="side", face="corner", sub="level"))
    return out


def _safe(hs, us):
    return A._safe(hs, us)


def score_land(cs, u):
    hs = sorted({c["h"] for c in cs if c["kind"] == "land" and "drift" not in c["name"]})
    uh = [max(u[i] for i, c in enumerate(cs) if c["h"] == h and c["kind"] == "land") for h in hs]
    i30 = [i for i, c in enumerate(cs) if c["h"] == H_T and c["kind"] == "land"]
    wi = max(i30, key=lambda i: u[i])
    return dict(h_safe=round(_safe(hs, uh), 1), u30=round(float(u[wi]), 3), worst=cs[wi]["name"])


def score_side(cs, u):
    vs = sorted({c["h"] for c in cs if c["kind"] == "side"})
    uv = [max(u[i] for i, c in enumerate(cs) if c["h"] == v and c["kind"] == "side") for v in vs]
    i15 = [i for i, c in enumerate(cs) if c["h"] == V_SIDE and c["kind"] == "side"]
    wi = max(i15, key=lambda i: u[i])
    return dict(v_safe=round(math.sqrt(_safe([v * v for v in vs], uv)), 2), u15=round(float(u[wi]), 3), worst_side=cs[wi]["name"])


def tol_of(res):
    t = []
    if "h_safe" in res:
        t.append(res["h_safe"] / H_T)
    if "v_safe" in res:
        t.append((res["v_safe"] / V_SIDE) ** 2)
    return round(min(t), 3)


# ============================================================================================================ the grid
def energy_share(D, P, S):
    """the energy one spring must hold for the design case, and how many share it (E): the bottom, a 30 cm drop on the
    effective mass at one foot; a face, a 1.5 m/s hit on the effective mass at its middle"""
    if P["name"] == "bottom":
        foot = A.CAL[D.b]["F"][0]; i = D.nn.index(foot)
        me = D.m_eff(D.cX[D.contacts.index(D.bump[i][0])], [0, 0, -1.0]) * 1e-3
        E = me * G0 * H_T / 100
    else:
        me = D.m_eff(np.mean(P["nodes"], 0), P["e"]) * 1e-3
        E = 0.5 * me * V_SIDE ** 2
    share = {"guide1": 1, "guide2": 1.5, "guide3": 1.5, "hinge": 1, "boat": 1, "boat2": 1.5, "coilover4": 2, "hexapod": 3,
             "pads": 2, "legs8": 1.5}[S["scheme"]]
    if S["scheme"] in ("boat", "boat2"):
        share *= 0.8                                                  # the diagonal's motion ratio (E)
    return E * 1e3, share                                             # mJ


def grid(D, P, S, forms=FIELD_FORMS):
    """the coarse grid: travel (pad height or coil free length follow it) x rate or force level x preload, one bump stop"""
    Emj, share = energy_share(D, P, S)
    out = []
    for f in forms:
        F = FORMS[f]
        travels = (6.0, 10.0, 15.0, 22.0) if F["law"] == "lin" else (8.0, 12.0, 18.0, 25.0)
        for s in travels:
            if F["law"] == "lin":
                k0 = 2 * Emj / share / (0.85 * s) ** 2
                for mult in (0.5, 1.0, 2.0):
                    for pre in ((0.0, 0.5) if F["fam"] == "spring" else (0.0, 0.3)):
                        for dmp in (("none", "elast") if f == "mw_helix" else ("none",)):
                            out.append(dict(form=f, k=round(k0 * mult * (1 - 0.6 * pre), 3), s=s, pre=pre, Fp=0.0, damper=dmp,
                                            bump="b50_4", grommet="none", dual=1.0, mult=mult))
            else:
                F0 = Emj / share / (0.85 * s)
                for mult in (0.6, 0.85, 1.2, 1.7):
                    out.append(dict(form=f, k=0.0, s=s, pre=0.0, Fp=round(F0 * mult, 2), damper="none",
                                    bump="b80_3" if F["law"] == "honey" else "b50_4", grommet="none", dual=1.0, mult=mult))
    return out


def refine(rows, n_best=4):
    """around the best rows (and the best of each form): every bump stop, a dual-rate stack, every damper, finer rate"""
    keyf = lambda r: (-min(r["tol"], 1.0), r["strut_g"])           # noqa: E731
    pick = sorted(rows, key=keyf)[:n_best]
    for f in {r["form"] for r in rows}:
        pick.append(sorted([r for r in rows if r["form"] == f], key=keyf)[0])
    out = {}
    base_keys = ("form", "k", "s", "pre", "Fp", "damper", "bump", "grommet", "dual", "mult")
    for r in pick:
        b = {k: r[k] for k in base_keys}
        F = FORMS[b["form"]]
        vars_ = []
        for bp in BUMPS:
            vars_.append(dict(b, bump=bp))
        for m_ in (0.8, 1.25):
            if F["law"] == "lin":
                vars_.append(dict(b, k=round(b["k"] * m_, 3), mult=b["mult"] * m_))
            else:
                vars_.append(dict(b, Fp=round(b["Fp"] * m_, 2), mult=b["mult"] * m_))
        if F["law"] == "lin" and F["fam"] == "spring":
            vars_.append(dict(b, dual=2.5, k=round(b["k"] * 0.7, 3)))
            for dm in DAMPERS:
                vars_.append(dict(b, damper=dm))
        for v_ in vars_:
            out[json.dumps(v_, sort_keys=True)] = v_
    return list(out.values())


def elem_g(D, L, P_by_group):
    """the struts' grams: springs, dampers, bump stops, grommets and hardware (E)"""
    g = 0.0; detail = {}
    for el in L["elems"]:
        g += el.get("hw", 0.0)
        if el["kind"] != "spr":
            continue
        p = P_by_group.get(el["group"]) or P_by_group.get("main")
        g += spring_g(p, D.b) + DAMPERS[p.get("damper", "none")][2] * SC[D.b]
        g += bump_k(p.get("bump", "b50_4"), D.b)[2] + grommet_k(p.get("grommet", "none"), D.b)[2]
    n_att = len({tuple(np.round(el["ar"], 0)) for el in L["elems"] if el["kind"] in ("spr", "link", "pin")})
    g += 0.4 * SC[D.b] * n_att                                       # a boss on the rigid part at each attach (E)
    return g


def modes6(D, L, P_by_group, grommets=True):
    """each floating piece's six modes on its struts at rest (the rigid part held): preloaded springs sit on their seats
    (stiff, the grommets in series), the rest on their rates; Hz"""
    out = {}
    for bi in range(1, len(L["bodies"])):
        mf, cgf, If = L["bodies"][bi]; Kq = np.zeros((6, 6))
        for el in L["elems"]:
            if el["b"] != bi:
                continue
            p = P_by_group.get(el["group"]) or P_by_group.get("main") or {}
            r = (np.asarray(el["ap"]) - np.asarray(cgf)) * 1e-3
            J = np.hstack([np.eye(3), -np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])])
            e = _unit(el["e"]) if el["kind"] != "link" and el.get("mode") != "ball" else _unit(np.asarray(el["ap"]) - np.asarray(el["ar"]))
            ka = kl = 0.0
            if el["kind"] == "spr":
                F = FORMS[p["form"]]
                k = p["k"] * 1e3 if F["law"] == "lin" else p["Fp"] / max(0.06 * p["s"], 0.05) * 1e3
                if p.get("pre", 0) > 0 and F["law"] == "lin":
                    k = K_TOP
                kgr = grommet_k(p.get("grommet", "none"), D.b)[0] if grommets else 0.0
                if kgr > 0:
                    k = 1.0 / (1.0 / k + 1.0 / kgr)
                ka = k
                kl = K_BUSH if el.get("mode") == "guided" else (el.get("lat", 0.0) * k if el.get("mode") == "pad" else 0.0)
            elif el["kind"] == "bush":
                kl = K_BUSH
            elif el["kind"] == "link":
                ka = K_ARM
            elif el["kind"] == "side":
                ka = el["k"]
            elif el["kind"] == "pin":
                ka = kl = K_PIN
            Kq += J.T @ (ka * np.outer(e, e) + kl * (np.eye(3) - np.outer(e, e))) @ J
        Mq = np.zeros((6, 6)); Mq[:3, :3] = np.eye(3) * mf * 1e-3; Mq[3:, 3:] = np.asarray(If) * 1e-9
        w2 = np.sort(np.linalg.eigvals(np.linalg.solve(Mq, Kq + np.eye(6) * 1e-6)).real)
        f = np.sqrt(np.maximum(w2, 0)) / (2 * math.pi)
        out[bi] = [round(float(q), 1) for q in f]
    return out


def wash(D, G, L, P_by_group=None, pieces_rods=None):
    """thrust lost to what sits in each prop's wash (E): every rod, node, strut and spring inside the wash cylinder below the
    prop (the slipstream contracting to 0.71 r), its drag C_d 1.2 at the local wash speed (actuator disc: v_i (1 + z /
    sqrt(r^2 + z^2))) over the thrust 2 rho A v_i^2; returns % per prop (worst) and the blocked area (mm2)"""
    X = D.X; rem = set(L["remove"]) if L else set()
    segs = []                                                         # (a, b, diameter)
    for k, m in enumerate(D.data["members"]):
        if k in rem:
            continue
        i, j = int(m["i"]), int(m["j"])
        if i in D.side and j in D.side:
            continue                                                  # the core and arms are the same in every layout
        segs.append((X[i], X[j], float(D.sec[m["section"]].get("d_out", 3.0))))
    if L:
        bo = {p["b"]: p for p in L["pieces"]}
        for rods in (pieces_rods or []):
            for a, b_ in rods:
                segs.append((np.asarray(a), np.asarray(b_), 3.0))
        for el in L["elems"]:
            dia = {"spr": 9.0, "bush": 0.0, "link": 3.0, "side": 0.0, "pin": 6.0}.get(el["kind"], 3.0) * math.sqrt(SC[D.b])
            if dia > 0:
                segs.append((np.asarray(el["ap"]), np.asarray(el["ar"]), dia))
    worst = 0.0; area_w = 0.0
    for c, ax, r, ht in D.props:
        loss = 0.0; area = 0.0
        for a, b_, dia in segs:
            n = max(2, int(np.linalg.norm(b_ - a) / 2.0))
            for s_ in np.linspace(0, 1, n):
                p = a + s_ * (b_ - a); rel = p - c; z = -float(rel @ ax)
                if z < 2.0 or z > 4 * r:
                    continue
                rad = np.linalg.norm(rel + z * ax); rw = r * (0.71 + 0.29 * math.exp(-z / (0.5 * r)))
                if rad < rw:
                    dA = dia * np.linalg.norm(b_ - a) / (n - 1)
                    vr = 1 + z / math.sqrt(r * r + z * z)
                    loss += 1.2 * dA * vr * vr / (4 * math.pi * r * r); area += dA
        worst = max(worst, loss); area_w = max(area_w, area)
    return dict(loss_pct=round(100 * worst, 2), area_mm2=round(area_w, 0))


def clearance(D, G, L, pose, Pieces):
    """the least gaps (mm) at the deepest pose: each floating piece's rods to the props, to the rigid cage, and between
    pieces (a clash)"""
    out = dict(prop=None, rigid=None, clash=None)
    rigid = np.array([D.X[i] for i in G.top + G.hub] + [D.X[D.nn.index(n)] for n in ("P0", "P1", "P2", "P3") if n in D.nn])
    moved = {}
    for (Pc, bi) in Pieces:
        q = np.asarray(pose[bi - 1]); cg = np.asarray(L["bodies"][bi][1])
        pts = []
        for a, b_ in Pc["rods"]:
            for s_ in np.linspace(0, 1, 6):
                pts.append(a + s_ * (b_ - a))
        P_ = np.array(pts); P_ = P_ + q[:3] * 1e3 + np.cross(q[3:], P_ - cg)
        moved[bi] = P_
        gp = 1e9
        for c, ax, r, ht in D.props:
            rel = P_ - c; za = rel @ ax; rad = np.linalg.norm(rel - np.outer(za, ax), axis=1)
            da, dr = np.abs(za) - ht, rad - r
            d = np.where((da <= 0) & (dr <= 0), np.maximum(da, dr), np.hypot(np.maximum(da, 0), np.maximum(dr, 0)))
            gp = min(gp, float(d.min()))
        gr = float(np.min(np.linalg.norm(P_[:, None] - rigid[None], axis=2)))
        out["prop"] = round(gp, 1) if out["prop"] is None else min(out["prop"], round(gp, 1))
        out["rigid"] = round(gr, 1) if out["rigid"] is None else min(out["rigid"], round(gr, 1))
    ks = list(moved)
    for a in range(len(ks)):
        for b_ in range(a + 1, len(ks)):
            g = float(np.min(np.linalg.norm(moved[ks[a]][:, None] - moved[ks[b_]][None], axis=2)))
            out["clash"] = round(g, 1) if out["clash"] is None else min(out["clash"], round(g, 1))
    return out


# ============================================================================================================ field
def piece_cases(P):
    if P["name"] == "bottom":
        return [c for h in (20, 30, 45, 70) for c in landing_cases(h)] + drift_cases()
    return side_cases(P["name"])


def make_piece(G, which, s_side=12.0, split="low"):
    if which == "bottom":
        return piece_bottom(G, bumper="none")
    z_l = {"low": G.zb + 12.0, "mid": G.zb + 0.35 * (G.zt - G.zb), "high": G.zb + 0.6 * (G.zt - G.zb)}[split]
    return piece_face(G, which, s_side, z_l)


def run_piece(D, G, cal, which, sch, forms=FIELD_FORMS, split="low", log=print, keep=40):
    P = make_piece(G, which, split=split)
    if which == "bottom" and sch in ("guide1", "boat", "boat2"):
        P = piece_bottom(G, bumper="none", hub=True)
    S = scheme(G, P, sch)
    L = assemble(G, [(P, S, "main")])
    cs = piece_cases(P)
    rows = []; t0 = time.time()
    def batch(Pg):
      chunk = max(1, int(2400 / len(cs)))
      for q0 in range(0, len(Pg), chunk):
        Pq = Pg[q0:q0 + chunk]
        r = simulate(D, L, [{"main": p} for p in Pq], cs)
        for qq, p in enumerate(Pq):
            sel = np.where(r["qi"] == qq)[0]
            u = np.maximum(r["F"][sel] / cal["F_cap"], r["a"][sel] / cal["a_cap"])
            u = np.where(r["diverged"][sel], 9.0, u)
            res = score_land(cs, u) if which == "bottom" else score_side(cs, u)
            res["tol"] = tol_of(res)
            i_t = [i for i, c in enumerate(cs) if c["h"] in (H_T, V_SIDE) and "drift" not in c["name"]]
            dk = int(sel[int(np.argmax(r["depth"][sel]))])
            g = elem_g(D, L, {"main": p}) - P["new_g"] * 0 + 0.0
            # where the bump stop starts (lowest ladder step on which it is touched) and its peak there
            hb = None
            for h in sorted({c["h"] for c in cs}):
                ix = [i for i, c in enumerate(cs) if c["h"] == h]
                if r["bump"][sel][ix].any():
                    hb = h; break
            lad = sorted({c["h"] for c in cs if "drift" not in c["name"]})
            u_lad = [round(float(max(u[i] for i, c in enumerate(cs) if c["h"] == h and "drift" not in c["name"])), 3) for h in lad]
            F_lad = [round(float(max(r["F"][sel][i] for i, c in enumerate(cs) if c["h"] == h)), 0) for h in lad]
            a_lad = [round(float(max(r["a"][sel][i] for i, c in enumerate(cs) if c["h"] == h)), 1) for h in lad]
            u_drift = round(float(max([u[i] for i, c in enumerate(cs) if "drift" in c["name"]] + [0.0])), 3)
            row = dict(p, **res, lad=lad, u_lad=u_lad, F_lad=F_lad, a_lad=a_lad, u_drift=u_drift,
                       strut_g=round(g, 2), F30=round(float(r["F"][sel][i_t].max()), 0),
                       a30=round(float(r["a"][sel][i_t].max()), 1), e30=round(float(r["e"][sel][i_t].max()), 3),
                       travel_used=round(float(r["cmax"][sel].max()) * 1e3, 1), bump_from=hb,
                       Fbump=round(float(r["Fbump"][sel].max()), 0), Fbush=round(float(r["Fbush"][sel].max()), 0),
                       pose=r["pose"][dk].tolist())
            row["modes"] = modes6(D, L, {"main": p})[1]
            rows.append(row)
    batch(grid(D, P, S, forms))
    batch(refine(rows))
    for row in rows:
        row["piece_g"] = round(row["strut_g"] + P["new_g"] - G.members_g(L["remove"]) * 0 + P["feet_dg"], 2)
    rows.sort(key=lambda r: (-min(r["tol"], 1.0), r["piece_g"]))
    best = rows[:3]
    for r_ in best:
        r_["clear"] = clearance(D, G, L, r_["pose"], [(P, 1)])
    for r_ in rows[3:]:
        r_.pop("pose", None)
    meta = dict(piece=which, scheme=sch, count=S["count"], notes=S["notes"], piece_mass=round(P["body"][0], 1),
                new_g=round(P["new_g"], 1), removed=len(P["remove"]), removed_g=round(G.members_g(P["remove"]), 1),
                feet_dg=round(P["feet_dg"], 1), n_rows=len(rows), n_cases=len(cs), secs=round(time.time() - t0, 1),
                wash=wash(D, G, L, pieces_rods=[P["rods"]]), split=split)
    if which != "bottom":
        meta.update(o=round(P["o"], 1), width_add=round(P["width_add"], 1))
    return meta, rows[:keep]


def calib(drone, log=print):
    """the capacities on today's drone (all bumpers on, as the frame model ran it)"""
    return A.calibrate(A.Drone(drone, keep_top=True), log)


def field(drone, which, schemes=None, log=print):
    D = A.Drone(drone); G = Geo(D); cal = calib(drone, log)
    path = os.path.join(RESULTS, f"armor_split_{D.b}.json")
    out = json.load(open(path)) if os.path.exists(path) else {}
    out.update(drone=drone, cal=cal, total_g=round(D.total, 1), total_today_g=round(D.total_today, 1),
               top_bumper_g=round(D.top_bumper_g, 1), tag="F reduced model calibrated on the frame model (joint picks on); grams E")
    out.setdefault("pieces", [])
    done = {(x["piece"], x["scheme"], x.get("split", "low")) for x in out["pieces"]}
    kind = "bottom" if which == "bottom" else "face"
    for sch in (schemes or SCHEMES[kind]):
        if (which, sch, "low") in done:
            continue
        try:
            meta, rows = run_piece(D, G, cal, which, sch, log=log)
        except Exception:                                             # noqa: BLE001
            import traceback
            log(f"{which} {sch} ERROR {traceback.format_exc()[-900:]}"); continue
        out = json.load(open(path)) if os.path.exists(path) else out
        out.setdefault("pieces", []).append(dict(meta, rows=rows))
        json.dump(out, open(path, "w"), indent=0, default=float)
        b = rows[0]
        log(f"{which} {sch} ({meta['count']} struts): {meta['n_rows']} x {meta['n_cases']} in {meta['secs']} s; best tol {b['tol']} "
            f"{b['piece_g']:+.1f} g {b['form']} k {b['k']} Fp {b['Fp']} s {b['s']} pre {b['pre']} {b['damper']} {b['bump']} "
            f"F {b['F30']} a {b['a30']} e {b['e30']} bump from {b['bump_from']} modes {b['modes'][:2]} clear {b.get('clear')} wash {meta['wash']}")
    return out


if __name__ == "__main__":
    what = sys.argv[1]; drone = sys.argv[2]
    lg = open(os.path.join(os.environ.get("SM_LOG_DIR", "."), f"split_{what}_{SM.base(drone)}_{'_'.join(sys.argv[3:])[:40]}.log"), "a")

    def log(s):
        print(s, flush=True); lg.write(s + "\n"); lg.flush()
    if what == "field":
        field(drone, sys.argv[3], sys.argv[4:] or None, log)
    elif what == "smoke":
        D = A.Drone(drone); G = Geo(D); cal = calib(drone, log)
        log(f"top {[D.nn[i] for i in G.top]} hub {[D.nn[i] for i in G.hub]} mid {[D.nn[i] for i in G.mid]} zt {G.zt} zb {G.zb} node_avg {G.node_avg:.2f}")
        for which, sch in (("bottom", "guide1"), ("bottom", "boat"), ("bottom", "pads"), ("left", "guide2"), ("nose", "boat")):
            P = make_piece(G, which)
            if which == "bottom" and sch in ("guide1", "boat"):
                P = piece_bottom(G, hub=True)
            S = scheme(G, P, sch); L = assemble(G, [(P, S, "main")])
            cs = piece_cases(P)[:12] if which == "bottom" else side_cases(which, (1.5,))
            Pg = grid(D, P, S)[:4] + grid(D, P, S, ["tpu_honeycomb"])[:2]
            t0 = time.time(); r = simulate(D, L, [{"main": p} for p in Pg], cs)
            u = np.maximum(r["F"] / cal["F_cap"], r["a"] / cal["a_cap"])
            log(f"{which} {sch} ({S['count']}): m {P['body'][0]:.1f} g new {P['new_g']:.1f} rm {len(P['remove'])} {len(Pg)}x{len(cs)} "
                f"{time.time() - t0:.1f} s dt {r['dt']:.1e} u {np.round(u[:6], 2)} F {np.round(r['F'][:6])} a {np.round(r['a'][:6], 1)} "
                f"bump {r['bump'][:6]} e {np.round(r['e'][:6], 2)} g {round(elem_g(D, L, {'main': Pg[0]}), 1)} modes {modes6(D, L, {'main': Pg[0]})} "
                f"wash {wash(D, G, L, pieces_rods=[P['rods']])} notes {S['notes']}")
