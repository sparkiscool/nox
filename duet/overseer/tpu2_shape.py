"""Shape-first feet (6 Dec; duet/overseer/TPU_V2.md, section 11).

Spark, 6 Dec, on the 28 x 28 x 33 feet: "would it not make sense to choose a wider shape", "i just dont think we should be
designing around the feet but desining around whats the best for reducing the impact and then fitting it to the nodes", then
"because wouldent the best shape be a sphere". So this round picks the absorber's shape first, on the same landing model and
scores as section 10 (tpu2_soft.py), and fits it to the nodes after.

What is new against tpu2_soft (every number E unless tagged; the landing model F):
  the contact angle    every foot's law is taken at the angle th between its axis and the drop direction (v3.columns3 with
                       the platen tilted th, the pattern's off-axis plateau v3.kth), case by case, foot by foot; section 10
                       ran every foot at th 0. The splayed feet meet a flat floor at 15 deg, a 30 deg tilt up to 45 deg.
  the contact point    the ground meets each foot at its support point in that direction (the column's crown edge, the
                       sphere's point under its centre: the rolling contact), so the moment a foot puts on its node follows
                       the shape (the tip is tied to the node rigidly in rotation, frame.py iso spring k_rot)
  the saucer           a foot wider than the node face (R 12.2, M) stands on a rigid PCTG saucer bolted with the same two M3
                       (longer screws): its floor flat to the saucer rim, every column supported (no column over air), the
                       saucer rim a hard stop (a wide flat foot at a steep tilt meets it), 2.4 mm flange over the face
                       (DEFAULT), the foot 4.4 mm further out (2.0 dish + 2.4 flange, C)
  the shapes           v3's kinds and the general rule (layers, stop, step) at any th; square and oval columns; hollow
                       shells (solid walls, Reissner then Pogorelov: dome_model.shell's law) alone or over an infill core;
                       the round-3 node-centred crush dome (dome_model.lattice) re-tested; extra perimeters (walls > 1) as a
                       thin wall in parallel (a column: v3's bellows smear; a dome: a shell)
  the material         the feet are the foaming spool only (Spark 6 Dec, relayed: "we will just be using the foaming"):
                       Siraya Tech Flex TPU Air 65A-82A, one setting per nozzle temperature 230 / 240 / 250 / 260 / 270 C
                       with Siraya's flow for it (MATS: Shore, printed density, strength P from Siraya's TDS where it gives
                       them, E between); the solid's modulus scales by Gent's Shore law against TPU 95A (k), the lattice's
                       densification by the printed density over the filament's (d), grams by the printed density
  tuning               every lattice variant takes a set energy (E_t, 2.5 J main; 1.7 J soft and 3.75 J firm for the key
                       shapes, the one-foot 30 cm landing's share, F): its infill is the energy-best (Gibson-Ashby) one under
                       the lowest force cap that still takes E_t along the foot's own axis, so shapes and settings
                       meet the same landing at their lowest force; a solid-wall shell has no infill and runs as drawn
  laws               every variant's law at th 0 / 15 / 30 / 45 (E): duet/results/tpu2/shape/laws.json
  shape1 id          one variant on the landing model v2 (tpu2_soft.soft_one's scan, ladders, side hits, skids, bounce,
                     durability) with the per-case laws and contact points -> TPU2_SAVE/shape/<id>.json
  gh n ids           a GitHub Actions job (duet/gh_runs/overseer_tpu_shape.json)
  collect            -> duet/results/tpu2/shape/summary.json: the ranking (protect the drone: no foot past 85 % of its
                     stroke at 30 cm, then the drone's lowest worst utilisation, within 3 % the lighter), the pick, the best
                     per setting and per family flat and tilted; a foot's stress is reported, never gates
  clearance          the room round every bottom node's foot axis (the assembly's meshes, C): duet/results/tpu2/shape/room.json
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

from duet.overseer import tpu2 as T2, tpu2_field as TF, tpu2_soft as TS  # noqa: E402
from duet.bumpers import v3 as V3, v2 as V, rdome as RD  # noqa: E402
from duet.lib import dome_model as DM, geom as G  # noqa: E402

OUT = os.path.join(ROOT, "duet", "results", "tpu2", "shape")
SAVE = os.path.abspath(os.environ.get("TPU2_SAVE") or os.path.join(ROOT, "duet", "results", "tpu2"))
H0, HARD_FRAC, SAFE_MIN, TIE = TS.H0, TS.HARD_FRAC, TS.SAFE_MIN, TS.TIE
TH_STEP = 2.5                  # deg: laws and contact points on a 2.5 deg grid (E)
FACE_R = 12.2                  # mm: the bottom nodes' face (the dish rim 11.2 and the flat annulus round it, M: node meshes)
SAUCER_T = 2.4                 # DEFAULT: the saucer's PCTG flange over the node face
Z_SAUCER = RD.H_CUP + SAUCER_T  # the foot's floor over today's dish floor (C)
WALL_X = 0.42                  # mm: each perimeter past the first (0.4 nozzle, E)
FLAT_TH = 15.0                 # deg: the splayed feet meet a flat floor at 15 deg (C)


# ------------------------------------------------------------------------------------------------ v3 kinds this study adds
def _sq_top(X, Y, b, H, f):
    dx = np.maximum(0.0, np.abs(X) - (b - f)); dy = np.maximum(0.0, np.abs(Y) - (b - f))
    q = dx * dx + dy * dy
    return np.where(q <= f * f, H - f + np.sqrt(np.maximum(f * f - q, 0.0)), -1e9)


_ENV0, _EXT0, _STOPS0, _ENVS0 = V3.envelope_pts, V3.extent, V3.stops, V3.envelope


def _envelope_pts(s, X, Y, Z):
    k = s["kind3"]
    if k == "square":                      # half side a, rounded edges f (top and vertical edges)
        return (Z <= _sq_top(X, Y, s["a"], s["H"], s["f"])) & (Z >= 0.0)
    if k == "oval":                        # semi-axes a (x, the tilt's direction) and ay; a column's crown and fillet
        r = np.hypot(X, Y * s["a"] / s["ay"])
        return (Z <= V3._zcol(r, s["a"], s["H"], s["f"])) & (Z >= np.maximum(0.0, r - s["rf"]))
    return _ENV0(s, X, Y, Z)


def _extent(s):
    ra, zt = _EXT0(s)
    if s["kind3"] == "square":
        ra = s["a"] * math.sqrt(2.0) + 0.5
    elif s["kind3"] == "oval":
        ra = max(s["a"], s["ay"]) + 0.5
    return ra, zt


def _stops(s):
    """the screw heads and, on a saucer, its rim (r = saucer, z = 0: the foot's floor) in place of the dish's"""
    if not s.get("_saucer"):
        return _STOPS0(s)
    tt = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    rs = float(s["_saucer"])
    rim = np.stack([rs * np.cos(tt), rs * np.sin(tt), np.zeros(tt.shape)], axis=1)
    return np.vstack([V3.head_points(s), rim])


def _envelope(s):
    k = s["kind3"]
    if k == "square":
        b, H, f = s["a"], s["H"], s["f"]
        return G.rbox([-b, -b, -f - 1.0], [b, b, H], f, seg=24) ^ G.box([-b - 1, -b - 1, 0.0], [b + 1, b + 1, H + 1])
    if k == "oval":
        q = dict(s, kind3="column", rf=s["a"])
        return _ENVS0(q).scale([1.0, s["ay"] / s["a"], 1.0])
    return _ENVS0(s)


V3.envelope_pts, V3.extent, V3.stops, V3.envelope = _envelope_pts, _extent, _stops, _envelope


# ------------------------------------------------------------------------------------------------ the material
# Siraya Tech Flex TPU Air 65A-82A (Spark's spool, 6 Dec): a foaming TPU, softer and lighter the hotter it prints. Siraya's TDS
# (siraya.tech/pages/siraya-tech-flex-tpu-air-tds, P): printed part density ISO 845, Shore A ISO 7619, tensile yield and break
# X-Y ISO 527; 230 to 270 C; filament 1.15 g/cm3; no modulus given. TPU 95A: the round's own (dome_model: 1.20 g/cm3).
MATS = {
    "95A": dict(name="TPU 95A", T=None, shore=95, rho_g=1.20, yield_MPa=None, break_MPa=None, src="dome_model (E), Bambu TDS"),
    "air230": dict(name="Flex TPU Air at 230 C", T=230, shore=82, rho_g=1.00, yield_MPa=7.5, break_MPa=12.0, flow=0.90,
                   flow_range="85 to 90 %", src="E: Siraya gives no measured row at 230 C; 82A the spool's own upper bound "
                   "(65A-82A, P), density, yield and break extrapolated from 240 / 250 C toward the 1.15 filament (E); flow P"),
    "air240": dict(name="Flex TPU Air at 240 C", T=240, shore=78, rho_g=0.88, yield_MPa=6.3, break_MPa=10.3, flow=0.85,
                   flow_range="85 to 90 %", src="Siraya TDS (P)"),
    "air250": dict(name="Flex TPU Air at 250 C", T=250, shore=71, rho_g=0.70, yield_MPa=4.4, break_MPa=7.2, flow=0.68,
                   flow_range="65 to 70 %", src="Siraya TDS (P)"),
    "air260": dict(name="Flex TPU Air at 260 C", T=260, shore=68, rho_g=0.59, yield_MPa=3.4, break_MPa=5.0, flow=0.58,
                   flow_range="55 to 60 %", src="Siraya TDS (P)"),
    "air270": dict(name="Flex TPU Air at 270 C", T=270, shore=63, rho_g=0.51, yield_MPa=2.8, break_MPa=3.8, flow=0.53,
                   flow_range="50 to 55 %", src="Siraya TDS (P)"),
}
AIRS = ("air230", "air240", "air250", "air260", "air270")
AIR_FILAMENT = 1.15            # g/cm3, Siraya TDS (P)


def e_shore(S):
    """Young's modulus from Shore A (Gent 1958, the BS 903 / ASTM D2240 relation), MPa (E): used only as a ratio to 95A"""
    return 0.0981 * (56.0 + 7.62336 * S) / (0.137505 * (254.0 - 2.54 * S))


def mat(name):
    """dict(k: the lattice's plateau and the shell's modulus over TPU 95A's (the walls' modulus ratio: an elastomeric lattice
    collapses by elastic buckling, plateau ~ E_s rho^2, Gibson and Ashby; E), d: the wall's own solid fraction (the printed
    density over the filament's: a foamed wall densifies later, eps_d = 1 - ad rho d, E), g: printed density g/cm3 (P))"""
    m = dict(MATS[name or "95A"])
    m["k"] = 1.0 if (name or "95A") == "95A" else round(e_shore(m["shore"]) / e_shore(95.0), 4)
    m["d"] = 1.0 if (name or "95A") == "95A" else round(m["rho_g"] / AIR_FILAMENT, 4)
    return m


_PL0, _ED0 = V3.plateau, V3.eps_d
_MAT = dict(k=1.0, d=1.0)


def _plateau(p, rho, th=0.0):
    return _PL0(p, rho, th) * _MAT["k"]


def _eps_d(p, rho):
    return _ED0(p, rho * _MAT["d"])


V3.plateau, V3.eps_d = _plateau, _eps_d


class _Mat:
    def __init__(self, name):
        self.m = mat(name)

    def __enter__(self):
        self.old = dict(_MAT); _MAT.update(k=self.m["k"], d=self.m["d"]); return self.m

    def __exit__(self, *a):
        _MAT.update(self.old)


class _Face:
    """a saucer: the supported face is the saucer (R_FACE_D for the Overseer set to its rim) while columns are classified"""
    def __init__(self, s):
        self.r = s.get("_saucer")

    def __enter__(self):
        if self.r:
            self.old = RD.R_FACE_D["overseer"]; RD.R_FACE_D["overseer"] = float(self.r) + 0.01

    def __exit__(self, *a):
        if self.r:
            RD.R_FACE_D["overseer"] = self.old


# ------------------------------------------------------------------------------------------------ a shape spec
SHELLS = ("shell", "shellcore")
NODE_DOME = "rdome3"


def norm(p):
    q = dict(kind="column", pattern="honeycomb", wall=1.2, walls=1, step=None, saucer=None)
    q.update(copy.deepcopy(p))
    if q.get("layers") is None:
        q["layers"] = [[0.0, q.get("rho", 0.15)]]
    return T2.norm(q)


def footprint(p):
    """the foot's widest radius at its floor (C)"""
    k = p["kind"]
    if k == "square":
        return p["a"] * math.sqrt(2.0)
    if k == "oval":
        return max(p["a"], p["ay"])
    if k in ("dome", "ring", "shell", "shellcore"):
        R, H = p["R"], p["H"]
        return R if H >= R else math.sqrt(max(R * R - (R - H) ** 2, 0.0))
    if k == "spheroid":
        return p["A"]
    if k == NODE_DOME:
        return p["R"] * math.sin(math.radians(p["half"]))
    return p["a"]


def vs(p):
    """the v3 spec of a shape (the core's for a shell over a core), the saucer applied"""
    p = norm(p)
    k = p["kind"]
    lay = p["layers"]
    k3 = {"shellcore": "dome"}.get(k, k)
    kw = dict(rho=lay[-1][1], H=p["H"], a=p.get("a"), wall=p["wall"], name=p.get("name", "shape"))
    if len(lay) == 2 and lay[0][0] == 0.0 and lay[0][1] != lay[1][1]:
        kw.update(cap=lay[1][0], rho_cap=lay[0][1])
    for x in ("r_in", "at", "aw", "f", "R", "A", "C"):
        if p.get(x) is not None:
            kw[x] = p[x]
    s = V3.spec("overseer", k3, pattern=p["pattern"], **kw)
    if k3 in ("square", "oval"):
        s["kind3"] = k3
        if k3 == "oval":
            s["ay"] = float(p["ay"])
    if p.get("saucer"):
        fr = footprint(p)
        if k3 in ("dome", "ring"):
            R, H = s["R"], s["H"]
            s["rf"] = fr if H <= R else R                  # a cap meets the floor at its own edge; a taller sphere stands
            s["a"] = fr if H <= R else R                   # on its equator's cylinder (the bullet: no overhang)
            if H > R:
                s["kind3"] = "bullet"
        elif k3 == "spheroid":
            s["rf"] = s["a"] = float(s["A"])
        else:
            s["rf"] = s["a"] if k3 == "oval" else max(fr, s["a"])
        s["_saucer"] = round(fr + 0.5, 2)
    return s


def _bullet_pts(s, X, Y, Z):
    """a sphere's crown over a straight skirt to the saucer: the bullet"""
    r = np.hypot(X, Y)
    R, H = s["R"], s["H"]
    zc = H - R
    zo = np.where(r <= R, zc + np.sqrt(np.maximum(R * R - r * r, 0.0)), -1e9)
    return (r <= R) & (Z <= zo) & (Z >= 0.0)


_ENV1 = V3.envelope_pts


def _envelope_pts2(s, X, Y, Z):
    if s["kind3"] == "bullet":
        return _bullet_pts(s, X, Y, Z)
    return _ENV1(s, X, Y, Z)


def _envelope2(s):
    if s["kind3"] == "bullet":
        R, H = s["R"], s["H"]
        zc = H - R
        prof = [(0.0, 0.0), (R, 0.0), (R, zc)] + [(R * math.cos(t), zc + R * math.sin(t))
                                                  for t in np.linspace(0, math.pi / 2, 24)[1:]]
        return V3._revolve(prof)
    return _envelope(s)


V3.envelope_pts, V3.envelope = _envelope_pts2, _envelope2


def z_floor(p):
    return Z_SAUCER if norm(p).get("saucer") else 0.0


def shell_t(p):
    """a shell's wall: n perimeters (0.45 the first, 0.42 each after, E)"""
    return 0.45 + WALL_X * (max(int(p.get("walls", 1)), 1) - 1)


# ------------------------------------------------------------------------------------------------ the law at an angle
def _general(p, s, th, n_w=90):
    """tpu2.law_full (layers in series, a stop, a stepped top; columns over air at kfree) at the platen tilt th"""
    pat = p["pattern"]
    c = V3.columns3(dict(s, cap=None), th, dx=_dx(s))
    se, L, sup = c["se"].copy(), c["L"].copy(), c["sup"]
    r = np.hypot(c["x"], c["y"])
    z0 = float(c["c"][2])
    tp = V3.top(s)
    lay = p["layers"]
    st = p.get("stop")
    nl = len(lay) + (1 if st else 0)
    rho_col = np.zeros((len(L), nl)); h = np.zeros((len(L), nl)); ring = np.zeros(len(L), bool)
    if p.get("step"):
        rs, g, rr = p["step"][:3]
        ring = (r <= rs) if T2.step_inner(p) else (r > rs)
        se[ring] -= g
        L[ring] = np.maximum(L[ring] - g, 0.0)
    nn_ = c["n"]
    ze = (float(np.dot(c["c"], nn_)) + se - c["x"] * nn_[0]) / max(nn_[2], 1e-3)   # the entry's height (print axis: the
    zb = ze - L * nn_[2]                                                              # layers are horizontal)

    def fill(m, ly):
        for k, (dk, rho) in enumerate(ly):
            hi = tp - dk
            lo = tp - ly[k + 1][0] if k + 1 < len(ly) else -1e9
            h[m, k] = (np.clip(np.minimum(ze, hi) - np.maximum(zb, lo), 0.0, None) / max(nn_[2], 0.2))[m]
            rho_col[m, k] = rho
    inner = (r <= st[2]) if st else np.zeros(len(L), bool)
    fill(~inner, lay)
    if st:
        fill(inner, [x for x in lay if x[0] < st[0]] + [(float(st[0]), float(st[1]))])
    if p.get("step"):
        h[ring] = 0.0; h[ring, -1] = L[ring]; rho_col[ring, -1] = p["step"][2]
    keep = L > 1e-6
    s0 = float(c["s0"]); stroke = s0 - float(c["s_head"])
    if stroke < 1.0:
        return None, c
    ws = np.linspace(0.0, stroke, n_w)[1:]
    off = s0 - se
    rho_core = T2.main_rho(p)
    F = np.zeros(len(ws))
    hq = np.round(h / 0.08).astype(int)
    keys = {}
    for i in np.where(keep)[0]:
        nz = tuple((int(hq[i, k]), round(float(rho_col[i, k]), 4)) for k in range(nl) if hq[i, k] > 0)
        keys.setdefault((nz, bool(ring[i])), []).append(i)
    for (nz, _), idx in keys.items():
        idx = np.array(idx)
        d = ws[None, :] - off[idx][:, None]
        Lc = np.maximum(L[idx][:, None], 1e-6)
        e_all = np.clip(d / Lc, 0.0, 0.99)
        if len(nz) <= 1:
            rho = nz[0][1] if nz else rho_core
            sig = np.where(d > 0, V3.stress(pat, e_all, rho, th), 0.0)
        else:
            D = sum(hk * 0.08 * V3.eps_of_sig(pat, rk, th, T2.SIG) for hk, rk in nz)
            D = np.maximum.accumulate(D + 1e-12 * np.arange(len(D)))
            sig = np.where(d > 0, np.interp(d, D, T2.SIG), 0.0)
        rk = p["step"][2] if (p.get("step") and ring[idx[0]]) else rho_core
        kf = V3.PATTERNS[pat]["kfree"] * V3.plateau(pat, rk, th)
        sig = np.where(sup[idx][:, None], sig, V3.free(pat, e_all, rk, th, sig, kf))
        F += sig.sum(axis=0) * c["dA"]
    return [(float(w), float(f)) for w, f in zip(ws, F)], c


def _dx(s):
    ra = _extent(s)[0]
    return 0.4 if ra <= 15.5 else 0.5 if ra <= 20.5 else 0.6


def _support_cols(c):
    """the support point (x along the tilt, z along the axis, foot frame over the foot's floor) from the columns: the first
    column the platen meets (C)"""
    k = int(np.argmax(c["se"]))
    n = c["n"]
    x, y = float(c["x"][k]), float(c["y"][k])
    z = (float(np.dot(c["c"], n)) + float(c["se"][k]) - x * n[0] - y * n[1]) / max(n[2], 1e-3)
    return [round(x, 2), round(z, 2)]


def _shell_curve(R, t, w_end, n=60):
    """dome_model.shell's law (Reissner's start, Pogorelov's mirror buckling; nu 0.45, E 15 MPa at impact, E)"""
    E = DM.E_IMPACT * _MAT["k"]
    k = 2.31 * E * t ** 2 / (R * math.sqrt(1 - DM.NU ** 2))
    cc = 1.93 * E * t ** 2.5 / R
    ws = np.linspace(0.0, w_end, n)[1:]
    return ws, np.minimum(k * ws, cc * np.sqrt(ws))


def _sphere_support(p, th):
    """a sphere's crown: the point under its centre while it lies on the cap (rolling), else the cap's edge (C)"""
    R, H = p["R"], p["H"]
    zc = H - R
    alpha = math.degrees(math.acos(max(-1.0, min(1.0, -zc / R)))) if H < 2 * R else 180.0   # the cap's half-angle
    t = math.radians(min(th, alpha))
    return [round(R * math.sin(t), 2), round(zc + R * math.cos(t), 2)]


def _node_dome(p, th):
    """the round-3 crush dome (NOTES r4: a gyroid-filled sector R about the node, half-angle a, seat r_s), dome_model.lattice:
    the same law in any direction inside its cone (the push passes through the node centre), its edge's beyond (E)"""
    R, half, rs, rho = p["R"], p["half"], p.get("r_s", 12.0), p["layers"][-1][1]
    k, d = _MAT["k"], _MAT["d"]
    curve, _, _ = DM.lattice(R, half, rs, rho, wall_rho=DM.WALL_SOLID * d)       # densification on the foamed wall
    curve = [(w, f * k / d ** DM.N_PLATEAU) for w, f in curve]                     # the plateau on this study's rule (mat)
    m = DM.lattice(R, half, rs, rho)[1]                                            # grams at 1.20 (scaled in grams())
    return curve, m


_LAW = {}


def law_th(p, th):
    """dict(pts: the frame model's CurveLaw points at the contact angle th (deg), sup: the support point [x, z] over the foot's
    floor, stroke, peak / plateau numbers). Cached on the spec and th (2.5 deg grid)"""
    p = norm(p)
    th = round(min(max(float(th), 0.0), 85.0) / TH_STEP) * TH_STEP
    key = json.dumps(p, sort_keys=True, default=str) + f"|{th}"
    if key in _LAW:
        return _LAW[key]
    with _Mat(p.get("mat")):
        out = _law_th(p, th)
    out["th"] = th
    _LAW[key] = out
    return out


def _law_th(p, th):
    k = p["kind"]
    sup = None
    if k == NODE_DOME:
        curve, _ = _node_dome(p, th)
        if th > p["half"]:                                    # past its cone: the edge, a quarter of the stroke (E)
            curve = [(w * 0.25, f) for w, f in curve]
        sup = [0.0, 0.0]                                      # (the node dome's contact is placed on the node's sphere)
    elif k == "shell":
        s = vs(dict(p, kind="dome"))
        with _Face(s):
            hp = V3.stops(s)
        sup = _sphere_support(p, th)
        t_ = math.radians(th)
        n = np.array([math.sin(t_), 0.0, math.cos(t_)])
        s0 = sup[0] * n[0] + sup[1] * n[2]
        stroke = s0 - float((hp @ n).max()) - shell_t(p)
        curve = None
        if stroke >= 1.0:
            ws, F = _shell_curve(p["R"], shell_t(p), stroke)
            curve = list(zip(ws.tolist(), F.tolist()))
    else:
        s = vs(p)
        with _Face(s):
            if T2._simple(p) and k not in ("square", "oval"):
                c = V3.columns3(s, th, dx=_dx(s))
                curve = V3.law_full(s, th, cols=c) if (c["s0"] - c["s_head"]) >= 1.0 else None
            else:
                curve, c = _general(p, s, th)
        sup = _support_cols(c)
        if curve is not None:
            ws = np.array([w for w, _ in curve]); F = np.array([f for _, f in curve])
            nw = max(int(p.get("walls", 1)), 1) - 1
            if k == "shellcore" or (nw > 0 and k in ("dome", "spheroid", "ring")):
                t = shell_t(p) if k == "shellcore" else WALL_X * nw
                Rr = p.get("R") or p.get("A")
                _, Fs = _shell_curve(Rr, t, float(ws[-1]), n=len(ws) + 1)
                F = F + Fs
            elif nw > 0 and k not in ("lattice", "bellows"):
                q = dict(p, kind="bellows" if k in ("column", "pad", "tube") else k, wall=WALL_X * nw, walls=1,
                         layers=[[0.0, round(min(0.5, 1.15 * 2 * WALL_X * nw / max(p.get("a", 10.0), 4.0)), 3)]],
                         stop=None, step=None, pattern="honeycomb", F_t=None)
                if k in ("column", "pad", "tube"):
                    sb = vs(q)
                    with _Face(sb):
                        cw = V3.law_full(sb, th, cols=V3.columns3(sb, th, dx=_dx(sb)))
                else:
                    with _Face(vs(q)):
                        cw, _ = _general(norm(q), vs(q), th)
                if cw:
                    F = F + np.interp(ws, [w for w, _ in cw], [f for _, f in cw], right=cw[-1][1])
            curve = list(zip(ws.tolist(), F.tolist()))
    if curve is None or len(curve) < 3 or curve[-1][1] <= 0:
        pts = [[0.3, 2000.0], [0.6, 8000.0]]                  # the stop meets the ground first: a hard hit (E)
        out = dict(pts=pts, sup=sup or [0.0, 0.0], stroke=0.3, hard_contact=True)
    else:
        L = DM.thin(V3.monotone(curve), 14)
        w1, f1 = L[-1]
        pts = [[round(w, 3), round(f, 1)] for w, f in L] + [[round(w1 + 0.3, 3), round(max(f1 * 4.0, f1 + 2000.0), 1)]]
        out = dict(pts=pts, sup=sup, stroke=round(float(pts[-2][0]), 2), hard_contact=False)
    return out


E_REF = 1.0       # J, DEFAULT: about a foot's share of a flat 30 cm landing (2.28 kg x g x 0.3 m over the feet that meet
                  # the floor, F): the reported force F1J is the force at which a law has taken it


def force_at(pts, E=E_REF):
    """the force at which the law has taken E (J) (the tuning force: equal force at equal energy, whatever the curve's shape);
    a law that ends first gives its stop's force"""
    w = np.array([0.0] + [a for a, _ in pts[:-1]]); f = np.array([0.0] + [b for _, b in pts[:-1]])
    W = np.linspace(0.0, w[-1], 3000); Fi = np.interp(W, w, f)
    e = np.concatenate([[0.0], np.cumsum(0.5 * (Fi[1:] + Fi[:-1]) * np.diff(W))]) / 1000.0
    if e[-1] < E:
        return float(pts[-1][1])
    return float(np.interp(E, e, Fi))


def energy_to_stop(pts):
    w = [0.0] + [a for a, _ in pts[:-1]]; f = [0.0] + [b for _, b in pts[:-1]]
    return float(np.trapezoid(f, w) / 1000.0)


def plateau_of(pts, dome=False):
    """the median force over 10 to 40 % of the stroke (a dome: the force at 40 %), N (reported)"""
    st = pts[-2][0]
    w = [0.0] + [a for a, _ in pts[:-1]]; f = [0.0] + [b for _, b in pts[:-1]]
    if dome:
        return float(np.interp(0.4 * st, w, f))
    xs = np.linspace(0.1 * st, 0.4 * st, 13)
    return float(np.median(np.interp(xs, w, f)))


DOMES = ("dome", "spheroid", "ring", "shell", "shellcore", NODE_DOME)


def _scaled(p, scale):
    q = copy.deepcopy(p)
    q["layers"] = [[d, round(min(max(r * scale, 0.02), 0.9), 4)] for d, r in p["layers"]]
    if q.get("stop"):
        q["stop"] = [q["stop"][0], round(min(q["stop"][1] * scale, 0.9), 4), q["stop"][2]]
    if q.get("step"):
        st = list(q["step"]); st[2] = round(min(st[2] * scale, 0.9), 4); q["step"] = st
    q["E_t"] = None
    return q


def best_under(p, Ft):
    """(energy J, log scale): the infill (every layer, the stop and the step scaled together; main 3 to 80 %) that takes the
    most energy along the foot's own axis (th 0) before its force passes Ft: the ideal absorber for that force (Gibson and
    Ashby's energy diagram). A log grid, then a golden search (E)"""
    main = T2.main_rho(p)

    def E(x):
        return T2.energy(law_th(_scaled(p, math.exp(x)), 0.0)["pts"], Ft)
    xs = np.linspace(math.log(0.03 / main), math.log(0.80 / main), 9)
    es = [E(x) for x in xs]
    k = int(np.argmax(es))
    a, b = xs[max(k - 1, 0)], xs[min(k + 1, len(xs) - 1)]
    g = (math.sqrt(5) - 1) / 2
    c, d = b - g * (b - a), a + g * (b - a)
    ec, ed = E(c), E(d)
    for _ in range(4):
        if ec >= ed:
            b, d, ed = d, c, ec; c = b - g * (b - a); ec = E(c)
        else:
            a, c, ec = c, d, ed; d = a + g * (b - a); ed = E(d)
    return max([(es[k], xs[k]), (ec, c), (ed, d)])


def tune(p):
    """a spec with E_t (J): the softest foot of its shape and material that still takes E_t along its own axis: the lowest
    force cap Ft (bisection on log Ft, 40 to 3000 N, 8 steps) whose energy-best infill (best_under) takes E_t; the spec comes
    back with that infill, F_t (N) and E_cap (J). A shape that cannot take E_t below 3000 N keeps its most capable infill"""
    p = norm(p)
    Et = p.get("E_t")
    if not Et or p["kind"] == "shell":
        return p
    base = [r for _, r in p["layers"]]
    lo, hi = math.log(40.0), math.log(3000.0)
    eh, xh = best_under(p, math.exp(hi))
    best = (math.exp(hi), eh, xh)
    if eh >= Et:
        for _ in range(8):
            mid = 0.5 * (lo + hi)
            em, xm = best_under(p, math.exp(mid))
            if em >= Et:
                hi = mid; best = (math.exp(mid), em, xm)
            else:
                lo = mid
    Ft, e_best, x_best = best
    q = _scaled(p, math.exp(x_best))
    q["layers"] = [[dd, round(r, 3)] for dd, r in q["layers"]]
    q.update(E_t=Et, F_t=round(Ft, 1), E_cap=round(float(e_best), 3), _tuned_from=base)
    return q


# ------------------------------------------------------------------------------------------------ grams and the crown
def _body(p):
    s = vs(p)
    b, z = V3.solid(s)
    if p.get("step"):
        rs, g = p["step"][:2]
        big = p["H"] + 5.0
        if T2.step_inner(p):
            ann = G.cyl([0, 0, p["H"] - g], [0, 0, big], rs, seg=96)
        else:
            ann = G.diff(G.cyl([0, 0, p["H"] - g], [0, 0, big], footprint(p) + 2.0, seg=96),
                         [G.cyl([0, 0, p["H"] - g - 1.0], [0, 0, big + 1.0], rs, seg=96)])
        b = G.diff(b, [ann])
        z = b ^ G.diff(z, [])
    return b, z


def saucer_g(p):
    """the PCTG saucer (C geometry, E mass): the plug that fills the node's dish (R 9.2 to 11.2 over 2.0) and the flange"""
    if not norm(p).get("saucer"):
        return 0.0
    rs = footprint(p) + 0.5
    plug = math.pi * RD.H_CUP / 3.0 * (9.2 ** 2 + 9.2 * 11.2 + 11.2 ** 2)
    return round(V.RHO_PCTG * 1e-3 * (plug + math.pi * rs * rs * SAUCER_T - 2 * math.pi * 1.7 ** 2 * (SAUCER_T + 2.0)), 3)


_G = {}


def grams(p):
    """dict(tpu, saucer, part, tip) g (E): v3.mass's rule per kind (skin, the zone under the plate, each layer's core), extra
    perimeters over the outer surface; a shell its wall over its cap and a hub round the plate"""
    p = norm(p)
    key = json.dumps(p, sort_keys=True, default=str)
    if key in _G:
        return _G[key]
    k = p["kind"]
    rw = 1.20e-3
    if k == NODE_DOME:
        tpu = _node_dome(p, 0.0)[1]
    elif k == "shell":
        R, H, t = p["R"], p["H"], shell_t(p)
        zc = H - R
        cap = 2 * math.pi * R * (R - zc) if zc > -R else 4 * math.pi * R * R       # the sphere's area over the floor
        skirt = 2 * math.pi * R * zc if (zc > 0 and p.get("saucer")) else 0.0
        hub = math.pi * 7.6 ** 2 * (V.OS["zone_top"] + 1.0)
        tpu = rw * (t * (cap + skirt) + hub)
    else:
        s = vs(p)
        with _Face(s):
            b, zone = _body(p)
            Vb, A = b.volume(), b.surface_area()
            Vz = zone.volume()
            sk = V.SKIN if s.get("walls", True) else V3.SKIN_NOWALL
            skin = min(A * sk, Vb)
            tp = V3.top(s)
            lay = p["layers"]
            core, above = 0.0, 0.0
            for i in range(len(lay)):
                zlo = tp - lay[i + 1][0] if i + 1 < len(lay) else None
                if zlo is None:
                    Vk = Vb - above
                else:
                    up = b.trim_by_plane((0.0, 0.0, 1.0), zlo)
                    Vk = up.volume() - above; above = up.volume()
                core += max(Vk, 0.0) * (1.0 - skin / max(Vb, 1e-9)) * lay[i][1]
            st = p.get("stop")
            if st:
                zin = b ^ G.cyl([0, 0, -5], [0, 0, p["H"] + 5], st[2], seg=96)
                Vs = zin.volume() - zin.trim_by_plane((0.0, 0.0, 1.0), tp - st[0]).volume()
                r0 = [x[1] for x in lay if x[0] <= st[0]][-1]
                core += Vs * (1.0 - skin / max(Vb, 1e-9)) * (st[1] - r0)
            if p.get("step"):
                rs = p["step"][0]
                inner = b ^ G.cyl([0, 0, -5], [0, 0, p["H"] + 5], rs, seg=96)
                ring = inner if T2.step_inner(p) else G.diff(b, [G.cyl([0, 0, -5], [0, 0, p["H"] + 5], rs, seg=96)])
                core += ring.volume() * (1.0 - skin / max(Vb, 1e-9)) * (p["step"][2] - T2.main_rho(p))
            nw = max(int(p.get("walls", 1)), 1) - 1
            extra = WALL_X * nw * 0.8 * A if k != "shellcore" else 0.0
            if k == "shellcore":
                extra = (shell_t(p) - V.SKIN) * 0.8 * A
            tpu = rw * (skin + extra + max(Vz - 0.3 * skin, 0.0) * (1 - T2.main_rho(p)) + core)
    tpu = tpu * mat(p.get("mat"))["rho_g"] / 1.20                  # the printed density (foamed: Siraya TDS, P)
    sg = saucer_g(p)
    hw = V.HW_G["overseer"] + (2 * 7.9e-3 * 5.7 * Z_SAUCER if p.get("saucer") else 0.0)    # longer M3 (x 16)
    part = tpu + V.plate_mass() + hw + sg
    out = dict(tpu=round(float(tpu), 3), saucer=sg, part=round(float(part), 3), tip=round(float(part) + T2.INSERT_G["B"], 3))
    _G[key] = out
    return out


def crown(p):
    """the crown over the foot's own floor (C)"""
    p = norm(p)
    if p["kind"] in ("shell", NODE_DOME):
        return float(p["H"]) if p["kind"] == "shell" else float(p["R"]) - 3.3
    s = vs(p)
    with _Face(s):
        return float(V3.top(s))


# ------------------------------------------------------------------------------------------------ the frame
_PART0 = TF.part


def _part(spec, role):
    """tpu2_field.part for a shape spec (marked _shape): its law at the flat landing's angle (the frame's start; every drop
    sets its own), grams and the crown over today's dish floor (the saucer's rise in it)"""
    if not spec.get("_shape"):
        return _PART0(spec, role)
    q = {k: v for k, v in spec.items() if k != "_shape"}
    L = law_th(q, FLAT_TH)["pts"]
    g = grams(q)
    tp = crown(q) + z_floor(q)
    if q["kind"] == NODE_DOME:
        tp = T2.top(T2.TODAY["B"])                     # placed on the node's sphere by apply()
    return dict(law=L, grams=g, top=round(tp, 3), E270=round(T2.energy(L, 270.0), 3), E600=round(T2.energy(L, 600.0), 3),
                E1100=round(T2.energy(L, 1100.0), 3), E_all=round(T2.energy(L), 3), stroke=round(L[-2][0], 2))


TF.part = _part


class Feet:
    """the model's eight feet: per foot its spring, contact point, axis, the dish floor's offset from the node centre (C)"""
    def __init__(self, M, specs):
        import frame as FR
        self.FR = FR
        self.M = M
        self.specs = specs
        self.q, self.ci, self.ax, self.z0, self.tip = {}, {}, {}, {}, {}
        nn = M.node_names
        for q, s in enumerate(M.springs):
            if s["role"] != "bumper":
                continue
            n, x = nn[s["i"]], nn[s["j"]]
            if not n.startswith("B"):
                continue
            self.q[n] = q
            ci = M.contact_nodes.index(s["j"])
            self.ci[n] = ci; self.tip[n] = s["j"]
            r = M.contact_X[ci] - M.X[s["j"]]
            L1 = float(np.linalg.norm(r)); ax = r / L1
            self.ax[n] = ax
            sp = specs[n]
            self.z0[n] = L1 - (crown(sp) + z_floor(sp)) if sp["kind"] != NODE_DOME else L1 - T2.top(T2.TODAY["B"])
        self.X0 = M.contact_X.copy()

    def refresh(self, D):
        """a built Dyn brought to the model's current laws and contact points (its spring tables and contact maps: building a
        new one takes about 25 s, this a few ms; the members' damping is the rigid frame's, so it does not change)"""
        D._spring_tables()
        T = self.M.T
        reach = self.M.contact_X - self.M.X[self.M.contact_nodes]
        P = []
        for c, r in zip(self.M.contact_nodes, reach):
            A = np.zeros((3, 6)); A[:, :3] = np.eye(3); A[:, 3:] = -self.FR.skew(r)
            P.append(A @ T[6 * c:6 * c + 6, :])
        D.P = np.array(P); D.Xc = self.M.contact_X.copy()

    def apply(self, d, D=None):
        """every foot's law and contact point for a hit along d (the drop or the wall's direction, body frame): (feet info
        for one_drop, per foot th); D, a built Dyn, is refreshed to them"""
        d = np.asarray(d, float); d = d / np.linalg.norm(d)
        info, ths = {}, {}
        for n, q in self.q.items():
            ax = self.ax[n]; sp = self.specs[n]
            c = float(np.clip(np.dot(ax, d), -1.0, 1.0))
            th = math.degrees(math.acos(c))
            e = d - c * ax
            ne = float(np.linalg.norm(e))
            e = e / ne if ne > 1e-6 else np.cross(ax, [0.0, 1.0, 0.0] if abs(ax[1]) < 0.9 else [1.0, 0.0, 0.0])
            e = e / np.linalg.norm(e)
            Lw = law_th(sp, th)
            self.M.springs[q]["laws"] = [self.FR.CurveLaw(Lw["pts"])]
            Xt = self.M.X[self.tip[n]]
            if sp["kind"] == NODE_DOME:
                R = float(sp["R"])
                w = d if th <= sp["half"] else math.cos(math.radians(sp["half"])) * ax + math.sin(math.radians(sp["half"])) * e
                self.M.contact_X[self.ci[n]] = Xt + R * w
            else:
                x_s, z_s = Lw["sup"]
                self.M.contact_X[self.ci[n]] = Xt + ax * (self.z0[n] + z_floor(sp) + z_s) + e * x_s
            info["X" + n] = foot_info(Lw)
            ths[n] = Lw["th"]
        if D is not None:
            self.refresh(D)
        return info, ths


def foot_info(Lw):
    from duet.overseer import tpu2_collect as TC
    L = Lw["pts"]; st = float(L[-2][0])
    w = [0.0] + [a for a, _ in L]; f = [0.0] + [b for _, b in L]
    pl = [b for a, b in L[:-1] if 0.1 * st <= a <= 0.4 * st]
    W = np.linspace(0.0, HARD_FRAC * st, 2000)
    return dict(law=L, stroke=round(st, 2), plateau=round(statistics.median(pl) if pl else L[0][1], 1), knee=round(TC.knee(L), 2),
                E85=round(float(np.trapezoid(np.interp(W, w, f), W) / 1000.0), 3), th=Lw["th"], hard_contact=Lw["hard_contact"])


# ------------------------------------------------------------------------------------------------ the variants
def C(a, H, rho=0.15, pattern="honeycomb", kind="column", **k):
    q = dict(kind=kind, a=float(a), H=float(H), pattern=pattern, layers=[[0.0, rho]]); q.update(k); return q


def Dm(R, H, rho=0.15, pattern="honeycomb", kind="dome", **k):
    q = dict(kind=kind, R=float(R), H=float(H), pattern=pattern, layers=[[0.0, rho]]); q.update(k); return q


E_REQ = 2.5        # J, DEFAULT: the energy a foot must take along its axis: the first foot's share of a one-foot 30 cm landing
                   # (m_eff g h, F: 1.55 to 1.70 J at B0, B1, B2, B4, B5, B6; 2.52 J at B3; 3.75 J at B7 under the L2)
E_LEVELS = {"soft": 1.7, "main": E_REQ, "firm": 3.75}


def shapes():
    """the shapes (name, family, spec); every one is run in each of the spool's five settings"""
    sau = dict(saucer=True)
    S_ = []

    def add(fam, label, spec, key=False):
        S_.append((fam, label, spec, key))
    # columns (round, on a saucer past the node face) and today's dish
    for a, H, key in ((17.0, 40.0, False), (20.0, 33.0, False), (20.0, 40.0, True), (24.0, 40.0, False), (20.0, 48.0, False),
                      (24.0, 48.0, True)):
        add("column", f"round column R {a:g} x {H:g}", C(a, H, **sau), key)
    add("column", "round column R 14 x 45 on today's dish (no saucer)", C(14, 45))
    # wide-short, flared, ring, square, oval
    add("pad", "pad R 28 x 22", C(28, 22, kind="pad", **sau), True)
    add("flared", "flared frustum R 22 base, R 12 top x 40", C(22, 40, kind="frustum", at=12.0, **sau))
    add("ring", "ring (tube) R 22, bore R 11 x 40", C(22, 40, kind="tube", r_in=11.0, **sau))
    add("square", "square 34 x 34 x 40", C(17, 40, kind="square", **sau))
    add("oval", "oval 44 x 30 x 40 (long side along the tilt)", C(22, 40, kind="oval", ay=15.0, **sau))
    # patterns (the 3D ones keep their force off-axis) and walls on the R 20 x 40 column
    for pat in ("gyroid", "honeycomb3d"):
        add("pattern", f"R 20 x 40 column, {pat}", C(20, 40, pattern=pat, **sau))
    for nw in (2, 3):
        add("walls", f"R 20 x 40 column, {nw} walls", C(20, 40, walls=nw, **sau))
    add("walls", "R 20 x 40 column, no wall (open lattice)", C(20, 40, kind="lattice", **sau))
    # two-stage
    add("two-stage", "R 20 x 44, a softer top 14 mm (x 2/3) over the core", dict(C(20, 44, **sau), layers=[[0.0, 0.10], [14.0, 0.15]]))
    add("two-stage", "R 22 x 44 nested: a soft centre R 12 proud 8 mm, the ring x 2", dict(C(22, 44, 0.10, **sau), step=[12.0, 8.0, 0.20]))
    # spheres, domes and hemispheres, lattice filled (rolling contact)
    for R, H, lab, key in ((20.0, 20.0, "hemisphere R 20", False), (24.0, 24.0, "hemisphere R 24", True),
                           (28.0, 28.0, "hemisphere R 28", False), (30.0, 18.0, "dome cap R 30 x 18 (base R 28)", False),
                           (18.0, 36.0, "sphere crown R 18 on a skirt, 36 tall (bullet)", False),
                           (22.0, 44.0, "sphere crown R 22 on a skirt, 44 tall (bullet)", True),
                           (16.0, 48.0, "sphere crown R 16 on a skirt, 48 tall (bullet)", False)):
        add("sphere-lattice", f"{lab}, honeycomb", Dm(R, H, **sau), key)
    add("sphere-lattice", "sphere crown R 22 on a skirt x 44, gyroid", Dm(22, 44, pattern="gyroid", **sau))
    add("sphere-lattice", "prolate hemispheroid R 18 x 40 (egg)", Dm(0, 40, kind="spheroid", A=18.0, C=40.0, **sau))
    add("sphere-lattice", "sphere R 16 x 30 on today's dish (its lower half a 45 deg cone, over air past the dish)", Dm(16, 30))
    # hollow shells (solid walls, no infill) and a shell over a core
    add("sphere-shell", "hollow hemisphere R 24, 12 walls (5.07 mm)", Dm(24, 24, kind="shell", walls=12, **sau))
    add("sphere-shell", "hollow sphere crown R 18 on a skirt x 36, 8 walls (3.39 mm)", Dm(18, 36, kind="shell", walls=8, **sau))
    add("sphere-shell-core", "hemisphere R 22, a 4-wall shell over honeycomb", Dm(22, 22, kind="shellcore", walls=4, **sau))
    add("sphere-shell-core", "sphere crown R 20 on a skirt x 40, a 4-wall shell over honeycomb", Dm(20, 40, kind="shellcore", walls=4, **sau))
    # the round-3 node-centred crush dome, re-tested (NOTES r4: R 31 about the node, gyroid, half-angle 61)
    add("node dome (r3)", "round-3 crush dome R 31 about the node, gyroid, half-angle 61",
        dict(kind=NODE_DOME, R=31.0, H=31.0, half=61.0, r_s=12.0, pattern="gyroid", layers=[[0.0, 0.20]]))
    return S_


def variants():
    """the set: every shape in each of the spool's five settings (230 to 270 C), each tuned to the softest infill that takes
    E_REQ along its axis (tune); the key shapes also at E 1.7 J (soft) and 3.75 J (firm). Ids P001 .."""
    V_ = []
    for lev in ("main", "soft", "firm"):
        for fam, label, spec, key in shapes():
            if lev != "main" and not key:
                continue
            for m in AIRS:
                sp = dict(spec, mat=m)
                if spec["kind"] != "shell":
                    sp["E_t"] = E_LEVELS[lev]
                lab = f"{label}, {MATS[m]['T']} C" + (f", {lev} ({E_LEVELS[lev]:g} J)" if lev != "main" else "")
                V_.append(dict(id=f"P{len(V_) + 1:03d}", family=fam, label=lab, mat=m, level=lev, shape=label,
                               feet=dict(sp, _shape=True)))
    return V_


_VAR = None


def by_id(cid):
    global _VAR
    if _VAR is None:
        _VAR = {v["id"]: v for v in variants()}
    return _VAR[cid]


def ids():
    return [v["id"] for v in variants()]


def candidate(cid):
    """the candidate with every foot's spec tuned (eight feet alike, DEFAULT)"""
    c = copy.deepcopy(by_id(cid))
    sp = {k: v for k, v in c["feet"].items() if k != "_shape"}
    q = tune(sp) if sp.get("E_t") else norm(sp)
    specs = {f"B{i}": q for i in range(8)}
    c["feet"] = dict(q, _shape=True)
    return c, specs


# ------------------------------------------------------------------------------------------------ one variant (F)
def shape_one(cid, log=print):
    import soft_mount as SM, landing_model as LM, soft_mount_field as SMF
    smoke = os.environ.get("TPU2_SOFT_SMOKE") == "1"
    t0 = time.time()
    c, specs = candidate(cid)
    d, info = TF.frame_data(c)
    M = SM.model_of(d, TF.DRONE)
    SM.install(TF.DRONE)
    caps = SM.caps_pair(M)[0]
    FT = Feet(M, specs)
    ctx = dict(caps=caps, thr=SM.through_checks(M, caps))
    log(f"{cid} {c['label']}: {M.total_mass:.1f} g, feet {[specs['B2'].get('layers')]} [{time.time() - t0:.0f} s]", flush=True)
    cases = TS.targets(M)
    if smoke:
        cases = [x for x in cases if x["name"].startswith(("flat", "tilt30 az135", "one foot XB1"))]

    D = SM.make_dyn(M, TF.DRONE)

    def drop(cs, h):
        ctx["feet"], ths = FT.apply(cs["d"], D)
        r, _ = TS.one_drop(M, D, cs, h, ctx)
        r["th"] = {n: ths[n] for n in sorted(ths)}
        return r
    scan = []
    for cs in cases:
        r = drop(cs, H0)
        scan.append(r)
        log(f"  {r['case']:22s} 30 cm nodes {r['u_node']:.3f} {r['check']} {r['where'][:24]:24s} strap {r['u_strap']:.3f} "
            f"feet {r['feet'][:2]} {'HARD' if r['hard'] else ''} [{time.time() - t0:.0f} s]", flush=True)
    byname = {TS.short(x["name"]): x for x in cases}
    order = sorted(scan, key=lambda r: -r["u_all"])
    lad = [r["case"] for r in order[:1]]                       # the drone's worst case, the nodes' worst and the flat landing
    wn = max(scan, key=lambda r: r["u_node"])["case"]
    if wn not in lad:
        lad.append(wn)
    if "flat" in byname and "flat" not in lad:
        lad.append("flat")
    if smoke:
        lad = lad[:1]
    runs = {r["case"]: [r] for r in scan}

    def ladder(nm, n):
        pts = runs[nm]
        for _ in range(n):
            lo, hi = TS.bracket(pts, "u_all")
            if lo and hi:
                if hi["h"] / lo["h"] <= 1.12:
                    break
                v = math.sqrt(lo["h"]) + (1.0 - lo["u_all"]) / max(hi["u_all"] - lo["u_all"], 1e-6) * (math.sqrt(hi["h"]) - math.sqrt(lo["h"]))
                hn = float(np.clip(v * v, 1.04 * lo["h"], hi["h"] / 1.04))
            elif hi:
                hn = float(np.clip(hi["h"] / max(hi["u_all"], 1e-3) ** 2, 4.0, 0.92 * hi["h"]))
            else:
                if lo["h"] >= TS.H_CAP - 0.5:
                    break
                hn = float(np.clip(lo["h"] / max(lo["u_all"], 0.05) ** 2, 1.15 * lo["h"], min(1.8 * lo["h"], TS.H_CAP)))
            r = drop(byname[nm], hn)
            pts.append(r)
            log(f"    {r['case']:22s} {hn:6.1f} cm u {r['u_all']:.3f} nodes {r['u_node']:.3f} {r['check']} {r['where'][:24]} "
                f"strap {r['u_strap']:.3f}", flush=True)
    for nm in lad:
        ladder(nm, 1 if smoke else 3)
    hw = min(TS.height(runs[nm], "u_all")[0] for nm in lad)
    if not smoke:
        top_ = max(r["u_all"] for r in scan)
        conf = [r["case"] for r in order if r["case"] not in lad and r["u_all"] >= 0.6 * top_][:5]
        for nm in conf:
            r = drop(byname[nm], hw)
            runs[nm].append(r)
            log(f"    {nm:22s} {hw:6.1f} cm u {r['u_all']:.3f} nodes {r['u_node']:.3f} {r['where'][:24]} (confirm)", flush=True)
            if r["u_all"] >= 1.0:
                ladder(nm, 2)
                lad.append(nm)
    hs = {nm: dict(all=TS.height(runs[nm], "u_all"), nodes=TS.height(runs[nm], "u_node"), strap=TS.height(runs[nm], "u_strap"),
                   runs=[(p["h"], p["u_all"], p["u_node"], p["u_strap"], p["where"][:30]) for p in sorted(runs[nm], key=lambda p: p["h"])])
          for nm in runs if len(runs[nm]) > 1}

    def low(key):
        nm = min(hs, key=lambda k: hs[k][key][0])
        return dict(h=hs[nm][key][0], flag=hs[nm][key][1], case=nm)
    walls, skid, rb = [], [], None
    if not smoke:
        for nm, dv in (("front", (1, 0, 0)), ("side", (0, 1, 0))):
            FT.apply(dv)
            w = SMF.walls(M, TF.DRONE, TF.V_WALL, dirs=((nm, dv),))[0]
            walls.append(dict(dir=w["dir"], u=w["u"], check=w["check"], where=w["where"][:40], v_safe=round(TF.V_WALL / max(w["u"], 1e-3), 2)))
        for cs in LM.case_set(M, tilt=0.0, foot_tilt=None, flat=False):
            r = drop(cs, TF.H_SKID)
            skid.append(r)
            log(f"  skid {r['case'][:30]:30s} {TF.H_SKID:.1f} cm u {r['u_all']:.3f} nodes {r['u_node']:.3f} {r['where'][:24]}", flush=True)
        flat = next(x for x in LM.case_set(M) if x["name"].startswith("flat"))
        FT.apply(flat["d"])
        rb = SM.rebound(M, TF.DRONE, H0, case=flat)
    from duet.overseer import tpu2_collect as TC
    order_cls = ["plateau", "densifying", "bottomed"]
    cls, worst = "plateau", None
    for r in scan:
        for nm, cr, F, frac, jump in r["feet"]:
            st = cr / max(frac, 1e-6)
            c_ = "bottomed" if frac >= HARD_FRAC or cr >= st - 0.5 else "densifying" if frac >= 0.7 else "plateau"
            if worst is None or (order_cls.index(c_), cr) > (order_cls.index(cls), worst[1]):
                cls, worst = c_, (nm, cr)
    walled = all(specs[f"B{i}"]["kind"] != "lattice" for i in range(8))
    yl = TC.YEAR_LOSS["walled" if walled else "open"]
    land = TC.LIFE[cls][0]
    dur = dict(cls=cls, foot=worst[0] if worst else None, crush_mm=worst[1] if worst else 0.0, landings=int(land),
               year_loss_pct=yl, verdict="pass" if land >= 1000 and yl <= 10.0 else "fail", tag="E")
    tilted = [r for r in scan if not r["case"].startswith("flat")]
    wn_ = max(scan, key=lambda r: r["u_node"]); ws_ = max(scan, key=lambda r: r["u_strap"])
    wt_ = max(tilted, key=lambda r: r["u_node"]) if tilted else wn_
    fl_ = next((r for r in scan if r["case"].startswith("flat")), None)
    hard = [dict(case=r["case"], **x) for r in scan for x in r["hard"]]
    fr = max(((r["case"],) + tuple(f) for r in scan for f in r["feet"]), key=lambda x: x[4], default=None)
    sp2 = specs["B2"]
    g = grams(sp2)
    mt = mat(sp2.get("mat"))
    Fpk = max((f[2] for r in scan for f in r["feet"]), default=0.0)
    fp = footprint(sp2)
    rel = (shell_t(sp2) * 2 * math.pi * fp / (math.pi * fp * fp) if sp2["kind"] == "shell" else T2.main_rho(sp2)) * mt["d"]
    sig = Fpk / (math.pi * fp * fp * max(rel, 1e-3))
    foot_stress = dict(F_peak_N=round(Fpk, 1), wall_stress_MPa=round(sig, 2), break_MPa=mt["break_MPa"],
                       may_tear=bool(mt["break_MPa"] and sig > mt["break_MPa"]),
                       note="the peak foot force over its footprint's solid wall area (footprint x infill x the foam's solid "
                            "fraction), E; against Siraya's break strength (P). Reported only: the feet are sacrificial")
    laws = {str(t): {k: v for k, v in law_th(sp2, t).items() if k != "pts"} | dict(plateau=round(plateau_of(law_th(sp2, t)["pts"],
                     sp2["kind"] in DOMES), 1), F1J=round(force_at(law_th(sp2, t)["pts"]), 1), E85=foot_info(law_th(sp2, t))["E85"])
            for t in (0.0, 15.0, 30.0, 45.0)}
    out = dict(id=cid, family=c.get("family", "baseline"), label=c["label"], mat=sp2.get("mat"), level=c.get("level"),
               shape=c.get("shape"), material=mt, foot_stress=foot_stress, spec=sp2, specs_at={n: specs[n] for n in ("B0", "B1")
                                                                                                if specs[n] != sp2},
               mass_g=round(float(M.total_mass), 1), feet_g=g, crown_mm=round(crown(sp2), 2), floor_mm=z_floor(sp2),
               footprint_r=round(footprint(sp2), 2), laws=laws,
               node_u30=wn_["u_node"], node_case=wn_["case"], node_where=wn_["where"], node_check=wn_["check"],
               node_flat=fl_["u_node"] if fl_ else None, node_tilt=wt_["u_node"], node_tilt_case=wt_["case"],
               strap_u30=ws_["u_strap"], strap_case=ws_["case"], all_u30=max(r["u_all"] for r in scan),
               stroke_max=dict(case=fr[0], foot=fr[1], crush=fr[2], F=fr[3], frac=fr[4], jump=fr[5]) if fr else None,
               hard=hard, bottomed_hard=bool(hard), scan=scan, heights=hs,
               h_land=low("all"), h_nodes=low("nodes"), h_strap=low("strap"),
               walls=walls, v_side=min((w["v_safe"] for w in walls), default=None),
               side_ok=all(w["u"] <= 1.0 for w in walls) if walls else None,
               skid=skid, v_skid=round(TF.V_SKID / max(max((r["u_all"] for r in skid), default=0.0), 1e-3), 2) if skid else None,
               skid_ok=all(r["u_all"] <= 1.0 for r in skid) if skid else None,
               rebound=rb, bounce_cm=(rb or {}).get("bounce_cm"), durability=dur,
               ride_mm_vs_y01=round((crown(sp2) + z_floor(sp2) - 33.0) * math.cos(math.radians(TS.FOOT_TILT)), 1),
               s=round(time.time() - t0), rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024),
               smoke=smoke, tag="F (laws, grams E; crown, footprint C)")
    p = os.path.join(SAVE, "shape", f"{cid}.json")
    os.makedirs(os.path.dirname(p), exist_ok=True)
    json.dump(out, open(p, "w"), indent=1, default=float)
    log(f"=> {cid}: nodes {out['node_u30']} at 30 cm ({out['node_case']}, {out['node_where']}), flat {out['node_flat']}, "
        f"tilted {out['node_tilt']}, strap {out['strap_u30']}, hard {len(hard)}, safe {out['h_land']['h']} cm "
        f"(nodes {out['h_nodes']['h']}), side {out['v_side']} skid {out['v_skid']} m/s, bounce {out['bounce_cm']} cm, "
        f"{out['mass_g']} g [{out['s']} s]", flush=True)
    return out


def gh_batch(par, ids):
    """one job (4 cores, 16 GB): shape1 for each id, par at a time; a variant already saved is skipped"""
    from concurrent.futures import ThreadPoolExecutor
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    os.makedirs(os.path.join(SAVE, "log"), exist_ok=True)

    def run(cid):
        if os.path.exists(os.path.join(SAVE, "shape", f"{cid}.json")):
            print(f"shape1 {cid} already saved", flush=True)
            return 0
        t0 = time.time()
        with open(os.path.join(SAVE, "log", f"shape1_{cid}.log"), "w") as lg:
            rc = subprocess.run([sys.executable, os.path.abspath(__file__), "shape1", cid], stdout=lg, stderr=subprocess.STDOUT,
                                env=env).returncode
        print(f"shape1 {cid} rc {rc} [{time.time() - t0:.0f} s]", flush=True)
        return rc
    with ThreadPoolExecutor(par) as ex:
        res = list(ex.map(run, ids))
    bad = [i for i, r in zip(ids, res) if r]
    print("gh batch done;", len(bad), "with errors", bad, flush=True)
    return 1 if bad else 0


# ------------------------------------------------------------------------------------------------ the cheap look (E)
def laws(ids_=None):
    """every variant's tuned infill, law at 0 / 15 / 30 / 45 deg, crown, footprint and grams (E): laws.json"""
    out = []
    for cid in ids_ or ids():
        try:
            c, specs = candidate(cid)
        except KeyError:
            break
        sp = specs["B2"]
        row = dict(id=cid, family=c.get("family"), label=c["label"], spec=sp, crown=round(crown(sp), 2), floor=z_floor(sp),
                   footprint_r=round(footprint(sp), 2), grams=grams(sp), th={})
        for t in (0.0, 15.0, 30.0, 45.0):
            Lw = law_th(sp, t)
            row["th"][str(t)] = dict(F=round(plateau_of(Lw["pts"], sp["kind"] in DOMES), 1), F1J=round(force_at(Lw["pts"]), 1),
                                     stroke=Lw["stroke"],
                                     E85=foot_info(Lw)["E85"], sup=Lw["sup"], hard=Lw["hard_contact"])
        out.append(row)
        print(f"{cid:4s} {c['label'][:58]:58s} rho {[r for _, r in sp['layers']]} crown {row['crown']:5.1f} R {row['footprint_r']:5.1f} "
              f"{row['grams']['part']:5.1f} g  " + "  ".join(f"{k[:2]}: {v['F1J']:5.0f} N {v['stroke']:4.1f} mm {v['E85']:.2f} J"
                                                          for k, v in row["th"].items()), flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(dict(E_levels=E_LEVELS, mats={m: mat(m) for m in AIRS}, rows=out, tag="E (laws, grams), C (crown, footprint)"),
              open(os.path.join(OUT, "laws.json"), "w"), indent=1, default=float)
    return out


# ------------------------------------------------------------------------------------------------ the room round the feet (C)
def clearance():
    """the room in front of every bottom node's face (the assembly's meshes, the domes left out, C): for each level along the
    foot's axis from the dish floor, the nearest part's radius from the axis; and how far the nearest part behind the face
    stands from the face's plane (a saucer's flange lies on it)"""
    import trimesh
    import soft_mount as SM
    from duet.overseer import tpu2_pics as TP
    d = SM.load_data(TF.DRONE); nn = d["node_names"]; X = np.array(d["nodes"], float)
    top0 = T2.top(T2.TODAY["B"]); parts = TP.assembly()
    out = {}
    for i, r in zip(d["contact_nodes"], d["contact_reach"]):
        x = nn[i]
        if not x.startswith("XB"):
            continue
        k = x[1:]; r = np.asarray(r, float); L0 = float(np.linalg.norm(r)); ax = r / L0; O = X[i] + ax * (L0 - top0)
        free, behind = {}, {}
        for name, m, _ in parts:
            if name.startswith("dome "):
                continue
            cen = m.triangles.mean(axis=1); keep = np.linalg.norm(cen - O, axis=1) < 90
            if not keep.any():
                continue
            vv, _ = trimesh.remesh.subdivide_to_size(m.vertices, m.faces[keep], max_edge=1.0, max_iter=12)
            p = vv - O; a = p @ ax; rho = np.linalg.norm(p - np.outer(a, ax), axis=1)
            own = name == f"node {k}"
            for lv in range(3, 61):
                msk = (a >= lv - 0.5) & (a < lv + 0.5)
                if own:
                    msk &= ~(rho < 12.4)
                if msk.any():
                    rr = float(rho[msk].min())
                    if lv not in free or rr < free[lv][0]:
                        free[lv] = (round(rr, 1), name)
            for R in (16, 20, 24, 28, 32):
                msk = (rho <= R) & (rho > 12.4) & (a < 2.5)
                if own:
                    msk &= a < 1.9
                if msk.any():
                    g = round(2.17 - float(a[msk].max()), 2)
                    if R not in behind or g < behind[R][0]:
                        behind[R] = (g, name)
        out[k] = dict(axis=np.round(ax, 3).tolist(), dish_floor_from_centre=round(L0 - top0, 2),
                      free_in_front={str(l): v for l, v in sorted(free.items())},
                      gap_behind_face_plane={str(R): v for R, v in sorted(behind.items())})
        print(k, "in front:", (min(free.values()) if free else "nothing within 90 mm"), "behind the face plane:", behind)
    os.makedirs(OUT, exist_ok=True)
    J = dict(nodes=out, face_r=FACE_R, tag="C (overseer_duet.assembly.json meshes, domes left out)",
             note="free_in_front: levels (mm along the foot's axis from the dish floor) where any part lies within 90 mm of the "
                  "axis, its radius and name; none means nothing but the ground. gap_behind_face_plane: per saucer radius, the "
                  "nearest part behind the node face's plane (2.17 over the dish floor, M) between R 12.4 and that radius")
    json.dump(J, open(os.path.join(OUT, "room.json"), "w"), indent=1)
    return J


# ------------------------------------------------------------------------------------------------ collect (after the run)
def collect(glob_pat=None):
    """the ranking (Spark 6 Dec, relayed: protect the drone, the feet are sacrificial): gate, no foot past 85 % of its stroke
    in any 30 cm landing (no bottoming); score, the drone's worst utilisation over the 30 cm landings (every node and joint
    check and the pack strap, F; lower protects more); within 3 % the lighter feet (eight parts with their saucers). A foot's
    stress is reported, never gates. Also the best per setting, per family (flat and tilted) and per shape"""
    pat = glob_pat or os.path.join(ROOT, "duet", "results", "tpu2", "gh", "shape-*", "shape", "*.json")
    rows = [json.load(open(p)) for p in sorted(glob.glob(pat))]
    rows = [r for r in rows if not r.get("smoke")]
    if not rows:
        print("no results under", pat); return None
    for r in rows:
        r["past_85"] = sum(1 for x in r["hard"] if x["frac"] > HARD_FRAC)
        r["knee_hits"] = sum(1 for x in r["hard"] if x["frac"] <= HARD_FRAC)
        r["no_bottom"] = r["past_85"] == 0
        r["feet8_g"] = round(8 * r["feet_g"]["part"], 1)
    ok = sorted([r for r in rows if r["no_bottom"]], key=lambda r: r["all_u30"])
    pick, ru = None, []
    if ok:
        best = ok[0]["all_u30"]
        near = [r for r in ok if r["all_u30"] <= (1 + TIE) * best]
        pick = sorted(near, key=lambda r: r["feet8_g"])[0]
        seen = {pick["shape"]}
        for r in ok:
            if r is not pick and r["shape"] not in seen:
                ru.append(r); seen.add(r["shape"])
            if len(ru) == 2:
                break

    def best_of(sel):
        sel = [r for r in sel if r["no_bottom"]]
        return min(sel, key=lambda r: (r["all_u30"], r["feet8_g"]))["id"] if sel else None
    fams = {}
    for r in rows:
        f = fams.setdefault(r["family"], dict(n=0, n_ok=0))
        f["n"] += 1; f["n_ok"] += int(r["no_bottom"])
        for key in ("all_u30", "node_u30", "node_flat", "node_tilt"):
            if r.get(key) is None:
                continue
            for tag, cond in (("", True), ("_ok", r["no_bottom"])):
                if cond and (key + tag not in f or r[key] < f[key + tag][0]):
                    f[key + tag] = (r[key], r["id"], r["label"][:70])
    per_mat = {m: best_of([r for r in rows if r["mat"] == m]) for m in AIRS}
    per_shape = {}
    for r in rows:
        per_shape.setdefault(r["shape"], []).append((r["mat"], r["level"], r["all_u30"], r["node_u30"], r["past_85"], r["feet8_g"]))
    slim = lambda r: dict(id=r["id"], family=r["family"], shape=r["shape"], mat=r["mat"], level=r["level"], label=r["label"],
                          all_u30=r["all_u30"], node_u30=r["node_u30"], node_case=r["node_case"], node_where=r["node_where"],
                          node_flat=r["node_flat"], node_tilt=r["node_tilt"], node_tilt_case=r["node_tilt_case"],
                          strap_u30=r["strap_u30"], past_85=r["past_85"], knee_hits=r["knee_hits"], stroke_max=r["stroke_max"],
                          foot_stress=r["foot_stress"], h_land=r["h_land"], h_nodes=r["h_nodes"],
                          v_side=r["v_side"], v_skid=r["v_skid"], bounce_cm=r["bounce_cm"], mass_g=r["mass_g"],
                          feet_g=r["feet_g"], feet8_g=r["feet8_g"], crown_mm=r["crown_mm"], floor_mm=r["floor_mm"],
                          footprint_r=r["footprint_r"], ride_mm_vs_y01=r["ride_mm_vs_y01"], spec=r["spec"], laws=r["laws"],
                          material=r["material"])
    J = dict(title="Overseer V2: shape-first feet in the foaming spool (6 Dec)", method="duet/overseer/TPU_V2.md, section 11",
             rule=dict(gate="no foot past 85 % of its stroke in any 30 cm landing", score="the drone's worst utilisation over "
                       "the 30 cm landings (nodes, joints, the strap), F", tie=TIE, then="the lighter feet (8 parts, E)",
                       not_gating="foot stress (sacrificial), safe height, side hit, skids, durability: reported"),
             pick=slim(pick) if pick else None, runners_up=[slim(r) for r in ru], per_setting=per_mat, families=fams,
             per_shape=per_shape, field=[slim(r) for r in sorted(rows, key=lambda r: (not r["no_bottom"], r["all_u30"]))],
             tag="F (grams E, crown C, material P / E)")
    os.makedirs(OUT, exist_ok=True)
    json.dump(J, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=float)
    print(f"{len(rows)} variants, {len(ok)} without bottoming; pick {pick['id'] if pick else None}; runners-up {[r['id'] for r in ru]}")
    print(f"{'id':5s} {'label':64s} {'drone':>6s} {'nodes':>6s} {'flat':>6s} {'tilt':>6s} {'p85':>3s} {'8 ft g':>7s} {'MPa':>5s}")
    for r in sorted(rows, key=lambda r: (not r["no_bottom"], r["all_u30"]))[:60]:
        print(f"{r['id']:5s} {r['label'][:64]:64s} {r['all_u30']:6.3f} {r['node_u30']:6.3f} {r['node_flat'] or 0:6.3f} "
              f"{r['node_tilt']:6.3f} {r['past_85']:3d} {r['feet8_g']:7.1f} {r['foot_stress']['wall_stress_MPa']:5.1f}")
    print("best per setting:", per_mat)
    for k, f in fams.items():
        print(f"  {k:18s} n {f['n']:3d} ok {f['n_ok']:3d}  flat {f.get('node_flat_ok')}  tilted {f.get('node_tilt_ok')}")
    return J


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "laws":
        laws(sys.argv[2:] or None)
    elif cmd == "shape1":
        shape_one(sys.argv[2])
    elif cmd == "gh":                            # python3 duet/overseer/tpu2_shape.py gh <par> <id> ... (TPU2_SAVE=<run folder>)
        sys.exit(gh_batch(int(sys.argv[2]), sys.argv[3:]))
    elif cmd == "clearance":
        clearance()
    elif cmd == "collect":
        collect(sys.argv[2] if len(sys.argv) > 2 else None)
