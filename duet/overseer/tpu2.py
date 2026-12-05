"""TPU2: the Overseer V2's TPU shock absorption, second option (5 Dec; duet/overseer/TPU_V2.md). Off by default.

Spark, 4 Dec: "the overseer v2 is the one with the tpu shock absorbtion so keep working on that one with the most optimal design".
The field (duet/overseer/tpu2_field.py) tested the feet's and tops' force curves, their count, place, footprint and height, and the
TPU soft core mount, on V2 with the joint pick (landing model v2). This module holds the parts it tests and the pick:

  part spec   dict(kind, a, H, pattern, layers=[(depth from the crown mm, infill), ...], stop=None | (depth, infill, r),
              step=None | (r, gap, infill[, 1]), wall)
              layers top down, the last one to the plate; one layer is today's single rate; a stop is a stiffer zone under its depth
              inside radius r (a slicer modifier cylinder over the dish: the series two-step pad); a step is a parallel two-step
              pad (the outer ring's top, or with 1 the centre's, lowered by gap, at its own infill)
  law(spec)   the frame model's force curve along the axis (duet/bumpers/v3.py's column model, generalised to n layers in series
              and a stepped top), E
  grams(spec) TPU, part (with the plate and screws) and tip (with the two inserts) grams, E

Turn it on for the V2 build with the environment variable TPU2=pick (or a field id with a part spec here); v2.py carries the one
line hook. Every number E (law and grams) unless tagged.
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
if os.path.join(ROOT, "duet", "tests") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))

INSERT_G = {"B": 0.604, "T": 0.597}      # tip mass in the frame (6.90 / 6.32 g) minus the part's (6.296 / 5.723 g): two Ruthex M3 (E)
TODAY = {"B": dict(kind="column", a=14.0, H=21.0, pattern="honeycomb", layers=[(0.0, 0.15), (5.0, 0.20)]),
         "T": dict(kind="column", a=13.0, H=19.0, pattern="honeycomb", layers=[(0.0, 0.20)])}
SIG = np.geomspace(1e-4, 2e3, 900)


def _v3():
    import warnings
    warnings.filterwarnings("ignore")
    from duet.bumpers import v3 as V3, v3land as L3, v2 as V
    from duet.lib import dome_model as DM, geom as G
    return V3, L3, V, DM, G


class _Face:
    """a part on a wider face (spec r_face: the dish's rim radius, today 11.2 for both rings): duet/bumpers/rdome's R_FACE_D for
    the Overseer set to it while the part's columns are classified (supported over the dish or over air), then put back"""
    def __init__(self, p):
        self.r = p.get("r_face") if isinstance(p, dict) else None

    def __enter__(self):
        if self.r:
            from duet.bumpers import rdome as RD
            self.old = RD.R_FACE_D["overseer"]; RD.R_FACE_D["overseer"] = float(self.r)

    def __exit__(self, *a):
        if self.r:
            from duet.bumpers import rdome as RD
            RD.R_FACE_D["overseer"] = self.old


def _faced(fn):
    def w(p, *a, **k):
        with _Face(p):
            return fn(p, *a, **k)
    w.__doc__ = fn.__doc__; w.__name__ = fn.__name__
    return w


def norm(p):
    q = dict(kind="column", pattern="honeycomb", wall=1.2, step=None)
    q.update(p)
    lay = []
    for d_, r_ in (tuple(map(float, x)) for x in q["layers"]):
        if not lay or abs(lay[-1][1] - r_) > 1e-9:          # consecutive layers at one infill are one layer
            lay.append((d_, r_))
    q["layers"] = lay
    if q.get("step"):
        q["step"] = tuple(map(float, q["step"]))
    return q


def v3spec(p):
    """the v3 spec (core infill the last layer's; one cap when two layers, so v3's own law and mass run on today's parts)"""
    V3 = _v3()[0]
    p = norm(p)
    lay = p["layers"]
    kw = dict(rho=lay[-1][1], H=p["H"], a=p["a"], wall=p["wall"], name=p.get("name", "tpu2"))
    if len(lay) == 2 and lay[0][0] == 0.0 and lay[0][1] != lay[1][1]:
        kw.update(cap=lay[1][0], rho_cap=lay[0][1])
    for k in ("r_in", "at", "aw", "n", "rp", "rc", "f"):
        if p.get(k) is not None:
            kw[k] = p[k]
    return V3.spec("overseer", p["kind"], pattern=p["pattern"], **kw)


def _simple(p):
    """v3's own law and mass serve it: one infill, no step, no stop (a layered part runs the general rule, which reproduces v3's
    graded law when the core is the main layer: today's foot 2.05 / 2.32 / 2.58 J below 300 / 600 / 1000 N either way)"""
    return not p.get("step") and not p.get("stop") and len(p["layers"]) == 1


@_faced
def law_full(p, n_w=90):
    """[(w, F)] along the axis (th 0) to the screw heads: every column of the part's envelope (v3.columns3) crushed as layers in
    series (each layer's strain at a stress from v3.eps_of_sig, the v3 graded rule) or, one layer, v3.stress with its peak; a
    column over air capped at kfree x the plateau (v3.free); a stepped top drops the outer columns' entry by the gap"""
    V3 = _v3()[0]
    p = norm(p)
    s = v3spec(p)
    if _simple(p):
        return V3.law_full(dict(s), 0.0, n_w=n_w)
    pat = p["pattern"]
    c = V3.columns3(dict(s, cap=None), 0.0)
    se, L, sup = c["se"].copy(), c["L"].copy(), c["sup"]
    r = np.hypot(c["x"], c["y"])
    z0 = float(c["c"][2])
    top = V3.top(s)
    lay = p["layers"]
    st = p.get("stop")
    nl = len(lay) + (1 if st else 0)
    rho_col = np.full((len(L), nl), 0.0)
    h = np.zeros((len(L), nl))
    ring = np.zeros(len(L), bool)
    if p.get("step"):
        rs, g, rr = p["step"][:3]
        ring = (r <= rs) if step_inner(p) else (r > rs)          # the lowered columns, at the step's infill
        se[ring] -= g
        L[ring] = np.maximum(L[ring] - g, 0.0)
    ze = z0 + se; zb = ze - L

    def fill(m, ly):
        for k, (dk, rho) in enumerate(ly):
            hi = top - dk
            lo = top - ly[k + 1][0] if k + 1 < len(ly) else -1e9
            h[m, k] = np.clip(np.minimum(ze, hi) - np.maximum(zb, lo), 0.0, None)[m]
            rho_col[m, k] = rho
    inner = (r <= st[2]) if st else np.zeros(len(L), bool)
    fill(~inner, lay)
    if st:                                                     # the stop: a stiffer zone under depth st[0] inside r st[2]
        fill(inner, [x for x in lay if x[0] < st[0]] + [(float(st[0]), float(st[1]))])
    if p.get("step"):
        h[ring] = 0.0; h[ring, -1] = L[ring]; rho_col[ring, -1] = p["step"][2]
    keep = L > 1e-6
    s0 = float(c["s0"])
    stroke = s0 - float(c["s_head"])
    ws = np.linspace(0.0, stroke, n_w)[1:]
    off = s0 - se
    rho_core = main_rho(p)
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
            sig = np.where(d > 0, V3.stress(pat, e_all, rho, 0.0), 0.0)
        else:
            D = sum(hk * 0.08 * V3.eps_of_sig(pat, rk, 0.0, SIG) for hk, rk in nz)
            D = np.maximum.accumulate(D + 1e-12 * np.arange(len(D)))
            sig = np.where(d > 0, np.interp(d, D, SIG), 0.0)
        # a column over air bends down at kfree x the part's main layer (v3's rule: its core), a stepped ring's at the ring's
        rk = p["step"][2] if (p.get("step") and ring[idx[0]]) else rho_core
        kf = V3.PATTERNS[pat]["kfree"] * V3.plateau(pat, rk, 0.0)
        sig = np.where(sup[idx][:, None], sig, V3.free(pat, e_all, rk, 0.0, sig, kf))
        F += sig.sum(axis=0) * c["dA"]
    return [(float(w), float(f)) for w, f in zip(ws, F)]


def step_inner(p):
    """a step's lowered columns: the outer ring (step = (r, gap, infill)) or the centre (step = (r, gap, infill, 1))"""
    st = p.get("step")
    return bool(st and len(st) > 3 and st[3])


def main_rho(p):
    """the infill of the layer with the longest span (the part's main layer: today's 20 % core under its 5 mm cap)"""
    p = norm(p)
    lay = p["layers"]
    span = [(lay[k + 1][0] if k + 1 < len(lay) else p["H"] - 7.2) - lay[k][0] for k in range(len(lay))]   # 7.2: the plate's cover
    return lay[int(np.argmax(span))][1]


@_faced
def law(p, n=14):
    """the frame model's CurveLaw points (v3.law's rule: monotone at equal energy, n points, a steep rise past the stop)"""
    V3, _, _, DM, _ = _v3()
    p = norm(p)
    if _simple(p):
        return V3.law(v3spec(p), 0.0, n=n)
    L = DM.thin(V3.monotone(law_full(p)), n)
    w1, f1 = L[-1]
    return [[round(w, 3), round(f, 1)] for w, f in L] + [[round(w1 + 0.3, 3), round(max(f1 * 4.0, f1 + 2000.0), 1)]]


def body(p):
    """(body, zone) solids of the part in its print frame (v3.solid), the stepped top cut"""
    V3, _, _, _, G = _v3()
    p = norm(p)
    s = v3spec(p)
    b, z = V3.solid(s)
    if p.get("step"):
        rs, g = p["step"][:2]
        big = p["H"] + 5.0
        if step_inner(p):
            ann = G.cyl([0, 0, p["H"] - g], [0, 0, big], rs, seg=96)
        else:
            ann = G.diff(G.cyl([0, 0, p["H"] - g], [0, 0, big], p["a"] + 2.0, seg=96),
                         [G.cyl([0, 0, p["H"] - g - 1.0], [0, 0, big + 1.0], rs, seg=96)])
        b = G.diff(b, [ann])
        z = b ^ G.diff(z, [])
    return b, z


@_faced
def grams(p):
    """dict(tpu, part, tip) g: v3.mass's rule (skin at full density, the zone under the plate, each layer's core at its infill),
    generalised to n layers and a stepped ring (E)"""
    V3, L3, V, _, G = _v3()
    p = norm(p)
    s = v3spec(p)
    role = p.get("role", "B")
    if _simple(p):
        tpu = V3.mass(s)
    else:
        b, zone = body(p)
        Vb, A = b.volume(), b.surface_area()
        Vz = zone.volume()
        sk = V.SKIN
        skin = min(A * sk, Vb)
        top = V3.top(s)
        lay = p["layers"]
        rr = p["step"][2] if p.get("step") else None
        if rr is not None:
            rs = p["step"][0]
            inner = b ^ G.cyl([0, 0, -5], [0, 0, p["H"] + 5], rs, seg=96)
            outer = G.diff(b, [G.cyl([0, 0, -5], [0, 0, p["H"] + 5], rs, seg=96)])
            ring, cen = (inner, outer) if step_inner(p) else (outer, inner)
        else:
            ring, cen = None, b
        Vc = cen.volume()
        core = 0.0
        above_prev, area_prev = 0.0, 0.0
        for k in range(len(lay)):
            zlo = top - lay[k + 1][0] if k + 1 < len(lay) else None
            if zlo is None:
                Vk = Vc - above_prev
            else:
                up = cen.trim_by_plane((0.0, 0.0, 1.0), zlo)
                Vk = up.volume() - above_prev
                above_prev = up.volume()
            core += max(Vk, 0.0) * (1.0 - skin / max(Vb, 1e-9)) * lay[k][1]
        if ring is not None:
            core += ring.volume() * (1.0 - skin / max(Vb, 1e-9)) * rr
        st = p.get("stop")
        if st:
            zin = b ^ G.cyl([0, 0, -5], [0, 0, p["H"] + 5], st[2], seg=96)
            zs = top - st[0]
            Vs = zin.volume() - zin.trim_by_plane((0.0, 0.0, 1.0), zs).volume()
            r0 = [x[1] for x in lay if x[0] <= st[0]][-1]
            core += Vs * (1.0 - skin / max(Vb, 1e-9)) * (st[1] - r0)
        tpu = 1.20e-3 * (skin + max(Vz - 0.3 * skin, 0.0) * (1 - main_rho(p)) + core)
    part = tpu + V.plate_mass() + V.HW_G["overseer"]
    return dict(tpu=round(float(tpu), 3), part=round(float(part), 3), tip=round(float(part) + INSERT_G[role], 3))


@_faced
def top(p):
    return float(_v3()[0].top(v3spec(p)))


@_faced
def modifiers(p):
    """the slicer's modifiers on the part (same origin): [(name, solid, infill)]: the 100 % zone under the plate, each layer that
    is not the main one (its band), the stop (a cylinder r under its depth), a step's ring. The part's own infill is main_rho"""
    G = _v3()[4]
    p = norm(p)
    b, zone = body(p)
    tp = float(_v3()[0].top(v3spec(p)))
    out = [("solid", zone, 1.0)]
    lay = p["layers"]
    mr = main_rho(p)
    for k, (dk, rho) in enumerate(lay):
        if rho == mr:
            continue
        hi = tp + 1.0 if k == 0 else tp - dk
        lo = tp - lay[k + 1][0] if k + 1 < len(lay) else -5.0
        out.append((f"layer {round(100 * rho)} %", b ^ G.box([-40, -40, lo], [40, 40, hi]), rho))
    zt = _v3()[2].OS["zone_top"]                 # a stop or step modifier is a plain solid from the plate's cover up (the slicer
    if p.get("stop"):                            # applies it where the part is; cut by the counterbores it would leave necks)
        d_, r_, R_ = p["stop"]
        out.append((f"stop {round(100 * r_)} %", G.cyl([0, 0, zt], [0, 0, tp - d_], R_, seg=96), r_))
    if p.get("step"):
        rs = p["step"][0]
        c = G.cyl([0, 0, zt], [0, 0, p["H"] + 1.0], rs, seg=96)
        ring = c if step_inner(p) else G.diff(G.cyl([0, 0, zt], [0, 0, p["H"] + 1.0], p["a"] + 1.0, seg=96),
                                              [G.cyl([0, 0, zt - 1.0], [0, 0, p["H"] + 2.0], rs, seg=96)])
        out.append((f"step {round(100 * p['step'][2])} %", ring, p["step"][2]))
    return out


def energy(curve, F=None):
    """J under the curve to the force F (None: to the last point before the stop)"""
    w = [0.0] + [q[0] for q in curve[:-1]]; f = [0.0] + [q[1] for q in curve[:-1]]
    W = np.linspace(0.0, w[-1], 4000); Fi = np.interp(W, w, f)
    if F is not None:
        m = Fi <= F
        k = int(np.argmax(~m)) if (~m).any() else len(W)
        W, Fi = W[:k], Fi[:k]
    return float(np.trapezoid(Fi, W) / 1000.0) if len(W) > 1 else 0.0


def fuse(curve, F_fuse, length):
    """a crush fuse behind the pad (duet/research/offroad_suspension.md candidate 3): once the pad's force reaches F_fuse the
    fuse crushes at F_fuse over length mm, then the pad's own curve goes on (E)"""
    w = np.array([q[0] for q in curve]); f = np.array([q[1] for q in curve])
    if f.max() <= F_fuse:
        return [list(q) for q in curve]
    k = int(np.argmax(f > F_fuse))
    w0 = float(np.interp(F_fuse, [f[k - 1] if k else 0.0, f[k]], [w[k - 1] if k else 0.0, w[k]]))
    out = [[float(a), float(b)] for a, b in zip(w[:k], f[:k])] + [[w0, F_fuse], [w0 + length, F_fuse * 1.01]]
    out += [[float(a) + length, float(b)] for a, b in zip(w[k:], f[k:])]
    return [[round(a, 3), round(b, 1)] for a, b in out]


# ------------------------------------------------------------------------------------------------ the pick (set by the field)
FIELD = os.path.join(ROOT, "duet", "results", "overseer_v2_tpu_field.json")


def pick_parts():
    """the pick's part specs: dict(feet=spec | None, tops=spec | None) (None: today's)"""
    return json.load(open(FIELD))["pick"]["parts"]


def profile(p):
    """the revolved outline (r, z over the floor) v2.py draws and checks (its RINGS prof): flat on the floor to R_FLOOR, 45 deg up
    to the column's radius, straight, the crown fillet, the flat crown"""
    from duet.bumpers import v2 as V, rdome as RD
    p = norm(p)
    a, H = float(p["a"]), float(p["H"])
    f = float(p.get("f") or V.FILLET); rf = RD.R_FLOOR["overseer"]
    out = [[0.0, 0.0], [rf, 0.0], [a, round(a - rf, 3)], [a, H - f]]
    for t in np.linspace(0.0, math.pi / 2, 7)[1:-1]:
        out.append([round(a - f + f * math.cos(t), 3), round(H - f + f * math.sin(t), 3)])
    return out + [[a - f, H], [0.0, H]]


def ring_entry(p, role):
    """v2.py's RINGS entry for a part spec: a, top, R, rho, part_g, stroke, law, prof (E)"""
    q = dict(p, role=role)
    L = law(q)
    return dict(a=float(q["a"]), top=float(q["H"]), R=20.0, rho=float(main_rho(q)), part_g=grams(q)["part"],
                stroke=float(L[-2][0]), law=L, prof=profile(q), tpu2=q)


def hook(RINGS):
    """v2.py's one line: with the environment variable TPU2=pick (or a field id) the pick's feet and tops replace RINGS' B and T;
    unset, RINGS is returned as it was. The entries come from the field file (written by tpu2_field.py collect) or are computed.
    Placement changes (a bumper dropped, the feet's angle) are not wired here: TPU_V2.md says which the pick needs"""
    sel = os.environ.get("TPU2", "").strip()
    if not sel:
        return RINGS
    J = json.load(open(FIELD))
    if sel in ("pick", J["pick"]["id"]):
        parts, ready = J["pick"]["parts"], J["pick"].get("rings") or {}
    else:
        row = next(r for r in J["rows"] if r["id"] == sel)
        parts, ready = row["spec"], {}
    out = dict(RINGS)
    for role, key in (("B", "feet"), ("T", "tops")):
        if parts.get(key):
            sp = {k: v for k, v in parts[key].items() if not k.startswith("_")}
            out[role] = ready.get(role) or ring_entry(sp, role)
    return out
