"""v2 domes and feet on the raised dish face (rdome.py, interface.json): the solid, the print frame, the crush law, the mass.

Print frame = the part's own frame: z along the bumper axis, z = 0 the dish floor (the bed), the crown up; in the node frame
the part sits at z_f (per node, interface.json). One part per ring serves every node of that ring (the dish is the same on
every node), so the print files are per ring, not per node.

Shapes (kind):
  dome    sphere R, crown H over the floor, its underside flat on the floor to R_FLOOR then 45 deg up and out until it meets the
          sphere (footprint a); gyroid TPU 95A (or foaming TPU, an option).
  column  a cylinder of radius a with a top fillet, the same underside; hex core along the axis (Bambu's honeycomb sparse infill
          stacks straight up when printed axis up): a flat plateau. The landing-foot candidate (bumper research concepts.md).
  spheroid  study only: an oblate (F) or prolate (E) cap, semi-axes A (radial) and C (axial).
Retention: Scout washer ring hole, shelf and counterbore; Overseer stadium plate pocket over a shelf, two counterbores (below).

Crush law (E): a column model like duet/lib/bumper.py: columns along the axis from the outer surface down to the first hard
surface (the dish, the shelf or the plate's solid cover; a slicer modifier makes those 100 %); a column with only air under it
(past the face edge) carries K_FREE of the plateau; no TPU in the counterbores; the law stops where the wall meets the screw
heads. Stress: gyroid TPU 95A, dome_model.foam_stress (impact rate); hex core: honeycomb TPU absorbs 42 % more than gyroid at
the same density (Beloshenko 2021, P), taken as a 1.42 x plateau that stays flat (no 25 % rise), a 1.15 x peak at 4 %, the
same densification (E).
"""
import math
import numpy as np
import manifold3d as mf

from duet.lib import dome_model as DM, geom as G
from duet.bumpers import rdome as RD

SEG = 96
SKIN = 0.45                 # one wall (0.45) plus top shells, the domes study's skin
RHO_TPU = 1.20              # g/cm3 TPU 95A (and foaming TPU printed unfoamed)
RHO_PCTG = 1.21
K_FREE = 0.5
HEX_GAIN, HEX_PEAK = 1.42, 1.15
FILLET = 3.0                # column top fillet

# the retention in the print frame (C). z = 0 the dome's flat bottom (on the node's floor).
# Scout: the node's PCTG ring (OD 8 x 2.2) stands in a Ø8.4 hole; the M3 x 12 x 1 washer goes in from the top through a Ø13
# counterbore and lies on a solid TPU shelf 2.4 thick; screwed down it squeezes the shelf 0.2 and lands on the ring. Pulled
# off, the shelf under the washer rim punches out: tau x pi x 12 x 2.4.
SC = dict(ring_hole=4.2, shelf_top=2.4, r_cb=6.5, zone_r=7.5, head_top=2.2 + 1.0 + 1.65, washer=(12.0, 1.0),
          screw="M3 x 8 button head (ISO 7380)", screw_L=8.0)
# Overseer: a printed PCTG stadium plate 2.4 thick (21 x 11: radius 5.5 round each screw at +-5, the load path straight to the
# two screws, so it barely bends: a round Ø18 plate needs 3.0 for the same stress, 0.3 g more and 0.6 higher) with two Ø7.4
# bosses under it (3.8 long) lies on a solid TPU shelf 4.0 thick in a stadium pocket (4.0 and 6.4 are 0.2 layer tops: the pause
# goes at 6.4); the bosses go down through the shelf and, screwed down, land on the floor (PCTG on PCTG, the shelf squeezed
# 0.2). The cover printed over the plate after the pause captures it (dome and plate are one part; the stadium keys its turn).
# Pulled off, the shelf under the plate rim punches out: tau x the rim's sum of shelf height (4.0, less past the floor's
# radius where the underside rises) = 796 N at 4 MPa (597 to 1195). Plate bending at the release: about 25 MPa (E, a 2.65
# cantilever from the head's edge, PCTG about 36 MPa yield P); if it yields the dome lets go, still before the inserts
# (2 x about 910 N, E).
OS = dict(plate_rs=5.5, plate_t=2.4, shelf=4.0, boss_d=7.4, squeeze=0.2, pocket_gap=0.2, boss_hole=3.9, screw_x=5.0, r_cb=3.5,
          screw_hole=1.7, zone_rs=(4.0, 7.2), shells=0.8, release_tau4=796.0,
          screw="M3 x 12 button head (ISO 7380), two", screw_L=12.0)
OS["boss_h"] = OS["shelf"] - OS["squeeze"]
OS["plate_top"] = OS["shelf"] + OS["plate_t"]
OS["head_top"] = OS["plate_top"] + 1.65
SC["zone_top"] = SC["shelf_top"]
OS["zone_top"] = OS["plate_top"] + OS["shells"]           # the cover's first shells over the plate are solid (slicer)
OS["pocket_rs"] = OS["plate_rs"] + OS["pocket_gap"]
# hardware (E: steel 7.9 g/cm3; button head about 25 mm3 + 5.7 mm3 per mm of shank; washer 12 x 3.2 x 1)
HW_G = dict(scout=round(7.9e-3 * (25 + 5.7 * 8) + 7.9e-3 * math.pi * (36 - 2.56), 2),
            overseer=round(2 * 7.9e-3 * (25 + 5.7 * 12), 2))


def spec(drone, kind="dome", H=None, rho=0.2, R=None, a=None, A=None, C=None, r_in=None, law="gyroid",
         wall_rho=DM.WALL_SOLID, wall=1.2, name=None, cap=None, rho_cap=None):
    """kind: dome (sphere R), spheroid (A radial, C axial), ring (sphere R, open centre r_in), column (flat top, radius a),
    bellows (a thin-walled column, wall thick: smeared as a hex column at its wall's area fraction, E). H is the crown over
    the floor (z_f), print frame. cap, rho_cap: a dual-rate foot, the top cap mm (down from the crown) at the softer infill
    rho_cap over the stiffer core rho (one height-range modifier in the slicer)."""
    s = dict(drone=drone, kind=kind, H=float(H), rho=float(rho), law=law, wall_rho=float(wall_rho), rf=RD.R_FLOOR[drone],
             R=R, A=A, C=C, r_in=r_in, name=name, cap=float(cap) if cap else None,
             rho_cap=float(rho_cap) if rho_cap else None)
    if kind in ("dome", "ring"):
        s["a"] = _meet(lambda r: _sphere(R, s["H"], r), R, s["rf"])
    elif kind == "spheroid":
        s["a"] = _meet(lambda r: _spheroid(A, C, s["H"], r), A, s["rf"])
    else:
        s["a"] = float(a)
    if kind == "bellows":
        s.update(law="hex", wall=wall, rho=round(min(0.5, 1.15 * 2 * wall / s["a"]), 3))
    if kind == "ring" and r_in is None:
        s["r_in"] = round(0.45 * s["a"], 2)
    return s


def _sphere(R, H, r):
    return H - R + np.sqrt(np.maximum(R * R - np.asarray(r, float) ** 2, 0.0))


def _spheroid(A, C, H, r):
    return H - C + C * np.sqrt(np.maximum(1 - (np.asarray(r, float) / A) ** 2, 0.0))


def _meet(f, rmax, rf):
    """radius where the outer surface f(r) comes down to the 45 deg underside z = r - rf (the footprint a)"""
    lo, hi = rf, rmax
    for _ in range(60):
        m = 0.5 * (lo + hi)
        (lo, hi) = (m, hi) if float(f(m)) > m - rf else (lo, m)
    return lo


def footprint(R, H, rf):
    return _meet(lambda r: _sphere(R, H, r), R, rf)


def outer(s, r):
    """outer surface height over radius r (inside the footprint), print frame"""
    r = np.asarray(r, float)
    k = s["kind"]
    if k in ("dome", "ring"):
        z = _sphere(s["R"], s["H"], r)
    elif k == "spheroid":
        z = _spheroid(s["A"], s["C"], s["H"], r)
    else:
        f = FILLET; a = s["a"]
        z = np.full(r.shape, s["H"])
        m = r > a - f
        z[m] = s["H"] - f + np.sqrt(np.maximum(f * f - (r[m] - (a - f)) ** 2, 0.0))
    return np.maximum(z, r - s["rf"])


def under(s, r):
    return np.maximum(0.0, np.asarray(r, float) - s["rf"])


def head_top(s):
    return SC["head_top"] if s["drone"] == "scout" else OS["head_top"]


def top(s):
    """the part's real crown: the highest TPU (a counterbore or an open centre takes the sphere's top away), print frame"""
    if "_top" not in s:
        s["_top"] = round(float(columns(s, n=160)["zo"].max()), 3)
    return s["_top"]


def stroke(s):
    """crown travel until a flat surface meets the screw head(s)"""
    return top(s) - head_top(s)


def proud(s):
    """crown over the face edge (z_b = z_f + 2.0)"""
    return top(s) - RD.H_CUP


# --------------------------------------------------------------------------------------------------------------- law
def stress(s, eps, rho):
    if s["law"] == "gyroid":
        return DM.foam_stress(eps, rho, wall_rho=s["wall_rho"])
    sp = HEX_GAIN * DM.sigma_pl(rho, wall_rho=s["wall_rho"]); ed = DM.eps_d(rho, s["wall_rho"])
    eps = np.asarray(eps, float)
    out = np.where(eps < 0.04, HEX_PEAK * sp * eps / 0.04, sp)
    dens = sp * np.exp(np.clip(8.0 * (eps - ed) / (1 - ed), 0, 50))
    return np.where(eps > ed, dens, out)


def plateau(s, rho):
    return (1.0 if s["law"] == "gyroid" else HEX_GAIN) * DM.sigma_pl(rho, wall_rho=s["wall_rho"])


def columns(s, n=120):
    a = s["a"]
    g = np.linspace(-a, a, n); dx = g[1] - g[0]
    x, y = np.meshgrid(g, g); x = x.ravel(); y = y.ravel(); r = np.hypot(x, y)
    m0 = r < a
    x, y, r = x[m0], y[m0], r[m0]
    zo = outer(s, r); zu = under(s, r)
    hard = r <= RD.R_FACE_D[s["drone"]]
    if s["drone"] == "scout":
        keep = r >= SC["r_cb"]
        zone = r <= SC["zone_r"]
        zh = np.where(zone, np.maximum(zu, SC["shelf_top"]), zu)
    else:
        keep = (np.hypot(x - OS["screw_x"], y) >= OS["r_cb"]) & (np.hypot(x + OS["screw_x"], y) >= OS["r_cb"])
        ds = _stadium_dist(x, y)
        zone = ds <= OS["zone_rs"][1]
        zh = np.where(ds <= OS["pocket_rs"], OS["zone_top"], np.where(zone, np.maximum(zu, OS["shelf"]), zu))
    hard = hard | zone
    if s["kind"] == "ring":
        keep &= r >= s["r_in"]
    keep &= zo > zh + 0.05
    return dict(x=x[keep], y=y[keep], r=r[keep], dA=dx * dx, zo=zo[keep], zh=zh[keep], hard=hard[keep])


def _stadium_dist(x, y):
    """distance from the segment between the two screws (x = +-screw_x, y = 0): a stadium of radius r is ds <= r"""
    return np.hypot(np.maximum(np.abs(x) - OS["screw_x"], 0.0), y)


def _stadium(rs, z0, z1, seg=64):
    sx = OS["screw_x"]
    return G.hull([G.cyl([sx, 0, z0], [sx, 0, z1], rs, seg=seg), G.cyl([-sx, 0, z0], [-sx, 0, z1], rs, seg=seg)])


def law_full(s, n_w=80):
    if s.get("cap"):
        return _law_graded(s, n_w)
    c = columns(s)
    Hc = c["zo"] - c["zh"]
    out = []
    for w in np.linspace(0.0, stroke(s), n_w)[1:]:
        d = w - (top(s) - c["zo"]); m = d > 0
        eps = np.clip(np.where(m, d / Hc, 0.0), 0.0, 0.99)
        sig = stress(s, eps, s["rho"])
        sig = np.where(c["hard"], sig, np.minimum(sig, K_FREE * plateau(s, s["rho"])))
        out.append((float(w), float(np.sum(np.where(m, sig, 0.0)) * c["dA"])))
    return out


def z_split(s):
    """the dual-rate foot's split (print frame): the soft cap above, the stiff core below"""
    return top(s) - s["cap"]


_SIG = np.geomspace(1e-4, 2e3, 900)


def _eps_of_sig(s, rho):
    """the inverse of a monotone version of the stress law (the hex 1.15 peak left out, a 2 % rise on its plateau so the
    inverse is single valued): strain at each stress of _SIG"""
    e = np.linspace(0.0, 0.995, 4000)
    if s["law"] == "gyroid":
        sg = DM.foam_stress(e, rho, wall_rho=s["wall_rho"])
    else:
        sp = plateau(s, rho); ed = DM.eps_d(rho, s["wall_rho"])
        sg = np.where(e < 0.04, sp * e / 0.04, sp * (1 + 0.02 * (e - 0.04) / (ed - 0.04)))
        sg = np.where(e > ed, sp * 1.02 * np.exp(np.clip(8.0 * (e - ed) / (1 - ed), 0, 50)), sg)
    sg = np.maximum.accumulate(sg + 1e-9 * e)
    return np.interp(_SIG, sg, e)


def _law_graded(s, n_w=80):
    """dual-rate column model: each column is the soft cap (rho_cap) over the stiff core (rho) in series, one stress
    through both; the cap crushes first, then the core (E, the same laws as one-rate)"""
    c = columns(s)
    Hc = c["zo"] - c["zh"]
    zs = z_split(s)
    ht = np.clip(c["zo"] - np.maximum(zs, c["zh"]), 0.0, Hc)
    hb = Hc - ht
    et, eb = _eps_of_sig(s, s["rho_cap"]), _eps_of_sig(s, s["rho"])
    cap_free = K_FREE * plateau(s, s["rho"])
    key = np.round(ht / 0.05).astype(int) * 100000 + np.round(hb / 0.05).astype(int)
    groups = {}
    for i, k in enumerate(key):
        groups.setdefault(k, []).append(i)
    ws = np.linspace(0.0, stroke(s), n_w)[1:]
    F = np.zeros(len(ws))
    t0 = top(s)
    for k, idx in groups.items():
        idx = np.array(idx)
        D = ht[idx[0]] * et + hb[idx[0]] * eb                  # column shortening at each stress
        D = np.maximum.accumulate(D + 1e-12 * np.arange(len(D)))
        d = ws[None, :] - (t0 - c["zo"][idx])[:, None]          # columns x crown travel
        sig = np.where(d > 0, np.interp(d, D, _SIG), 0.0)
        sig = np.where(c["hard"][idx][:, None], sig, np.minimum(sig, cap_free))
        F += sig.sum(axis=0) * c["dA"]
    return [(float(w), float(f)) for w, f in zip(ws, F)]


def law(s, n=12):
    """[(mm, N)] for the frame model's CurveLaw; past the last point (the heads) a steep rise"""
    L = DM.thin(law_full(s), n)
    w1, f1 = L[-1]
    return [[round(w, 3), round(f, 1)] for w, f in L] + [[round(w1 + 0.3, 3), round(max(f1 * 4.0, f1 + 2000.0), 1)]]


def energy_J(s, F_cap=None):
    return DM.energy(law_full(s), F_cap)


# ------------------------------------------------------------------------------------------------------------- solids
def _revolve(prof, seg=SEG):
    cs = mf.CrossSection([prof])
    if cs.area() < 0:
        cs = mf.CrossSection([prof[::-1]])
    return mf.Manifold.revolve(cs, seg, 360.0)


def profile(s):
    a = s["a"]; rf = s["rf"]
    prof = [(0.0, 0.0), (rf, 0.0), (a, a - rf)]
    if s["kind"] in ("column", "bellows"):
        f = FILLET
        prof += [(a, s["H"] - f)]
        prof += [(a - f + f * math.cos(t), s["H"] - f + f * math.sin(t)) for t in np.linspace(0, math.pi / 2, 12)[1:]]
        prof += [(0.0, s["H"])]
    else:
        rs = np.linspace(a, 0.0, 72)[1:]
        prof += [(float(r), float(outer(s, np.array([r]))[0])) for r in rs]
    return prof


def envelope(s):
    return _revolve(profile(s))


def solid(s):
    """the printed TPU part, print frame; returns (body, zone): zone is the part of the body printed 100 % (a modifier)"""
    body = envelope(s)
    big = s["H"] + 5.0
    if s["drone"] == "scout":
        cuts = [G.cyl([0, 0, -1], [0, 0, SC["shelf_top"]], SC["ring_hole"], seg=64),
                G.cyl([0, 0, SC["shelf_top"]], [0, 0, big], max(SC["r_cb"], s.get("r_in") or 0), seg=64)]
        body = G.diff(body, cuts)
        zone = G.cyl([0, 0, -1], [0, 0, SC["shelf_top"]], SC["zone_r"], seg=64)
    else:
        sx = OS["screw_x"]; sh = OS["shelf"]; pt = OS["plate_top"]
        cuts = [_stadium(OS["pocket_rs"], sh, pt)]
        cuts += [G.cyl([q, 0, -1], [q, 0, sh + 0.01], OS["boss_hole"], seg=48) for q in (sx, -sx)]
        cuts += [G.cyl([q, 0, pt - 0.01], [q, 0, big], OS["r_cb"], seg=48) for q in (sx, -sx)]
        if s["kind"] == "ring":
            cuts.append(G.cyl([0, 0, OS["zone_top"] + 0.2], [0, 0, big], min(s["r_in"], 8.0), seg=64))
        body = G.diff(body, cuts)
        zone = G.diff(_stadium(OS["zone_rs"][1], -1, sh), [_stadium(OS["zone_rs"][0], -2, sh + 1)])
    return body, body ^ zone


def plate():
    """the Overseer's captured stadium plate (PCTG), print frame: its top face on the bed, the two bosses up"""
    t = OS["plate_t"]; h = t + OS["boss_h"]; sx = OS["screw_x"]
    p = G.union([_stadium(OS["plate_rs"], 0, t, seg=96)] +
                [G.cyl([q, 0, t - 0.01], [q, 0, h], OS["boss_d"] / 2, seg=48) for q in (sx, -sx)])
    return G.diff(p, [G.cyl([q, 0, -1], [q, 0, h + 1], OS["screw_hole"], seg=32) for q in (sx, -sx)])


def mass(s, m=None):
    """grams (E): a skin SKIN thick at the wall density, the modifier zone solid, the rest at the infill (a dual-rate foot:
    the cap above z_split at rho_cap)"""
    body, zone = solid(s) if m is None else m
    V, A = body.volume(), body.surface_area()
    Vz = zone.volume()
    skin = min(A * SKIN, V)
    rw = s["wall_rho"] * 1e-3
    core = (V - skin) * s["rho"]
    if s.get("cap"):
        zs = z_split(s)
        up = body.trim_by_plane((0.0, 0.0, 1.0), zs)
        cut = sum(abs(p.area()) for p in [body.slice(zs)]) if up.volume() > 0 else 0.0
        Vt = up.volume(); skin_t = min(max(up.surface_area() - cut, 0.0) * SKIN, Vt)
        Vb = V - Vt; skin_b = max(skin - skin_t, 0.0)
        core = (Vt - skin_t) * s["rho_cap"] + (Vb - skin_b) * s["rho"]
    return float(rw * (skin + max(Vz - 0.3 * skin, 0.0) * (1 - s["rho"]) + core))


def cap_modifier(s, m=None):
    """the dual-rate foot's slicer modifier: the body above z_split (infill rho_cap)"""
    body = (solid(s) if m is None else m)[0]
    return body.trim_by_plane((0.0, 0.0, 1.0), z_split(s))


def plate_mass():
    return float(plate().volume() * RHO_PCTG * 1e-3)


def part_mass(s, m=None):
    """the dome or foot as fitted: TPU + (Overseer) the plate + the screws (and the Scout washer), g (E)"""
    return mass(s, m) + (plate_mass() if s["drone"] == "overseer" else 0.0) + HW_G[s["drone"]]


# ----------------------------------------------------------------------------------------------------------- release
def release_N(drone, tau=None):
    """retention release force (E): the shelf under the washer or plate rim punches out, tau x pi x D x t"""
    t = RD.TAU if tau is None else (tau,)
    if drone == "scout":
        return [round(x * math.pi * SC["washer"][0] * SC["shelf_top"], 0) for x in t]
    return [round(x / 4.0 * OS["release_tau4"], 0) for x in t]


# ------------------------------------------------------------------------------------------------------------ coupons
def seat_coupon(drone):
    """PCTG seat block for the pull and drop tests: the node's face as drawn (flat floor, 45 deg dish up 2.0 to the face edge,
    the insert pilots Ø4.0 x 7 under the floor at a 3.0 wall, the Scout's washer ring), on a square block with vise flats.
    Print frame: the block's bottom on the bed, the dish up (no supports)."""
    rf = RD.R_FLOOR[drone]; rface = RD.R_FACE_D[drone]
    half = rface + 7.0
    zf = RD.PILOT_L + RD.BOSS_WALL                                   # floor 10.0 over the bed: the pilot keeps 3.0 under it
    zt = zf + RD.H_CUP
    blk = G.box([-half, -half, 0.0], [half, half, zt])
    dish = _revolve([(0.0, zf), (rf, zf), (rface, zt), (rface + 0.01, zt + 5), (0.0, zt + 5)])
    body = G.diff(blk, [dish])
    pts = [(0.0, 0.0)] if drone == "scout" else [(OS["screw_x"], 0.0), (-OS["screw_x"], 0.0)]
    cuts = [G.cyl([x, y, zf - RD.PILOT_L], [x, y, zf + 4], RD.PILOT_D / 2, seg=32) for x, y in pts]   # through the ring
    if drone == "scout":
        ring = G.cyl([0, 0, zf - 0.01], [0, 0, zf + 2.2], 4.0, seg=48)                  # the node's washer ring, OD 8 x 2.2
        body = G.union([body, ring])
    return G.diff(body, cuts)


def pull_puck(drone):
    """TPU 95A pull puck: the dome's bottom and retention exactly (shelf, washer or plate, counterbores), a plain cylinder
    above with a Ø5 cord hole across it over the screw heads; print 100 % (the release is the shelf, solid in the dome too).
    Print frame as the dome: flat bottom on the bed."""
    rf = RD.R_FLOOR[drone]
    R = 13.0 if drone == "scout" else 16.0
    ht = SC["head_top"] if drone == "scout" else OS["head_top"]
    zc = ht + 4.5                                                    # cord hole centre: the screwdriver goes in first
    H = zc + 2.5 + 5.0
    s = dict(drone=drone, kind="column", H=H, a=R, rf=rf, rho=1.0, law="gyroid", wall_rho=DM.WALL_SOLID, r_in=None)
    body, _ = solid(s)
    a, b = ([0, -R - 1], [0, R + 1]) if drone == "scout" else ([-R - 1, 0], [R + 1, 0])   # Overseer: along the screws' line
    zr = zc + 2.5 * math.sqrt(2)
    hole = G.hull([G.cyl(a + [zc], b + [zc], 2.5, seg=32), G.cyl(a + [zr], b + [zr], 0.05, seg=8)])     # teardrop roof
    return G.diff(body, [hole])
