"""v3 bumper study: shape x infill pattern x density, loaded on and off axis (Spark 4 Dec: "Can we confirm the I fill is optimal
it Dosent look like the best compression"; "We need to stop comps comparing one or two structures ... This includes the shape
of the bumpers as well"). Method, field and sources: duet/bumpers/STUDY.md, section "Shape and infill study (4 Dec)".

Same envelope as v2 (v2.py, rdome.py): the same dish seat, screws, washer or plate, the part no wider than today's footprint and
its crown no higher than today's (proud, C). Print frame: z along the bumper axis, z = 0 the dish floor (the bed), crown up.

Crush model (E), v2's column model generalised:
  * columns run along the LOAD direction, not the part's axis: a flat platen (the ground, a wall) tilted th to the axis pushes
    along its normal; each column runs from where it first meets TPU down to the first thing under it: hard (the PCTG dish,
    the solid shelf, the plate and its cover, the washer ring: supported) or air (an overhang, a counterbore, the gap under an
    hourglass's bulb: free, carries kfree x the plateau, v2's K_FREE rule);
  * the column's crush strain is the platen's penetration over its length; the stress is the pattern's law at the infill
    density and at the angle th between the load and the pattern's own axis (the print's z, the part's axis);
  * the law stops where the platen meets a screw head (v2's stroke), then a steep rise.
At th = 0 with v2's own laws (pattern "v2hex" or "gyroid") this is v2's law_full (check: study3 --check).

Pattern laws (E, built on published tests, every source in SOURCES and STUDY.md): plateau stress
  sigma_pl = C x k(th) x RATE x SIG20 x (rho / 0.20) ** n     (dome_model.py's gyroid law is C = 1, n = 2, k = 1)
linear to strain 0.04 at peak x sigma_pl, back down to the plateau over the next DROP strain when peak > 1 (cell-wall
buckling of a straight-stacked 2D pattern), the plateau rising by `rise` to eps_d = 1 - ad x rho, then densification
(dome_model's exp law). Off the pattern's axis the plateau takes k(th) (table OFF) and the peak fades as
1 + (peak - 1) exp(-(th / PEAK_FADE) ** 2).
"""
import math
import numpy as np
import manifold3d as mf

from duet.lib import dome_model as DM, geom as G
from duet.bumpers import v2 as V, rdome as RD

SOURCES = {
    "BEL21": "Beloshenko et al. 2021, Polymers 13(17) 2986: TPU honeycomb vs gyroid lattices, compression",
    "LC21": "Leon-Calero et al. 2021, Polymers 13 (PMC8540301): ten TPUs, grid / gyroid / honeycomb infill 10-80 %, compression",
    "NACE21": "Nace et al. 2021, Rapid Prototyping J 27(11): TPU 93A concentric, cross, cross3D, gyroid infill, compression",
    "BUS25": "Bustihan, Hirian, Botiz 2025, Polymers 17(22) 3035: TPU 70A / 85A / 95A honeycombs, out-of-plane, 3 cycles",
    "INS25": "Infill pattern and density of 3D-printed insoles, Applied Sciences 2025, 15(7) 3916: TPU95 honeycomb, grid, "
             "triangular, cubic, gyroid at 14-20 %",
    "WANG25": "Wang et al. 2025, BioResources 20(3) 5398: Bambu TPU 75A-95A corner guards, linear / honeycomb / gyroid",
    "JL22": "Jung and Lee 2022, J Korean Soc Clothing Textiles 46(3) 481: TPU, 12 Cura infill patterns at 20 / 50 / 80 %",
    "ARQ23": "Arquilla et al. 2023, Materials 16 5462: Al honeycomb under combined normal-shear load at 0, 15, 25 deg",
    "BATES16": "Bates, Farrow, Trask 2016 (SPIE) and 2019 (Materials & Design): NinjaFlex TPU honeycombs, uniform and graded",
    "GA97": "Gibson and Ashby 1997, Cellular Solids, 2nd ed.: honeycomb and foam scaling, densification 1 - 1.4 rho",
    "QIU04": "Qiu, Lang, Slocum 2004, J MEMS 13(2): curved-beam bistable mechanism, F_top about 740 E I h / l^3",
    "ORCA": "OrcaSlicer wiki, infill patterns quick reference: relative X-Y / Z strength ratings (rigid material)",
    "BAMBU": "Bambu Lab wiki, Bambu Studio fill patterns and Locked Zag pages",
}

DROP = 0.04          # strain over which a buckled 2D pattern falls back to its plateau (E)
PEAK_FADE = 10.2     # deg: ARQ23, the Al honeycomb peak / plateau 1.88 at 0 deg falls to 1.10 at 15 deg (fit, E)
# k(th): plateau along the load at th off the pattern's axis, over its on-axis plateau
OFF = {
    "prism": ((0, 15, 25, 45, 90), (1.0, 0.95, 0.75, 0.40, 0.10)),     # ARQ23 measured to 25 deg (P); 45 and 90 E (GA97 in-plane)
    "tri": ((0, 15, 25, 45, 90), (1.0, 0.97, 0.86, 0.62, 0.35)),       # triangulated walls take shear in-plane (E)
    "rings": ((0, 15, 25, 45, 90), (1.0, 0.92, 0.68, 0.30, 0.06)),     # nested tubes, no radial ties (E)
    "iso": ((0, 90), (1.0, 1.0)),                                       # gyroid and the 3D patterns (E: cubic symmetry)
    "near": ((0, 45, 90), (1.0, 0.92, 0.95)),                           # 3D patterns with a z bias (E)
}

# C, n, peak, rise, ad: see the module doc; kfree: the share of the plateau a column over air carries; cross: lines that
# cross in one layer (the nozzle drags TPU over them); tier: 1 serious candidate, 2 listed and modelled, 3 listed only
PATTERNS = {
    "honeycomb": dict(bambu="Honeycomb", fam="2D hexagonal prisms, stacked straight up", C=1.42, n=2.0, peak=1.5, rise=0.0,
                      ad=1.5, off="prism", kfree=0.5, cross=0, tier=1,
                      why="BEL21 +42 % energy vs gyroid (P, abstract; its honeycomb at 29.7 % against gyroid 37.0 %); LC21, INS25, "
                          "WANG25: highest compressive strength and energy of the patterns tested (P); BUS25: TPU 95A hex out of "
                          "plane, peak 1.5 MPa, CLE 0.665, so peak / mean 1.5 (P)"),
    "grid": dict(bambu="Grid", fam="2D square prisms, both directions every layer", C=1.25, n=2.0, peak=1.5, rise=0.0, ad=1.5,
                 off="prism", kfree=0.5, cross=2, tier=1,
                 why="LC21: grid stiffer and stronger than gyroid at 10-20 %, under honeycomb (P); INS25 same order (P); NACE21: a "
                     "straight-stacked 2D pattern buckles and drops after collapse (P, cross pattern)"),
    "triangles": dict(bambu="Triangles", fam="2D triangular prisms, three directions every layer", C=1.30, n=2.0, peak=1.6,
                      rise=0.0, ad=1.5, off="tri", kfree=0.5, cross=3, tier=1,
                      why="INS25 tested (between honeycomb and gyroid, P); JL22: patterns with the same shape every layer carry "
                          "the most (P); peak and shear E"),
    "trihex": dict(bambu="Tri-hexagon", fam="2D kagome prisms", C=1.30, n=2.0, peak=1.5, rise=0.0, ad=1.5, off="tri", kfree=0.5,
                   cross=2, tier=2, why="no TPU test found; as triangles (E)"),
    "concentric": dict(bambu="Concentric", fam="2D nested rings", C=1.10, n=2.0, peak=1.6, rise=0.0, ad=1.5, off="rings",
                       kfree=0.2, cross=0, tier=1,
                       why="NACE21: concentric 20 % buckles and drops (elastoplastic), 30 % elastomeric; softest 2D (P)"),
    "rectilinear": dict(bambu="Rectilinear (also Zig Zag, Cross Zag)", fam="lines turning 90 deg every layer (woodpile)", C=0.55,
                        n=2.2, peak=1.0, rise=0.6, ad=1.4, off="iso", kfree=0.5, cross=0, tier=1,
                        why="ORCA: Z strength 2 of 6 against honeycomb 6 (rigid, P rating); JL22: alternating-layer patterns "
                            "carry less (P); WANG25: linear lowest of three (P); magnitude E"),
    "cubic": dict(bambu="Cubic", fam="3D: tilted planes, cubes on a corner", C=1.05, n=2.0, peak=1.05, rise=0.2, ad=1.45,
                  off="iso", kfree=0.5, cross=3, tier=1,
                  why="INS25: between honeycomb and gyroid (P); 3D, so no buckling drop (NACE21 for 3D patterns, P); C E"),
    "adaptive_cubic": dict(bambu="Adaptive Cubic", fam="cubic, cells growing toward the core", C=0.90, n=2.0, peak=1.05, rise=0.25,
                           ad=1.45, off="iso", kfree=0.5, cross=3, tier=2,
                           why="cubic with a coarser core (E: about 0.85 of cubic's plateau at the same nominal %)"),
    "gyroid": dict(bambu="Gyroid", fam="3D TPMS", C=1.0, n=2.0, peak=1.0, rise=0.25, ad=1.4, off="iso", kfree=0.5, cross=0, tier=1,
                   why="dome_model.py law (SIG20 0.27 MPa came from LC21's GRID 10-20 %, not gyroid; LC21: gyroid clearly under "
                       "grid at 10-20 %, P); NACE21: elastomeric, no drop (P); isotropic (E)"),
    "honeycomb3d": dict(bambu="3D Honeycomb", fam="3D: zigzag walls turning with height (truncated octahedra)", C=1.10, n=2.0,
                        peak=1.0, rise=0.30, ad=1.4, off="near", kfree=0.5, cross=0, tier=1,
                        why="no TPU test of this pattern found; NACE21's cross3D (a 3D pattern) had the highest plateau stiffness "
                            "and densification stress of four, elastomeric (P, analogue only); ORCA Z 5 of 6, less material; C E"),
    "crosshatch": dict(bambu="Cross Hatch", fam="blocks of straight walls turning 90 deg every few mm", C=1.15, n=2.0, peak=1.3,
                       rise=0.1, ad=1.45, off="tri", kfree=0.5, cross=0, tier=1,
                       why="no TPU test found; ORCA Z 5 (P rating); within a block the walls stack straight (peak E)"),
    "lockedzag": dict(bambu="Locked Zag", fam="cross zag skin, zig zag core", C=0.60, n=2.2, peak=1.0, rise=0.5, ad=1.4,
                      off="iso", kfree=0.5, cross=0, tier=3,
                      why="BAMBU: made for shoes; ORCA material 8 (heaviest), Z 3 (P ratings); like rectilinear in z (E)"),
    "v2hex": dict(bambu="Honeycomb (v2.py law, kept for the check)", fam="", C=V.HEX_GAIN, n=2.0, peak=V.HEX_PEAK, rise=0.0, ad=1.4,
                  off="iso", kfree=V.K_FREE, cross=0, tier=0, drop=0.0, fd=0.0, why="v2.py"),
}
NOT_IN_BAMBU = ["TPMS-D, Lateral Honeycomb, Lateral Lattice (OrcaSlicer 2.3 only, ORCA)",
                "Lightning, Hilbert Curve, Archimedean Chords, Octagram Spiral (no load path in z or decorative)",
                "Aligned Rectilinear (parallel plates in one direction: no lateral bracing, tips over)"]


def kth(p, th):
    x, y = OFF[PATTERNS[p]["off"]]
    return float(np.interp(abs(th), x, y))


def peak(p, th):
    return 1.0 + (PATTERNS[p]["peak"] - 1.0) * math.exp(-(abs(th) / PEAK_FADE) ** 2)


def plateau(p, rho, th=0.0):
    P = PATTERNS[p]
    return P["C"] * kth(p, th) * DM.RATE * DM.SIG20 * (rho / 0.20) ** P["n"]


def eps_d(p, rho):
    return min(0.75, 1.0 - PATTERNS[p]["ad"] * rho)


def stress(p, eps, rho, th=0.0):
    P = PATTERNS[p]
    sp, ed, pk = plateau(p, rho, th), eps_d(p, rho), peak(p, th)
    dr = P.get("drop", DROP)
    e = np.asarray(eps, float)
    pl = sp * (1.0 + P["rise"] * np.clip(e - 0.04, 0, None) / (ed - 0.04))
    out = np.where(e < 0.04, pk * sp * e / 0.04, pl)
    if pk > 1.0 and dr > 0:
        t = np.clip((e - 0.04) / dr, 0, 1)
        out = np.where((e >= 0.04) & (e < 0.04 + dr), pk * sp * (1 - t) + pl * t, out)
    dens = sp * (1.0 + P["rise"]) * np.exp(np.clip(8.0 * (e - ed) / (1 - ed), 0, 50))
    return np.where(e > ed, dens, out)


def eps_of_sig(p, rho, th, sig):
    """strain at each stress of sig on a monotone version of the law (the peak left out, a 2 % rise on a flat plateau so the
    inverse is single valued): for the series (graded) columns, as v2._eps_of_sig"""
    e = np.linspace(0.0, 0.995, 4000)
    P = PATTERNS[p]
    sp, ed = plateau(p, rho, th), eps_d(p, rho)
    r = max(P["rise"], 0.02)
    sg = np.where(e < 0.04, sp * e / 0.04, sp * (1 + r * (e - 0.04) / (ed - 0.04)))
    sg = np.where(e > ed, sp * (1 + r) * np.exp(np.clip(8.0 * (e - ed) / (1 - ed), 0, 50)), sg)
    sg = np.maximum.accumulate(sg + 1e-9 * e)
    return np.interp(sig, sg, e)


# ------------------------------------------------------------------------------------------------------------ shapes
KINDS = {
    "dome": "sphere cap R, crown H (v2)",
    "column": "flat-topped cylinder radius a, 3 mm top fillet (v2)",
    "pad": "a wide low column: radius a, height H, 1.5 mm fillet",
    "frustum": "cone frustum: base a, flat top radius at (point up)",
    "hourglass": "waisted column: base a, waist aw at mid height, top at (45 deg max overhang above the waist)",
    "tube": "column with an open bore r_in",
    "ring": "sphere cap with an open centre r_in (a torus-like crown, v2)",
    "spheroid": "flat or tall spheroid cap, semi-axes A (radial), C (axial) (v2)",
    "bellows": "thin-walled column, the wall smeared as prisms (v2)",
    "posts": "n small flat-topped posts radius rp on a pitch circle rc, on a common base over the retention",
    "lattice": "column with no wall and no top skin: the infill open to the ground",
    "spring": "n curved TPU beams over the axis (a curved-beam metamaterial), analytic law (QIU04)",
}
FIL_PAD = 1.5


def spec(drone, kind, pattern="honeycomb", rho=0.25, H=None, a=None, R=None, A=None, C=None, at=None, aw=None, r_in=None,
         n=None, rp=None, rc=None, f=None, wall=1.2, cap=None, rho_cap=None, walls=True, name=None, beam=None):
    """a v3 part; v2's keys too (drone, kind, H, rho, a, R, A, C, r_in, rf, law) so v2's solids and checks run on the v2 kinds"""
    k2 = {"dome": "dome", "ring": "ring", "spheroid": "spheroid", "column": "column", "pad": "column", "lattice": "column",
          "bellows": "bellows"}.get(kind, "column")
    a0 = a if a is not None else 10.0
    s = V.spec(drone, kind=k2, H=H, rho=rho, R=R, a=a0, A=A, C=C, r_in=r_in, law="hex", wall=wall, cap=cap, rho_cap=rho_cap)
    s.update(kind3=kind, pattern=pattern, at=at, aw=aw, n=n, rp=rp, rc=rc, walls=walls, name=name, beam=beam,
             f=(f if f is not None else (FIL_PAD if kind == "pad" else V.FILLET)))
    if kind == "bellows":
        s["rho"] = round(min(0.5, 1.15 * 2 * wall / s["a"]), 3)
    if kind == "ring" and r_in is None:
        s["r_in"] = round(0.45 * s["a"], 2)
    if kind == "lattice":
        s["walls"] = False
    return s


def _zcol(r, a, H, f):
    z = np.full(np.shape(r), float(H))
    m = r > a - f
    z = np.where(m, H - f + np.sqrt(np.maximum(f * f - (r - (a - f)) ** 2, 0.0)), z)
    return np.where(r <= a, z, -1e9)


def _zb(s):
    return s["a"] - s["rf"]


def _rout_hg(s, z):
    """hourglass outer radius at height z (print frame)"""
    a, H = s["a"], s["H"]
    zb = _zb(s); zw = 0.5 * (zb + H)
    return np.interp(z, [zb, zw, H], [a, s["aw"], s["at"]], left=a, right=s["at"])


def _posts(s):
    n, rc = s["n"], s["rc"]
    return [(rc * math.cos(2 * math.pi * k / n), rc * math.sin(2 * math.pi * k / n)) for k in range(n)]


def base_top(s):
    """posts: the common base's top (over the retention: the Scout's shelf, the Overseer's plate cover), print frame"""
    return (V.SC["shelf_top"] if s["drone"] == "scout" else V.OS["zone_top"]) + 1.0


def envelope_pts(s, X, Y, Z):
    """the part's outer envelope (before the retention cuts) at points, print frame"""
    r = np.hypot(X, Y)
    zu = np.maximum(0.0, r - s["rf"])
    k = s["kind3"]
    if k in ("dome", "ring", "spheroid"):
        zo = V.outer(s, r)
        m = (r <= s["a"]) & (Z <= zo)
        if k == "ring":
            m &= r >= s["r_in"]
    elif k in ("column", "pad", "lattice", "bellows", "tube"):
        m = Z <= _zcol(r, s["a"], s["H"], s["f"])
        if k == "tube":
            m &= r >= s["r_in"]
    elif k == "frustum":
        a, at, H, zb = s["a"], s["at"], s["H"], _zb(s)
        zo = np.where(r <= at, H, H - (r - at) * (H - zb) / max(a - at, 1e-6))
        m = (r <= a) & (Z <= zo)
    elif k == "hourglass":
        m = (r <= _rout_hg(s, Z)) & (Z <= s["H"])
    elif k == "posts":
        bt = base_top(s)
        m = (r <= s["a"]) & (Z <= bt)
        for x0, y0 in _posts(s):
            rr = np.hypot(X - x0, Y - y0)
            m |= Z <= _zcol(rr, s["rp"], s["H"], min(s["f"], 0.5 * s["rp"]))
        m &= r <= s["a"]
    else:
        raise ValueError(k)
    return m & (Z >= zu)


def classify(s, X, Y, Z):
    """(tpu, hard): crushable TPU, and what stops a column (PCTG dish and floor, the solid shelf or cover, the plate, the ring)"""
    env = envelope_pts(s, X, Y, Z)
    r = np.hypot(X, Y)
    zu = np.maximum(0.0, r - s["rf"])
    face = (Z < zu) & (r <= RD.R_FACE_D[s["drone"]])
    if s["drone"] == "scout":
        cb = (r < V.SC["r_cb"]) & (Z > V.SC["shelf_top"])
        ring = (r < V.SC["ring_hole"]) & (Z < V.SC["shelf_top"])
        zone = (r <= V.SC["zone_r"]) & (Z < V.SC["shelf_top"]) & env
        tpu = env & ~cb & ~ring & ~zone
        hard = face | ring | zone
    else:
        sx = V.OS["screw_x"]
        ds = V._stadium_dist(X, Y)
        cb = ((np.hypot(X - sx, Y) < V.OS["r_cb"]) | (np.hypot(X + sx, Y) < V.OS["r_cb"])) & (Z > V.OS["plate_top"])
        pocket = (ds <= V.OS["pocket_rs"]) & (Z >= V.OS["shelf"]) & (Z <= V.OS["zone_top"])
        zone = (ds <= V.OS["zone_rs"][1]) & (Z < V.OS["shelf"]) & env
        tpu = env & ~cb & ~pocket & ~zone
        hard = face | pocket | zone
    if s["kind3"] == "tube":
        tpu &= ~((r < s["r_in"]) & (Z > 0))
    return tpu, hard


def stops(s):
    """the hard points a platen meets first: the screw head(s) (button head, radius 2.85) and the dish's face edge ring
    (r = R_FACE_D at z = H_CUP); past them the law ends in a steep rise (v2's stroke)"""
    tt = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    rd = RD.R_FACE_D[s["drone"]]
    rim = np.stack([rd * np.cos(tt), rd * np.sin(tt), np.full(tt.shape, RD.H_CUP)], axis=1)
    return np.vstack([head_points(s), rim])


def head_points(s):
    if s["drone"] == "scout":
        c = [(0.0, 0.0)]; zt = V.SC["head_top"]
    else:
        c = [(V.OS["screw_x"], 0.0), (-V.OS["screw_x"], 0.0)]; zt = V.OS["head_top"]
    out = []
    for x0, y0 in c:
        for t in np.linspace(0, 2 * np.pi, 24, endpoint=False):
            out.append((x0 + 2.85 * math.cos(t), y0 + 2.85 * math.sin(t), zt))
        out.append((x0, y0, zt))
    return np.array(out)


def extent(s):
    return s["a"] + 0.5, max(s["H"], 1.0) + 0.5


def columns3(s, th=0.0, dx=0.4, ds=0.08):
    """columns along the load (a platen tilted th about y, pushing along -n): per column its entry height along n (s_e), its
    crushable length L, whether it stands on something hard, and its zone (graded parts); dA = dx^2"""
    t = math.radians(th)
    n = np.array([math.sin(t), 0.0, math.cos(t)])
    u = np.array([math.cos(t), 0.0, -math.sin(t)])
    v = np.array([0.0, 1.0, 0.0])
    ra, zt = extent(s)
    c = np.array([0.0, 0.0, 0.5 * (zt - 3.0)])
    Lh = math.hypot(ra + 0.5, 0.5 * (zt + 3.0)) + 0.5
    g = np.arange(-Lh, Lh + 1e-9, dx)
    al, be = np.meshgrid(g, g); al = al.ravel(); be = be.ravel()
    ss = np.arange(Lh, -Lh - 1e-9, -ds)
    zsplit = (top(s) - s["cap"]) if s.get("cap") else None
    out = dict(se=[], L=[], sup=[], Lt=[], x=[], y=[])
    for i0 in range(0, len(al), 600):
        a_, b_ = al[i0:i0 + 600], be[i0:i0 + 600]
        P0 = c[None, :] + a_[:, None] * u[None, :] + b_[:, None] * v[None, :]
        X = P0[:, 0][:, None] + ss[None, :] * n[0]
        Y = P0[:, 1][:, None] + ss[None, :] * n[1]
        Z = P0[:, 2][:, None] + ss[None, :] * n[2]
        tpu, hard = classify(s, X, Y, Z)
        has = tpu.any(axis=1)
        if not has.any():
            continue
        idx = np.where(has)[0]
        tp = tpu[idx]; hd = hard[idx]
        e = np.argmax(tp, axis=1)
        after = np.arange(len(ss))[None, :] >= e[:, None]
        gap = after & ~tp
        x_ = np.where(gap.any(axis=1), np.argmax(gap, axis=1), len(ss) - 1)
        L = (x_ - e) * ds
        sup = hd[np.arange(len(idx)), np.minimum(x_, len(ss) - 1)]
        if zsplit is not None:
            Zi = Z[idx]
            seg = after & (np.arange(len(ss))[None, :] < x_[:, None])
            Lt = (seg & (Zi > zsplit)).sum(axis=1) * ds
        else:
            Lt = np.zeros(len(idx))
        out["se"].append(ss[e]); out["L"].append(L); out["sup"].append(sup); out["Lt"].append(Lt)
        out["x"].append(X[idx, e]); out["y"].append(Y[idx, e])
    res = {k: np.concatenate(v_) if v_ else np.zeros(0) for k, v_ in out.items()}
    keep = res["L"] > 1e-6
    res = {k: v_[keep] for k, v_ in res.items()}
    H = stops(s)
    res.update(dA=dx * dx, n=n, s0=float(res["se"].max()) if len(res["se"]) else 0.0,
               s_head=float(((H - c[None, :]) @ n).max()), th=th, c=c)
    return res


def band(s):
    """width of the open cells round a wall-less lattice (one cell, E: about 2 x line spacing / density, as the page's hex)"""
    return min(4.0, 2.0 * 0.407 / max(s["rho"], 0.08))


def law_full(s, th=0.0, n_w=90, cols=None):
    """[(w mm, F N)] along the load at th off the axis, to the screw head(s); spring kind: analytic"""
    if s["kind3"] == "spring":
        return spring_law(s)
    c = cols if cols is not None else columns3(s, th)
    p = s["pattern"]
    stroke = c["s0"] - c["s_head"]
    ws = np.linspace(0.0, stroke, n_w)[1:]
    kf = PATTERNS[p]["kfree"] * plateau(p, s["rho"], th)
    if s.get("cap"):
        return _graded(s, th, c, ws, kf)
    off = c["s0"] - c["se"]
    sup = c["sup"]
    d = ws[:, None] - off[None, :]; m = d > 0
    eps = np.clip(np.where(m, d / c["L"][None, :], 0.0), 0.0, 0.99)
    sig = stress(p, eps, s["rho"], th)
    if not s.get("walls", True):              # no wall: the outer band of open cells buckles out at kfree x the plateau, but it
        bd = sup & (np.hypot(c["x"], c["y"]) >= s["a"] - band(s))       # stands on the dish, so it still densifies (E)
        sig = np.where(bd[None, :], free(p, eps, s["rho"], th, sig, kf, fd=1.0), sig)
    sig = np.where(sup[None, :], sig, free(p, eps, s["rho"], th, sig, kf))
    F = np.sum(np.where(m, sig, 0.0), axis=1) * c["dA"]
    return list(zip(ws.tolist(), F.tolist()))


FREE_DENSIFY = 0.0    # 0: v2's rule (the main study); 1: the sensitivity check (study3 --densify)


def free_share(s, th, w):
    """the share of the force at crush w carried by columns over air (v2's K_FREE rule, the model's weakest assumption)"""
    c = columns3(s, th); p = s["pattern"]
    d = w - (c["s0"] - c["se"]); m = d > 0
    eps = np.clip(np.where(m, d / c["L"], 0.0), 0.0, 0.99)
    sig = np.where(m, stress(p, eps, s["rho"], th), 0.0)
    kf = PATTERNS[p]["kfree"] * plateau(p, s["rho"], th)
    fr = np.where(c["sup"], 0.0, free(p, eps, s["rho"], th, sig, kf))
    tot = np.where(c["sup"], sig, fr).sum()
    return float(fr.sum() / tot) if tot > 0 else 0.0


def free(p, eps, rho, th, sig, kf, fd=None):
    """a column over air (past the dish's face edge, under an overhang): v2's rule, kfree of the plateau and no more (the lip
    bends down into the air rather than crushing). FREE_DENSIFY = 1, the sensitivity check: once crushed past its
    densification strain it densifies against the node under it (rdome CLEAR: the underside sits 0.5 over the collars) at
    kfree of the excess (E). The truth is between: under most of the overhang there is air, under some a collar."""
    P = PATTERNS[p]
    top = plateau(p, rho, th) * (1.0 + P["rise"])
    fd = (FREE_DENSIFY if fd is None else fd) * P.get("fd", 1.0)
    return np.minimum(sig, kf) + fd * P["kfree"] * np.maximum(sig - top, 0.0) * (np.asarray(eps) > eps_d(p, rho))


_SIG = np.geomspace(1e-4, 2e3, 900)


def _graded(s, th, c, ws, kf):
    p = s["pattern"]
    ht = np.clip(c["Lt"], 0, c["L"]); hb = c["L"] - ht
    et, eb = eps_of_sig(p, s["rho_cap"], th, _SIG), eps_of_sig(p, s["rho"], th, _SIG)
    key = np.round(ht / 0.08).astype(int) * 100000 + np.round(hb / 0.08).astype(int)
    off = c["s0"] - c["se"]
    F = np.zeros(len(ws))
    for k in np.unique(key):
        idx = np.where(key == k)[0]
        D = ht[idx[0]] * et + hb[idx[0]] * eb
        D = np.maximum.accumulate(D + 1e-12 * np.arange(len(D)))
        d = ws[None, :] - off[idx][:, None]
        sig = np.where(d > 0, np.interp(d, D, _SIG), 0.0)
        e_all = np.clip(d / max(ht[idx[0]] + hb[idx[0]], 1e-6), 0.0, 0.99)
        sig = np.where(c["sup"][idx][:, None], sig, free(p, e_all, s["rho"], th, sig, kf))
        F += sig.sum(axis=0) * c["dA"]
    return [(float(w), float(f)) for w, f in zip(ws, F)]


def spring_law(s, n_w=80):
    """a stack of curved-beam layers (QIU04: a clamped-clamped cosine beam pushed at mid-span snaps through at about
    740 E I h / l^3, near a third of its rise h, then its force falls and goes negative; here a layer's force is taken to fall
    to zero at 0.75 h and the next layer then loads): s["beam"] = (b width, t thickness, l span, h rise, nb beams a layer,
    k layers); E is TPU 95A at impact (DM.E_IMPACT, E). Quasi-static, the stack is a sawtooth between 0 and the snap force."""
    b, t, l, h, nb, k = s["beam"]
    I = b * t ** 3 / 12.0
    f1 = 740.0 * DM.E_IMPACT * I * h / l ** 3 * nb
    ws = np.linspace(0, k * 0.75 * h, n_w)[1:]
    F = []
    for w in ws:
        x = (w % (0.75 * h)) / h
        F.append(f1 * x / 0.33 if x < 0.33 else max(f1 * (1.0 - (x - 0.33) / 0.42), 0.0))
    return list(zip(ws.tolist(), F))


def with_stop(curve):
    """the law past its last point (the screw head or the dish rim): the frame model's steep rise (v2.law)"""
    w1, f1 = curve[-1]
    return list(curve) + [(w1 + 0.3, max(f1 * 4.0, f1 + 2000.0))]


def law(s, th=0.0, n=14, cols=None):
    """the frame model's CurveLaw: n points, a monotone curve with the same energy below every force level (so a buckling peak
    and its fall keep their energy: frame.CurveLaw takes rising points only), then a steep rise past the stop"""
    L = monotone(law_full(s, th, cols=cols))
    L = DM.thin(L, n)
    w1, f1 = L[-1]
    return [[round(w, 3), round(f, 1)] for w, f in L] + [[round(w1 + 0.3, 3), round(max(f1 * 4.0, f1 + 2000.0), 1)]]


def monotone(curve, n=600):
    """a rising curve with the true curve's energy at every force level: where the force falls back (a buckled pattern) it is
    held at the running peak over the displacement that stores the same energy, until the force climbs past that peak again;
    the energy before the force first reaches any level is unchanged"""
    c = np.array([(0.0, 0.0)] + [tuple(q) for q in curve], float)
    W = np.linspace(0.0, c[-1, 0], n)
    F = np.interp(W, c[:, 0], c[:, 1])
    dE = 0.5 * (F[1:] + F[:-1]) * np.diff(W)
    Gm = np.maximum.accumulate(F)
    dW = dE / np.maximum(0.5 * (Gm[1:] + Gm[:-1]), 1e-9)
    Wq = np.concatenate([[0.0], np.cumsum(dW)])
    return list(zip(Wq.tolist(), Gm.tolist()))[1:]


# ---------------------------------------------------------------------------------------------------------- figures
def energy_to(curve, cap):
    """J absorbed before the force first reaches cap (or the end of the law: the head)"""
    E, w0, f0 = 0.0, 0.0, 0.0
    for w, f in curve:
        if f >= cap:
            wc = w0 + (cap - f0) / (f - f0) * (w - w0) if f > f0 else w
            return (E + 0.5 * (f0 + cap) * (wc - w0)) / 1000.0, wc, True
        E += 0.5 * (f0 + f) * (w - w0); w0, f0 = w, f
    return E / 1000.0, w0, False


def peak_plateau(curve):
    """peak in the first 30 % of the stroke over the median force from 30 to 70 % (> 1: a buckling peak)"""
    c = np.array(curve)
    if len(c) < 5:
        return float("nan")
    W, F = c[:, 0], c[:, 1]
    w1 = W[-1]
    pk = F[W <= 0.3 * w1].max(initial=0.0)
    mid = F[(W >= 0.3 * w1) & (W <= 0.7 * w1)]
    return float(pk / np.median(mid)) if len(mid) and np.median(mid) > 0 else float("nan")


def eff(curve, cap):
    """crush efficiency below the cap: energy to the cap over cap x the travel to it (1 = a square plateau at the cap)"""
    E, wc, hit = energy_to(curve, cap)
    return E * 1000.0 / (cap * wc) if wc > 0 else 0.0


# ------------------------------------------------------------------------------------------------------------ solids
def _revolve(prof):
    return V._revolve([(max(float(x), 0.0), float(z)) for x, z in prof])


def profile(s):
    k = s["kind3"]; a, rf, H = s["a"], s["rf"], s["H"]
    if k in ("dome", "ring", "spheroid", "column", "lattice", "bellows", "tube", "pad"):
        s2 = dict(s, kind=("column" if k in ("pad", "lattice", "tube", "bellows") else s["kind"]))
        if k in ("column", "pad", "lattice", "tube", "bellows"):
            f = s["f"]
            prof = [(0.0, 0.0), (rf, 0.0), (a, a - rf), (a, H - f)]
            prof += [(a - f + f * math.cos(t), H - f + f * math.sin(t)) for t in np.linspace(0, math.pi / 2, 12)[1:]]
            return prof + [(0.0, H)]
        return V.profile(s2)
    if k == "frustum":
        return [(0.0, 0.0), (rf, 0.0), (a, a - rf), (s["at"], H), (0.0, H)]
    if k == "hourglass":
        zb = _zb(s); zw = 0.5 * (zb + H)
        return [(0.0, 0.0), (rf, 0.0), (a, zb), (s["aw"], zw), (s["at"], H), (0.0, H)]
    raise ValueError(k)


def envelope(s):
    k = s["kind3"]
    if k == "posts":
        bt = base_top(s); rf = s["rf"]; a = s["a"]
        base = _revolve([(0.0, 0.0), (rf, 0.0), (min(a, rf + bt), min(a - rf, bt)), (a, min(a - rf, bt)) if a - rf < bt else
                         (min(a, rf + bt), bt), (min(a, rf + bt), bt), (0.0, bt)] if a - rf < bt else
                        [(0.0, 0.0), (rf, 0.0), (rf + bt, bt), (0.0, bt)])
        parts = [base]
        fp = min(s["f"], 0.5 * s["rp"])
        for x0, y0 in _posts(s):
            rp = s["rp"]
            prof = [(0.0, bt - 0.5), (rp, bt - 0.5), (rp, s["H"] - fp)]
            prof += [(rp - fp + fp * math.cos(t), s["H"] - fp + fp * math.sin(t)) for t in np.linspace(0, math.pi / 2, 10)[1:]]
            prof += [(0.0, s["H"])]
            parts.append(_revolve(prof).translate([x0, y0, 0.0]))
        body = G.union(parts)
        # each post's foot follows the dish's 45 deg underside where it reaches past the floor
        return body ^ _revolve([(0.0, -1.0), (rf + 1.0, -1.0), (a + 0.5, a + 0.5 - rf), (a + 0.5, s["H"] + 1), (0.0, s["H"] + 1)])
    return _revolve(profile(s))


def solid(s):
    """(body, zone) as v2.solid, for every v3 kind"""
    if s["kind3"] == "spring":
        raise ValueError("spring: analytic only")
    body = envelope(s)
    big = s["H"] + 5.0
    if s["drone"] == "scout":
        cuts = [G.cyl([0, 0, -1], [0, 0, V.SC["shelf_top"]], V.SC["ring_hole"], seg=64),
                G.cyl([0, 0, V.SC["shelf_top"]], [0, 0, big], max(V.SC["r_cb"], (s.get("r_in") if s["kind3"] in ("ring", "tube") else 0) or 0), seg=64)]
        body = G.diff(body, cuts)
        zone = G.cyl([0, 0, -1], [0, 0, V.SC["shelf_top"]], V.SC["zone_r"], seg=64)
    else:
        sx = V.OS["screw_x"]; sh = V.OS["shelf"]; pt = V.OS["plate_top"]
        cuts = [V._stadium(V.OS["pocket_rs"], sh, pt)]
        cuts += [G.cyl([q, 0, -1], [q, 0, sh + 0.01], V.OS["boss_hole"], seg=48) for q in (sx, -sx)]
        cuts += [G.cyl([q, 0, pt - 0.01], [q, 0, big], V.OS["r_cb"], seg=48) for q in (sx, -sx)]
        if s["kind3"] in ("ring", "tube"):
            cuts.append(G.cyl([0, 0, V.OS["zone_top"] + 0.2], [0, 0, big], s["r_in"], seg=64))
        body = G.diff(body, cuts)
        zone = G.diff(V._stadium(V.OS["zone_rs"][1], -1, sh), [V._stadium(V.OS["zone_rs"][0], -2, sh + 1)])
    if s["kind3"] == "tube" and s["drone"] == "scout":
        body = G.diff(body, [G.cyl([0, 0, V.SC["shelf_top"]], [0, 0, big], s["r_in"], seg=64)])
    return body, body ^ zone


SKIN_NOWALL = 0.12     # mm: a wall-less part keeps only its 2 bottom layers over the bed, smeared over its area (E)


def mass(s, m=None):
    """TPU grams (E), v2.mass with the skin per kind (spring: n beams b x t x l, solid)"""
    if s["kind3"] == "spring":
        b, t, l, h, nb, k = s["beam"]
        beams = k * nb * b * t * (l + 2.7 * h * h / l)            # cosine arc length (C)
        posts = k * nb * 2 * b * 1.5 * (h + t)                     # the clamped ends: 1.5 mm posts a beam end (E)
        return float((beams + posts) * 1.20e-3 + 0.4)             # + the base that holds the stack over the screw (E)
    body, zone = solid(s) if m is None else m
    Vb, A = body.volume(), body.surface_area()
    Vz = zone.volume()
    sk = V.SKIN if s.get("walls", True) else SKIN_NOWALL
    skin = min(A * sk, Vb)
    rw = 1.20e-3
    core = (Vb - skin) * s["rho"]
    if s.get("cap"):
        zs = top(s) - s["cap"]
        up = body.trim_by_plane((0.0, 0.0, 1.0), zs)
        cut = abs(body.slice(zs).area()) if up.volume() > 0 else 0.0
        Vt = up.volume(); skin_t = min(max(up.surface_area() - cut, 0.0) * sk, Vt)
        Vbt = Vb - Vt; skin_b = max(skin - skin_t, 0.0)
        core = (Vt - skin_t) * s["rho_cap"] + (Vbt - skin_b) * s["rho"]
    return float(rw * (skin + max(Vz - 0.3 * skin, 0.0) * (1 - s["rho"]) + core))


def top(s):
    if s["kind3"] == "spring":
        return float(s["H"])
    if "_top3" not in s:
        c = columns3(dict(s, cap=None), 0.0, dx=0.5, ds=0.05)
        s["_top3"] = round(float(c["s0"] + 0.5 * (extent(s)[1] - 3.0)), 3)
    return s["_top3"]


def one_piece(s):
    """the printed part is one body (a bore past the shelf would cut the crown off its seat)"""
    if s["kind3"] == "spring":
        return True
    return len(solid(s)[0].decompose()) == 1


def overhang_ok(s):
    """printable crown up with no supports: every outer surface at 45 deg or steeper (C)"""
    k = s["kind3"]
    if k == "hourglass":
        zb = _zb(s); zw = 0.5 * (zb + s["H"])
        return (s["at"] - s["aw"]) <= (s["H"] - zw) + 1e-6
    if k == "spring":
        return True
    return True
