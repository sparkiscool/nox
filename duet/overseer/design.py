"""Overseer Duet: Spark's Overseer rebuilt as ONE carbon space frame round a printed core, with a floating pack and TPU
crushers on every outer node (Duet = two bodies in concert: the drone and its pack).

Parts on hand only (duet brief; dimensions.md O, M; parts-list): SunnySky X2216 II 880 KV x4 (68 + 13 g), 1045 props (10 g),
Unitree L2 (230 g, 75 x 75 x 65), 2 x DECXIN 2633V2 front cameras + 1 rear camera (15 g each), MicoAir743-Lite on the 55A
4-in-1 (24 g + ESC cap 5), Pi 5 + Active Cooler (55 g), 5 V UBEC (15), 12 V buck (6), XR2 (2), MTF-02P (1.5), Zeee 4S 5200
(138 x 47 x 48, 475 g), 3.0 mm carbon rod, 6 x 4 carbon tube, PCTG and TPU 95A on the A1 mini. No S500 plates.

The idea (the Scout Duet's, sized up):
  1. Truss arms. Each motor pod is a printed node on three carbon members: one arm in to the core, one brace out to its
     side's rim axis node (B1 / B5, a mirror pair) and a leg straight down to its foot (in the motor's own shadow, no wash).
     No cantilever arm anywhere (the printed arms are 86 to 97 g each and one snapped a motor off on 9 Nov).
  2. One frame. The cage (geodesic disk: an octagon roof ring over the props, an octagon rim under them, a triangulated roof,
     an antiprism side band, a floor down to four feet under the motors) is tied into the core by the pod arms, the foot
     ties, roof ties and floor ties along the axes (the axes are wash-free below the props). Every node has concurrent
     socket axes; every member is a 6 x 4 tube (as 3 mm rods the ties and braces buckled in the frame model's crash cases).
  3. Floating pack. The 475 g pack rides in a cartridge whose cone boss sits in a cone seat under the core, pulled up by two
     closed TPU 95A bands over hooks on the core (rigid below PRELOAD_G x its weight, then soft for STROKE mm, then a stop);
     swapped from below: push the bands off the hook tips and the pack, cartridge and bands drop out of the floor opening.
  4. Crushers. Every hull node carries a gyroid-filled TPU 95A crush dome centred on it (R 31, about 13 mm of crush), glued
     and snapped on a 45 deg cone boss printed with the node, so a wall or floor hit crushes TPU before any carbon or node takes
     the load (the domes study, 2 Dec: a hollow shell carries little force per gram; E until the drop test). One file per size.
  5. L2 at the nose, outside the cage, nothing of the drone in its 75 deg field; its mount is a braced truss (12 tubes: 2 to
     the core, 2 to the keel node BM, 8 to the cage's front nodes), never a stalk. The body (core and pack) sits behind the thrust centre to balance it,
     inside the wash-free strip along the x axis. The flow sensor hangs under node BM, ahead of the pack, looking down, inside
     a printed skirt that stands 14 mm under its face (the crash probes reach it last).
  6. Round 3: the L2 mode (the whole cage pitching on the core about the keel) is braced by a keel diagonal R0-CBF and two
     front-feet ties K0-CBR+, K3-CBR- (45.8 -> 78.5 Hz, F); the roof ring is 37 mm up and the side and rear flats 1 mm wider
     so the cage leads the L2 by 23.5 mm and every prop disc by 17 mm or more; DIAG sits at its buckling floor (0.982).
Frame: x nose, y left, z up; prop plane z 0, thrust centre (0, 0, 0). Units mm, g, N.
Run: python3 -m duet.overseer.design  (from /home/user/nox) -> duet/overseer/overseer_duet.assembly.json, .frame.json, meshes/
"""
import os, sys, json
import numpy as np
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.lib import geom as G                                   # noqa: E402
from duet.lib.design import Design, SECTIONS, PCTG_RHO, TPU_RHO   # noqa: E402
from duet.lib import domes as DD, dome_model as DM   # noqa: E402

DEG = np.pi / 180.0
# the two short roof ties (R2 to the core's CTR / CTF hubs, 81 and 65 mm between node centres in r4): 15 mm (2.5 d) sockets, so the
# node's and the core's socket bodies never meet on the tube (with 24 mm sockets they overlapped by 15 mm: fit FAIL R2 / core)
SECTIONS.setdefault("tube64s", dict(SECTIONS["tube64"], depth=15.0))
# the rear legs (pod to foot, 68 mm): 22 mm sockets, so the pod's and the foot node's socket bodies do not meet (24: 0.8 mm overlap)
SECTIONS.setdefault("tube64m", dict(SECTIONS["tube64"], depth=22.0))
# the three floor ties (BM to the nose hub CBF, B3 to the rear hubs CBR+-): 12 mm (2 d) sockets, so the core's hub sleeves, which
# point fore and aft along the spine, keep the core inside the A1 mini's 180 bed (with 24 mm sockets it was 199.7 long)
SECTIONS.setdefault("tube64t", dict(SECTIONS["tube64"], depth=12.0))
# socket depths from the system model (r4, 2 Dec): at the 35 g crash the worst socket reads moment util 0.09 (3.6 MPa at the mouth,
# p = 6M / (d L^2), against the research's 20 MPa, util 0.5) and pullout 0.19, so the 24 and 22 mm sleeves were far deeper than
# the loads need; both go to 3 d (18 mm), the research's bond floor (materials_and_joints.md rule 24). tube64s (15) and tube64t
# (12) stay under it as before (fit R2 / core and the core's 180 bed). DUET_DEPTHS="tube64=18,tube64m=18" overrides (variants).
DEPTHS = dict(tube64=18.0, tube64m=18.0)
if os.environ.get("DUET_DEPTHS"):
    DEPTHS.update({k.strip(): float(v) for k, v in (kv.split("=") for kv in os.environ["DUET_DEPTHS"].split(",") if kv.strip())})
for _k, _v in DEPTHS.items():
    SECTIONS[_k]["depth"] = _v
P = dict(
    A=133.35,                    # motor offset on x and y: tip gap 12.7 = 0.05 D (was 139.5, 0.1 D; r4: smaller, 2 Dec)
    R=127.0, HALF_T=7.0,         # 1045 swept radius, band half thickness (overseer.cage.json, the baseline's protected disc)
    CLR=12.0,                    # rod surface to swept band (the repo's 12 mm rule)
    MOTOR_H=26.0, MOTOR_R=13.85, PROP_GAP=11.0,   # X2216 II body (baseline mesh M): base z -37, top -11, prop plane 0
    PAD_T=5.0, PAD_R=16.0,
    FLAT=278.45, DIAG=330.58,    # cage octagon: front flat / diagonal flats (>= A + 127 + 12 + 3 and A sqrt 2 + 142). r4: every
    # flat 6.15 in with A, the L2 base with them (293.85), so the head keeps its place on the front flat (was 284.6 / 339.5 / 300:
    # past 284.6 the head's booms to T0 / T7 clipped the L2's envelope). DIAG at its floor A sqrt 2 + 142
    FLAT_Y=279.45, FLAT_R=279.45,  # side and rear flats: 1 mm wider than the front, so a crash probe meets the cage 16.75 mm or more
    # before any prop disc's rim (16.5 is the baseline's; at 284.6 all round prop 1 read 16.49)
    ZT=37.0, ZB=-100.0,          # roof ring (over the props) and rim ring (low: the floor ring is then nearly flat, so the
                                 # one bottom opening has no side slots, and a side hit splits 60 / 40 rim / roof, not 80 / 20).
    # The roof at 37 (26 before): an up-and-forward hit meets the front roof domes 23.5 mm before the L2's top (22.3 is the baseline's)
    RD=65.0, RD_R=50.0,          # roof spine nodes R0 (x +RD) and R2 (x -RD_R): their ties drop to the core and the keel inside the
    # free cross. r4 (props 12.7 apart): the cross is narrow by the motors, so R0 came in from 105 (BM-R0 6.6 -> 14.7 mm to the
    # swept band) and R2 from -105 (R2-CTR 6.0 -> 12.8, R2-CTF 9.8 -> 18.4); the 12 mm rule holds on every rod
    ZP=-50.0,                    # pod node centre (pad -42..-37 under the motor)
    CBF_DX=4.0,                  # front floor-tie hub 4 ahead of the core's front, over the pack's front edge (its hub 3.3 over the
    # pack's top): with the keel diagonal's sleeve on it the core is 179.4 long (16 made it 198, over the bed)
    ZK=-118.0,                   # foot node centre; its crusher reaches FOOT_L lower
    CORE=dict(L=130.0, w=34.0, z0=-66.0, z1=-20.0),   # printed core (spine in the wash-free strip)
    PACK=dict(L=138.0, W=47.0, H=48.0, m=475.0, ztop=-72.0),       # Zeee 4S 5200 (brief E)
    XP=-129.02,                  # pack centre x: solved for balance by balanced() with XP None (-129.02 on the r4 build: domes,
    # the 0.05 D gap and 18 mm sockets; -132.03 with 24 mm, -133.83 in r3); held here so the print files stay the solid-checked ones
    PRELOAD_G=10.0, STROKE=12.0, K_AFTER=9.0,                      # floating seat (E): two closed bands 2.4 x 8, 250 long, 5 % pre-stretch
    L2=dict(base=(293.85, 0.0, -20.0), tilt=15.0, side=75.0, h=65.0, m=230.0, half=75.0),   # base 17 mm ahead of the front
    # flat: the front rim node B7 (283) then sits clear behind the field cone and carries its own dome
    # TPU 95A crush domes, one round every hull node, centred on it: a wall's push on a sphere passes through its centre, so a
    # dome loads its node with no lever. Gyroid filled, not hollow (the domes study, 2 Dec, noxen/duet/domes/README.md): a
    # hollow TPU 95A shell only resists by bending and carries little force per gram; a gyroid core crushes at a plateau over
    # most of its depth. Sphere R about the node, a 45 deg chamfer down to a 2 mm foot ring, a 45 deg cone pocket over the
    # node's PCTG boss (seat sphere rs), printed crown up with no supports. Laws: the study's gyroid crush model at impact rate
    # (E: the drop test, DROP_TEST.md, sets the infill on the real spool), last point the stop. Half-angle: the node's own,
    # at most theta, stepped down until the dome's underside clears every socket collar by 0.5 mm.
    DOME_T=dict(R=31.0, theta=70.0, infill=0.20, walls=1, rs=12.0, wall=2.4, win=0.50),   # roof: 9.9 g, ~830 N at 11 mm
    DOME_B=dict(R=31.0, theta=70.0, infill=0.25, walls=1, rs=12.0, wall=3.0, win=0.30),   # rim: 11.6 g, ~1300 N at 11 mm
    DOME_K=dict(R=31.0, theta=70.0, infill=0.20, walls=2, rs=12.0, wall=2.4, win=0.0),    # feet: 12.1 g (two walls: landings)
    # wall / win: only for a dome turned down out of the L2's field (B7), which keeps the hollow shell it had (its law and mass
    # from the study's thin-shell model, not the old credited law)
    WIN=0.40,                    # share of each dome cut away in six windows (mass; the apex stays whole)
    NECK=4.5,
    CKR=(-6.0, 28.0, 7.0),        # rear foot-tie hub: x from the core's rear face, |y|, depth under the core's top. Aft, wide and
    # low: clear of the Pi 5 + cooler's rear top corners and 12 mm or more from prop bands 2 and 3 (at (3, 20, 3) it clipped the
    # Pi by 76 mm3 a side and stood 10.1 mm from the band); its bore axis stays 8.6 mm off the CRU pod-arm bore's (2.4 mm of wall)
    CKF_D=6.0,                   # front foot tie hubs CKF+-: depth under the core's top (r4: 3 -> 6; the rear props' discs now pass
    # over the core's front corners, and at 3 the hubs' tops stood 9.6 mm off band 2, under the 12 mm rule)
    CTR=(-97.0, 10.5), CTF_D=7.0, CTF_DX=4.0,   # rear roof tie's core node: x, depth under the core's top (beside the power
    # shelf); r4: -107.5 -> -97 so R2-CTR crosses the prop plane inside the narrower free cross (12 mm rule), and 9.2 -> 10.5 deep
    # so its R2 socket's top stands 12.1 mm off band 2 (11.2 at 9.2; at 11.5 the hub meets the RX). CTF_DX: the front
    # roof tie's hub from the core's front (r4: -10 -> +4, on the nose over CBF), so the V R2-CTF / R2-CTR opens 25 deg at R2
    # (with CTF at -10 it was 14 deg and R2's tie sockets ran down into the core: fit 512 mm3)
    SEC=dict(brace="tube64", tie="tube64"),    # frame model (T3): 3 mm rods buckle in every crash case they carry
    KEEL_DIAG=True, KEEL_SEC="tube64t",       # keel diagonal R0-CBF (12 mm sockets: the core stays in the bed)
    FOOT_TIE="CBR", FOOT_SEC="tube64t",       # front feet to the core's rear floor hubs (12 mm sockets: 5 g lighter)
    SKIRT_D=14.0, SKIRT_R=40.0,               # flow sensor skirt: depth under the sensor's face, rim radius
    B7_IN=0.75,                               # nose rim node 0.75 aft: the HU to B7 booms clear the L2 (0.35 mm3 clip at 0); probes hold 17.46
)
QUADS = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def octagon(flat, diag, fy=None, fr=None):
    """the cage's octagon: front flat x = flat, side flats y = +-fy, rear flat x = -fr (each defaults to flat), the four diagonal
    flats at diag; left-right mirror symmetric"""
    fy = flat if fy is None else fy; fr = flat if fr is None else fr; d2 = diag * np.sqrt(2)
    af, ay, ar = d2 - flat, d2 - fy, d2 - fr
    return np.array([(flat, af), (ay, fy), (-ay, fy), (-fr, ar), (-fr, -ar), (-ay, -fy), (ay, -fy), (flat, -af)])


def core_box(p):
    """the core box centred over the pack (its x solved for balance), CORE["L"] long"""
    C = dict(p["CORE"]); xp = p["XP"] if p["XP"] is not None else -110.0
    C["x0"], C["x1"] = xp - C["L"] / 2, xp + C["L"] / 2
    return C


def l2_frame(p):
    t = p["L2"]["tilt"] * DEG
    a = np.array([np.cos(t), 0.0, -np.sin(t)])          # L2 axis: forward, 15 deg down (Spark, layout v1)
    u = np.array([np.sin(t), 0.0, np.cos(t)])           # base plane "up"
    y = np.array([0.0, 1.0, 0.0])
    return np.asarray(p["L2"]["base"], float), a, u, y


def obox(c, ax, half, ):
    """oriented box: centre c, axes (3 unit vectors as rows), half sizes"""
    R = np.asarray(ax, float).T
    M = np.zeros((3, 4)); M[:, :3] = R; M[:, 3] = c
    return G.mf.Manifold.cube([2 * h for h in half], True).transform(M) if hasattr(G, "mf") else None


def in_l2_field(q, p, margin_deg=0.0):
    """True if point q is inside the L2's field cone (apex at its base point: conservative, the optical centre is ahead)"""
    base, a, _, _ = l2_frame(p)
    d = np.asarray(q, float) - base; L = np.linalg.norm(d)
    return bool(L > 1e-6 and float(d @ a) > L * np.cos((p["L2"]["half"] + margin_deg) * DEG))


def dome_of(n, p):
    return p["DOME_K"] if n.startswith("K") else p["DOME_T"] if n.startswith("T") else p["DOME_B"]


def _perp(v):
    v = np.asarray(v, float); e1 = np.cross(v, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([1.0, 0.0, 0.0])
    e1 = e1 / np.linalg.norm(e1); return e1, np.cross(v, e1)


def cap_points(c, v, R, theta_deg, n_ring=16, n_lat=5):
    """points on a spherical cap (centre c, axis v, radius R, half angle theta)"""
    v = np.asarray(v, float); e1, e2 = _perp(v); out = [c + v * R]
    for th in np.linspace(theta_deg / n_lat, theta_deg, n_lat) * DEG:
        for ph in np.linspace(0, 2 * np.pi, n_ring, endpoint=False):
            out.append(c + R * (np.cos(th) * v + np.sin(th) * (np.cos(ph) * e1 + np.sin(ph) * e2)))
    return out


def _revolve(prof, seg=64, deg=360.0):
    """a closed (rho, z) profile revolved about z (exact profile: no facet slivers); counter-clockwise either way"""
    pr = np.asarray(prof, float)
    area = 0.5 * np.sum(pr[:, 0] * np.roll(pr[:, 1], -1) - np.roll(pr[:, 0], -1) * pr[:, 1])
    if area < 0:
        pr = pr[::-1]
    return G.mf.Manifold.revolve(G.mf.CrossSection([pr.tolist()]), seg, deg)


def dome_frame(v):
    """local -> world rotation for a dome on axis v: columns e1, e2, v (e1 from v x z), so a left-right mirror pair maps
    phase phi to pi - phi: the six windows (0, 60, ..) and the seat's three windows (90, 210, 330) stay mirror pairs"""
    v = np.asarray(v, float); v = v / np.linalg.norm(v); e1, e2 = _perp(v)
    return np.column_stack([e1, e2, v])


def _rotz(m, deg):
    return m.rotate([0.0, 0.0, float(deg)])


def dome_local(q, win=0.4):
    """TPU 95A crush dome in its own frame (axis +z, centre at the origin): a spherical shell sector R - wall .. R, half angle
    theta, revolved from its exact profile, six round windows mid-cap kept >= 5 mm off the rim and >= 5 mm webs apart"""
    R, w, th = q["R"], q["wall"], q["theta"] * DEG
    ri = R - w
    t = np.linspace(0.0, th, 33)
    prof = [(R * np.sin(x), R * np.cos(x)) for x in t] + [(ri * np.sin(x), ri * np.cos(x)) for x in t[::-1]]
    shell = _revolve(prof)
    tw = th / 2 + 3.0 * DEG                                        # window centres
    rho = min(np.sqrt(win * (1 - np.cos(th)) / 3.0),               # the share of the cap
              th - tw - 5.0 / R,                                    # rim band >= 5 mm
              tw - 4.0 / R,                                         # crown >= 4 mm round the apex
              (2 * np.pi * R * np.sin(tw) / 6 - 5.0) / (2 * R))     # webs >= 5 mm
    if rho * R < 3.0:
        return shell
    cuts = []
    for k in range(6):
        ph = k * np.pi / 3
        d = np.array([np.sin(tw) * np.cos(ph), np.sin(tw) * np.sin(ph), np.cos(tw)])
        cuts.append(G.cyl(d * (ri - 3.0), d * (R + 3.0), rho * R, seg=32))
    return G.diff(shell, cuts)


def seat_local(q, t=3.0):
    """the node's PCTG seat for its dome, own frame: a conical flange along the dome's rim cone from r 4 (inside the hub) to
    R + 1, t thick outside the cone (the dome's rim face lands and is glued on it), three windows between three spokes"""
    R, th = q["R"], q["theta"] * DEG
    s, c = np.sin(th), np.cos(th); n = np.array([c, -s]); g = np.array([s, c])
    r0, r1 = 4.0, R + 1.0
    ring = _revolve([g * r0, g * r1, g * r1 + n * t, g * r0 + n * t])
    a0, a1 = 7.5, R - 3.0                                          # ring band R - 3 .. R + 1 under the dome's rim
    if a1 - a0 < 6.0:
        return ring
    wp = [g * a0 - n * 1.0, g * a1 - n * 1.0, g * a1 + n * (t + 1.0), g * a0 + n * (t + 1.0)]
    cuts = [_rotz(_revolve(wp, 24, 90.0), ph - 45.0) for ph in (90.0, 210.0, 330.0)]    # 90 deg windows, 30 deg spokes
    return G.diff(ring, cuts)


def dome_clear_theta(D, n, v, q, air=0.5, step=1.0):
    """the dome's half-angle: q["theta"] at most, stepped down until its underside (foot ring, chamfer, pocket rim) sits
    `air` mm or more off every socket collar (bore / 2 + wall, out to the socket's bottom + depth) and the rod beyond it"""
    c = np.asarray(D.nodes[n]["p"], float); Rm = dome_frame(v)
    stops = D.socket_stops(n, gap=3.0)
    segs = []
    for k, w, sec in D.dirs_at(n, printed=False):
        L = stops[k] + sec["depth"]
        segs.append((w, 0.0, L, sec["bore"] / 2 + sec["wall"]))
        segs.append((w, L, q["R"] + 15.0, sec.get("d_out", sec["bore"]) / 2))
    for th in np.arange(q["theta"], 19.9, -step):
        P = DD.profile_points(q["R"], float(th), q["rs"]) @ Rm.T
        ok = True
        for w, a, b, r in segs:
            t = np.clip(P @ w, a, b)
            if float(np.min(np.linalg.norm(P - t[:, None] * w[None, :], axis=1))) - r < air:
                ok = False; break
        if ok:
            return float(th)
    return None


def placed(local, c, v):
    """(world solid, 4x4 pose) of a local dome-frame solid at node c on axis v"""
    Rm = dome_frame(v); T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = c
    return local.transform(G._affine(Rm, np.asarray(c, float))), T


def socket_webs(D, n, max_deg=30.0):
    """a solid web inside every cluster of three sockets whose axes lie within max_deg of each other (three collars that
    close round a channel leave a sealed pocket at the hub otherwise); the bores are cut after it"""
    c = D.nodes[n]["p"]; ds = D.dirs_at(n); out = []
    W = [w for _, w, _ in ds]
    stops = D.socket_stops(n, gap=3.0)
    L = [stops[k] + sec["depth"] for k, _, sec in ds]
    import itertools
    for i, j, k in itertools.combinations(range(len(W)), 3):
        if all(np.degrees(np.arccos(np.clip(W[a] @ W[b], -1, 1))) < max_deg for a, b in ((i, j), (i, k), (j, k))):
            out.append(G.hull([G.cyl(c, c + W[m] * (L[m] - 4.0), 2.0, seg=12) for m in (i, j, k)]))
    return out


def tube_ring(c, v, r, n=12):
    """points on a ring of radius r round axis v at c"""
    v = np.asarray(v, float); e1 = np.cross(v, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([1.0, 0.0, 0.0])
    e1 = e1 / np.linalg.norm(e1); e2 = np.cross(v, e1)
    return [c + r * (np.cos(t) * e1 + np.sin(t) * e2) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)] + [c]


class OverseerDesign(Design):
    """the shared Design, plus crusher tips as contact nodes (frame_json)"""

    def frame_json(self, extra):
        out = super().frame_json(extra)
        names = list(self.nodes)
        tips = self.extra.get("tips", {})
        out["contact_nodes"] = [i for i, n in enumerate(names)
                                if self.nodes[n]["kind"] == "tip" or (self.nodes[n]["kind"] == "cage" and n not in tips)]
        # each dome's crown (the harness finds a crash's touching face on these points; loads still go in at the nodes)
        reach = []
        for i in out["contact_nodes"]:
            n = names[i]
            q = tips.get(n[1:]) if self.nodes[n]["kind"] == "tip" else None
            reach.append((np.asarray(q["v"]) * (q["R"] - 0.2)).round(3).tolist() if q else [0.0, 0.0, 0.0])
        out["contact_reach"] = reach
        return out


def build(p=P, outdir=HERE):
    D = OverseerDesign("overseer_duet", "overseer", outdir)
    D.dedupe = True                                       # a mirror pair of printed parts is one file
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A, sy * A, 0.0]) for sx, sy in QUADS]
    C = core_box(p)

    # ---- cage: roof ring T (octagon vertices), rim B (edge midpoints: B0 diag ++, B1 axis +y, ..., B7 axis +x), roof diamond R
    oc = octagon(p["FLAT"], p["DIAG"], p.get("FLAT_Y"), p.get("FLAT_R"))
    for k, (x, y) in enumerate(oc):
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    for k, (x, y) in enumerate(mids):
        D.node(f"B{k}", [x - (p.get("B7_IN", 0.0) if k == 7 else 0.0), y, p["ZB"]], "cage")
    rd = p["RD"]
    for k, (x, y) in ((0, (rd, 0)), (2, (-p.get("RD_R", rd), 0))):       # roof spine nodes on the mirror plane
        D.node(f"R{k}", [x, y, p["ZT"]], "cage")
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"K{k}", [sx * A, sy * A, p["ZK"]], "cage")            # feet, under the motors
        D.node(f"P{k}", [sx * A, sy * A, p["ZP"]], "pod")             # pods

    # ---- core attachment points (slaved to the core body)
    x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    zu, zl = z1 - 4.0, z0 + 4.0
    fi = 15.0                                                            # front nodes inset so their collars stay in the print
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"CFU{s}", [x1 - fi, sy * w, zu], "core", body="core")   # front upper: pod arm
        D.node(f"CRU{s}", [x0, sy * w, zu], "core", body="core")        # rear upper: pod arm
        D.node(f"CSL{s}", [x1 - 45.0, sy * w, zl], "core", body="core")  # side floor tie
        D.node(f"CHL{s}", [x1 - 20.0, sy * 25.0, zl], "core", body="core")  # head boom
        D.node(f"CKF{s}", [x1 - 3.0, sy * 20.0, z1 - p["CKF_D"]], "core", body="core")  # front foot tie, top corner (steep)
        D.node(f"CKR{s}", [x0 + p["CKR"][0], sy * p["CKR"][1], z1 - p["CKR"][2]], "core", body="core")  # rear foot tie (steep)
    D.node("CTF", [x1 + p.get("CTF_DX", -10.0), 0.0, z1 - p["CTF_D"]], "core", body="core")   # front roof tie (7 mm under the top: both its
    # tubes 33 mm or longer, so carbon earns its length)
    D.node("CTR", [max(p["CTR"][0], x0 + 12.0), 0.0, z1 - p["CTR"][1]], "core", body="core")   # rear roof tie (in the rear free cross,
    # x > -113), 9 mm down in the core so its tube is 33 mm or longer (carbon where its length earns it), clear over the Pi
    if p.get("FLOOR_TIES", True):
        # the floor ties' hubs stay off the pack's top: the front one on a nose ahead of the pack, the rear pair on the core's
        # rear corners outside the pack's width (on the floor over the pack their sockets cut 3 to 7 mm into its top edges)
        D.node("CBF", [x1 + p["CBF_DX"], 0.0, zl], "core", body="core")                  # front floor tie (nose)
        for s, sy in (("+", 1), ("-", -1)):
            D.node(f"CBR{s}", [x0, sy * (w + 1.0), z0 + 8.0], "core", body="core")       # rear floor ties (a V to B3)
    # keel mid node: splits the 365 mm front floor tie (B7 to the core) and takes a post up to the roof diamond R0 and a V back
    # to the head's lower nodes, so the keel is held at its middle both ways (a bare-B7 corner hit buckled the whole keel)
    zbm = p["ZB"] + (zl - p["ZB"]) * (p["FLAT"] / 2 - 100.0) / (p["FLAT"] / 2 - (x1 - 20.0))
    D.node("BM", [100.0, 0.0, zbm], "brace")

    # ---- head (L2 mount): four socket nodes behind the mount plate, slaved to the head body
    base, a, u, yv = l2_frame(p)
    hc = base - 16.0 * a
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"HU{s}", hc + 30.0 * u + sy * 30.0 * yv, "head", body="head")
        D.node(f"HL{s}", hc - 30.0 * u + sy * 30.0 * yv, "head", body="head")

    # ---- members
    T = lambda k: f"T{k % 8}"
    B = lambda k: f"B{k % 8}"
    # roof: the ring and a spine R0-R2 on the mirror plane, fanned symmetrically (left half, then its mirror). The front flat
    # T0-T7 is the L2 plate's top edge (HU+ to HU-, rigid): the head's booms close that cell.
    for e in (("R0", "R2"), ("T1", "T2"), ("T2", "T3"), ("T3", "T4"), ("T4", "T5"), ("T5", "T6")):
        D.member(*e, "tube64", "cage")
    for a_, b_ in (("T0", "T1"), ("R0", "T0"), ("R0", "T1"), ("T1", "R2"), ("R2", "T2"), ("R2", "T3")):
        D.member(a_, b_, "tube64", "cage")
        m_ = {"T0": "T7", "T1": "T6", "T2": "T5", "T3": "T4"}
        if (a_, b_) != ("T0", "T1"):
            D.member(m_.get(a_, a_), m_.get(b_, b_), "tube64", "cage")
        else:
            D.member("T7", "T6", "tube64", "cage")
    # side band (antiprism) and rim
    for k in range(8):
        D.member(T(k), B(k), "tube64", "cage")
        D.member(B(k), T(k + 1), "tube64", "cage")
        D.member(B(k), B(k + 1), "tube64", "cage")
    # floor: each foot to its diagonal rim node and the two axis rim nodes beside it
    diag = {0: 0, 1: 2, 2: 4, 3: 6}                       # foot k -> diagonal rim node
    axes = {0: (7, 1), 1: (1, 3), 2: (3, 5), 3: (5, 7)}  # foot k -> (x-side axis node, y-side axis node)
    for k in range(4):
        D.member(f"K{k}", B(diag[k]), "tube64", "cage")
        for b in axes[k]:
            D.member(f"K{k}", B(b), "tube64", "cage")
    # pods: arm in to the core, braces out to the rim's axis nodes, leg down to the foot
    for k, (sx, sy) in enumerate(QUADS):
        s = "+" if sy > 0 else "-"
        cu = f"CFU{s}" if sx > 0 else f"CRU{s}"
        D.member(f"P{k}", cu, "tube64", "arm")
        D.member(f"P{k}", B(1 if sy > 0 else 5), p["SEC"]["brace"], "arm")   # one brace out to its side's rim node (B1 / B5:
        # left-right mirror pairs; a brace to B7 / B3 added little: the arm already runs fore-aft, those nodes carry the most sockets)
        D.member(f"P{k}", f"K{k}", "tube64" if sx > 0 else "tube64m", "arm")
        D.member(f"K{k}", f"CKF{s}" if sx > 0 else f"CKR{s}", "tube64", "tie")   # foot tie to the core's top: the arm's
        # triangle (pod, foot, core) is closed and steep, and the cage's pitch is held at +-139.5; under the arm (its shadow)
    # roof ties (through the free cross) and floor ties (along the axes, wash-free under the props)
    st = p["SEC"]["tie"]
    D.member("R2", "CTR", "tube64t", "tie")
    D.member("R2", "CTF", "tube64s", "tie")                                    # the roof's V into the core (pitch); as a 3 mm rod it
    # halves the ties' socket side load but drops the L2 head mode under 44.5 Hz (T5), so it stays a tube
    D.member(B(7), "BM", st, "tie"); D.member("BM", "R0", st, "tie")
    # the keel's diagonal: R0 down to the nose hub CBF closes the keel quad (CBF, BM, R0 and the core) into two triangles. The
    # old R0-CTF tie ran 16 deg off the spine R0-R2, so the roof's front and the head hung on a near-mechanism: the L2's first
    # mode (T5) was the whole cage pitching on the core at 45.8 Hz; R0-CBF alone makes it 61.5, and the ties' socket loads drop
    keel = "CBF" if p.get("FLOOR_TIES", True) and p.get("KEEL_DIAG", True) else "CTF"
    D.member("R0", keel, p.get("KEEL_SEC", st), "tie")
    if p.get("FLOOR_TIES", True):
        D.member("BM", "CBF", "tube64t", "tie")
        # the front feet to the core's rear floor hubs (K0-CBR+, K3-CBR-): the first ties off the cage's pitch pivot (every other tie
        # points at the core). With the keel diagonal they lift the L2 mode from 45.8 to 78.5 Hz for 28 g and two carbon cuts
        # (0.72 m); they run under the core's sides, above the pack's drop (|y| 35 or more)
        if p.get("FOOT_TIE"):
            fs = p.get("FOOT_SEC", "tube64")
            D.member("K0", f"{p['FOOT_TIE']}+", fs, "tie"); D.member("K3", f"{p['FOOT_TIE']}-", fs, "tie")
        D.member(B(3), "CBR+", "tube64t", "tie"); D.member(B(3), "CBR-", "tube64t", "tie")
    D.member(B(1), "CSL+", st, "tie"); D.member(B(5), "CSL-", st, "tie")
    # head truss: 4 tubes back to the core's front corners, 4 to the cage's front nodes
    for s, sy in (("+", 1), ("-", -1)):
        D.member(f"HU{s}", "R0", "tube64", "boom")
        D.member(f"HL{s}", f"CHL{s}", "tube64", "boom")
        D.member(f"HU{s}", T(0) if sy > 0 else T(7), "tube64", "boom")
        D.member(f"HL{s}", B(0) if sy > 0 else B(6), "tube64", "boom")
        D.member(f"HU{s}", B(7), "tube64", "boom")                # the head's vertical leg: down to the front rim node
        D.member(f"HL{s}", "BM", "tube64", "boom")                # the keel's side hold (a V from the head)

    # ---- crusher tips: one on every hull node of the cage, along its outward normal
    cage = [n for n, v in D.nodes.items() if v["kind"] == "cage"]
    X = np.array([D.nodes[n]["p"] for n in cage])
    hull = ConvexHull(X)
    nrm = {i: [] for i in hull.vertices}
    for eq, s in zip(hull.equations, hull.simplices):       # each distinct face plane once (coplanar facets are one face)
        for i in s:
            if i in nrm and not any(np.allclose(eq[:3], q, atol=1e-3) for q in nrm[i]):
                nrm[i].append(eq[:3])
    nrm = {i: np.sum(v, axis=0) for i, v in nrm.items()}
    D.extra["tips"] = {}
    for i, v in nrm.items():
        n = cage[i]
        q = dict(dome_of(n, p))
        if n.startswith("K"):
            v = np.array([0.0, 0.0, -1.0])
        elif n.startswith("T"):                              # roof ring: 45 deg up and out (a ceiling or a wall)
            c_ = D.nodes[n]["p"]; v = np.array([c_[0], c_[1], 0.0]); v = v / np.linalg.norm(v) + np.array([0, 0, 1.0])
        v = v / np.linalg.norm(v)
        c = D.nodes[n]["p"]
        ok = False
        for th in np.arange(q["theta"], 19.0, -5.0):         # a dome in the L2's field turns down and narrows until clear (B7)
            for t in np.linspace(0.0, 1.0, 21):              # (its seat's flange too: 6 deg wider than the cap at R + 1)
                w = (1 - t) * v + t * np.array([0.0, 0.0, -1.0]); w = w / np.linalg.norm(w)
                if not any(in_l2_field(x, p) for x in cap_points(c, w, q["R"] + 1.0, th + 6.0)):
                    ok = True; break
            if ok:
                break
        if not ok:
            continue                                         # no dome here: a bare node
        turned = th < q["theta"] or float(np.dot(w, v)) < 0.9999
        if turned:                                           # turned down out of the L2's field: today's hollow shell, its law and
            q["theta"] = float(th); q["shell"] = True        # mass from the study's thin-shell model (Reissner, then Pogorelov)
            cv, ms = DM.shell(q["R"], q["theta"], q["wall"], win=q["win"], r_hub=10.0)
            q["curve"] = [list(x) for x in DM.thin(cv, 12)]; q["mass"] = round(float(ms), 2)
        else:                                                # gyroid filled: the node's own half-angle, collar-clear
            tc_ = dome_clear_theta(D, n, w, q)
            if tc_ is None:
                continue
            q["theta"] = tc_
            q["curve"] = DD.law(q["R"], tc_, q["rs"], q["infill"]); q["mass"] = round(DD.mass(q["R"], tc_, q["rs"], q["infill"], q["walls"]), 2)
        q["stroke"] = float(q["curve"][-1][0])               # the stop: the core crushed to the pocket
        D.node(f"X{n}", c.copy(), "tip")                     # the dome's spring acts at the node centre (no lever)
        D.extra["tips"][n] = dict(v=w.round(4).tolist(), **q)

    # ---- bare nodes a wall cannot reach (report): deeper inside the hull of the dome caps than a dome's stroke plus the
    # node's own socket radius (the roof spine R sits 31 mm under the roof domes' crowns). The frame model gets the crowns
    # through contact_reach, so these never land on a crash face there either.
    pts = [D.nodes[n]["p"] for n in cage]
    for n, q in D.extra["tips"].items():
        pts += cap_points(D.nodes[n]["p"], q["v"], q["R"], q["theta"])
    hq = ConvexHull(np.array(pts)).equations
    smax = max(q["stroke"] for q in D.extra["tips"].values())
    D.extra["shielded"] = {}
    for n in cage:
        if n in D.extra["tips"]:
            continue
        depth = -float(np.max(hq[:, :3] @ D.nodes[n]["p"] + hq[:, 3]))
        if depth >= smax + SECTIONS["tube64"]["bore"] / 2 + SECTIONS["tube64"]["wall"]:   # stroke + the socket radius
            D.extra["shielded"][n] = round(depth, 1)

    # ---- clearance of every cage / tie / boom rod to the swept bands (rod surface)
    clear = []
    for m in D.members:
        if m["role"] == "arm":
            continue
        pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
        rr = SECTIONS[m["section"]]["d_out"] / 2
        d = min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - rr
        clear.append((d, m["name"]))
    clear.sort()
    D.extra["rod_clearance_min"] = dict(mm=round(clear[0][0], 2), rod=clear[0][1], worst5=[(round(d, 2), n) for d, n in clear[:5]])
    return D, props, p


# ------------------------------------------------------------------------------------------------------------------ parts
MASS = dict(motor=81.0, prop=10.0, L2=230.0, cam=15.0, fc=24.0, esc_cap=5.0, pi=55.0, ubec=15.0, buck=6.0, rx=2.0, flow=1.5,
            wires=80.0, pack=475.0)          # brief / baseline manifest (M where weighed, E otherwise)


def l2_box(p):
    base, a, u, y = l2_frame(p)
    S, H = p["L2"]["side"], p["L2"]["h"]
    return base + a * H / 2, np.array([a, u, y]), (H / 2, S / 2, S / 2)




def make_parts(D, props, p):
    """printed solids, bought envelopes and their masses"""
    C, PK = core_box(p), p["PACK"]
    x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    xp = p["XP"]
    tips = D.extra["tips"]
    # ---- cage nodes: each hull node carries its dome's seat (a conical flange the dome's rim is glued on)
    seats, domes = {}, {}
    for n, v in list(D.nodes.items()):
        if v["kind"] not in ("cage", "brace"):
            continue
        extra = socket_webs(D, n)
        if n == "BM":                                   # flow sensor tray under the hub: clear view down through the floor opening
            c = v["p"]; zt_ = c[2] - 9.0                 # tray 4 thick, the sensor's face 3 under it
            if p.get("SKIRT", True):
                # a conical skirt round the sensor (PCTG, 3.0 radial = 2.4 normal wall): SKIRT_D deep under the sensor's face, its
                # inside 2.4 mm or more outside the sensor's 40 deg view cone (taken from the face's corners) down to its rim. Every edge
                # or post outside that cone meets the rim 16.5 mm or more before the sensor (the 2.5 mm lip it replaces gave 2.8)
                dk = p.get("SKIRT_D", 14.0); zr = zt_ - 7.0 - dk; tn = np.tan(40.0 * DEG)
                ro = p.get("SKIRT_R", 40.0)                                                       # rim outside radius
                k = (ro - 16.0) / dk; dz = 2.4 * np.hypot(1.0, k) / k                            # 2.4 normal wall
                assert ro - 16.0 * 0 - k * dz >= 7.0 * np.sqrt(2) + tn * dk + 2.0, "skirt in the flow sensor's view"
                collar = G.diff(G.cyl([c[0], 0.0, zt_ - 2.0], [c[0], 0.0, zt_ - 8.0], 16.0, seg=48),
                                [G.cyl([c[0], 0.0, zt_ - 1.9], [c[0], 0.0, zt_ - 8.1], 11.0, seg=48)])
                view = G.cyl([c[0], 0.0, zt_ - 6.9], [c[0], 0.0, zr - 1.0], 11.0, 7.0 * np.sqrt(2) + tn * (dk + 1.0) + 2.0, seg=48)
                skirt = G.diff(G.cyl([c[0], 0.0, zt_ - 7.0], [c[0], 0.0, zr], 16.0, ro, seg=48),
                               [G.cyl([c[0], 0.0, zt_ - 7.0 - dz], [c[0], 0.0, zr - dz], 16.0, ro, seg=48), view])
                rim = G.diff(G.cyl([c[0], 0.0, zr], [c[0], 0.0, zr + 3.0], ro + 0.5, seg=48),
                             [G.cyl([c[0], 0.0, zr - 0.1], [c[0], 0.0, zr + 3.1], ro - k * dz - 1.5, seg=48)])   # square bead: no knife rim
                skirt = G.union([collar, skirt, rim])
                skirt = G.diff(skirt, [G.box([c[0] - 18.0, -2.5, zt_ - 8.0], [c[0] - 9.0, 2.5, zt_ - 3.5])])   # lead notch, aft
                extra += [G.cyl(c, [c[0], c[1], zt_ - 1.0], 5.0), G.cyl([c[0], 0.0, zt_ - 4.0], [c[0], 0.0, zt_], 16.0, seg=48),
                          skirt]
            else:
                lip = G.diff(G.rbox([c[0] - 10.0, -10.0, zt_ - 4.0 - 5.5], [c[0] + 10.0, 10.0, zt_ - 3.5], 1.0),
                             [G.box([c[0] - 7.6, -7.6, zt_ - 11.0], [c[0] + 7.6, 7.6, zt_ - 3.0]),
                              G.box([c[0] - 11.0, -2.5, zt_ - 6.5], [c[0] - 7.0, 2.5, zt_ - 3.0])])     # lead notch, aft wall
                extra += [G.cyl(c, [c[0], c[1], zt_ - 1.0], 5.0), G.rbox([c[0] - 10.0, -10.0, zt_ - 4.0], [c[0] + 10.0, 10.0, zt_], 1.0), lip]
        root = None
        if n in tips:
            q = tips[n]; key = (q["R"], q["theta"], q.get("shell", False), "cone")
            if key not in seats:                             # filled: the 45 deg cone boss and foot ring; shell: the conical flange
                seats[key] = seat_local(q) if q.get("shell") else DD.seat(q["theta"], q["rs"])
            root = placed(seats[key], v["p"], q["v"])[0]
        s = D.build_node(n, extra=extra + ([root] if root is not None else []), neck_r=p["NECK"])
        if root is not None and not q.get("shell") and DD.inner_shells(s):   # the cone root grazed a socket collar: sealed
            key = (q["R"], q["theta"], False, "sphere")                        # slivers; a sphere root leaves every collar square on
            if key not in seats:
                seats[key] = DD.seat(q["theta"], q["rs"], root="sphere")
            s = D.build_node(n, extra=extra + [placed(seats[key], v["p"], q["v"])[0]], neck_r=p["NECK"])
            D.extra.setdefault("sphere_root", []).append(n)
        D.part(f"node {n}", s, role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da",
               note="moment-free socket node (concurrent axes)" + (", dome seat" if n in tips else "")
                    + (", with the flow sensor's guard skirt under it (not a dome seat: the sensor looks down through it, and a "
                       "rod or post from below meets its rim 16.5 mm before the sensor)" if n == "BM" and p.get("SKIRT", True) else ""))
    for n, q in tips.items():
        c = D.nodes[n]["p"]; foot = n.startswith("K")
        if q.get("shell"):
            win = q.get("win", p["WIN"])
            key = f"{'foot' if foot else 'dome'}_r{q['R']:.0f}_w{q['wall']:.1f}_t{q['theta']:.0f}_win{win:.2f}".replace(".", "p")
            if key not in domes:
                domes[key] = dome_local(q, win)
            note = (f"TPU 95A hollow crush dome R {q['R']:.0f}, wall {q['wall']}, {q['theta']:.0f} deg cap, turned down out of the "
                    f"L2's field (a filled dome there would reach into it); law from the thin-shell model (E)")
        else:
            key = f"{'foot' if foot else 'dome'}_r{q['R']:.0f}_t{q['theta']:.0f}_g{q['infill'] * 100:.0f}".replace(".", "p")
            if key not in domes:
                domes[key] = DD.solid(q["R"], q["theta"], q["rs"])
            note = (f"TPU 95A crush dome, gyroid filled {q['infill'] * 100:.0f} %, {q['walls']} wall{'s' if q['walls'] > 1 else ''}: "
                    f"sphere R {q['R']:.0f} round the node, {q['theta']:.0f} deg, 45 deg chamfer to a 2 mm foot ring, cone pocket "
                    f"over the node's boss; prints crown up, no supports (TPU dried 70 C 8 h, 0.2 mm, 220-230 C, 20-30 mm/s). "
                    f"Glued (sanded, IPA, 770 primer, CA) and held by the boss lip. Crushes {q['stroke']:.0f} mm (E: the drop "
                    f"test sets the infill); one file per size")
        world, T = placed(domes[key], c, q["v"])
        D.part(f"{'foot' if foot else 'dome'} {n}", world, role="cage", material="tpu", printed=True, share=(key, domes[key], T),
               group="crushers", color="#3a7bd5", mass_g=q["mass"], note=note)
    # ---- pods: motor pad on three members (arm, brace, leg)
    zb = -p["PROP_GAP"] - p["MOTOR_H"]                       # motor base z (-37)
    for k in range(4):
        n = f"P{k}"; c = D.nodes[n]["p"]
        pad = G.cyl([c[0], c[1], zb - p["PAD_T"]], [c[0], c[1], zb], p["PAD_R"])
        web = G.cyl(c, [c[0], c[1], zb - 1.0], 5.0)
        s = D.build_node(n, extra=[pad, web], neck_r=p["NECK"])
        cuts = [G.cyl([c[0], c[1], zb - 3.0], [c[0], c[1], zb + 1.0], 4.0)]          # shaft and circlip relief, blind
        for j, (r_, ang) in enumerate(((8.0, 0.0), (9.5, 90.0), (8.0, 180.0), (9.5, 270.0))):   # X2216: 16 / 19 mm, M3
            q = [c[0] + r_ * np.cos((ang + 45.0) * DEG), c[1] + r_ * np.sin((ang + 45.0) * DEG)]
            cuts.append(G.cyl([q[0], q[1], zb - p["PAD_T"] - 1.0], [q[0], q[1], zb + 1.0], 1.65))
        D.part(f"motor pod {k + 1}", G.diff(s, cuts), role="structure", material="pctg", printed=True, group="pods",
               color="#e8e4da", note="motor pad (X2216 16 / 19 mm M3) on three members: arm, brace, leg")
    # ---- core: a frame of 4 to 5 mm stock (floor plate, top rails and cross bars, pillars) with 2.4 mm panels in its sides
    # and ends; every socket hub sits on that stock (solid check: a hub hung on 2.4 mm skins is a neck)
    t, tr, tp = 4.0, 5.0, 2.4                                                            # floor, rails and pillars, panels
    xa1, xa2 = xp - 36.0, xp + 32.0                                                      # the two band hooks (clear of the
    # Pi's and the FC's posts, the side and keel hubs)
    sol = [G.diff(G.rbox([x0, -w, z0], [x1, w, z0 + t], 1.0),
                  [G.rbox([xa1 - 3.4, -18.0, z0 - 1], [xp - 18.0, 18.0, z0 + t + 1], 3.0)])]       # floor, one window
    xs = [x0, xp - 22.5, xp + 20.0, x1]                                                  # pillar stations (xp + 20: the side hubs)
    for sy in (1, -1):
        ya, yb_ = (w - tr, w) if sy > 0 else (-w, -w + tr)
        sol.append(G.rbox([x0, ya, z1 - tr], [x1, yb_, z1], 1.0))                        # top rail
        for xc in xs:
            xa_ = min(max(xc - 3.0, x0), x1 - 6.0)
            sol.append(G.rbox([xa_, ya, z0], [xa_ + 6.0, yb_, z1], 1.0))                # pillar
        yp = (w - tp, w) if sy > 0 else (-w, -w + tp)
        panel = G.rbox([x0, yp[0], z0], [x1, yp[1], z1], 1.0)
        wins = [G.rbox([xs[i] + 8.0, sy * w - 4, z0 + t + 5.0], [xs[i + 1] - 8.0, sy * w + 4, z1 - tr - 5.0], 4.0)
                for i in range(len(xs) - 1) if xs[i + 1] - xs[i] > 26.0]
        sol.append(G.diff(panel, wins))
    for xc in (x0 + 3.0, x1 - 3.0, D.nodes["CTR"]["p"][0], D.nodes["CTF"]["p"][0]):    # top cross bars (the top hubs sit on them)
        xc = min(max(xc, x0 + 3.0), x1 - 3.0)
        sol.append(G.rbox([xc - 3.0, -w, z1 - tr], [xc + 3.0, w, z1], 1.0))
    for xe, sx in ((x0, 1), (x1, -1)):                                                   # end panels
        lo, hi = min(xe, xe + sx * tp), max(xe, xe + sx * tp)
        yw = 29.2 if sx > 0 else w - 9                                                  # the rear window clears the Pi 5 (56 wide)
        sol.append(G.diff(G.rbox([lo, -w, z0], [hi, w, z1], 0.8),
                          [G.rbox([lo - 1, -yw, z0 + t + 5], [hi + 1, yw, z1 - tr - 5], 4.0)]))
    xf = x1 - 20.5                                                                       # FC stack centre (30.5 pattern)
    posts = [G.cyl([xf + sx * 15.25, sy * 15.25, z0 + t - 0.5], [xf + sx * 15.25, sy * 15.25, z0 + t + 8.0], 3.8)
             for sx in (1, -1) for sy in (1, -1)]
    xpi = x0 + 43.0                                                                      # Pi 5 centre (58 x 49 holes)
    posts += [G.cyl([xpi + sx * 29.0, sy * 24.5, z0 + t - 0.5], [xpi + sx * 29.0, sy * 24.5, z0 + t + 8.0], 3.6)
              for sx in (1, -1) for sy in (1, -1)]
    # the pack's cone seat: a hollow cone under the floor (the cartridge's boss rises into it), 4.5 mm of floor over it
    seat = G.diff(G.cyl([xp, 0, z0 - 3.4], [xp, 0, z0 + t], 13.0, 9.0), [G.cyl([xp, 0, z0 - 3.8], [xp, 0, z0 - 0.5], 9.75, 5.0)])
    # band hooks: a 4 x 4 bar under each side of the floor on a 5 x 4 post, open toward the nose (a band slides off its tip)
    hooks = []
    for xa_ in (xa1, xa2):
        for sy in (1, -1):
            ya, yb_ = sorted((sy * 27.0, sy * 31.0))
            hooks.append(G.rbox([xa_ - 10.0, ya, z0 - 7.0], [xa_ - 5.0, yb_, z0 + 2.0], 0.8))
            hooks.append(G.rbox([xa_ - 10.0, ya, z0 - 7.0], [xa_ + 6.0, yb_, z0 - 3.0], 0.8))
    sol += posts + [seat] + hooks                       # the flow sensor sits under node BM (the pack fills the view under the core)
    if p["CBF_DX"] > 0:                                 # nose under the FC, over the pack's front: carries the front floor-tie hub
        sol.append(G.rbox([x1 - 6.0, -7.0, z0], [x1 + p["CBF_DX"], 7.0, z0 + 8.0], 1.5))
    for n, v in D.nodes.items():
        if v["body"] == "core":
            sol.append(D.build_node(n, neck_r=p["NECK"]))
    core = G.union(sol)
    cuts = [G.cyl([xf + sx * 15.25, sy * 15.25, z0 - 1], [xf + sx * 15.25, sy * 15.25, z0 + t + 9.0], 1.6) for sx in (1, -1) for sy in (1, -1)]
    cuts += [G.cyl([xpi + sx * 29.0, sy * 24.5, z0 - 1], [xpi + sx * 29.0, sy * 24.5, z0 + t + 9.0], 1.25) for sx in (1, -1) for sy in (1, -1)]
    for n in ("CFU+", "CFU-", "CRU+", "CRU-"):            # the pod-arm hubs' tops and collars trimmed level 12 mm under the prop
        c = D.nodes[n]["p"]                                 # bands (z -19.1; they stood 10.1 mm off bands 2 and 3); 2.1 mm or more of
        xa_ = 16.0 if n.startswith("CFU") else 8.0         # wall left over the bores (the CFU collars run shallow toward the nose)
        cuts.append(G.box([c[0] - 8.0, c[1] - 8.0, -7.0 - p["CLR"] - 0.1], [c[0] + xa_, c[1] + 8.0, z1 + 10.0]))
    for k, m in enumerate(D.members):                                                     # re-bore every socket the walls crossed
        for end in ("a", "b"):
            n = m[end]
            if D.nodes[n]["body"] == "core":
                pa, pb = D.nodes[n]["p"], D.nodes[m["b" if end == "a" else "a"]]["p"]
                u = (pb - pa) / np.linalg.norm(pb - pa); st = D.stops[(k, n)]; S = SECTIONS[m["section"]]
                cuts.append(G.cyl(pa + u * st, pa + u * (st + S["depth"] + 8.0), S["bore"] / 2))
    D.part("core", G.diff(core, cuts), role="structure", material="pctg", printed=True, group="core", color="#e8e4da",
           note="frame of 4 to 5 mm stock round the FC stack and the Pi (floor, rails, cross bars, pillars, 2.4 panels): 16 socket "
                "hubs on it, the pack's cone seat, two pairs of band hooks")
    # ---- head: L2 plate behind the L2's base, four socket nodes on posts, two camera brackets (all behind the L2's base plane)
    base, a, u, yv = l2_frame(p)
    S = p["L2"]["side"]
    Rm = np.array([a, u, yv])
    plate_c = base - a * 2.0
    plate = obox(plate_c, Rm, (2.0, S / 2, S / 2))
    win = obox(plate_c, Rm, (3.0, S / 2 - 9.0, S / 2 - 9.0))
    hs = [D.build_node(n, neck_r=p["NECK"]) for n in ("HU+", "HU-", "HL+", "HL-")]
    posts = [G.hull([G.sphere(D.nodes[n]["p"], 4.0), G.sphere(base - a * 2.0 + (D.nodes[n]["p"] - (base - 16.0 * a)), 4.0)])
             for n in ("HU+", "HU-", "HL+", "HL-")]
    cam = []
    for sy in (1, -1):
        cc = cam_centre(p, sy)
        cam.append(G.hull([G.sphere(D.nodes[f"HU{'+' if sy > 0 else '-'}"]["p"], 3.5), G.sphere(cc - cam_axis(sy) * 12.0, 3.5)]))
        cam.append(obox(cc - cam_axis(sy) * 11.0, cam_frame(sy), (1.2, 12.0, 12.0)))     # camera back plate
    head = G.union([G.diff(plate, [win])] + posts + hs + cam)
    cuts = [G.cyl(base - a * 6.0 + u * su * 26.0 + yv * sy * 26.0, base + a * 1.0 + u * su * 26.0 + yv * sy * 26.0, 1.7)
            for su in (1, -1) for sy in (1, -1)]                                          # L2 screws (E: 52 mm square, M3)
    for k, m in enumerate(D.members):
        for end in ("a", "b"):
            n = m[end]
            if D.nodes[n]["body"] == "head":
                pa, pb = D.nodes[n]["p"], D.nodes[m["b" if end == "a" else "a"]]["p"]
                uu = (pb - pa) / np.linalg.norm(pb - pa); st = D.stops[(k, n)]; Sx = SECTIONS[m["section"]]
                cuts.append(G.cyl(pa + uu * st, pa + uu * (st + Sx["depth"] + 8.0), Sx["bore"] / 2))
    cuts.append(G.box([280.0, -20.0, -70.0], [296.0, 20.0, -44.0]))                     # notch in the plate's lower middle: the two
    # HU to B7 booms pass there (through-bores left a necked blob between them)
    D.part("head mount", G.diff(head, cuts), role="structure", material="pctg", printed=True, group="head", color="#e8e4da",
           note="the L2's plate (behind its base plane), four tube sockets, the two front cameras' plates")
    # ---- bought: L2 and the cameras (head), motors and props
    c_, R_, h_ = l2_box(p)
    D.part("Unitree L2", obox(c_, R_, h_), role="bought", material="bought", mass_g=MASS["L2"], protect=True, group="head",
           color="#111111", tag="M", note="75 x 75 x 65, 230 g; axis 15 deg down; nothing of the drone in its 75 deg field")
    for sy, nm in ((1, "camera left"), (-1, "camera right")):
        D.part(nm, obox(cam_centre(p, sy), cam_frame(sy), (10.0, 12.0, 12.0)), role="bought", material="bought", mass_g=MASS["cam"],
               protect=True, group="head", color="#111111", tag="E", note="front camera, 30 deg out, 10 deg down")
    for k, c in enumerate(props):
        D.bought_cyl(f"motor {k + 1}", c + [0, 0, zb], c + [0, 0, -p["PROP_GAP"]], p["MOTOR_R"], MASS["motor"], color="#444444",
                     group="motors", note="SunnySky X2216 II 880 KV with screws (M)")
        D.bought_cyl(f"prop {k + 1} (1045 swept)", c + [0, 0, -p["HALF_T"]], c + [0, 0, p["HALF_T"]], p["R"], MASS["prop"], color="#9aa5b1",
                     group="props", note="1045 swept disc")
        D.props.append(dict(centre=c.tolist(), axis=[0, 0, 1], r_mm=p["R"], half_t_mm=p["HALF_T"], motor=f"motor {k + 1}",
                            hub_r_mm=p["MOTOR_R"]))   # T7: the bell's own footprint (13.85), as the baseline overlay declares
    # ---- electronics (core): FC stack ahead, Pi aft, power and radio between
    zf = z0 + t + 8.0
    D.bought_box("FC stack (MicoAir743-Lite on 55A 4-in-1)", [xf - 18, -18, zf], [xf + 18, 18, zf + 14], MASS["fc"], color="#1b4332", group="core")
    D.bought_box("ESC cap", [xf - 18, 19, zf], [xf - 6, 27, zf + 9], MASS["esc_cap"], color="#1b4332", group="core")
    D.bought_box("Pi 5 + Active Cooler", [xpi - 42.5, -28, zf], [xpi + 42.5, 28, zf + 21], MASS["pi"], color="#264653", group="core")
    zs = zf + 16.0                                                                        # power and radio on a shelf over the FC
    D.bought_box("UBEC 5 V", [xf - 17, -24, zs], [xf + 1, -8, zs + 8], MASS["ubec"], color="#6c757d", group="core")   # outboard:
    # the two roof-tie hubs drop into the shelf's middle
    D.bought_box("buck 12 V", [xf + 2, -24, zs - 1.0], [xf + 16, -10, zs + 5.0], MASS["buck"], color="#6c757d", group="core")
    # r4: 1 mm lower than the shelf (1 mm over the FC stack), under the CKF- hub that now sits 3 mm deeper (fit 0.9 mm3 at zs)
    D.bought_box("RX XR2", [xf - 6, 4, zs], [xf + 6, 14, zs + 3], MASS["rx"], color="#6c757d", group="core")
    cbm = D.nodes["BM"]["p"]; zfl = cbm[2] - 13.0
    D.bought_box("flow MTF-02P", [cbm[0] - 7.0, -7.0, zfl - 3.0], [cbm[0] + 7.0, 7.0, zfl], MASS["flow"], color="#2a9d8f", group="core",
                 note="under node BM's tray (x 100), looking down through the floor opening; under the core the pack would fill its view")
    D.bought_box("wires and plugs", [x0 + 24, -11, z0 + t + 0.5], [x0 + 99, 11, zf - 0.5], MASS["wires"], color="#6c757d", group="core",
                 protect=False, note="80 g as the baseline (E): the core bundle in the 8 mm under the boards, between the posts and the tie hubs; motor leads along the arms")
    rc = np.array([x0 - 15.0, 0.0, z0 + 14.0])                                      # 7 mm aft of the core: the plate clears the Pi
    D.part("camera rear", obox(rc, [[-0.766, 0, -0.643], [0, 1, 0], [-0.643, 0, 0.766]], (8.0, 10.0, 10.0)), role="bought",
           material="bought", mass_g=MASS["cam"], protect=True, group="core", color="#111111", tag="E",
           note="on the core's rear wall, looking back and down through the cage")
    rcb = G.union([obox(rc + np.array([0.766, 0, 0.643]) * 9.0, [[-0.766, 0, -0.643], [0, 1, 0], [-0.643, 0, 0.766]], (1.2, 11.0, 11.0)),
                   G.rbox([x0 - 9.0, -11.0, z0 + 6.0], [x0 + 0.5, 11.0, z0 + 12.0], 1.0)])
    D.part("rear camera plate", rcb, role="structure", material="pctg", printed=True, group="core", color="#e8e4da")
    # ---- floating pack: cartridge (top frame with the cone boss, sole, end walls) + two closed TPU 95A bands. Each band runs
    # under the sole, up both sides and over the core's two hooks on its station: its tension pulls the boss up into the seat
    # (preload); swap: push both bands' tops forward off the hook tips and the pack, its cartridge and the bands drop out below
    L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zbk = zt - H
    tc = 2.4; Wo = W / 2 + tc
    cart = G.union([
        G.diff(G.rbox([xp - L / 2 - tc, -Wo, zt], [xp + L / 2 + tc, Wo, zt + tc], 1.0),
               [G.rbox([xa_, -W / 2 + 7, zt - 1], [xb_, W / 2 - 7, zt + tc + 1], 3.0) for xa_, xb_ in
                ((xp - L / 2 + 8, xp - 16.0), (xp + 16.0, xp + L / 2 - 8))]),
        G.cyl([xp, 0, zt], [xp, 0, z0 - 1.0], 12.5, 5.2),                               # cone boss (0.5 mm off the seat's cone)
        G.diff(G.rbox([xp - L / 2 - tc, -Wo, zbk - tc], [xp + L / 2 + tc, Wo, zbk], 1.0),
               [G.rbox([xp - L / 2 + 10, -W / 2 + 7, zbk - tc - 1], [xp + L / 2 - 10, W / 2 - 7, zbk + 1], 3.0)]),
    ] + [G.rbox([xp + sx * (L / 2) + (0 if sx > 0 else -tc), -Wo, zbk - tc], [xp + sx * (L / 2) + (tc if sx > 0 else 0),
                Wo, zt + tc], 0.8) for sx in (1, -1)])
    cart = G.diff(cart, [G.rbox([xp + sx * (L / 2 + tc / 2) - 2.0, -W / 2 + 6, zbk + 8], [xp + sx * (L / 2 + tc / 2) + 2.0, W / 2 - 6, zt - 8], 2.0)
                         for sx in (1, -1)])
    D.part("pack cartridge", cart, role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
           note="the pack's sled: top frame with the cone boss, sole, end walls; one strap round it")
    zb_in, zb_out = zbk - tc, zbk - 2 * tc
    for xa_, nm in ((xa2, "fore"), (xa1, "aft")):
        band = G.diff(G.rbox([xa_ - 4.0, -33.4, zb_out], [xa_ + 4.0, 33.4, z0 - 0.3], 1.0),
                      [G.rbox([xa_ - 5.0, -31.0, zb_in], [xa_ + 5.0, 31.0, z0 - 2.7], 0.5)])
        D.part(f"TPU band {nm}", band, role="structure", material="tpu", printed=True, group="pack band", color="#3a7bd5",
               note="closed TPU 95A loop 2.4 x 8: under the sole, up both sides, over the core's two hooks (preload E)")
    D.bought_box("battery Zeee 4S 5200", [xp - L / 2, -W / 2, zbk], [xp + L / 2, W / 2, zt], MASS["pack"], color="#2d6a4f",
                 group="pack", tag="M", protect=False, note="138 x 47 x 48, 475 g (brief); not a protected part, as the baseline's "
                 "manifest (the swap part in the bottom opening); protected, a bar rising 15 deg from below reaches it under the feet")
    D.parts[-1]["swap"] = True
    strap = G.diff(G.box([xp + 14.5, -Wo - 1.5, zbk - tc - 1.5], [xp + 21.5, Wo + 1.5, zt + tc + 1.5]),
                   [G.box([xp + 13.5, -Wo, zbk - tc], [xp + 22.5, Wo, zt + tc])])           # a loop round the sled, between seat and hooks
    D.part("pack strap", strap, role="bought", material="bought", mass_g=5.0, protect=False, group="pack", color="#555555", tag="E",
           note="hook-and-loop strap round the pack and its sled (E), 1.5 thick, between the cone seat and the fore band's hooks")
    D.parts[-1]["swap"] = True
    # ---- carbon (trimmed to the socket bottoms) and epoxy
    rows = D.carbon()
    for role in ("cage", "arm", "tie", "boom"):
        for sec in ("tube64", "rod3"):
            sel = [r for r in rows if r["role"] == role and r["section"].startswith(sec)]       # tube64s / m: short-socket tubes
            if not sel:
                continue
            rr = 3.0 if sec == "tube64" else 1.5
            nm = f"carbon {'tubes 6 x 4' if sec == 'tube64' else 'rods 3.0'}: {role} ({len(sel)})"
            D.part(nm, G.carbon_mesh([r["ends"] for r in sel], rr), role="cage", material="carbon",   # every tube is a member of the
                   # one space frame (arms, ties and booms included); the frame's own members stand for them in T7
                   mass_g=sum(r["mass_g"] for r in sel), group="carbon", color="#222222",
                   note=f"{len(sel)} pieces, {sum(r['cut_mm'] for r in sel):.0f} mm", tag="C")
            if role != "cage":            # T7: every tube is also one of the frame's members, so its mesh never counts twice
                D.parts[-1]["downwash"] = False
    n_joints = 2 * len(D.members)
    D.part("epoxy (E)", None, role="structure", material="epoxy", mass_g=n_joints * 0.08, cg=[x1 / 2, 0, -20], tag="E", group="carbon")


def cam_axis(sy):
    yaw, pitch = 30.0 * DEG, -10.0 * DEG
    return np.array([np.cos(pitch) * np.cos(yaw), sy * np.cos(pitch) * np.sin(yaw), np.sin(pitch)])


def cam_frame(sy):
    a = cam_axis(sy); s = np.cross([0, 0, 1.0], a); s /= np.linalg.norm(s); up = np.cross(a, s)
    return np.array([a, s, up])


def cam_centre(p, sy):
    base, a, u, yv = l2_frame(p)
    return base - a * 4.0 + yv * sy * 65.0 + u * 15.0


# ------------------------------------------------------------------------------------------------------------------ frame model
def _inertia(rows, cg, extra_pts=()):
    """body inertia about its CG (g mm2): every part's mesh inertia (scaled to its mass) + parallel axis; point masses too"""
    I = np.zeros(3)
    for r, sol in rows:
        m = r["mass_g"]; c = np.asarray(r["cg"]) - cg
        I += m * (np.sum(c ** 2) - c ** 2)
        if sol is not None and abs(sol.volume) > 1e-6:
            Iself = np.diag(sol.moment_inertia) * m / abs(sol.volume)
            I += np.abs(Iself)
    for m, x in extra_pts:
        c = np.asarray(x) - cg; I += m * (np.sum(c ** 2) - c ** 2)
    return I.round(0).tolist()


def bodies(D, p):
    """lumped node masses, the rigid bodies (core, head, pack) and the springs (floating seat, crushers)"""
    rods = {r["k"]: r for r in D.carbon()}
    for v in D.nodes.values():
        v["mass_g"] = 0.0
    for r in D.parts:
        nm = r["name"]
        if nm.startswith("node "):
            D.nodes[nm[5:]]["mass_g"] += r["mass_g"]
        elif nm.startswith(("dome ", "foot ")):
            D.nodes["X" + nm.split()[1]]["mass_g"] += r["mass_g"]
        elif nm.startswith("motor pod"):
            D.nodes[f"P{int(nm.split()[-1]) - 1}"]["mass_g"] += r["mass_g"]
    for k in range(4):
        D.nodes[f"P{k}"]["mass_g"] += MASS["motor"] + MASS["prop"]
    for k, m in enumerate(D.members):
        for e in ("a", "b"):
            if D.nodes[m[e]]["body"] is None:
                D.nodes[m[e]]["mass_g"] += rods[k]["mass_g"] / 2
    ep = next(r for r in D.parts if r["name"].startswith("epoxy"))
    ep_cage = ep["mass_g"]
    sol = D.solids

    def body(name, pred, extra_nodes=()):
        rows = [(r, sol.get(r["name"])) for r in D.parts if pred(r)]
        pts = [(rods[k]["mass_g"] / 2, D.nodes[m[e]]["p"]) for k, m in enumerate(D.members) for e in ("a", "b")
               if D.nodes[m[e]]["body"] == name]
        m = sum(r["mass_g"] for r, _ in rows) + sum(q for q, _ in pts)
        cg = (sum(r["mass_g"] * np.asarray(r["cg"]) for r, _ in rows) + sum(q * x for q, x in pts)) / m
        D.bodies[name] = dict(mass_g=m, cg=cg.tolist(), I=_inertia(rows, cg, pts),
                              nodes=[n for n, v in D.nodes.items() if v["body"] == name] + list(extra_nodes))
        return m, cg

    head_m, head_cg = body("head", lambda r: r["group"] == "head")
    core_m, core_cg = body("core", lambda r: r["group"] in ("core", "pack band") or r["name"].startswith("epoxy"))
    pack_rows = lambda r: r["group"] == "pack"
    pk_m = sum(r["mass_g"] for r in D.parts if pack_rows(r))
    pk_cg = sum(r["mass_g"] * np.asarray(r["cg"]) for r in D.parts if pack_rows(r)) / pk_m
    D.node("PACK", pk_cg, "pack", body="pack")
    D.node("SEAT", pk_cg, "core", body="core")
    D.bodies["core"]["nodes"].append("SEAT")
    D.bodies["pack"] = dict(mass_g=pk_m, cg=pk_cg.tolist(), I=_inertia([(r, sol.get(r["name"])) for r in D.parts if pack_rows(r)], pk_cg),
                            nodes=["PACK"])
    F0 = p["PRELOAD_G"] * pk_m * 9.81e-3
    D.springs.append(dict(i="SEAT", j="PACK", role="seat", isotropic=True, k_axial=1e5, k_lateral=1e5, k_rot=1e9,
                          preload_N=round(F0, 2), k_after=p["K_AFTER"], stroke_mm=p["STROKE"], capacity_N=800.0,
                          note="floating pack: cone seat preloaded by two TPU 95A bands (E): rigid to PRELOAD_G x its weight, "
                               "then soft for its stroke, then the cartridge's frame lands on the core floor"))
    for n, q in D.extra["tips"].items():
        cv = q["curve"]
        D.springs.append(dict(i=n, j=f"X{n}", role="bumper", isotropic=True, curve=cv, k_rigid=round(cv[0][1] / cv[0][0], 2),
                              k_rot=1.0e7, axis=q["v"],
                              note=(f"TPU 95A hollow dome (E, thin-shell model), " if q.get("shell") else
                                    f"TPU 95A crush dome, gyroid {q['infill'] * 100:.0f} % (E, the domes study's crush model at impact "
                                    f"rate), ") + f"centred on its node (the push passes through the centre, no lever): "
                                   f"{cv[len(cv) // 2][1]:.0f} N at {cv[len(cv) // 2][0]:.1f} mm, stop at {cv[-1][0]:.1f} mm. No "
                                   f"force limit of its own: past the stop the node and its rods take it (their checks)"))
    return dict(head=(head_m, head_cg), core=(core_m, core_cg), pack=(pk_m, pk_cg))


def balanced(p=P, iters=6, outdir=HERE):
    """solve the pack's x so the CG sits on the thrust axis with the pack in (the pack is the one mass free to move)"""
    import copy
    p = copy.deepcopy(p)
    if p["XP"] is None:
        p["XP"] = -100.0
    else:
        iters = 0                                                                   # held: build as given
    for _ in range(iters):
        D, props, _ = build(p, outdir)
        make_parts(D, props, p)
        m, cg = D.mass_cg()
        mov = sum(r["mass_g"] for r in D.parts if r["group"] in ("pack", "pack band", "core"))   # the core follows the pack
        p["XP"] = round(p["XP"] - cg[0] * m / mov, 2)
    D, props, _ = build(p, outdir)
    make_parts(D, props, p)
    return D, props, p


# ------------------------------------------------------------------------------------------------------------------ self checks
def self_checks(D, p, props):
    out = {}
    m, cg = D.mass_cg(); mo, cgo = D.mass_cg(exclude_swap=True)
    out["cg_pack_in_mm"] = round(float(np.hypot(cg[0], cg[1])), 2)
    out["cg_pack_out_mm"] = round(float(np.hypot(cgo[0], cgo[1])), 2)
    out["rod_clearance_min_mm"] = D.extra["rod_clearance_min"]["mm"]
    # cage first: the convex hull of the crusher tips and bare cage nodes must hold every protected part, with 3 mm,
    # except the L2 and the front cameras inside their own fields (they sit outside by design: guarded from behind)
    pts = [v["p"] for n, v in D.nodes.items() if v["kind"] == "cage"]
    for n, q in D.extra["tips"].items():
        pts += cap_points(D.nodes[n]["p"], q["v"], q["R"], q["theta"])
    pts = np.array(pts)
    hull = ConvexHull(pts)
    worst = (1e9, None)
    for r in D.parts:
        if not r.get("protect") or r["name"] in ("Unitree L2", "camera left", "camera right"):
            continue
        t = D.solids.get(r["name"])
        if t is None:
            continue
        V = np.asarray(t.vertices)
        d = -(V @ hull.equations[:, :3].T + hull.equations[:, 3])   # distance inside every face plane
        dm = float(d.min(axis=1).min())
        if dm < worst[0]:
            worst = (dm, r["name"])
    out["cage_first_hull_margin_mm"] = dict(mm=round(worst[0], 1), part=worst[1],
                                            note="inside the hull of the domes and cage nodes by this much")
    # the L2's field: nothing else of the drone inside its 75 deg cone
    bad = []
    for r in D.parts:
        if r["name"] == "Unitree L2":
            continue
        t = D.solids.get(r["name"])
        if t is None:
            continue
        V = np.asarray(t.vertices)
        if r["material"] == "carbon":
            for row in D.carbon():
                for s_ in np.linspace(0, 1, 30):
                    q = np.asarray(row["ends"][0]) + s_ * (np.asarray(row["ends"][1]) - np.asarray(row["ends"][0]))
                    if in_l2_field(q, p):
                        bad.append(row["name"]); break
            continue
        if any(in_l2_field(q, p) for q in V[:: max(1, len(V) // 2000)]):
            bad.append(r["name"])
    out["l2_field_intruders"] = sorted(set(bad))
    # the front cameras' fields (55 deg half angle): the largest half angle with nothing of the drone in it
    cams = {}
    for sy, nm in ((1, "camera left"), (-1, "camera right")):
        c = cam_centre(p, sy) + cam_axis(sy) * 10.0; a = cam_axis(sy); best = 90.0; who = None
        for r in D.parts:
            if r["name"] == nm:
                continue
            t = D.solids.get(r["name"])
            if t is None:
                continue
            V = np.asarray(t.vertices); V = V[:: max(1, len(V) // 3000)]
            d = V - c; L = np.linalg.norm(d, axis=1); ang = np.degrees(np.arccos(np.clip((d @ a) / np.maximum(L, 1e-9), -1, 1)))
            k = int(np.argmin(ang))
            if ang[k] < best:
                best, who = float(ang[k]), r["name"]
        cams[nm] = dict(clear_half_angle_deg=round(best, 1), first_in_view=who)
    out["front_camera_fields"] = cams
    # printed parts: 180 cube (min-area rectangle on the largest flat face is T8's; here: the smallest box over 12 turns)
    fits = {}
    for r in D.parts:
        if not r.get("printed"):
            continue
        t = D.solids[r["name"]]
        ext = sorted(t.bounding_box_oriented.primitive.extents)
        fits[r["name"]] = [round(e, 1) for e in ext]
    out["printed_over_180"] = {k: v for k, v in fits.items() if max(v) > 180.0}
    out["printed_largest_extent_mm"] = max((max(v), k) for k, v in fits.items())
    return out


def main(p=P, outdir=HERE, quiet=False):
    D, props, p = balanced(p, outdir=outdir)
    bb = bodies(D, p)
    m, cg = D.mass_cg()
    chk = self_checks(D, p, props)
    D.extra["self_checks"] = chk
    # mated bought parts on their printed mounts (as the baseline manifest declares its mounts): the envelopes are E boxes, so
    # each mate gets a limit of about 1.5 x its embed on this build; every other pair keeps the 0.5 mm3 rule
    D.extra["contact_pairs"] = [["camera rear", "rear camera plate", 900.0], ["core", "rear camera plate", 50.0],
                                ["core", "camera rear", 40.0], ["head mount", "Unitree L2", 250.0],
                                ["head mount", "camera left", 200.0], ["head mount", "camera right", 200.0]]
    D.extra["design_params"] = {k: v for k, v in p.items() if not isinstance(v, np.ndarray)}
    tc = [0.0, 0.0, 0.0]
    base, a, u, yv = l2_frame(p)
    frame_extra = dict(
        landing_nodes=[f"XK{k}" for k in range(4)],
        protected=[dict(name=f"prop {k + 1}", node=f"P{k}", clearance_mm=p["CLR"],
                        disc=dict(centre=props[k].tolist(), axis=[0, 0, 1], r_mm=p["R"], half_h_mm=p["HALF_T"])) for k in range(4)],
        sensors=[dict(name="FC", body="core", min_hz=100), dict(name="L2 (head)", body="head", min_hz=100)],
        pods=[dict(name=f"motor {k + 1}", node=f"P{k}", axis=[0, 0, 1]) for k in range(4)],
        note="Overseer Duet: one carbon space frame (6 x 4 tubes, 3 mm rods), TPU crushers on every hull node, floating pack",
    )
    openings = [dict(part="battery Zeee 4S 5200", axis=[0, 0, -1], half_angle_deg=40.0, skip_probes=True),
                dict(part="pack cartridge", axis=[0, 0, -1], half_angle_deg=40.0, skip_probes=True),
                dict(part="flow MTF-02P", axis=[0, 0, -1], half_angle_deg=40.0, skip_probes=True),
                dict(part="Unitree L2", axis=a.round(4).tolist(), half_angle_deg=p["L2"]["half"], field=True,
                     note="outside the cage at the nose, nothing of the drone in its 75 deg field; guarded only from behind"),
                dict(part="camera left", axis=cam_axis(1).round(4).tolist(), half_angle_deg=55.0, field=True),
                dict(part="camera right", axis=cam_axis(-1).round(4).tolist(), half_angle_deg=55.0, field=True)]
    prop_blk = dict(motor="SunnySky X2216 II 880KV", kv=880, prop="1045", cells=4, pack_mAh=5200, pack_Wh=76.96, chemistry="lipo")
    sensors = [dict(name="FC", part="core", min_hz=100), dict(name="L2", part="head mount", min_hz=100)]
    # the one bottom opening (K0 B1 K1 B3 K2 B5 K3 B7) is not flat (feet at -118, rim axis nodes at -100): it is declared as its
    # flat pieces, the feet's square and the four triangles on it, so the shell test reads the exact opening
    D.write(tc, prop_blk, sensors, cage_open=[dict(ring=["K0", "K1", "K2", "K3"])] + [dict(ring=[a, b, c]) for a, b, c in
            (("K0", "B1", "K1"), ("K1", "B3", "K2"), ("K2", "B5", "K3"), ("K3", "B7", "K0"))], openings=openings,
            frame_extra=frame_extra)
    # the head closes the cage's front cell (R0, T0, B7, T7): its plate's top edge (HU+ to HU-, printed, rigid) and the head's
    # booms to R0, T0 / T7 and B7 are that cell's edges, so the shell lists the two upper head nodes and those rods
    mp = os.path.join(outdir, f"{D.name}.assembly.json"); man = json.load(open(mp)); cs = man["cage_shell"]
    for h in ("HU+", "HU-"):
        cs["node_names"].append(h); cs["nodes"].append(D.nodes[h]["p"].round(3).tolist())
    ix = {n: i for i, n in enumerate(cs["node_names"])}
    cs["rods"].append([ix["HU+"], ix["HU-"]])
    for mb in D.members:
        if mb["role"] == "boom" and mb["a"] in ("HU+", "HU-") and mb["b"] in ix:
            cs["rods"].append([ix[mb["a"]], ix[mb["b"]]])
    cs["note"] = "cage nodes and rods, plus the head's two upper nodes: the L2 plate's top edge and its booms close the front cell"
    json.dump(man, open(mp, "w"), indent=1)
    printed = sum(r["mass_g"] for r in D.parts if r.get("printed"))
    carbon = sum(r["mass_g"] for r in D.parts if r["material"] == "carbon")
    tpu = sum(r["mass_g"] for r in D.parts if r.get("printed") and r["material"] == "tpu")
    print(f"all-up {m:.1f} g (baseline 2907.8)  CG {np.round(cg, 2)}  pack x {p['XP']}")
    print(f"printed {printed:.1f} g (TPU {tpu:.1f})  carbon {carbon:.1f} g  members {len(D.members)}  "
          f"cage nodes {sum(1 for v in D.nodes.values() if v['kind'] == 'cage')}  crushers {len(D.extra['tips'])}")
    print("bodies:", {k: (round(v[0], 1), np.round(v[1], 1).tolist()) for k, v in bb.items()})
    for k, v in chk.items():
        print(f"  {k}: {v}")
    big = sorted(D.parts, key=lambda r: -r["mass_g"])[:14]
    for r in big:
        print(f"  {r['mass_g']:7.1f}  {r['name']}")
    return D, p


if __name__ == "__main__":
    main()
