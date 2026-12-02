"""Overseer Duet: Spark's Overseer rebuilt as ONE carbon space frame round a printed core, with a floating pack and TPU
crushers on every outer node (Duet = two bodies in concert: the drone and its pack).

Parts on hand only (duet brief; dimensions.md O, M; parts-list): SunnySky X2216 II 880 KV x4 (68 + 13 g), 1045 props (10 g),
Unitree L2 (230 g, 75 x 75 x 65), 2 x DECXIN 2633V2 front cameras + 1 rear camera (15 g each), MicoAir743-Lite on the 55A
4-in-1 (24 g + ESC cap 5), Pi 5 + Active Cooler (55 g), 5 V UBEC (15), 12 V buck (6), XR2 (2), MTF-02P (1.5), Zeee 4S 5200
(138 x 47 x 48, 475 g), 3.0 mm carbon rod, 6 x 4 carbon tube, PCTG and TPU 95A on the A1 mini. No S500 plates.

The idea (the Scout Duet's, sized up):
  1. Truss arms. Each motor pod is a printed node on four carbon members: one arm in to the core, two braces out to the cage
     rim's axis nodes (they hold it sideways) and a leg straight down to its foot (in the motor's own shadow, so no wash).
     No cantilever arm anywhere (the printed arms are 86 to 97 g each and one snapped a motor off on 9 Nov).
  2. One frame. The cage (geodesic disk: an octagon roof ring over the props, an octagon rim under them, a triangulated roof,
     an antiprism side band, a floor down to four feet under the motors) is tied into the core by the pod arms, the foot
     ties, four roof ties and four floor ties along the axes (the axes are wash-free below the props). Every node has
     concurrent socket axes; tubes where the frame model needs them, 3 mm rod elsewhere.
  3. Floating pack. The 475 g pack rides in a cone seat under the core, pulled up by two preloaded TPU 95A bands (rigid below
     PRELOAD_G x its weight, then soft for STROKE mm, then a stop); swapped from below through the floor opening.
  4. Crushers. Every hull node carries a TPU 95A crusher tube (feet: longer, 20 mm of stroke), so a wall or floor hit
     strokes TPU before any carbon or node takes the load (research: rigid 6 x 4 cages are too stiff to be springs).
  5. L2 at the nose, outside the cage, nothing of the drone in its 75 deg field; its mount is a braced truss (4 tubes to the
     core, 4 to the cage's front nodes), never a stalk. The body (core and pack) sits behind the thrust centre to balance it,
     inside the wash-free strip along the x axis.
Frame: x nose, y left, z up; prop plane z 0, thrust centre (0, 0, 0). Units mm, g, N.
Run: python3 -m duet.overseer.design  (from /home/user/nox) -> duet/overseer/overseer_duet.assembly.json, .frame.json, meshes/
"""
import os, sys, json
import numpy as np
from scipy.spatial import Delaunay, ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.lib import geom as G                                   # noqa: E402
from duet.lib.design import Design, SECTIONS, PCTG_RHO, TPU_RHO   # noqa: E402

DEG = np.pi / 180.0
P = dict(
    A=139.5,                     # motor offset on x and y: the 279 square kept (tip gap 25 = 0.1 D, research 2)
    R=127.0, HALF_T=7.0,         # 1045 swept radius, band half thickness (overseer.cage.json, the baseline's protected disc)
    CLR=12.0,                    # rod surface to swept band (the repo's 12 mm rule)
    MOTOR_H=26.0, MOTOR_R=13.85, PROP_GAP=11.0,   # X2216 II body (baseline mesh M): base z -37, top -11, prop plane 0
    PAD_T=5.0, PAD_R=16.0,
    FLAT=283.0, DIAG=341.0,      # cage octagon: axis flats / diagonal flats (>= 139.5 + 127 + 12 + 3 and 197.3 + 142)
    ZT=26.0, ZB=-60.0,           # roof ring (over the props) and rim ring (under them)
    RD=105.0,                    # roof diamond on the axes (its ties drop to the core inside the free cross)
    ZP=-50.0,                    # pod node centre (pad -42..-37 under the motor)
    ZK=-118.0,                   # foot node centre; its crusher reaches FOOT_L lower
    CORE=dict(x0=-172.0, x1=-6.0, w=34.0, z0=-66.0, z1=-20.0),   # printed core (spine in the wash-free strip)
    PACK=dict(L=138.0, W=47.0, H=48.0, m=475.0, ztop=-72.0),       # Zeee 4S 5200 (brief E)
    XP=None,                     # pack centre x: solved for balance (None)
    PRELOAD_G=10.0, STROKE=12.0, K_AFTER=9.0,                      # floating seat (E): two bands 1.5 x 8, 100 long, 5 % pre-stretch
    L2=dict(base=(292.0, 0.0, -12.0), tilt=15.0, side=75.0, h=65.0, m=230.0, half=75.0),
    BUMP=dict(L=34.0, r=9.0, wall=2.0, k=120.0, preload=250.0, k_after=2.0, stroke=16.0, k_lat=40.0, stroke_lat=10.0, cap=1500.0),
    FOOT=dict(L=36.0, r=11.0, wall=2.0, k=150.0, preload=300.0, k_after=3.0, stroke=20.0, k_lat=50.0, stroke_lat=8.0, cap=2000.0),
    NECK=4.5,
)
QUADS = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def octagon(flat, diag):
    a = diag * np.sqrt(2) - flat
    return np.array([(flat, a), (a, flat), (-a, flat), (-flat, a), (-flat, -a), (-a, -flat), (a, -flat), (flat, -a)])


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
        out["contact_nodes"] = [i for i, n in enumerate(names) if self.nodes[n]["kind"] in ("cage", "tip")]
        return out


def build(p=P, outdir=HERE):
    D = OverseerDesign("overseer_duet", "overseer", outdir)
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A, sy * A, 0.0]) for sx, sy in QUADS]
    C = p["CORE"]

    # ---- cage: roof ring T (octagon vertices), rim B (edge midpoints: B0 diag ++, B1 axis +y, ..., B7 axis +x), roof diamond R
    oc = octagon(p["FLAT"], p["DIAG"])
    for k, (x, y) in enumerate(oc):
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    for k, (x, y) in enumerate(mids):
        D.node(f"B{k}", [x, y, p["ZB"]], "cage")
    rd = p["RD"]
    for k, (x, y) in enumerate([(rd, 0), (0, rd), (-rd, 0), (0, -rd)]):
        D.node(f"R{k}", [x, y, p["ZT"]], "cage")
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"K{k}", [sx * A, sy * A, p["ZK"]], "cage")            # feet, under the motors
        D.node(f"P{k}", [sx * A, sy * A, p["ZP"]], "pod")             # pods

    # ---- core attachment points (slaved to the core body)
    x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    zu, zl = z1 - 4.0, z0 + 4.0
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"CFU{s}", [x1, sy * w, zu], "core", body="core")        # front upper corners
        D.node(f"CFL{s}", [x1, sy * w, zl], "core", body="core")
        D.node(f"CRU{s}", [x0, sy * w, zu], "core", body="core")        # rear upper corners
        D.node(f"CRL{s}", [x0, sy * w, zl], "core", body="core")
        D.node(f"CSU{s}", [x1 - 26.0, sy * w, zu], "core", body="core")  # side, roof ties
        D.node(f"CSL{s}", [x1 - 26.0, sy * w, zl], "core", body="core")  # side, floor ties
    D.node("CTF", [x1, 0.0, zu], "core", body="core")                  # front roof tie
    D.node("CTR", [-110.0, 0.0, z1], "core", body="core")              # rear roof tie (inside the rear free cross, x > -113)
    D.node("CBF", [x1, 0.0, zl], "core", body="core")                  # front floor tie
    D.node("CBR", [x0, 0.0, zl], "core", body="core")                  # rear floor tie

    # ---- head (L2 mount): four socket nodes behind the mount plate, slaved to the head body
    base, a, u, yv = l2_frame(p)
    hc = base - 16.0 * a
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"HU{s}", hc + 30.0 * u + sy * 30.0 * yv, "head", body="head")
        D.node(f"HL{s}", hc - 30.0 * u + sy * 30.0 * yv, "head", body="head")

    # ---- members
    T = lambda k: f"T{k % 8}"
    B = lambda k: f"B{k % 8}"
    # roof: Delaunay of the ring and the diamond
    roof = [f"T{k}" for k in range(8)] + [f"R{k}" for k in range(4)]
    xy = np.array([D.nodes[n]["p"][:2] for n in roof])
    for s in Delaunay(xy).simplices:
        for i in range(3):
            D.member(roof[s[i]], roof[s[(i + 1) % 3]], "tube64", "cage")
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
        cl = f"CFL{s}" if sx > 0 else f"CRL{s}"
        D.member(f"P{k}", cu, "tube64", "arm")
        for b in axes[k]:
            D.member(f"P{k}", B(b), "rod3", "arm")
        D.member(f"P{k}", f"K{k}", "tube64", "arm")
        D.member(f"K{k}", cl, "tube64", "tie")             # foot tie, under the arm (its shadow)
    # roof ties (through the free cross) and floor ties (along the axes, wash-free under the props)
    D.member("R0", "CTF", "rod3", "tie"); D.member("R2", "CTR", "rod3", "tie")
    D.member("R1", "CSU+", "rod3", "tie"); D.member("R3", "CSU-", "rod3", "tie")
    D.member(B(7), "CBF", "rod3", "tie"); D.member(B(3), "CBR", "rod3", "tie")
    D.member(B(1), "CSL+", "rod3", "tie"); D.member(B(5), "CSL-", "rod3", "tie")
    # head truss: 4 tubes back to the core's front corners, 4 to the cage's front nodes
    for s, sy in (("+", 1), ("-", -1)):
        D.member(f"HU{s}", "R0", "tube64", "boom")
        D.member(f"HL{s}", f"CFL{s}", "tube64", "boom")
        D.member(f"HU{s}", T(0) if sy > 0 else T(7), "tube64", "boom")
        D.member(f"HL{s}", B(0) if sy > 0 else B(6), "tube64", "boom")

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
        if n.startswith("K"):
            v = np.array([0.0, 0.0, -1.0]); L = p["FOOT"]["L"]
        elif n.startswith("T"):                              # roof ring: 45 deg up and out (a ceiling or a wall)
            q = D.nodes[n]["p"]; v = np.array([q[0], q[1], 0.0]); v = v / np.linalg.norm(v) + np.array([0, 0, 1.0])
            L = p["BUMP"]["L"]
        else:
            L = p["BUMP"]["L"]
        v = v / np.linalg.norm(v)
        c = D.nodes[n]["p"]
        for t in np.linspace(0.0, 1.0, 41):                  # a tip in the L2's field turns down until it is clear (B7)
            w = (1 - t) * v + t * np.array([0.0, 0.0, -1.0]); w = w / np.linalg.norm(w)
            if not any(in_l2_field(q, p) for q in tube_ring(c + w * (L + 8.0), w, p["BUMP"]["r"] + 1.0)):
                break
        v = w
        D.node(f"X{n}", c + v * (L + 8.0), "tip")
        D.extra["tips"][n] = v.round(4).tolist()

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
