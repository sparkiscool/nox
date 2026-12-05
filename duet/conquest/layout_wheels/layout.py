"""The Conquest as a layout in basic shapes (Spark, 5 Dec, about 1:40 to 1:50 AM, relayed): two drive wheels at the sides that
are also the side bumpers, forward toward the front props; a servo tilt stand at the back with a small omni wheel; four open
props at the core_b spacing; electronics in the middle, the FS3 lidar in front, the battery near the rear; a carbon cage that
fills what the wheels leave open and sits on top of the wheels; a mechanical stop that keeps each wheel off the props; nothing
under any prop disc but the arms. No wheel, motor or gear design (Spark: "just like basic shapes ... a layout run for now").

Frame: x nose, y left, z up, prop plane z 0, thrust centre the origin (core_b's). mm, g. Tags: C drawn here, E estimate,
P published. Every primitive is a box, cylinder or sphere; each shown mesh is one closed body and is put through
nox/solid_check.py. Run:  nice -n 10 python3 duet/conquest/layout_wheels/layout.py  (then python3 duet/conquest/view.py)
"""
import json, math, os, re, subprocess, sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, REPO)
from duet.conquest import render3d as R3          # noqa: E402

MESH, PICS, RES = (os.path.join(HERE, d) for d in ("meshes", "pics", "results"))
rel = lambda f: os.path.relpath(f, REPO)

# ------------------------------------------------------------------ numbers
GAP = 105.0                  # prop tip-to-tip gap, DEFAULT (core_b's pick: 0.92 % interaction loss, E)
D, R = 254.0, 127.0          # 1045 props (C, V2's)
A = (D + GAP) / 2            # motors at (+-A, +-A): 179.5 (C)
PROPS = [(A, A), (-A, A), (-A, -A), (A, -A)]
Z_PROP = (0.0, 7.0)          # the props' swept band (V2's 1045 mesh, M)
WASH_MARGIN = 10.0           # nothing but the arms within the wash + this (core_b's DEFAULT)
MIX = 0.10                   # the slipstream edge's growth per mm below the disc (swing.py, E)
TR = 3.0                     # 6 mm carbon tube (the repo's 6 mm tube on printed nodes)
NODE_R = 7.0                 # printed cage node, drawn as a ball (E)
LIN = 0.0251                 # g/mm of 6 x 4 carbon tube (C: core_b's arms, 20.59 g for 4 x 205 mm)

Z_U = 12.0                   # cage upper ring: its tube 2 mm over the props' swept band (C)


def wash_r(z):
    """the wash's radius at height z: above the disc the inflow stream tube through the tip, below it the slipstream edge
    (uniform actuator disc, swing.py's model: w = 1 + zeta / sqrt(zeta^2 + R^2), r = R / sqrt(w), plus MIX per mm below; E)"""
    z = np.asarray(z, float)
    w = 1.0 - z / np.sqrt(z * z + R * R)
    r = R / np.sqrt(np.maximum(w, 1e-6))
    return np.where(z < 0, r + MIX * np.maximum(-z, 0.0), r)


def keep_out(z):
    """the radius round each prop axis that nothing but the arms may enter: the disc itself in plan (Spark: nothing under the
    props) or the wash at that height, whichever is wider (C/E)"""
    return np.maximum(R, wash_r(z))


# the cage: a closed band round the four discs, its plan an octagon at D_C from every prop axis, sized so the upper tube's top
# clears the inflow wash + margin (C)
D_C = math.ceil((float(wash_r(Z_U + TR)) + WASH_MARGIN + TR) * 2) / 2          # 148.5
XC = YC = A + D_C                                                              # 328.0
K45 = 2 * A + D_C * math.sqrt(2)                                               # chamfer line x + y = K45
CK = K45 - XC                                                                  # chamfer corner: 241.0


def z_low(x):
    """the cage's lower ring: z -75 under the FS3 and through the wheel hubs (front half), rising to -15 at the tail so the
    nose can tilt up in drive mode (C)"""
    return ZW if x >= -60.0 else ZW + (-15.0 - ZW) * (-60.0 - x) / (XC - 60.0)


# wheels: plain short cylinders, foaming TPU (Spark), forward toward the front props, outside the cage band (C, DEFAULT)
RW, WW = 100.0, 36.0         # 200 diameter x 36 wide: "pretty big, reasonable" (DEFAULT, E; no motor sizing in this layout)
XW, ZW = 200.0, -75.0        # axle 20 ahead of the front motors' x; wheel top 25 over the prop plane (C)
PAD_T, PAD_GAP = 4.0, 4.0    # wheel stop: a printed pad on the cage band, 4 thick, 4 from the wheel (C, DEFAULT)
YW_IN = YC + TR + PAD_T + PAD_GAP          # the wheel's inner face: 339 (C)
YW = YW_IN + WW / 2                        # its mid plane: 357 (C)

# FS3 (core_b's placeholder box, 50 x 90 x 60): its optical centre 3 behind its face and 3 ahead of the cage's front tube, so the
# whole cage, nodes included, is behind its 180 deg view plane (C, DEFAULT)
X_OPT = XC + NODE_R + 3.0
FS3 = ((X_OPT - 47.0, -45.0, -55.0), (X_OPT + 3.0, 45.0, 5.0))

ELEC_X = -15.0                                              # the electronics box's centre x: the middle, 15 aft so the
                                                            # balanced battery clears the stand's servo (C, DEFAULT)
ELEC = ((ELEC_X - 60.0, -45.0, -60.0), (ELEC_X + 60.0, 45.0, 16.0))
HUB = ((ELEC_X - 55.0, -40.0, -55.0), (ELEC_X + 55.0, 40.0, 14.0))     # the frame's printed hub inside it (C)
BATT_L, BATT_W, BATT_H, BATT_G = 138.0, 47.0, 48.0, 475.0   # V2's Zeee 4S 5200 (C)
BATT_Z = (-42.0, 6.0)

# tilt stand at the tail, on the centre line (C, DEFAULT)
XS, ZS = -312.0, -28.0       # the stand's pivot
R_O, W_O = 20.0, 16.0        # omni wheel 40 x 16 (E)
LEG_Y = 24.0                 # the two legs of the fork either side of the servo and the omni wheel
LEG = ZS - (ZW - RW) - R_O   # leg length so the flat stop sets the props level on three wheels: 122 (C)
SERVO = [((-322.0, -19.0, -42.0), (-302.0, 19.0, -2.0)), ((-322.0, -19.0, -51.0), (-302.0, 19.0, -42.0))]   # a standard servo
                             # (40 x 20 x 38, E) standing on its mount, the output shaft on the pivot (C)
CLEAR_MIN = 10.0             # body to ground in drive mode (DEFAULT)


# ------------------------------------------------------------------ primitives
def cyl(p0, p1, r):
    return dict(k="cyl", p0=np.asarray(p0, float), p1=np.asarray(p1, float), r=float(r))


def box(lo, hi):
    return dict(k="box", lo=np.asarray(lo, float), hi=np.asarray(hi, float))


def ball(c, r=NODE_R):
    return dict(k="ball", c=np.asarray(c, float), r=float(r))


def mirror_y(prims):
    out = []
    for q in prims:
        q = dict(q)
        for key in ("p0", "p1", "c"):
            if key in q: q[key] = q[key] * [1, -1, 1]
        if q["k"] == "box":
            lo, hi = q["lo"].copy(), q["hi"].copy()
            q["lo"] = np.array([lo[0], -hi[1], lo[2]]); q["hi"] = np.array([hi[0], -lo[1], hi[2]])
        out.append(q)
    return out


def cage():
    """nodes and tubes of the band (two rings and zig-zag diagonals) and the fenders over the wheels; perfect mirror in y"""
    up, lo = {}, {}
    for s in (1, -1):
        up.update({("fc", s): (XC, s * CK), ("sc", s): (CK, s * YC), ("s1", s): (120.0, s * YC), ("s0", s): (0.0, s * YC),
                   ("s2", s): (-120.0, s * YC), ("rc", s): (-CK, s * YC), ("rk", s): (-XC, s * CK)})
        mid = (310.0, 310.0)                    # out past the chamfer, so the lower chords round the corner clear the discs
        lo.update({("f", s): (XC, s * (CK / 2)), ("cf", s): (mid[0], s * mid[1]), ("hub", s): (XW, s * YC),
                   ("l1", s): (60.0, s * YC), ("l2", s): (-60.0, s * YC), ("l3", s): (-(CK + 120.0) / 2, s * YC),
                   ("cr", s): (-mid[0], s * mid[1]), ("r", s): (-XC, s * (CK / 2))})
    up[("r0", 0)] = (-XC, 0.0)
    P = {("u",) + k: np.array([v[0], v[1], Z_U]) for k, v in up.items()}
    P.update({("l",) + k: np.array([v[0], v[1], z_low(v[0])]) for k, v in lo.items()})
    E = []
    for s in (1, -1):
        ring_u = [("fc", s), ("sc", s), ("s1", s), ("s0", s), ("s2", s), ("rc", s), ("rk", s)]
        E += [(("u",) + a, ("u",) + b) for a, b in zip(ring_u, ring_u[1:])]
        E.append((("u", "rk", s), ("u", "r0", 0)))
        ring_l = [("f", s), ("cf", s), ("hub", s), ("l1", s), ("l2", s), ("l3", s), ("cr", s), ("r", s)]
        E += [(("l",) + a, ("l",) + b) for a, b in zip(ring_l, ring_l[1:])]
        diag = {("f", s): [("fc", s)], ("cf", s): [("fc", s), ("sc", s)], ("hub", s): [("sc", s), ("s1", s)],
                ("l1", s): [("s1", s), ("s0", s)], ("l2", s): [("s0", s), ("s2", s)], ("l3", s): [("s2", s), ("rc", s)],
                ("cr", s): [("rc", s), ("rk", s)], ("r", s): [("rk", s), ("r0", 0)]}
        E += [(("l",) + a, ("u",) + b) for a, bs in diag.items() for b in bs]
        # fender over the wheel: five nodes on an arc 20 outside the tyre, tied to the band (C)
        rf = RW + 20.0
        F = [np.array([XW + rf * math.sin(math.radians(a)), s * YW, ZW + rf * math.cos(math.radians(a))]) for a in (-60, -30, 0, 30, 60)]
        for i, f in enumerate(F):
            P[("f", i, s)] = f
        E += [(("f", i, s), ("f", i + 1, s)) for i in range(4)]
        E += [(("f", 0, s), ("u", "s1", s)), (("f", 1, s), ("u", "s1", s)), (("f", 2, s), ("u", "s1", s)),
              (("f", 3, s), ("u", "fc", s)), (("f", 4, s), ("l", "cf", s))]
    E.append((("u", "fc", 1), ("u", "fc", -1)))          # over the FS3
    E.append((("l", "f", 1), ("l", "f", -1)))            # under the FS3
    E.append((("l", "r", 1), ("l", "r", -1)))
    return P, E


def bodies(phi=0.0):
    """every body as primitives, in the flight frame (the stand at leg angle phi, rad, swung rearward). role: what the wash check
    lets through (arm, motor) or not"""
    B = {}
    P, E = cage()
    B["cage"] = dict(role="cage", prims=[cyl(P[a], P[b], TR) for a, b in E] + [ball(p) for p in P.values()])
    B["electronics"] = dict(role="core", prims=[box(*ELEC)])
    fr = [box(*HUB),
          cyl((ELEC_X + 50, 0, -25), (FS3[0][0] + 3, 0, -25), TR),               # to the FS3's back
          cyl((ELEC_X + 50, 0, -50), (XC, 0, ZW), TR),                           # to the cage's front lower tube
          cyl((-50, 0, 14), (-XC, 0, Z_U), TR),                                  # to the cage's tail node
          cyl((-50, 0, -48), (XS, 0, -48), TR)]                                  # to the stand's mount
    for s in (1, -1):
        fr += [cyl((0, s * 38, Z_U), (0, s * YC, Z_U), TR),
               cyl((0, s * 38, -50), P[("l", "l1", s)], TR), cyl((0, s * 38, -50), P[("l", "l2", s)], TR)]
    B["frame"] = dict(role="frame", prims=fr)
    for i, (mx, my) in enumerate(PROPS):
        B[f"arm {i + 1}"] = dict(role="arm", prims=[cyl((0, 0, -47), (mx, my, -47), TR)])
        B[f"motor {i + 1}"] = dict(role="motor", prims=[cyl((mx, my, -37), (mx, my, -11), 14.0), cyl((mx, my, -50), (mx, my, -37), 18.0)])
    B["FS3 lidar"] = dict(role="sensor", prims=[box(*FS3)])
    B["battery"] = dict(role="pack", prims=[box((0, -BATT_W / 2, BATT_Z[0]), (BATT_L, BATT_W / 2, BATT_Z[1]))])   # x set by balance()
    for s, side in ((1, "left"), (-1, "right")):
        wheel = [cyl((XW, s * YW_IN, ZW), (XW, s * (YW_IN + WW), ZW), RW)]
        drive = [cyl((XW, s * (YC - 6), ZW), (XW, s * (YW_IN - PAD_GAP), ZW), 15.0),          # hub on the cage's hub node
                 cyl((XW, s * (YW_IN - PAD_GAP), ZW), (XW, s * (YW_IN + WW - 2), ZW), 5.0),   # fixed axle, two bearings in the wheel
                 box((XW, s * (YW_IN + 2), ZW - 34), (XW + 45, s * (YW_IN + 8), ZW)) if s > 0 else
                 box((XW, -(YW_IN + 8), ZW - 34), (XW + 45, -(YW_IN + 2), ZW)),               # motor carrier on the axle
                 cyl((XW + 45, s * (YW_IN + 2), ZW - 30), (XW + 45, s * (YW_IN + 28), ZW - 30), 6.0)]   # gearmotor in the hub
        stop = [box((150.0, YC + 1.0, -10.0), (250.0, YC + TR + PAD_T, 14.0))]
        if s < 0: stop = mirror_y(stop)
        B[f"wheel {side}"] = dict(role="wheel", prims=wheel)
        B[f"wheel drive {side}"] = dict(role="drive", prims=drive)
        B[f"wheel stop {side}"] = dict(role="stop", prims=stop)
    B["stand servo"] = dict(role="stand", prims=[box(*b) for b in SERVO])
    piv = np.array([XS, 0.0, ZS])
    foot = piv + LEG * np.array([-math.sin(phi), 0.0, -math.cos(phi)])
    B["stand legs"] = dict(role="stand", prims=[cyl(piv + [0, -LEG_Y - TR, 0], piv + [0, LEG_Y + TR, 0], TR)]
                           + [cyl(piv + [0, s * LEG_Y, 0], foot + [0, s * LEG_Y, 0], TR) for s in (1, -1)]
                           + [cyl(foot + [0, -LEG_Y - TR, 0], foot + [0, LEG_Y + TR, 0], 3.0)])
    B["omni wheel"] = dict(role="stand", prims=[cyl(foot + [0, -W_O / 2, 0], foot + [0, W_O / 2, 0], R_O)])
    return B


# ------------------------------------------------------------------ geometry helpers
def samples(q, step=4.0):
    """points on a primitive's surface (C)"""
    if q["k"] == "ball":
        n = 80; i = np.arange(n) + 0.5; ph = np.arccos(1 - 2 * i / n); th = math.pi * (1 + 5 ** 0.5) * i
        return q["c"] + q["r"] * np.c_[np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)]
    if q["k"] == "box":
        lo, hi = q["lo"], q["hi"]
        ax = [np.linspace(lo[k], hi[k], max(2, int(math.ceil((hi[k] - lo[k]) / step)) + 1)) for k in range(3)]
        G = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
        on = np.zeros(len(G), bool)
        for k in range(3):
            on |= np.isclose(G[:, k], lo[k]) | np.isclose(G[:, k], hi[k])
        return G[on]
    p0, p1, r = q["p0"], q["p1"], q["r"]
    d = p1 - p0; L = float(np.linalg.norm(d)); u = d / L
    t = np.cross(u, [0, 0, 1.0]); t = t if np.linalg.norm(t) > 1e-6 else np.cross(u, [1.0, 0, 0]); t /= np.linalg.norm(t); w = np.cross(u, t)
    na = max(16, int(2 * math.pi * r / step)); ang = np.linspace(0, 2 * math.pi, na, endpoint=False)
    ring = np.cos(ang)[:, None] * t + np.sin(ang)[:, None] * w
    pts = [p0 + s * d + r * ring for s in np.linspace(0, 1, max(2, int(L / step) + 1))]
    for e in (p0, p1):
        for rr in np.linspace(0, r, max(2, int(r / step) + 1))[1:-1]:
            pts.append(e + rr * ring)
    return np.vstack(pts)


def body_pts(b):
    return np.vstack([samples(q) for q in b["prims"]])


def prim_mesh(q, sec=28):
    if q["k"] == "ball":
        return trimesh.creation.icosphere(subdivisions=2, radius=q["r"]).apply_translation(q["c"])
    if q["k"] == "box":
        m = trimesh.creation.box(extents=q["hi"] - q["lo"]); m.apply_translation((q["lo"] + q["hi"]) / 2); return m
    return trimesh.creation.cylinder(radius=q["r"], segment=[q["p0"], q["p1"]], sections=sec if q["r"] > 4 else 12)


def body_mesh(b):
    ms = [prim_mesh(q) for q in b["prims"]]
    return ms[0] if len(ms) == 1 else trimesh.boolean.union(ms, engine="manifold")


def plan_in(P):
    """per point: (nearest prop index, plan distance to its axis)"""
    d = np.stack([np.hypot(P[:, 0] - cx, P[:, 1] - cy) for cx, cy in PROPS], 1)
    return d.argmin(1), d.min(1)


def wash_clear(P):
    """plan distance (mm) of each point outside the keep-out round the nearest prop axis at its height: + outside"""
    d = np.stack([np.hypot(P[:, 0] - cx, P[:, 1] - cy) for cx, cy in PROPS], 1)
    return (d - keep_out(P[:, 2])[:, None]).min(1)


def disc_dist(P):
    """3D distance from each point to the nearest prop's swept disc (R, z 0..7)"""
    d = np.stack([np.hypot(P[:, 0] - cx, P[:, 1] - cy) for cx, cy in PROPS], 1).min(1)
    dz = np.maximum(0.0, np.maximum(P[:, 2] - Z_PROP[1], Z_PROP[0] - P[:, 2]))
    return np.hypot(np.maximum(0.0, d - R), dz)


def wheel_dist(P, s=1):
    """distance from points to the left (s=1) or right wheel's solid cylinder"""
    rho = np.hypot(P[:, 0] - XW, P[:, 2] - ZW); a = np.abs(P[:, 1] - s * YW) - WW / 2
    out = np.where(a <= 0, rho - RW, np.where(rho <= RW, a, np.hypot(np.maximum(rho - RW, 0), a)))
    return out


def seg_dist(a0, a1, b0, b1):
    """shortest distance between segments a0a1 and b0b1"""
    d1, d2, r = a1 - a0, b1 - b0, a0 - b0
    aa, ee, ff = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = aa * ee - b * b
    s = np.clip((b * ff - c * ee) / den, 0, 1) if den > 1e-12 else 0.0
    t = np.clip((b * s + ff) / ee, 0, 1)
    s = np.clip((b * t - c) / aa, 0, 1)
    return float(np.linalg.norm(a0 + d1 * s - (b0 + d2 * t)))


# ------------------------------------------------------------------ mass and balance
def masses(B, xb):
    """(name, g, cg, tag) for every item; the battery at x centre xb"""
    def tube_len(prims):
        return sum(float(np.linalg.norm(q["p1"] - q["p0"])) for q in prims if q["k"] == "cyl")

    def tube_cg(prims):
        L = [(float(np.linalg.norm(q["p1"] - q["p0"])), (q["p0"] + q["p1"]) / 2) for q in prims if q["k"] == "cyl"]
        return sum(l * c for l, c in L) / sum(l for l, _ in L)
    M = []
    for i, (mx, my) in enumerate(PROPS):
        M += [(f"motor {i + 1} (X2216 880KV)", 81.0, (mx, my, -24.0), "C (core_b)"), (f"prop {i + 1} (1045)", 10.0, (mx, my, 3.5), "C (core_b)"),
              (f"motor mount {i + 1}", 30.0, (mx, my, -45.0), "E"),
              (f"arm {i + 1}", LIN * tube_len(B[f"arm {i + 1}"]["prims"]), (mx / 2, my / 2, -47.0), "C")]
    M += [("electronics (FC, 4-in-1 ESC, Pi 5, GMSL HAT, buck, UBEC, RX, wiring)", 266.5, (ELEC_X, 0, -22.0), "C/E (core_b's list)"),
          ("core housing (printed)", 120.0, (ELEC_X, 0, -22.0), "E"),
          ("FS3 lidar", 160.0, tuple((FS3[0][k] + FS3[1][k]) / 2 for k in range(3)), "P (spec, at most 160)"),
          ("FS3 mount", 30.0, (FS3[0][0], 0, -25.0), "E"),
          ("battery (Zeee 4S 5200)", BATT_G, (xb, 0, sum(BATT_Z) / 2), "C"),
          ("frame tubes", LIN * tube_len(B["frame"]["prims"]), tuple(tube_cg(B["frame"]["prims"])), "C")]
    cp = B["cage"]["prims"]
    M += [("cage tubes", LIN * tube_len(cp), tuple(tube_cg(cp)), "C"),
          ("cage nodes", 8.0 * sum(q["k"] == "ball" for q in cp), tuple(np.mean([q["c"] for q in cp if q["k"] == "ball"], 0)), "E (8 g a node)")]
    for s, side in ((1, "left"), (-1, "right")):
        M += [(f"wheel {side} (foaming TPU)", 90.0, (XW, s * YW, ZW), "E"),
              (f"wheel drive {side} (gearmotor, ring gear, axle, two bearings, hub)", 50.0, (XW + 10, s * (YW - 8), ZW - 8), "E"),
              (f"wheel stop {side}", 6.0, (200.0, s * (YC + 4), 2.0), "E")]
    M += [("stand servo and mount", 45.0, (-312.0, 0, -25.0), "E"),
          ("stand legs and pins", LIN * tube_len(B["stand legs"]["prims"]) + 8.0, (XS, 0, ZS - LEG / 2), "C/E"),
          ("omni wheel", 20.0, (XS, 0, ZS - LEG), "E")]
    return M


def balance(B):
    """the battery's x that puts the CG on the thrust axis (C/E)"""
    M = masses(B, 0.0)
    m = sum(g for _, g, _, _ in M)
    mx = sum(g * c[0] for _, g, c, _ in M)
    return -mx / BATT_G


# ------------------------------------------------------------------ drive mode
def pitch_for(phi):
    """the nose-up pitch (rad) at which the omni wheel touches the ground with the drive wheels: the ground is tangent to both
    wheels; a body point's height is RW + sin(th) (x - XW) + cos(th) (z - ZW) (C)"""
    ox, oz = XS - LEG * math.sin(phi), ZS - LEG * math.cos(phi)
    f = lambda th: RW + math.sin(th) * (ox - XW) + math.cos(th) * (oz - ZW) - R_O
    lo, hi = math.radians(-20), math.radians(45)
    for _ in range(80):
        mid = (lo + hi) / 2
        if f(lo) * f(mid) <= 0: hi = mid
        else: lo = mid
    return (lo + hi) / 2


def heights(P, th):
    return RW + np.sin(th) * (P[:, 0] - XW) + np.cos(th) * (P[:, 2] - ZW)


def to_world(P, th, x0=0.0):
    """body points to the ground frame: pitched th nose up about the wheel axle, the axle at height RW over x = x0"""
    c, s = math.cos(th), math.sin(th)
    dx, dz = P[:, 0] - XW, P[:, 2] - ZW
    return np.c_[x0 + c * dx - s * dz, P[:, 1], RW + s * dx + c * dz]


def sweep(B0, xb):
    """leg angle 0 (flat stop: props level) to the largest angle where every body point stays CLEAR_MIN over the ground, the legs
    clear the cage, and the CG sits between the wheels and the omni wheel (C)"""
    P, E = cage()
    tubes = [(P[a], P[b]) for a, b in E]
    fixed = np.vstack([body_pts(b) for n, b in B0.items() if n not in ("wheel left", "wheel right", "stand legs", "omni wheel")])
    cg = cg_of(masses(B0, xb))
    rows = []
    for deg in np.arange(0.0, 130.1, 1.0):
        phi = math.radians(deg)
        th = pitch_for(phi)
        h = heights(fixed, th).min()
        piv = np.array([XS, 0.0, ZS]); foot = piv + LEG * np.array([-math.sin(phi), 0, -math.cos(phi)])
        leg_c = min(seg_dist(piv + [0, s * LEG_Y, 0], foot + [0, s * LEG_Y, 0], a, b) for s in (1, -1) for a, b in tubes) - 2 * TR
        omni_c = min(seg_dist(foot + [0, -W_O / 2, 0], foot + [0, W_O / 2, 0], a, b) for a, b in tubes) - R_O - TR
        w = to_world(np.array([cg, [XW, 0, ZW], foot]), th)
        stable = w[2, 0] < w[0, 0] < w[1, 0]
        rows.append(dict(leg_deg=float(deg), pitch_deg=round(math.degrees(th), 2), body_clear_mm=round(float(h), 1),
                         leg_to_cage_mm=round(leg_c, 1), omni_to_cage_mm=round(omni_c, 1), stable=bool(stable)))
    ok = [r for r in rows if r["body_clear_mm"] >= CLEAR_MIN and r["leg_to_cage_mm"] >= 3 and r["omni_to_cage_mm"] >= 3 and r["stable"]]
    best = max(ok, key=lambda r: r["pitch_deg"])
    return rows, best


def cg_of(M):
    m = sum(g for _, g, _, _ in M)
    return np.array([sum(g * c[k] for _, g, c, _ in M) / m for k in range(3)])


# ------------------------------------------------------------------ checks
def checks(B, xb, sw_best):
    out = {}
    M = masses(B, xb); cg = cg_of(M); m = sum(g for _, g, _, _ in M)
    out["mass_g"] = dict(value=round(m, 1), tag="C/E")
    out["cg_mm"] = dict(value=[round(float(v), 2) for v in cg], off_thrust_axis=round(float(math.hypot(cg[0], cg[1])), 2),
                        tag="C/E", rule="3 mm (DEFAULT)", note="battery x set by the balance")
    # the wash: every body down every prop's wash (plan disc or wash tube, whichever is wider), arms and motors excepted
    inside, near = [], {}
    phis = {"flat": 0.0, "drive": math.radians(sw_best["leg_deg"])}
    for tag, phi in phis.items():
        Bp = bodies(phi); Bp["battery"] = B["battery"]
        for n, b in Bp.items():
            if tag == "drive" and n not in ("stand legs", "omni wheel"):
                continue
            P = body_pts(b)
            c = wash_clear(P)
            key = n if tag == "flat" else f"{n} (drive)"
            near[key] = round(float(c.min()), 1)
            if c.min() < 0 and b["role"] not in ("arm", "motor"):
                inside.append(key)
    out["wash"] = dict(inside=inside, allowed_inside=["arm 1..4", "motor 1..4 (they carry the props)"],
                       nearest_mm=near, margin_rule=WASH_MARGIN, tag="C on the drawn shapes, E wash model",
                       how="each body's surface points against every prop's keep-out at their height: the disc in plan or the "
                           "inflow tube above and slipstream below, whichever is wider")
    short = sorted((k, v) for k, v in near.items() if v < WASH_MARGIN and not re.match(r"(arm|motor) \d", k))
    out["wash"]["inside_margin"] = [f"{k}: {v}" for k, v in short]
    # wheels: wash clearance, and at the stop (the wheel pushed in by the pad gap)
    Pw = body_pts(B["wheel left"])
    Ps = Pw - [0, PAD_GAP, 0]
    out["wheel_wash_clear_mm"] = dict(value=round(float(wash_clear(Pw).min()), 1), tag="C/E")
    out["wheel_at_stop"] = dict(plan_to_tip_circle_mm=round(float((plan_in(Ps)[1] - R).min()), 1),
                                to_swept_disc_mm=round(float(disc_dist(Ps).min()), 1),
                                outside_wash_mm=round(float(wash_clear(Ps).min()), 1), stop_gap_mm=PAD_GAP, tag="C/E")
    Pc = body_pts(B["cage"])
    out["wheel_to_cage_mm"] = dict(value=round(float(wheel_dist(Pc, 1).min()), 1), tag="C")
    # the FS3: nothing of the drone ahead of its optical plane
    allp = np.vstack([body_pts(b) for n, b in B.items() if n != "FS3 lidar"])
    bat = B["battery"]["prims"][0]
    out["battery_gaps_mm"] = dict(to_stand_servo=round(float(bat["lo"][0] - SERVO[0][1][0]), 1),
                                  to_electronics=round(float(ELEC[0][0] - bat["hi"][0]), 1), tag="C")
    assert min(out["battery_gaps_mm"]["to_stand_servo"], out["battery_gaps_mm"]["to_electronics"]) >= 3.0, out["battery_gaps_mm"]
    out["fs3"] = dict(optical_centre=[X_OPT, 0.0, -25.0], drone_ahead_of_view_plane_mm=round(float(allp[:, 0].max() - X_OPT), 1),
                      tag="C", note="negative: the whole drone is behind the 180 deg view plane")
    return out


def span(B, th=0.0, phi=0.0):
    Bp = bodies(phi); Bp["battery"] = B["battery"]
    P = np.vstack([body_pts(b) for b in Bp.values()] + [np.array([[cx + R * math.cos(a), cy + R * math.sin(a), 3.5]
                                                                  for a in np.linspace(0, 2 * math.pi, 72)]) for cx, cy in PROPS])
    if th:
        P = to_world(P, th)
    lo, hi = P.min(0), P.max(0)
    return dict(x=round(float(hi[0] - lo[0]), 1), y=round(float(hi[1] - lo[1]), 1), z=round(float(hi[2] - lo[2]), 1),
                lo=[round(float(v), 1) for v in lo], hi=[round(float(v), 1) for v in hi])


# ------------------------------------------------------------------ meshes, solid check
SHOWN = {  # mesh file: (body or bodies, viewer group, colour, material, printed, note)
    "cage": (["cage"], "cage", "#2b2b2b", "carbon", False, "6 mm carbon tubes on printed nodes: a band round the props, on top of the wheels."),
    "frame": (["frame"], "carbon", "#3a3a40", "carbon", False, "Carbon spines and spars from the core to the lidar, the stand and the cage."),
    "electronics": (["electronics"], "electronics", "#2b5d8a", "", False, "Electronics in the middle: FC, ESC, Pi 5, GMSL HAT."),
    "fs3": (["FS3 lidar"], "sensors", "#e06a50", "", False, "FS3 lidar in front, the whole drone behind its view."),
    "battery": (["battery"], "pack", "#e0a040", "", False, "Battery near the rear, placed so the CG sits on the thrust axis."),
    "motor": (["motor 1"], "pods", "#555560", "", False, "Prop motor on its mount."),
    "arm": (["arm 1"], "pods", "#2b2b2b", "carbon", False, "Arm: the only thing under a prop."),
    "wheel": (["wheel left"], "cage", "#5fae6e", "tpu", True, "Drive wheel and side bumper, foaming TPU."),
    "wheel_drive_left": (["wheel drive left"], "pods", "#c8c8d0", "petg", True, "Fixed axle, hub, gearmotor inside the wheel."),
    "wheel_drive_right": (["wheel drive right"], "pods", "#c8c8d0", "petg", True, "Fixed axle, hub, gearmotor inside the wheel."),
    "wheel_stop": (["wheel stop left"], "cage", "#ff8c1a", "petg", True, "Wheel stop: a pad on the cage the wheel meets first."),
    "stand_servo": (["stand servo"], "pods", "#7a7a90", "", False, "Tilt stand servo."),
    "stand_legs": (["stand legs"], "pods", "#2b2b2b", "carbon", False, "Tilt stand legs at the flat stop."),
    "omni": (["omni wheel"], "pods", "#b060c0", "", False, "Small omni wheel."),
    "prop_disc": (None, "props", "#9cc0ea", "", False, "Prop disc."),
}


def centred(m, c):
    m = m.copy(); m.apply_translation(-np.asarray(c, float)); return m


def write_meshes(B):
    """one closed body per file; repeated parts are written once and posed (C)"""
    os.makedirs(MESH, exist_ok=True)
    out = {}
    for key, (names, *_rest) in SHOWN.items():
        if key == "prop_disc":
            m = trimesh.creation.cylinder(radius=R, segment=[[0, 0, Z_PROP[0]], [0, 0, Z_PROP[1]]], sections=64)
        else:
            m = body_mesh(B[names[0]])
            if key == "motor": m = centred(m, (A, A, 0))
            elif key == "arm": m = centred(m, (0, 0, 0))
            elif key == "wheel": m = centred(m, (XW, YW, ZW))
            elif key == "wheel_stop": m = centred(m, (200.0, YC, 0))
        assert m.is_watertight and m.is_volume, key
        fn = os.path.join(MESH, key + ".stl")
        m.export(fn)
        out[key] = fn
    return out


def pitch_for_mesh(m):
    """the solid check's voxel pitch: 0.25 or 0.3 where the grid stays under 60 M cells. Between about 0.35 and 0.9 the
    check's 0.9 erosion reads the faceted edges of a box or a cylinder as a thin wall (an artifact, C), so the two big
    tube parts (the cage and the frame) go coarse instead, near 20 M cells, at most 1.5 (a 6 mm tube is still four cells
    across); at 0.9 and above the erosion test is vacuous, so those two are checked for closed, one body and volume only"""
    v = float(np.prod(m.extents + 2.0))
    for pt in (0.25, 0.3):
        if v / pt ** 3 <= 60e6:
            return pt
    return round(min(1.5, max(1.0, (v / 20e6) ** (1 / 3))), 2)


def solid_checks(files):
    res = {}
    for key, fn in files.items():
        m = trimesh.load(fn, force="mesh")
        pt = pitch_for_mesh(m)
        r = subprocess.run(["nice", "-n", "10", sys.executable, os.path.join(REPO, "nox", "solid_check.py"), fn, "--pitch", str(pt)],
                           capture_output=True, text=True, timeout=900)
        line = (r.stdout.strip().splitlines() or [""])[-1]
        res[key] = dict(passed=(r.returncode == 0 and " PASS " in line + " "), pitch=pt, out=line[len(fn):][:200].strip(),
                        watertight=bool(m.is_watertight), faces=int(len(m.faces)))
        print(f"  solid check {key}: {'PASS' if res[key]['passed'] else 'FAIL'} (pitch {pt})", flush=True)
    return res


# ------------------------------------------------------------------ pictures
COL = dict(cage=(50, 50, 56), frame=(70, 70, 78), electronics=(60, 120, 190), fs3=(225, 105, 80), battery=(236, 172, 72),
           motor=(95, 95, 105), arm=(50, 50, 56), wheel=(95, 175, 110), drive=(200, 200, 208), stop=(255, 140, 26),
           servo=(122, 122, 144), legs=(50, 50, 56), omni=(176, 96, 192), prop=(156, 192, 234))


def colour(n):
    for k, c in (("cage", "cage"), ("frame", "frame"), ("electronics", "electronics"), ("FS3", "fs3"), ("battery", "battery"),
                 ("motor", "motor"), ("arm", "arm"), ("wheel drive", "drive"), ("wheel stop", "stop"), ("wheel", "wheel"),
                 ("servo", "servo"), ("legs", "legs"), ("omni", "omni")):
        if n.startswith(k) or k in n:
            return COL[c]
    return (150, 150, 150)


def scene(B, phi=0.0, th=None, discs=True):
    Bp = bodies(phi); Bp["battery"] = B["battery"]
    items = [(body_mesh(b), colour(n)) for n, b in Bp.items()]
    if discs:
        for cx, cy in PROPS:
            items.append((trimesh.creation.cylinder(radius=R, segment=[[cx, cy, 1.0], [cx, cy, 3.0]], sections=64), COL["prop"]))
    if th is not None:
        for i, (m, c) in enumerate(items):
            m = m.copy(); m.vertices = to_world(np.asarray(m.vertices), th); items[i] = (m, c)
    return items


def proj(pts, az, el, frame, size):
    Rv = R3.view_matrix(az, el); s, c = frame; W, H = size
    q = np.asarray(pts, float) @ Rv.T
    return np.c_[(q[:, 0] - c[0]) * s + W / 2, -(q[:, 1] - c[1]) * s + H / 2]


def pictures(B, xb, best, chk, sp):
    from PIL import Image, ImageDraw, ImageFont
    os.makedirs(PICS, exist_ok=True)
    f = ImageFont.truetype(R3.FONT, 17)
    out = {}
    # 1. flight pose, from the front left above
    size = (1400, 950)
    im, fr = R3.render(scene(B), size, az=58, el=26, labels=[
        ((X_OPT, 0, 5), "FS3 lidar", (-60, 90)), ((XW, YW + WW / 2, ZW - 40), "drive wheel", (-120, 90)),
        ((200.0, YC + 6, 14), "wheel stop", (-230, 150)), ((XW, YW, ZW + RW + 22), "cage over the wheel", (220, 120)),
        ((-XC, 0, Z_U), "carbon cage", (120, -90)), ((ELEC_X, 0, 16), "electronics", (-330, -200)),
        ((xb, 0, 6), "battery", (40, -160)), ((XS, 0, ZS), "tilt stand", (200, 20)), ((-A, A, 3), "prop", (180, 180))])
    R3.title(im, "Conquest layout: flight", "basic shapes, gap 105, nothing under the props but the arms")
    out["flight"] = os.path.join(PICS, "flight.png"); im.save(out["flight"], optimize=True)
    # 2. plan view, prop discs drawn lightly over everything
    size = (1300, 1300)
    im, fr = R3.render(scene(B, discs=False), size, az=-90, el=89.9)
    ov = Image.new("RGBA", size, (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    for cx, cy in PROPS:
        for rr, fill, line in ((R, (90, 150, 230, 38), (90, 150, 230, 150)), (R + WASH_MARGIN, None, (90, 150, 230, 70))):
            c = proj([[cx, cy, 3.5]], -90, 89.9, fr, size)[0]; r = rr * fr[0]
            d.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], fill=fill, outline=line, width=2)
    im = Image.alpha_composite(im.convert("RGBA"), ov).convert("RGB")
    d = ImageDraw.Draw(im)
    for p, t, (dx, dy) in (((XW, YW, 0), "drive wheel", (-60, -40)), ((XW, -YW, 0), "drive wheel", (-60, 30)),
                           ((X_OPT - 20, 0, 0), "lidar", (30, -10)), ((xb, 0, 0), "battery", (-40, 40)), ((0, 0, 0), "electronics", (-50, 70)),
                           ((XS, 0, 0), "tilt stand", (-150, -10)), ((200, YC + 5, 0), "stop", (60, 40)), ((-A, A, 0), "prop disc", (-40, -10)),
                           ((-200, YC, 0), "cage", (-20, -36))):
        q = proj([p], -90, 89.9, fr, size)[0]
        d.text((q[0] + dx, q[1] + dy), t, fill=(30, 30, 30), font=f)
    R3.title(im, "Conquest layout: from above", "nose right; blue: prop discs, faint ring: wash keep-out; only the arms cross them")
    out["plan"] = os.path.join(PICS, "plan.png"); im.save(out["plan"], optimize=True)
    # 3. drive pose: takeoff (flat stop, props level) and drive (nose up), from the right side, nose right
    size = (1400, 600)
    th_d, phi_d = math.radians(best["pitch_deg"]), math.radians(best["leg_deg"])
    poses = ((0.0, 0.0, "Takeoff: level", "stand at its flat stop, props parallel to the ground"),
             (th_d, phi_d, f"Drive: nose up {best['pitch_deg']:.0f} deg", f"stand swung back {best['leg_deg']:.0f} deg"))
    sets = [scene(B, phi, th) for th, phi, _, _ in poses]
    V = np.vstack([m.vertices for items in sets for m, _ in items])
    lo, hi = V.min(0), V.max(0)
    W, H = size
    s = 0.92 * min(W / (hi[0] - lo[0] + 80), (H - 90) / (hi[2] - lo[2] + 30))
    frame = (s, np.array([(lo[0] + hi[0]) / 2, (lo[2] + hi[2]) / 2 + 35 / s]))
    panels = []
    for (th, phi, ttl, sub), items in zip(poses, sets):
        lab = []
        if th == 0.0:
            w = lambda p: to_world(np.array([p], float), 0.0)[0]
            lab = [(w((XW, -YW, ZW - 60)), "drive wheel", (60, 40)), (w((XS, 0, ZS - LEG)), "omni wheel", (-60, 40)),
                   (w((X_OPT, 0, -25)), "lidar", (40, -40)), (w((XS, 0, ZS)), "tilt stand", (-80, -60))]
        img, _ = R3.render(items, size, az=-90, el=0, frame=frame, labels=lab)
        d = ImageDraw.Draw(img)
        g = proj([[lo[0] - 40, 0, 0], [hi[0] + 40, 0, 0]], -90, 0, frame, size)
        d.line([tuple(g[0]), tuple(g[1])], fill=(110, 110, 110), width=3)
        R3.title(img, ttl, sub)
        panels.append(img)
    im = Image.new("RGB", (size[0], size[1] * 2 + 10), (255, 255, 255))
    im.paste(panels[0], (0, 0)); im.paste(panels[1], (0, size[1] + 10))
    out["drive"] = os.path.join(PICS, "drive.png"); im.save(out["drive"], optimize=True)
    return out


# ------------------------------------------------------------------ main
def main():
    B = bodies(0.0)
    xb = balance(B)
    B["battery"] = dict(role="pack", prims=[box((xb - BATT_L / 2, -BATT_W / 2, BATT_Z[0]), (xb + BATT_L / 2, BATT_W / 2, BATT_Z[1]))])
    rows, best = sweep(B, xb)
    chk = checks(B, xb, best)
    sp = dict(flight=span(B), drive=span(B, math.radians(best["pitch_deg"]), math.radians(best["leg_deg"])))
    M = masses(B, xb)
    files = write_meshes(B)
    sc = solid_checks(files)
    pics = pictures(B, xb, best, chk, sp)
    res = dict(
        title="Conquest wheel layout (5 Dec night), basic shapes",
        params=dict(gap=GAP, prop_D=D, motors_at=A, wash_margin=WASH_MARGIN, cage_offset=D_C, cage_x=XC, cage_y=YC,
                    cage_upper_z=Z_U, wheel_D=2 * RW, wheel_width=WW, wheel_axle=[XW, YW, ZW], wheel_inner_face_y=YW_IN,
                    stop_pad=PAD_T, stop_gap=PAD_GAP, fs3_optical_x=X_OPT, battery_x=round(xb, 1), battery_z=list(BATT_Z),
                    stand_pivot=[XS, 0, ZS], stand_leg=round(LEG, 1), omni_D=2 * R_O, drive_clear_min=CLEAR_MIN),
        checks=chk, span=sp,
        stand=dict(flat_stop=dict(leg_deg=0.0, pitch_deg=round(math.degrees(pitch_for(0.0)), 3) + 0.0, note="props level on the two wheels "
                                  "and the omni wheel; the leg is vertical, so the load goes into the pivot and its hard stop, not the servo"),
                   drive_max=best, nose_up_range_deg=[0.0, best["pitch_deg"]], servo_range_deg=[0.0, best["leg_deg"]],
                   weight_on_stand_flat_pct=round(100 * XW / (XW - XS), 1), tag="C"),
        masses=[dict(name=n, g=round(g, 1), cg=[round(float(v), 1) for v in c], tag=t) for n, g, c, t in M],
        meshes={k: rel(v) for k, v in files.items()}, solid_check=sc, pictures={k: rel(v) for k, v in pics.items()},
        sweep=rows[::5])
    os.makedirs(RES, exist_ok=True)
    json.dump(res, open(os.path.join(RES, "layout.json"), "w"), indent=1)
    print(json.dumps(dict(checks=chk, span=sp, stand=res["stand"], battery_x=round(xb, 1)), indent=1))
    print("solid check:", all(v["passed"] for v in sc.values()))


if __name__ == "__main__":
    main()
