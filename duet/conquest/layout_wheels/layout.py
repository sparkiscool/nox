"""The Conquest as a layout in basic shapes. First pass (Spark, 5 Dec, about 1:40 to 1:50 AM, relayed): two drive wheels at the
sides that are also the side bumpers; a servo tilt stand at the back with a small omni wheel; four open props at the core_b
spacing; electronics in the middle, the FS3 lidar in front, the battery near the rear; a carbon cage; nothing under any prop
disc but the arms.

Rework (Spark, 5 Dec 1:07 to 1:11 PM, relayed):
  1:07 "wheels too far forward no way we could mount them on a axle like this without getting in the propwash"
  1:08 "move the wheels back closer towards the center but as close to the front props as possible without getting in the way
       so right behind it"
  1:09 "the wheel should be mounted in the center vertically not towards the bottom that way top and bottom gets protection
       and the wheel should be bigger"
  1:10 "where there is the wheel we did not need carbon protection there so it should just be the wheel there and also include
       the motor and the axle and the mechanism that drives the wheels"
  1:11 a Stark-drone style cue, dropped at 1:33 ("just make the layout ... as fast iterations as possible"): basic shapes only
So: one through-axle across the core, as far forward as the front props' wash allows, at the frame's mid-height; bigger wheels
on its ends; a geared drive motor (Pololu 25D) and a spur stage beside each wheel, all on the axle, none on the cage; no cage
over or round the wheels (the band stops either side and ties to the axle); a plain box core housing.

Frame: x nose, y left, z up, prop plane z 0, thrust centre the origin (core_b's). mm, g. Tags: C drawn or calculated here,
E estimate, P published. Every primitive is a box, cylinder or sphere; each shown
mesh is one closed body and is put through nox/solid_check.py. Run:
  nice -n 10 python3 duet/conquest/layout_wheels/layout.py   (then python3 duet/conquest/view.py)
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
E_CF = 70000.0               # N/mm2, roll-wrapped carbon tube, bending (E)

Z_U = 12.0                   # cage upper ring: its tube 2 mm over the props' swept band (C)
Z_LO = -75.0                 # cage lower ring under the front half (kept from the first pass, C)
Z_TOP, Z_BOT = Z_U + NODE_R, Z_LO - NODE_R       # the frame's top and bottom: cage nodes, 19 and -82 (C)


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


# the cage band's plan: an octagon at D_C from every prop axis, sized so the upper tube's top clears the inflow wash + margin (C)
D_C = math.ceil((float(wash_r(Z_U + TR)) + WASH_MARGIN + TR) * 2) / 2          # 148.5
XC = YC = A + D_C                                                              # 328.0
K45 = 2 * A + D_C * math.sqrt(2)                                               # chamfer line x + y = K45
CK = K45 - XC                                                                  # chamfer corner: 241.0


def z_low(x):
    """the cage's lower ring: z -75 under the front half, rising to -15 at the tail so the nose can tilt up in drive (C)"""
    return Z_LO if x >= -60.0 else Z_LO + (-15.0 - Z_LO) * (-60.0 - x) / (XC - 60.0)


# ---- the wheel axle: one 16 x 14 carbon tube straight through the core (DEFAULT, the mount comparison below), at the frame's
# mid-height (Spark 1:09), as far forward as the front props' keep-out lets it go (Spark 1:08: right behind the front props)
AX_R, AX_RI = 8.0, 7.0       # 16 x 14 carbon tube (DEFAULT; E: 1.6 mm sag per wheel at 15 N, see mount_candidates)
ZW = (Z_TOP + Z_BOT) / 2     # -31.5: the frame's vertical centre (C)
XW = A - R - WASH_MARGIN - AX_R - 0.5     # 34.0: the axle's front edge 10.5 behind the front discs' plan keep-out (C)

# ---- the drive: Pololu 25D HP 12 V 34:1 gearmotor with encoder, item 4844 (P: 25 mm body, 67 mm long, 4 mm D shaft 12.5 out,
# 300 rpm no load, 95 to 110 g, 0.39 N m continuous limit), a spur stage 2.5:1 (module 1.5, 12 T pinion on the motor, 30 T
# gear on the wheel's inner face; DEFAULT) beside each wheel, the motor parallel to the axle under it, clamped to the axle
MOT_R, MOT_L, MOT_SH, MOT_G = 12.5, 67.0, 12.5, 110.0
MOT_RPM, MOT_CONT = 300.0, 0.39          # no-load rpm, continuous torque limit N m (P)
PIN_R, GEAR_R, GEAR_T = 9.0, 22.5, 6.0   # pitch radii (m 1.5 x 12 / 2, x 30 / 2) and face width (C, DEFAULT)
RATIO = GEAR_R / PIN_R                   # 2.5 (C)
XM = A - R - WASH_MARGIN - MOT_R - 1.0   # 29.0: the motor's front edge 11 behind the front discs' keep-out (C)
ZM = ZW - math.sqrt((PIN_R + GEAR_R) ** 2 - (XW - XM) ** 2)    # under the axle at the gear centre distance 31.5 (C)

WW = 36.0                    # wheel width (kept from the first pass, DEFAULT)
PROTRUDE_MIN = 20.0          # the wheel stands this far proud of the frame's top and bottom (DEFAULT, the foam tyre's squash)
TILT_MIN = 12.36             # nose-up drive range to keep: the first pass's (C)

# set by configure(): wheel radius, inner face, mid plane, axle tie node, the band's cut either side of the wheel, stand leg
RW = YW_IN = YW = YA = XF = XR = LEG = None

# FS3 (core_b's placeholder box, 50 x 90 x 60): its optical centre 3 behind its face and 3 ahead of the cage's front tube, so the
# whole cage, nodes included, is behind its 180 deg view plane (C, DEFAULT)
X_OPT = XC + NODE_R + 3.0
FS3 = ((X_OPT - 47.0, -45.0, -55.0), (X_OPT + 3.0, 45.0, 5.0))

# the electronics go forward of the axle, in the nose (the FS3 alone puts the CG far forward, so the battery must sit aft): an
# envelope of core_b's volume (120 x 90 x 76, about 0.82 L) reshaped long and narrow to stay inside the centre strip the props'
# wash leaves free (C, DEFAULT)
ELEC = ((48.0, -30.0, -66.0), (230.0, 30.0, 10.0))
ELEC_X = (ELEC[0][0] + ELEC[1][0]) / 2
HUB = ((-60.0, -36.0, -55.0), (44.0, 36.0, 12.0))          # the frame's printed hub: the arms' root and the axle clamp (C)
BATT_L, BATT_W, BATT_H, BATT_G = 138.0, 47.0, 48.0, 475.0   # V2's Zeee 4S 5200 (C)
BATT_Z = (-42.0, 6.0)
SHELL_T, PETG = 2.0, 1.27e-3                                # shell wall (the 2.0 floor) and PETG g/mm3 (C)

# the core housing: a plain printed box round the hub and the electronics, inside the centre strip the wash leaves free (C)
HOUSING = ((-70.0, -35.0, -70.0), (234.0, 35.0, 12.0))

# tilt stand at the tail, on the centre line (C, DEFAULT)
XS, ZS = -312.0, -28.0       # the stand's pivot
R_O, W_O = 20.0, 16.0        # omni wheel 40 x 16: a hub with eight rollers round its rim (E, basic shapes)
LEG_Y = 22.0                 # the two legs of the fork either side of the omni wheel (C)
LEVER = 20.0                 # the left leg runs on 20 above the pivot as the servo's lever (C)
# Spark 1:23 PM: the stand pivots on its own 6 mm shaft in two bearings in a printed bracket on the frame; torsion springs on
# the shaft hold the legs on a hard stop at the flat position; a landing goes up the vertical legs into the shaft, bearings and
# bracket, a forward rock into the stop, a rearward one into the springs. The servo (a standard one, 40 x 20 x 38, E) sits on
# the tail spar and only sets the angle through a slotted link to the lever: the slot means it can push the legs back against
# the springs but no landing load reaches it (C, DEFAULT)
SERVO = [((-296.0, -19.0, -32.0), (-276.0, 19.0, 8.0)), ((-294.0, -10.0, -45.0), (-278.0, 10.0, -32.0))]   # servo, its mount
HORN = np.array([-286.0, LEG_Y, -6.0])                     # the servo's output on its left face, in line with the lever (C)
BRACKET = [((-326.0, 30.0, -54.0), (-298.0, 36.0, -16.0)), ((-326.0, -36.0, -54.0), (-298.0, -30.0, -16.0)),   # cheeks
           ((-304.0, -36.0, -54.0), (-298.0, 36.0, -36.0)),                                                    # cross plate
           ((-309.0, -28.0, -54.0), (-304.0, 28.0, -40.0))]                                                    # hard stop
CLEAR_MIN = 10.0             # body to ground in drive mode (DEFAULT)


def configure(rw, y_in):
    """set the wheel's radius and inner face, and what follows from them (C)"""
    global RW, YW_IN, YW, YA, XF, XR, LEG
    RW, YW_IN = float(rw), float(y_in)
    YW = YW_IN + WW / 2
    YA = YW_IN - 20.0                       # the cage's tie node on the axle, inboard of the spur gear (C)
    XF = XW + RW + 15.0                     # the lower band stops 15 clear of the tyre ahead of and behind the wheel (C, DEFAULT)
    XR = XW - RW - 15.0
    LEG = ZS - (ZW - RW) - R_O              # leg length so the flat stop sets the props level on three wheels (C)


# ------------------------------------------------------------------ primitives
def cyl(p0, p1, r):
    return dict(k="cyl", p0=np.asarray(p0, float), p1=np.asarray(p1, float), r=float(r))


def box(lo, hi):
    return dict(k="box", lo=np.asarray(lo, float), hi=np.asarray(hi, float))


def ball(c, r=NODE_R):
    return dict(k="ball", c=np.asarray(c, float), r=float(r))


def hull(pts):
    return dict(k="hull", pts=np.asarray(pts, float))


def cage():
    """nodes and tubes of the band (two rings and zig-zag diagonals), cut either side of each wheel (Spark 1:10: just the wheel
    there) and tied to the axle at a printed clamp node inboard of the wheel; perfect mirror in y"""
    up, lo = {}, {}
    for s in (1, -1):
        up.update({("fc", s): (XC, s * CK), ("sc", s): (CK, s * YC),
                   ("sr", s): (XR, s * YC), ("rc", s): (-CK, s * YC), ("rk", s): (-XC, s * CK)})
        mid = (310.0, 310.0)                    # out past the chamfer, so the lower chords round the corner clear the discs
        lo.update({("f", s): (XC, s * (CK / 2)), ("cf", s): (mid[0], s * mid[1]), ("lf", s): (XF, s * YC),
                   ("lr", s): (XR, s * YC), ("l3", s): (-(CK - XR) / 2, s * YC), ("cr", s): (-mid[0], s * mid[1]),
                   ("r", s): (-XC, s * (CK / 2))})
    up[("r0", 0)] = (-XC, 0.0)
    P = {("u",) + k: np.array([v[0], v[1], Z_U]) for k, v in up.items()}
    P.update({("l",) + k: np.array([v[0], v[1], z_low(v[0])]) for k, v in lo.items()})
    E = []
    for s in (1, -1):
        P[("ax", s)] = np.array([XW, s * YA, ZW])                     # clamp node on the axle (C)
        for ring, names in (("u", [("fc", s), ("sc", s)]), ("u", [("sr", s), ("rc", s), ("rk", s)]),
                            ("l", [("f", s), ("cf", s), ("lf", s)]), ("l", [("lr", s), ("l3", s), ("cr", s), ("r", s)])):
            E += [((ring,) + a, (ring,) + b) for a, b in zip(names, names[1:])]
        E.append((("u", "rk", s), ("u", "r0", 0)))
        diag = {("f", s): [("fc", s)], ("cf", s): [("fc", s), ("sc", s)], ("lf", s): [("sc", s)],
                ("lr", s): [("sr", s)], ("l3", s): [("sr", s), ("rc", s)], ("cr", s): [("rc", s), ("rk", s)],
                ("r", s): [("rk", s), ("r0", 0)]}
        E += [(("l",) + a, ("u",) + b) for a, bs in diag.items() for b in bs]
        # the band's two open ends tie to the axle's clamp node: front and rear, upper and lower (C). The upper front tie runs
        # to the chamfer corner: a band node on the side near x 179.5 would sit inside the front prop's inflow + margin
        E += [(("ax", s), ("u", "sc", s)), (("ax", s), ("l", "lf", s)), (("ax", s), ("u", "sr", s)), (("ax", s), ("l", "lr", s))]
    E.append((("u", "fc", 1), ("u", "fc", -1)))          # over the FS3
    E.append((("l", "f", 1), ("l", "f", -1)))            # under the FS3
    E.append((("l", "r", 1), ("l", "r", -1)))
    return P, E


def axle_prims():
    """the through-axle: one 16 x 14 carbon tube from wheel to wheel through the core, its ends 5 inside the wheels' faces (C)"""
    return [cyl((XW, -(YW_IN + WW - 5.0), ZW), (XW, YW_IN + WW - 5.0, ZW), AX_R)]


def drive_prims(s):
    """one side's drive, basic shapes (C): the gearmotor under the axle, its pinion, the 30 T gear on the wheel's inner face,
    the wheel's bearing hub on the axle, and a printed clamp from the axle to the motor's face plate. Mirror for s = -1"""
    y_g0, y_g1 = YW_IN - 2.0 - GEAR_T, YW_IN - 2.0            # gear face, 2 off the tyre
    y_face = y_g0 - (MOT_SH - GEAR_T - 1.0)                     # motor face plate: the 12.5 shaft reaches through the pinion
    P = [cyl((XM, s * (y_face - MOT_L), ZM), (XM, s * y_face, ZM), MOT_R),                   # gearmotor body (P)
         cyl((XM, s * y_face, ZM), (XM, s * y_g1, ZM), 2.0),                                  # its 4 mm shaft
         cyl((XM, s * y_g0, ZM), (XM, s * y_g1, ZM), PIN_R + 1.5),                          # pinion (tip circle)
         cyl((XW, s * y_g0, ZW), (XW, s * y_g1, ZW), GEAR_R + 1.5),                          # wheel gear (tip circle)
         cyl((XW, s * (y_g1 - 0.5), ZW), (XW, s * (YW_IN + WW - 5.0), ZW), 16.0),            # bearing hub in the wheel
         box((XM - 13.0, s * (y_face - 12.0), ZM), (XW + 4.0, s * (y_face - 2.0), ZW))]       # clamp, axle to motor
    if s < 0:
        P[-1] = box((XM - 13.0, -(y_face - 2.0), ZM), (XW + 4.0, -(y_face - 12.0), ZW))
    return P


def bodies(phi=0.0, mount="through"):
    """every body as primitives, in the flight frame (the stand at leg angle phi, rad, swung rearward). role: what the wash check
    lets through (arm, motor) or not, and what the cage-first check counts as a guard"""
    B = {}
    P, E = cage()
    B["cage"] = dict(role="cage", prims=[cyl(P[a], P[b], TR) for a, b in E] + [ball(p) for p in P.values()])
    B["core housing"] = dict(role="core", prims=[box(*HOUSING)])
    B["electronics"] = dict(role="core", prims=[box(*ELEC)])
    fr = [box(*HUB),
          cyl((HUB[1][0], 0, -12), (FS3[0][0] + 3, 0, -12), TR),                 # to the FS3's back, over the axle
          cyl((HUB[1][0], 0, -50), (XC, 0, Z_LO), TR),                           # to the cage's front lower tube
          cyl((-50, 0, 14), (-XC, 0, Z_U), TR),                                  # to the cage's tail node
          cyl((-50, 0, -48), (-301.0, 0, -48), TR)]                              # to the stand's bracket
    B["frame"] = dict(role="frame", prims=fr)
    B["axle"] = dict(role="axle", prims=axle_prims())
    for i, (mx, my) in enumerate(PROPS):
        B[f"arm {i + 1}"] = dict(role="arm", prims=[cyl((0, 0, -47), (mx, my, -47), TR)])
        B[f"motor {i + 1}"] = dict(role="motor", prims=[cyl((mx, my, -37), (mx, my, -11), 14.0), cyl((mx, my, -50), (mx, my, -37), 18.0)])
    B["FS3 lidar"] = dict(role="sensor", prims=[box(*FS3)])
    B["battery"] = dict(role="pack", prims=[box((0, -BATT_W / 2, BATT_Z[0]), (BATT_L, BATT_W / 2, BATT_Z[1]))])   # x set by balance()
    for s, side in ((1, "left"), (-1, "right")):
        B[f"wheel {side}"] = dict(role="wheel", prims=[cyl((XW, s * YW_IN, ZW), (XW, s * (YW_IN + WW), ZW), RW)])
        B[f"wheel drive {side}"] = dict(role="drive", prims=drive_prims(s))
    piv = np.array([XS, 0.0, ZS])
    dn = np.array([-math.sin(phi), 0.0, -math.cos(phi)])
    foot = piv + LEG * dn
    lever = piv - LEVER * dn + [0, LEG_Y, 0]
    B["stand servo"] = dict(role="standgear", prims=[box(*b) for b in SERVO] + [cyl(HORN - [0, 3, 0], HORN + [0, 3, 0], 6.0)])
    B["stand bracket"] = dict(role="standgear", prims=[box(*b) for b in BRACKET]
                              + [cyl(piv + [0, -38, 0], piv + [0, 38, 0], 3.0)]                               # pivot shaft
                              + [cyl(piv + [0, s * 30, 0], piv + [0, s * 37, 0], 8.0) for s in (1, -1)]       # bearings
                              + [cyl(piv + [0, s * 25.5, 0], piv + [0, s * 29.8, 0], 8.0) for s in (1, -1)])  # torsion springs
    B["stand link"] = dict(role="standgear", prims=[cyl(lever, HORN, 2.0), ball(lever, 3.5), ball(HORN, 3.5)])
    B["stand legs"] = dict(role="stand", prims=[cyl(piv + s * np.array([0, LEG_Y, 0]), foot + [0, s * LEG_Y, 0], TR) for s in (1, -1)]
                           + [cyl(piv + [0, LEG_Y, 0], lever, TR)]
                           + [cyl(foot + [0, -LEG_Y - TR, 0], foot + [0, LEG_Y + TR, 0], 3.0)])
    B["omni wheel"] = dict(role="stand", prims=omni_prims(foot))
    return B


def omni_prims(c):
    """the omni wheel at centre c, axle along y: a hub and eight rollers round the rim, each on a tangent axis (C, basic)"""
    P = [cyl(c + [0, -W_O / 2 + 2, 0], c + [0, W_O / 2 - 2, 0], 13.0)]
    for k in range(8):
        a = 2 * math.pi * k / 8
        rad = np.array([math.cos(a), 0.0, math.sin(a)]); tan = np.array([-math.sin(a), 0.0, math.cos(a)])
        m = c + 16.0 * rad
        P.append(cyl(m - 5.0 * tan, m + 5.0 * tan, 4.0))
    return P


# ------------------------------------------------------------------ geometry helpers
def samples(q, step=4.0):
    """points on a primitive's surface (C)"""
    if q["k"] == "ball":
        n = 80; i = np.arange(n) + 0.5; ph = np.arccos(1 - 2 * i / n); th = math.pi * (1 + 5 ** 0.5) * i
        return q["c"] + q["r"] * np.c_[np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)]
    if q["k"] == "hull":
        m = trimesh.convex.convex_hull(q["pts"])
        pts, _ = trimesh.sample.sample_surface_even(m, max(400, int(m.area / step ** 2)), seed=1)
        return np.vstack([pts, q["pts"]])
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
    if q["k"] == "hull":
        return trimesh.convex.convex_hull(q["pts"])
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


def tube_props(od, idia):
    """area mm2, second moment mm4, g per mm of a carbon tube (1.55 g/cc, C)"""
    a = math.pi / 4 * (od ** 2 - idia ** 2)
    return a, math.pi / 64 * (od ** 4 - idia ** 4), a * 1.55e-3


# ------------------------------------------------------------------ mass and balance
def wheel_g():
    return 90.0 * (RW / 100.0) ** 2        # foaming TPU, scaled by area from the first pass's 90 g for 200 x 36 (E)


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
    sh = prim_mesh(B["core housing"]["prims"][0])
    M += [("electronics (FC, 4-in-1 ESC, Pi 5, GMSL HAT, buck, UBEC, RX, wiring)", 266.5, (ELEC_X, 0, -22.0), "C/E (core_b's list)"),
          ("core housing (printed PETG box, 2.0 walls)", float(sh.area) * SHELL_T * PETG, tuple(sh.center_mass), "C/E (area x 2.0)"),
          ("FS3 lidar", 160.0, tuple((FS3[0][k] + FS3[1][k]) / 2 for k in range(3)), "P (spec, at most 160)"),
          ("FS3 mount", 30.0, (FS3[0][0], 0, -25.0), "E"),
          ("battery (Zeee 4S 5200)", BATT_G, (xb, 0, sum(BATT_Z) / 2), "C"),
          ("frame tubes", LIN * tube_len(B["frame"]["prims"]), tuple(tube_cg(B["frame"]["prims"])), "C")]
    cp = B["cage"]["prims"]
    M += [("cage tubes", LIN * tube_len(cp), tuple(tube_cg(cp)), "C"),
          ("cage nodes", 8.0 * sum(q["k"] == "ball" for q in cp), tuple(np.mean([q["c"] for q in cp if q["k"] == "ball"], 0)), "E (8 g a node)")]
    ax = B["axle"]["prims"][0]
    M += [("axle (16 x 14 carbon tube)", tube_props(16, 14)[2] * float(np.linalg.norm(ax["p1"] - ax["p0"])), (XW, 0, ZW), "C"),
          ("axle clamp in the core", 20.0, (XW, 0, ZW), "E")]
    for s, side in ((1, "left"), (-1, "right")):
        M += [(f"wheel {side} (foaming TPU)", wheel_g(), (XW, s * YW, ZW), "E (area-scaled)"),
              (f"wheel motor {side} (Pololu 25D 34:1 HP 12 V, encoder)", MOT_G, (XM, s * (YW_IN - 13.5 - MOT_L / 2), ZM), "P (95 to 110)"),
              (f"wheel gears, bearing hub and motor clamp {side}", 35.0, (XW - 2, s * (YW_IN - 5), ZW - 8), "E")]
    M += [("stand servo, horn and mount", 50.0, (-286.0, 0, -14.0), "E"),
          ("stand bracket, shaft, two bearings, springs, stop", 40.0, (-310.0, 0, -36.0), "E"),
          ("stand slotted link", 4.0, (-299.0, LEG_Y, -7.0), "E"),
          ("stand legs and pins", LIN * tube_len(B["stand legs"]["prims"]) + 8.0, (XS, 0, ZS - LEG / 2), "C/E"),
          ("omni wheel (hub and eight rollers)", 25.0, (XS, 0, ZS - LEG), "E")]
    return M


def balance(B):
    """the battery's x that puts the CG on the thrust axis (C/E)"""
    M = masses(B, 0.0)
    mx = sum(g * c[0] for _, g, c, _ in M)
    return -mx / BATT_G


def cg_of(M):
    m = sum(g for _, g, _, _ in M)
    return np.array([sum(g * c[k] for _, g, c, _ in M) / m for k in range(3)])


def build(mount="through"):
    """bodies at the flat stop with the battery placed by the balance (C)"""
    B = bodies(0.0, mount)
    xb = balance(B)
    B["battery"] = dict(role="pack", prims=[box((xb - BATT_L / 2, -BATT_W / 2, BATT_Z[0]), (xb + BATT_L / 2, BATT_W / 2, BATT_Z[1]))])
    return B, xb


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
    fixed = np.vstack([body_pts(b) for n, b in B0.items() if n not in ("wheel left", "wheel right", "stand legs", "omni wheel",
                                                                          "stand link")])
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
                         leg_to_cage_mm=round(leg_c, 1), omni_to_cage_mm=round(omni_c, 1), stable=bool(stable),
                         cg_ahead_of_omni_mm=round(float(w[0, 0] - w[2, 0]), 1), cg_behind_axle_mm=round(float(w[1, 0] - w[0, 0]), 1)))
    ok = [r for r in rows if r["body_clear_mm"] >= CLEAR_MIN and r["leg_to_cage_mm"] >= 3 and r["omni_to_cage_mm"] >= 3 and r["stable"]]
    best = max(ok, key=lambda r: r["pitch_deg"])
    return rows, best


# ------------------------------------------------------------------ checks
def fib_dirs(n=600):
    i = np.arange(n) + 0.5; ph = np.arccos(1 - 2 * i / n); th = math.pi * (1 + 5 ** 0.5) * i
    return np.c_[np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)]


GUARD_ROLES = ("cage", "wheel", "stand")


def cage_first(B):
    """cage first, with the wheel as the guard on its side (Spark 1:10): for 600 directions, a flat obstacle coming from that
    direction meets a guard (cage, wheel, the stand's legs and omni wheel) at least 3 mm (DEFAULT) before a prop, prop motor,
    the core, the battery, the wheel drive or the axle. The FS3 is a field sensor guarded only from behind (directions with a
    forward part are its view side), so it is left out there (C)"""
    pts = {n: body_pts(b) for n, b in B.items() if b["role"] not in ("arm", "frame")}
    for i, (cx, cy) in enumerate(PROPS):
        a = np.linspace(0, 2 * math.pi, 96, endpoint=False)
        pts[f"prop {i + 1}"] = np.vstack([np.c_[cx + R * np.cos(a), cy + R * np.sin(a), np.full_like(a, z)] for z in Z_PROP])
    role = {n: (B[n]["role"] if n in B else "prop") for n in pts}
    worst, fails = None, []
    for d in fib_dirs():
        sup = {n: float((p @ d).max()) for n, p in pts.items()}
        g = max(v for n, v in sup.items() if role[n] in GUARD_ROLES)
        prot = [(v, n) for n, v in sup.items() if role[n] not in GUARD_ROLES and not (role[n] == "sensor" and d[0] > 0.0)]
        v, n = max(prot)
        m = g - v
        if worst is None or m < worst[0]:
            worst = (m, n, [round(float(x), 3) for x in d])
        if m < 3.0:
            fails.append(dict(dir=[round(float(x), 3) for x in d], body=n, margin_mm=round(m, 1)))
    return dict(directions=600, failing=len(fails), worst_margin_mm=round(worst[0], 1), worst_body=worst[1], worst_dir=worst[2],
                fails=fails[:12], rule="a guard 3 mm (DEFAULT) ahead of everything else, the FS3 excepted on its view side", tag="C")


def checks(B, xb, sw_best):
    out = {}
    M = masses(B, xb); cg = cg_of(M); m = sum(g for _, g, _, _ in M)
    out["mass_g"] = dict(value=round(m, 1), tag="C/E")
    out["cg_mm"] = dict(value=[round(float(v), 2) for v in cg], off_thrust_axis=round(float(math.hypot(cg[0], cg[1])), 2),
                        tag="C/E", rule="3 mm (DEFAULT)", note="battery x set by the balance")
    inside, near = [], {}
    phis = {"flat": 0.0, "drive": math.radians(sw_best["leg_deg"])}
    for tag, phi in phis.items():
        Bp = bodies(phi); Bp["battery"] = B["battery"]
        for n, b in Bp.items():
            if tag == "drive" and n not in ("stand legs", "omni wheel", "stand link"):
                continue
            c = wash_clear(body_pts(b))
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
    assert not short, short
    # the wheel set: wheel, axle and drive against the wash, in plan (the plan keep-out at the prop plane) and in section (3D)
    Pd = np.vstack([body_pts(B["wheel drive left"]), body_pts(B["axle"])])
    out["wheel_set_wash_mm"] = dict(wheel=near["wheel left"], drive=near["wheel drive left"], axle=near["axle"],
                                    axle_front_edge_behind_front_disc_mm=round(A - R - (XW + AX_R), 1),
                                    motor_front_edge_behind_front_disc_mm=round(A - R - (XM + MOT_R), 1),
                                    plan_only_drive_and_axle=round(float((plan_in(Pd)[1] - R).min()), 1), tag="C/E")
    out["cage_first"] = cage_first(B)
    allp = np.vstack([body_pts(b) for n, b in B.items() if n != "FS3 lidar"])
    bat = B["battery"]["prims"][0]
    out["battery_gaps_mm"] = dict(to_stand_bracket=round(float(bat["lo"][0] - BRACKET[2][1][0]), 1),
                                  to_housing=round(float(HOUSING[0][0] - bat["hi"][0]), 1), tag="C")
    out["battery_gaps_mm"]["to_stand_servo"] = round(float(bat["lo"][0] - SERVO[0][1][0]), 1)
    assert min(out["battery_gaps_mm"]["to_stand_servo"], out["battery_gaps_mm"]["to_housing"]) >= 3.0, out["battery_gaps_mm"]
    out["stand_load_path"] = ("landing on the flat stop: omni wheel, legs (vertical, so no turning moment), 6 mm pivot shaft, two "
                              "bearings, printed bracket, frame spar into the core; a forward rock goes into the hard stop, a "
                              "rearward one into the torsion springs; the servo's slotted link carries nothing then")
    out["fs3"] = dict(optical_centre=[X_OPT, 0.0, -25.0], drone_ahead_of_view_plane_mm=round(float(allp[:, 0].max() - X_OPT), 1),
                      tag="C", note="negative: the whole drone is behind the 180 deg view plane")
    assert out["fs3"]["drone_ahead_of_view_plane_mm"] < 0
    sh = prim_mesh(box(*HOUSING))
    corners = np.array([[x, y, z] for x in (ELEC[0][0], ELEC[1][0]) for y in (ELEC[0][1], ELEC[1][1]) for z in (ELEC[0][2], ELEC[1][2])])
    out["housing_holds_electronics"] = bool(sh.contains(corners).all())
    assert out["housing_holds_electronics"]
    out["axle_clears_electronics_mm"] = round(ELEC[0][0] - (XW + AX_R), 1)
    out["protrusion_mm"] = dict(over_frame_top=round(ZW + RW - Z_TOP, 1), under_frame_bottom=round(Z_BOT - (ZW - RW), 1), tag="C")
    v = MOT_RPM / RATIO / 60.0 * math.pi * 2 * RW / 1000.0
    tq = m / 1000 * 9.81 * math.sin(math.radians(20)) * RW / 1000 / 2
    out["drive"] = dict(wheel_rpm_no_load=round(MOT_RPM / RATIO, 1), speed_no_load_m_s=round(v, 2), wheel_torque_20deg_N_m=round(tq, 2),
                        gearbox_torque_20deg_N_m=round(tq / RATIO, 2), gearbox_continuous_limit_N_m=MOT_CONT,
                        tag="C from P (Pololu 4844) and E (mass)")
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


# ------------------------------------------------------------------ wheel size
def min_inner_face(rw):
    """the wheel's inner face nearest the centre line (1 mm steps from 320) where the wheel, its gear and its hub stay the
    margin outside every wash at the axle's spot (C/E)"""
    for y in np.arange(320.0, 460.0, 1.0):
        configure(rw, y)
        P = np.vstack([samples(q, 3.0) for q in [cyl((XW, YW_IN, ZW), (XW, YW_IN + WW, ZW), RW)] + drive_prims(1)])
        if wash_clear(P).min() >= WASH_MARGIN:
            return float(y)
    return None


def size_scan():
    """wheel diameter 200 to 280: the inner face the wash allows at the axle's spot, the drive tilt, protrusion, span, mass;
    the pick (DEFAULT) is the smallest bigger than the first pass's 200 (Spark 1:09: bigger) that stands PROTRUDE_MIN proud top
    and bottom and keeps the TILT_MIN nose-up range (C/E)"""
    rows = []
    for dia in range(200, 290, 10):
        y_in = min_inner_face(dia / 2)
        configure(dia / 2, y_in)
        B, xb = build()
        _, best = sweep(B, xb)
        M = masses(B, xb)
        rows.append(dict(wheel_D=dia, inner_face_y=y_in, nose_up_max_deg=best["pitch_deg"], servo_deg=best["leg_deg"],
                         over_top_mm=round(ZW + RW - Z_TOP, 1), under_bottom_mm=round(Z_BOT - (ZW - RW), 1),
                         span_y_mm=round(2 * (y_in + WW), 1), mass_g=round(sum(g for _, g, _, _ in M), 1),
                         battery_x=round(xb, 1)))
        print("  size", rows[-1], flush=True)
    ok = [r for r in rows if r["wheel_D"] > 200 and min(r["over_top_mm"], r["under_bottom_mm"]) >= PROTRUDE_MIN
          and r["nose_up_max_deg"] >= TILT_MIN]
    pick = min(ok, key=lambda r: r["wheel_D"])
    # what a bigger wheel costs at the inner face the pick uses: how far back its axle would have to go instead (C/E)
    back = []
    for dia in range(pick["wheel_D"] + 20, 290, 20):
        configure(dia / 2, pick["inner_face_y"])
        P = samples(cyl((XW, YW_IN, ZW), (XW, YW_IN + WW, ZW), RW), 3.0)
        need = None
        for dx in np.arange(0.0, 120.0, 0.5):
            if wash_clear(P - [dx, 0, 0]).min() >= WASH_MARGIN:
                need = float(dx); break
        back.append(dict(wheel_D=dia, axle_back_mm=need, or_inner_face_y=min_inner_face(dia / 2)))
    return rows, pick, back


# ------------------------------------------------------------------ mount candidates
def mount_candidates():
    """the serious ways to carry the wheel at the spot Spark picked, on the drawn shapes (C) with beam estimates (E): wash of the
    mount itself, its mass, the wheel's sag under 15 N (about half the drone on one wheel, E), the root stress, the parts, and
    where the load goes"""
    P_W = 15.0
    L = YW - 35.0                                       # the housing's side to the wheel's mid plane
    a16, i16, g16 = tube_props(16, 14)
    a6, i6, g6 = tube_props(6, 4)
    Pc, _ = cage()
    yb = YW_IN + WW / 2
    cands = {}
    # A: one through-axle across the core (pick)
    cands["through-axle"] = dict(
        label="Through-axle", prims=axle_prims(), parts=1, joints="one clamp in the core",
        mass_g=g16 * 2 * (YW_IN + WW - 2) + 20.0, sag_mm=P_W * L ** 3 / (3 * E_CF * i16), stress_mpa=P_W * L * 8 / i16,
        load="wheel to axle to core", note="one straight tube, both wheels' moments meet in the tube itself")
    # B: two stub axles, each clamped in the housing's side
    cands["stub axles"] = dict(
        label="Stub axles", prims=[cyl((XW, s * 50.0, ZW), (XW, s * (YW_IN + WW - 2), ZW), AX_R) for s in (1, -1)]
        + [box((XW - 20, s * 30.0 if s > 0 else -60.0, ZW - 16), (XW + 6, 60.0 if s > 0 else -30.0, ZW + 16)) for s in (1, -1)],
        parts=4, joints="two moment clamps in the housing", mass_g=2 * g16 * (YW_IN + WW - 52) + 2 * 30.0,
        sag_mm=P_W * L ** 3 / (3 * E_CF * i16), stress_mpa=P_W * L * 8 / i16, load="wheel to stub to a clamp in the housing",
        note="same tube, but each root clamp carries the full wheel moment into the printed housing")
    # C: a fork off the cage band: two plates either side of the tyre, joined over its top, hung from the band beside the wheel
    fork = []
    for s in (1, -1):
        yi, yo = s * (YW_IN - 10), s * (YW_IN + WW + 8)
        lo_y, hi_y = sorted((yi, yi + s * 4)); lo_o, hi_o = sorted((yo, yo - s * 4))
        fork += [box((XW - 20, lo_y, ZW - 10), (XW + 20, hi_y, ZW + RW + 14)), box((XW - 20, lo_o, ZW - 10), (XW + 20, hi_o, ZW + RW + 14)),
                 box((XW - 20, min(yi, yo), ZW + RW + 8), (XW + 20, max(yi, yo), ZW + RW + 14)),
                 cyl((XW - 90, s * YC, Z_U), (XW + 90, s * YC, Z_U), TR), cyl((XW - 90, s * YC, Z_LO), (XW + 90, s * YC, Z_LO), TR)]
    cands["fork off the band"] = dict(
        label="Fork off cage", prims=fork, parts=6, joints="band nodes beside the wheel, fork pivot",
        mass_g=2 * (2 * 40 * 4 * (RW + 24) * PETG * 1.0 + 40 * 6 * (WW + 18) * PETG) + 4 * 180 * LIN + 4 * 8.0,
        sag_mm=None, stress_mpa=None, load="wheel to fork to band to cage diagonals to core",
        note="loads the cage's nodes; needs the band beside the wheel; the bridge over the tyre sits in the inflow")
    # D: an A-frame of two 6 mm tubes from the housing's top and bottom edge to a hub carrier
    hub = np.array([XW, YA, ZW])
    af = []
    for s in (1, -1):
        h = hub * [1, s, 1]
        af += [cyl((XW, s * 40.0, 20.0), h, TR), cyl((XW, s * 40.0, -64.0), h, TR), cyl(h, (XW, s * (YW_IN + WW - 2), ZW), AX_R)]
    lm = math.hypot(YA - 40.0, 42.0); hh = 84.0
    cands["A-frame"] = dict(
        label="A-frame", prims=af, parts=6, joints="four root sockets, two hub carriers",
        mass_g=2 * (2 * lm * g6 + g16 * (YW_IN + WW - 2 - YA) + 15.0),
        sag_mm=2 * P_W * lm ** 3 / (hh ** 2 * E_CF * a6), stress_mpa=P_W * lm / hh / a6, load="wheel to two struts to core",
        note="stiffest in the vertical plane, but fore-aft (drive and braking) loads bend the struts sideways: needs a third strut")
    rows = []
    for k, c in cands.items():
        Pm = np.vstack([samples(q, 3.0) for q in c["prims"]])
        c["wash_mm"] = round(float(wash_clear(Pm).min()), 1)
        c["clears"] = c["wash_mm"] >= WASH_MARGIN
        rows.append(dict(name=k, wash_mm=c["wash_mm"], clears_wash=c["clears"], mass_g=round(c["mass_g"], 1),
                         sag_mm=None if c["sag_mm"] is None else round(c["sag_mm"], 2),
                         root_stress_mpa=None if c["stress_mpa"] is None else round(c["stress_mpa"], 1), parts=c["parts"],
                         joints=c["joints"], load=c["load"], note=c["note"], tag="C wash on shapes, E mass, sag, stress"))
    pick = "through-axle"
    return rows, pick, cands


# ------------------------------------------------------------------ meshes, solid check
SHOWN = {  # mesh file: (body or bodies, viewer group, colour, material, printed, note)
    "cage": (["cage"], "cage", "#2b2b2b", "carbon", False, "6 mm carbon tubes on printed nodes: a band round the props, open where the wheels are."),
    "frame": (["frame"], "carbon", "#3a3a40", "carbon", False, "Carbon spines from the core to the lidar, the stand and the cage."),
    "core_housing": (["core housing"], "electronics", "#4a5868", "petg", True, "Core housing round the hub and the electronics."),
    "electronics": (["electronics"], "electronics", "#2b5d8a", "", False, "Electronics: FC, ESC, Pi 5, GMSL HAT."),
    "fs3": (["FS3 lidar"], "sensors", "#e06a50", "", False, "FS3 lidar in front, the whole drone behind its view."),
    "battery": (["battery"], "pack", "#e0a040", "", False, "Battery near the rear, placed so the CG sits on the thrust axis."),
    "motor": (["motor 1"], "pods", "#555560", "", False, "Prop motor on its mount."),
    "arm": (["arm 1"], "pods", "#2b2b2b", "carbon", False, "Arm: the only thing under a prop."),
    "axle": (["axle"], "carbon", "#1e1e22", "carbon", False, "Through-axle, carbon tube across the core."),
    "wheel": (["wheel left"], "cage", "#5fae6e", "tpu", True, "Drive wheel and guard on its side."),
    "wheel_drive_left": (["wheel drive left"], "pods", "#c8c8d0", "petg", True, "Gearmotor, spur gears and bearing hub."),
    "wheel_drive_right": (["wheel drive right"], "pods", "#c8c8d0", "petg", True, "Gearmotor, spur gears and bearing hub."),
    "stand_servo": (["stand servo"], "pods", "#7a7a90", "", False, "Tilt stand servo: sets the angle only."),
    "stand_bracket": (["stand bracket"], "pods", "#c8c8d0", "petg", True, "Stand pivot: shaft, bearings, springs and hard stop."),
    "stand_link": (["stand link"], "pods", "#8a8a96", "", False, "Slotted link from the servo to the stand's lever."),
    "stand_legs": (["stand legs"], "pods", "#2b2b2b", "carbon", False, "Tilt stand legs at the flat stop."),
    "omni": (["omni wheel"], "pods", "#b060c0", "", False, "Omni wheel: rollers round the rim."),
    "prop_disc": (None, "props", "#9cc0ea", "", False, "Prop disc."),
}


def centred(m, c):
    m = m.copy(); m.apply_translation(-np.asarray(c, float)); return m


def write_meshes(B):
    """one closed body per file; repeated parts are written once and posed (C)"""
    os.makedirs(MESH, exist_ok=True)
    for old in ("wheel_stop.stl",):
        fp = os.path.join(MESH, old)
        if os.path.exists(fp): os.remove(fp)
    out = {}
    for key, (names, *_rest) in SHOWN.items():
        if key == "prop_disc":
            m = trimesh.creation.cylinder(radius=R, segment=[[0, 0, Z_PROP[0]], [0, 0, Z_PROP[1]]], sections=64)
        else:
            m = body_mesh(B[names[0]])
            if key == "motor": m = centred(m, (A, A, 0))
            elif key == "arm": m = centred(m, (0, 0, 0))
            elif key == "wheel": m = centred(m, (XW, YW, ZW))
        assert m.is_watertight and m.is_volume, key
        fn = os.path.join(MESH, key + ".stl")
        m.export(fn)
        out[key] = fn
    return out


def pitch_for_mesh(m):
    """the solid check's voxel pitch: 0.25, 0.3 or 0.33 where the grid stays under 60 M cells. Between about 0.35 and 0.9 the
    check's 0.9 erosion reads the faceted edges of a box or a cylinder as a thin wall (an artifact, C), so the big tube parts
    (the cage, the frame and the axle) go coarse instead, near 20 M cells, at most 1.5 (a 6 mm tube is still four cells
    across); at 0.9 and above the erosion test is vacuous, so those are checked for closed, one body and volume only"""
    v = float(np.prod(m.extents + 2.0))
    for pt in (0.25, 0.3, 0.33):
        if v / pt ** 3 <= 60e6:
            return pt
    return round(min(1.5, max(1.0, (v / 20e6) ** (1 / 3))), 2)


def solid_checks(files):
    res = {}
    for key, fn in files.items():
        m = trimesh.load(fn, force="mesh")
        pt = pitch_for_mesh(m)
        r = subprocess.run(["nice", "-n", "10", sys.executable, os.path.join(REPO, "nox", "solid_check.py"), fn, "--pitch", str(pt)],
                           capture_output=True, text=True, timeout=1500)
        line = (r.stdout.strip().splitlines() or [""])[-1]
        res[key] = dict(passed=(r.returncode == 0 and " PASS " in line + " "), pitch=pt, out=line[len(fn):][:200].strip(),
                        watertight=bool(m.is_watertight), faces=int(len(m.faces)))
        print(f"  solid check {key}: {'PASS' if res[key]['passed'] else 'FAIL'} (pitch {pt})", flush=True)
    return res


# ------------------------------------------------------------------ pictures (visuals only: short labels, no numbers)
COL = dict(cage=(50, 50, 56), frame=(70, 70, 78), shell=(88, 104, 124), electronics=(60, 120, 190), fs3=(225, 105, 80),
           battery=(236, 172, 72), motor=(95, 95, 105), arm=(50, 50, 56), wheel=(95, 175, 110), drive=(200, 200, 208),
           axle=(30, 30, 34), servo=(122, 122, 144), legs=(50, 50, 56), omni=(176, 96, 192), prop=(156, 192, 234),
           mount=(230, 120, 40))


def colour(n):
    for k, c in (("cage", "cage"), ("frame", "frame"), ("housing", "shell"), ("electronics", "electronics"), ("FS3", "fs3"),
                 ("battery", "battery"), ("motor", "motor"), ("arm", "arm"), ("wheel drive", "drive"), ("wheel", "wheel"),
                 ("axle", "axle"), ("servo", "servo"), ("bracket", "drive"), ("link", "servo"), ("legs", "legs"), ("omni", "omni"), ("mount", "mount")):
        if n.startswith(k) or k in n:
            return COL[c]
    return (150, 150, 150)


def scene(B, phi=0.0, th=None, discs=True, skip=("electronics",)):
    Bp = bodies(phi); Bp["battery"] = B["battery"]
    items = [(body_mesh(b), colour(n)) for n, b in Bp.items() if n not in skip]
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


def keepout_poly_xz(y, xs=np.linspace(-420, 420, 841), zs=np.linspace(-170, 130, 301)):
    """mask of the x-z plane at a given y inside any prop's keep-out + margin (C/E)"""
    X, Z = np.meshgrid(xs, zs)
    d = np.min([np.hypot(X - cx, y - cy) for cx, cy in PROPS], 0)
    return X, Z, d < keep_out(Z) + WASH_MARGIN


def pictures(B, xb, best, cands):
    from PIL import Image, ImageDraw, ImageFont
    os.makedirs(PICS, exist_ok=True)
    f = ImageFont.truetype(R3.FONT, 17)
    out = {}
    # 1. flight pose, from the front left above
    size = (1400, 950)
    im, fr = R3.render(scene(B), size, az=58, el=26, labels=[
        ((X_OPT, 0, 5), "FS3 lidar", (-60, 90)), ((XW, YW + WW / 2, ZW - 60), "drive wheel", (-120, 110)),
        ((XM, YW_IN - 40, ZM), "wheel motor", (-260, 150)), ((XW, -YW_IN, ZW), "axle", (-200, -170)),
        ((-XC, 0, Z_U), "carbon cage", (120, -90)), ((60, 0, 12), "core", (-330, -200)),
        ((xb, 0, 6), "battery", (40, -160)), ((XS, 0, ZS), "tilt stand", (200, 20)), ((-A, A, 3), "prop", (180, 180))])
    R3.title(im, "Conquest: flight")
    out["flight"] = os.path.join(PICS, "flight.png"); im.save(out["flight"], optimize=True)
    # 2. plan view with the wash keep-outs: the disc, the keep-out at the prop plane and its widest reach at the wheel's top
    size = (1300, 1300)
    im, fr = R3.render(scene(B, discs=False), size, az=-90, el=89.9)
    ov = Image.new("RGBA", size, (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    ztop = ZW + RW
    for cx, cy in PROPS:
        c = proj([[cx, cy, 3.5]], -90, 89.9, fr, size)[0]
        for rr, fill, line in ((float(keep_out(ztop)) + WASH_MARGIN, (230, 90, 70, 22), (230, 90, 70, 120)),
                               (R + WASH_MARGIN, (230, 90, 70, 30), (230, 90, 70, 170)), (R, (90, 150, 230, 60), (90, 150, 230, 190))):
            r = rr * fr[0]
            d.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], fill=fill, outline=line, width=2)
    im = Image.alpha_composite(im.convert("RGBA"), ov).convert("RGB")
    d = ImageDraw.Draw(im)
    for p, t, (dx, dy) in (((XW, YW, 0), "wheel", (-30, -70)), ((XW, -YW, 0), "wheel", (-30, 50)), ((XW, 0, 0), "axle", (40, -120)),
                           ((X_OPT - 20, 0, 0), "lidar", (30, -10)), ((xb, 0, 0), "battery", (-40, 40)),
                           ((XS, 0, 0), "tilt stand", (-150, -10)), ((-A, A, 0), "prop", (-20, -10)),
                           ((A, A + R + 10, 0), "keep-out", (40, -60)), ((-200, YC, 0), "cage", (-20, -36))):
        q = proj([p], -90, 89.9, fr, size)[0]
        d.text((q[0] + dx, q[1] + dy), t, fill=(30, 30, 30), font=f)
    R3.title(im, "From above: wash keep-outs")
    out["plan"] = os.path.join(PICS, "plan.png"); im.save(out["plan"], optimize=True)
    # 3. section through the wheel's inner face: the props' keep-out (red) against the wheel, axle, gear and motor
    size = (1300, 560)
    X, Z, mask = keepout_poly_xz(YW_IN)
    xs, zs = X[0], Z[:, 0]
    s = min((size[0] - 80) / (xs[-1] - xs[0]), (size[1] - 90) / (zs[-1] - zs[0]))
    tx = lambda x: 40 + (x - xs[0]) * s
    tz = lambda z: size[1] - 30 - (z - zs[0]) * s
    im = Image.new("RGB", size, (255, 255, 255)); d = ImageDraw.Draw(im, "RGBA")
    for j in range(len(zs) - 1):
        row = mask[j]
        for i in np.flatnonzero(row):
            d.rectangle([tx(xs[i]), tz(zs[j + 1]), tx(xs[i]) + s + 1, tz(zs[j])], fill=(230, 90, 70, 70))
    for cx, _ in PROPS[:2]:
        d.rectangle([tx(cx - R), tz(Z_PROP[1]), tx(cx + R), tz(Z_PROP[0])], fill=(90, 150, 230, 200))
    d.ellipse([tx(XW - RW), tz(ZW + RW), tx(XW + RW), tz(ZW - RW)], outline=(60, 150, 80), width=6, fill=(95, 175, 110, 60))
    d.ellipse([tx(XW - GEAR_R), tz(ZW + GEAR_R), tx(XW + GEAR_R), tz(ZW - GEAR_R)], fill=(200, 200, 208, 255), outline=(90, 90, 90))
    d.ellipse([tx(XM - MOT_R), tz(ZM + MOT_R), tx(XM + MOT_R), tz(ZM - MOT_R)], fill=(95, 95, 105, 255))
    d.ellipse([tx(XW - AX_R), tz(ZW + AX_R), tx(XW + AX_R), tz(ZW - AX_R)], fill=(30, 30, 34, 255))
    for x, z, t in ((XW, ZW + RW + 6, "wheel"), (A, 70, "front prop wash"), (-A, 70, "rear prop wash"), (XM + 40, ZM - 30, "motor")):
        bb = d.textbbox((0, 0), t, font=f); d.text((tx(x) - (bb[2] - bb[0]) / 2, tz(z) - 22), t, fill=(30, 30, 30), font=f)
    R3.title(im, "Section beside the wheel: clear of the wash")
    out["section"] = os.path.join(PICS, "section.png"); im.save(out["section"], optimize=True)
    # 4. drive pose: takeoff (flat stop, props level) and drive (nose up), from the right side, nose right
    size = (1400, 600)
    th_d, phi_d = math.radians(best["pitch_deg"]), math.radians(best["leg_deg"])
    poses = ((0.0, 0.0, "Takeoff: level"), (th_d, phi_d, "Drive: nose up"))
    sets = [scene(B, phi, th) for th, phi, _ in poses]
    V = np.vstack([m.vertices for items in sets for m, _ in items])
    lo, hi = V.min(0), V.max(0)
    W, H = size
    s = 0.92 * min(W / (hi[0] - lo[0] + 80), (H - 90) / (hi[2] - lo[2] + 30))
    frame = (s, np.array([(lo[0] + hi[0]) / 2, (lo[2] + hi[2]) / 2 + 35 / s]))
    panels = []
    for (th, phi, ttl), items in zip(poses, sets):
        lab = []
        if th == 0.0:
            w = lambda p: to_world(np.array([p], float), 0.0)[0]
            lab = [(w((XW, -YW, ZW - 60)), "drive wheel", (60, 60)), (w((XS, 0, ZS - LEG)), "omni wheel", (-60, 40)),
                   (w((X_OPT, 0, -25)), "lidar", (40, -40)), (w((XS, 0, ZS)), "tilt stand", (-80, -60))]
        img, _ = R3.render(items, size, az=-90, el=0, frame=frame, labels=lab)
        d = ImageDraw.Draw(img)
        g = proj([[lo[0] - 40, 0, 0], [hi[0] + 40, 0, 0]], -90, 0, frame, size)
        d.line([tuple(g[0]), tuple(g[1])], fill=(110, 110, 110), width=3)
        R3.title(img, ttl)
        panels.append(img)
    im = Image.new("RGB", (size[0], size[1] * 2 + 10), (255, 255, 255))
    im.paste(panels[0], (0, 0)); im.paste(panels[1], (0, size[1] + 10))
    out["drive"] = os.path.join(PICS, "drive.png"); im.save(out["drive"], optimize=True)
    # 5. the mount candidates: the left front quarter with each mount in orange, one small picture each
    tiles = []
    base = {n: b for n, b in bodies(0.0).items() if n not in ("axle", "wheel drive left", "wheel drive right", "electronics")}
    base["battery"] = B["battery"]
    for k in ("through-axle", "stub axles", "fork off the band", "A-frame"):
        c = cands[k]
        items = [(body_mesh(b), colour(n)) for n, b in base.items()]
        items += [(body_mesh(dict(prims=[q])), COL["mount"]) for q in c["prims"]]
        for cx, cy in PROPS:
            items.append((trimesh.creation.cylinder(radius=R, segment=[[cx, cy, 1.0], [cx, cy, 3.0]], sections=48), COL["prop"]))
        img, _ = R3.render(items, (640, 480), az=20, el=22, center=None)
        mark = "clear" if c["clears"] else "in the wash"
        R3.title(img, c["label"] + ("  (pick)" if k == "through-axle" else ""), mark)
        tiles.append(img)
    im = Image.new("RGB", (1290, 970), (255, 255, 255))
    for i, t in enumerate(tiles):
        im.paste(t, ((i % 2) * 650, (i // 2) * 490))
    out["candidates"] = os.path.join(PICS, "candidates.png"); im.save(out["candidates"], optimize=True)
    return out


# ------------------------------------------------------------------ main
def main():
    scan, pick, back = size_scan()
    configure(pick["wheel_D"] / 2, pick["inner_face_y"])
    B, xb = build()
    rows, best = sweep(B, xb)
    chk = checks(B, xb, best)
    mc, mpick, cands = mount_candidates()
    sp = dict(flight=span(B), drive=span(B, math.radians(best["pitch_deg"]), math.radians(best["leg_deg"])))
    M = masses(B, xb)
    cg = cg_of(M)
    files = write_meshes(B)
    sc = solid_checks(files)
    pics = pictures(B, xb, best, cands)
    res = dict(
        title="Conquest wheel layout (5 Dec, rework after Spark 1:07 to 1:11 PM), basic shapes",
        params=dict(gap=GAP, prop_D=D, motors_at=A, wash_margin=WASH_MARGIN, cage_offset=D_C, cage_x=XC, cage_y=YC,
                    cage_upper_z=Z_U, cage_lower_z=Z_LO, frame_top_bottom_z=[Z_TOP, Z_BOT], wheel_D=2 * RW, wheel_width=WW,
                    wheel_axle=[XW, YW, ZW], wheel_inner_face_y=YW_IN, axle_tube="16 x 14 carbon", motor="Pololu 25D HP 12 V 34:1 encoder (4844)",
                    motor_axis=[XM, ZM], spur_ratio=RATIO, band_cut_x=[XR, XF], axle_tie_y=YA, fs3_optical_x=X_OPT,
                    battery_x=round(xb, 1), battery_z=list(BATT_Z), stand_pivot=[XS, 0, ZS], stand_leg=round(LEG, 1), omni_D=2 * R_O,
                    drive_clear_min=CLEAR_MIN),
        wheel_size=dict(scan=scan, pick=pick, bigger_wheel_cost=back, rule="smallest over 200 that stands 20 proud top and bottom and "
                        "keeps the 12.4 deg nose-up range, at the axle spot (DEFAULT)", tag="C/E"),
        mount=dict(candidates=mc, pick=mpick, why="clears the wash with the fewest parts: one straight tube, one clamp in the core"),
        checks=chk, span=sp,
        stand=dict(flat_stop=dict(leg_deg=0.0, pitch_deg=round(math.degrees(pitch_for(0.0)), 3) + 0.0, note="props level on the two wheels "
                                  "and the omni wheel; the leg is vertical, so the load goes into the pivot and its hard stop, not the servo"),
                   drive_max=best, nose_up_range_deg=[0.0, best["pitch_deg"]], servo_range_deg=[0.0, best["leg_deg"]],
                   weight_on_stand_flat_pct=round(100 * (XW - cg[0]) / (XW - XS), 1), tag="C"),
        masses=[dict(name=n, g=round(g, 1), cg=[round(float(v), 1) for v in c], tag=t) for n, g, c, t in M],
        meshes={k: rel(v) for k, v in files.items()}, solid_check=sc, pictures={k: rel(v) for k, v in pics.items()},
        sweep=rows[::5])
    os.makedirs(RES, exist_ok=True)
    json.dump(res, open(os.path.join(RES, "layout.json"), "w"), indent=1)
    print(json.dumps(dict(checks=chk, span=sp, stand=res["stand"], battery_x=round(xb, 1), wheel=pick, mount=mc, back=back), indent=1))
    print("solid check:", all(v["passed"] for v in sc.values()))


if __name__ == "__main__":
    main()
