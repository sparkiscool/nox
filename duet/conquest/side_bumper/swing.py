"""The Conquest side bumper on swing arms with wheels (Spark, 5 Dec call; replaces the eight-shock shell of bumper.py).

Spark: put wheels on the bumpers so floor driving gets suspension from the bumper travel; far fewer springs, joints and hinges
instead; hits come mainly from the sides and below; two shocks a side, the wheel's included. This file compares the serious
arm and hinge layouts on one shell (the left; the right is its mirror) and both prop gaps (30 or 105 mm tip to tip, Spark's
call), sizes the springs, and writes the pick's hard points, press model, meshes and pictures.

Tags: P published, M measured, C calculated here, E estimate, F model. Frame: core_b's (x nose, y left, z up, mm, the prop
plane z 0, the thrust centre at the origin).

What it does:
  1. the core as core_b draws it (e7dfab2c: open 1045 props on a square X, pack upright, FS3 front, electronics back, a side
     frame each side at x 0 just outside the discs) as boxes and disc rings, at either gap; the props' wash (an actuator
     disc's inflow tube above, its contracting slipstream below, E)
  2. the shell: a carbon rod lattice round the left side, curving in toward the nose and the tail in plan (a superellipse whose
     tips stand NOSE_AHEAD ahead of the FS3 face, beside it, never in front of it), the least rod that keeps WASH_MARGIN
     outside the wash
  3. seven layouts (layouts()): XL one hinge along x, low and inboard; XH the same hinge high; LK five ball-ended links
     (an RC crawler style link set, the shell slides up and in without turning); SQ two quarter shells a side on
     semi-trailing arms; TQ two quarter shells on trailing arms (pivot along y); SW the shell and a separate wheel beam on
     one hinge line, a shock each. Each has variants (pivot place, shock nodes, wheel stations), screened statically
  4. a 3-D two-body impact model (the core and the moving body; hinges and links as stiff two-force links, shocks as
     springs with preload, rising rate and stops plus orifice dampers; gravity where it acts; a post or a flat face) on
     twelve cases: side centre, off centre, glancing, top and bottom edges, below, front corner, nose, tail, a 30 cm drop
     onto the wheels, a 30 cm fall onto the side, a front wall
  5. springs: per layout the softest linear rate that passes, then on the pick linear, dual rate, rising (bump stop) and
     preloads compared; real springs in springs.py
  6. outputs: swing.json, gap<G>/ folders, the pick's hardpoints_needed.json and press_model.json, meshes, pictures

    python3 duet/conquest/side_bumper/swing.py screen --gap 105            # quick: variants, levers, wash (local)
    python3 duet/conquest/side_bumper/swing.py fly --gap 105 --lay XL --out <dir>   # heavy: GitHub Actions (gh_runs)
    python3 duet/conquest/side_bumper/swing.py finish                       # the pick, outputs, pictures (local)
"""
import json, math, os, sys, time, subprocess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CQ = os.path.dirname(HERE)
ROOT = os.path.dirname(os.path.dirname(CQ))
sys.path.insert(0, CQ)
sys.path.insert(0, HERE)
import rc_shocks as RS


def _arg(name, default=None):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


G0 = 9.81
GAP = float(_arg("--gap", os.environ.get("SWING_GAP", "105")))   # prop tip to tip (Spark's choice, 30 or 105; DEFAULT 105 as core_b)
GAPS = (30.0, 105.0)
OUTDIR = os.path.join(HERE, "swing", f"gap{GAP:.0f}")
PICS = os.path.join(HERE, "pics")

# ---------------------------------------------------------------- 1. the core (core_b at e7dfab2c, C/E) and the props' wash
R_PROP = 127.0
PROP_A = R_PROP + GAP / 2                       # motors at (+-A, +-A): 142 or 179.5 (C)
PROPS = [(PROP_A, PROP_A), (-PROP_A, PROP_A), (-PROP_A, -PROP_A), (PROP_A, -PROP_A)]
WASH_MARGIN = 15.0      # mm a bumper part keeps outside the wash edge (E: tip vortex wander, blade flex, build tolerance, sag)
MIX = 0.10              # the slipstream edge's growth per mm below the disc from mixing (E)
PART_R = 10.0           # mm, half the widest moving part (a shock body is 19.5 across, nodes about 20; C)
HIT_ROOM = 40.0         # mm from the shell to the prop tip circle at the prop plane (E: the travel a hit may push it in)
FS3 = dict(cx=PROP_A + 110.0, depth=50.0, half_w=45.0, z=(-55.0, 5.0))   # core_b's FS3 box: optical centre 5 ahead of the tips (C)
FS3_FACE = FS3["cx"] + FS3["depth"] / 2         # 314.5 at gap 105, 277 at gap 30 (C)
NOSE_AHEAD = 60.0       # mm the shell's front tips stand ahead of the FS3 face (DEFAULT)
Y_TIP = FS3["half_w"] + 15.0                     # the tips' half spacing: beside the FS3, never in front of its face (C)
Y_SIDE = PROP_A + math.sqrt((R_PROP + 25.0) ** 2 - (PROP_A - 60.0) ** 2)   # core_b's side frame plane (C): 273.4 / 269.9
SIDE_X, SIDE_Z = 54.0, (-30.0, 57.0)            # its end nodes' x and its low and high node levels (C, core_b)
M_CORE = 2.1292 if GAP < 60 else 2.144           # kg, core_b without the bumpers (C/E, core_b NOTES)
CG_CORE = np.array([0.0, 0.0, -22.8])           # mm (C/E, core_b)
MOTOR_R, MOTOR_Z = 18.0, (-37.0, -11.0)
BOXES = dict(pack=((0.0, 0.0, -34.0), (48.0, 47.0, 138.0)),
             deck=((0.0, 0.0, 55.0), (110.0, 70.0, 30.0)),
             fs3=((FS3["cx"], 0.0, -25.0), (FS3["depth"], 2 * FS3["half_w"], 60.0)),
             front_pod=((FS3["cx"] - 41.0, 0.0, -33.0), (50.0, 60.0, 40.0)),
             back=((-(PROP_A + 130.0), 0.0, -55.0), (110.0, 90.0, 70.0)),
             rear_camera=((-(PROP_A + 211.0), 0.0, -30.0), (25.0, 30.0, 25.0)),
             side_frame=((0.0, Y_SIDE, 13.0), (2 * SIDE_X + 20.0, 20.0, SIDE_Z[1] - SIDE_Z[0] + 20.0)),
             side_camera=((0.0, Y_SIDE, -64.0), (25.0, 25.0, 25.0)))
CORE_LOW = -103.0       # the pack's bottom, the core's lowest box (C); the hinge pins and brackets are checked apart


def wash_r(z):
    """the wash's radius at height z (mm): above the disc the inflow stream tube through the tip, below the slipstream edge.
    A uniformly loaded actuator disc's axial speed on its axis is w = v_i (1 + zeta / sqrt(zeta^2 + R^2)) (its wake a
    semi-infinite vortex cylinder, S5), w = 2 v_i far down (S6); continuity gives r = R sqrt(v_i / w): wider above (2 R about
    one radius up), contracting below toward R / sqrt 2, plus MIX per mm below (C, E)"""
    z = np.asarray(z, float)
    zeta = -z
    w = 1.0 + zeta / np.sqrt(zeta * zeta + R_PROP ** 2)
    r = R_PROP / np.sqrt(np.maximum(w, 1e-6))
    return np.where(z < 0, r + MIX * np.maximum(-z, 0.0), r)


def wash_clear(P):
    """signed plan distance (mm) of each point from the nearest prop's wash edge at its height: + outside"""
    P = np.atleast_2d(np.asarray(P, float))
    d = np.min([np.hypot(P[:, 0] - cx, P[:, 1] - cy) for cx, cy in PROPS], axis=0)
    return d - wash_r(P[:, 2])


def tip_room(P):
    P = np.atleast_2d(np.asarray(P, float))
    d = np.min([np.hypot(P[:, 0] - cx, P[:, 1] - cy) for cx, cy in PROPS], axis=0) - R_PROP
    return np.where(np.abs(P[:, 2]) <= 15.0, d, np.inf)


def box_dist(P, skip=()):
    P = np.atleast_2d(np.asarray(P, float))
    out = np.full(len(P), np.inf)
    for k, (c, s) in BOXES.items():
        if k in skip:
            continue
        q = np.maximum(np.abs(P - np.array(c)) - np.array(s) / 2, 0.0)
        out = np.minimum(out, np.linalg.norm(q, axis=1))
    for cx, cy in PROPS:
        dr = np.maximum(np.hypot(P[:, 0] - cx, P[:, 1] - cy) - MOTOR_R, 0.0)
        dz = np.maximum(np.maximum(MOTOR_Z[0] - P[:, 2], P[:, 2] - MOTOR_Z[1]), 0.0)
        out = np.minimum(out, np.hypot(dr, dz))
    return out


def core_points(step=12.0):
    """the core's outer surface (left half) and the left props' discs: nothing of the bumper may reach them"""
    pts = []
    for (cx, cy) in PROPS:
        if cy < 0:
            continue
        for r, zs in ((R_PROP, (-3.0, 0.0, 7.0)), (0.7 * R_PROP, (0.0,)), (0.35 * R_PROP, (0.0,))):
            for ang in np.arange(0, 2 * math.pi, step / r):
                for z in zs:
                    pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang), z))
        for ang in np.arange(0, 2 * math.pi, step / MOTOR_R):
            for z in np.linspace(MOTOR_Z[0], MOTOR_Z[1], 3):
                pts.append((cx + MOTOR_R * math.cos(ang), cy + MOTOR_R * math.sin(ang), z))
    for (c, s) in BOXES.values():
        c, s = np.array(c, float), np.array(s, float)
        for ax in range(3):
            o = [a for a in range(3) if a != ax]
            for sg in (-0.5, 0.5):
                for u in np.linspace(-0.5, 0.5, 6):
                    for v in np.linspace(-0.5, 0.5, 6):
                        p = c.copy(); p[ax] += sg * s[ax]; p[o[0]] += u * s[o[0]]; p[o[1]] += v * s[o[1]]
                        pts.append(tuple(p))
    P = np.array(pts)
    return P[P[:, 1] > -60.0]


# ---------------------------------------------------------------- 2. the shell
Z0, HZ, TH_E, BULGE = -50.0, 75.0, 60.0, 20.0   # section: mid height, half height (z -125 to 25), edge angle, bulge (E)
THETA = [-60.0, 0.0, 60.0]                       # levels: bottom, middle, top (deg, C)
NST = 9                                          # stations from the rear tip (0) to the front tip (8); 4 is x 0 (C)
SPLIT = 8.0                                      # mm of arc each quarter shell's end station stands off x 0 (C)
ROD3_G, TUBE6_G = 0.0084823, 0.0251327           # g/mm (M: frame.json rod3, tube64)
NODE_G = 4.5                                     # g a printed node until drawn (E; the drawn ones replace it)
SOCK_BOTTOM = {6.0: 8.0, 3.0: 9.0}               # mm from a node's centre to a rod's socket bottom (C, bumper.SOCK)
PLAN = None


def _plan(xf, ys, n, N=1601):
    t_tip = math.acos((Y_TIP / ys) ** (n / 2.0))
    t = np.linspace(-t_tip, t_tip, N)
    x = xf * np.sign(np.sin(t)) * np.abs(np.sin(t)) ** (2.0 / n); y = ys * np.abs(np.cos(t)) ** (2.0 / n)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))]); s -= s[N // 2]
    tx, ty = np.gradient(x, s), np.gradient(y, s); tn = np.hypot(tx, ty)
    return dict(xf=float(xf), ys=float(ys), n=float(n), s=s, x=x, y=y, tx=tx / tn, ty=ty / tn, s_tip=float(s[-1]))


def _bz(th_deg):
    t, te = math.radians(th_deg), math.radians(TH_E)
    return BULGE * (math.cos(t) - math.cos(te)) / (1 - math.cos(te)), Z0 + HZ * math.sin(t) / math.sin(te)


def _bz_d(th_deg):
    t, te = math.radians(th_deg), math.radians(TH_E)
    return -BULGE * math.sin(t) / (1 - math.cos(te)), HZ * math.cos(t) / math.sin(te)


def plan_at(s, P=None):
    P = P or PLAN
    s = float(np.clip(s, P["s"][0], P["s"][-1]))
    x, y = np.interp(s, P["s"], P["x"]), np.interp(s, P["s"], P["y"])
    tx, ty = np.interp(s, P["s"], P["tx"]), np.interp(s, P["s"], P["ty"]); tn = math.hypot(tx, ty)
    return np.array([x, y]), np.array([tx, ty]) / tn, np.array([-ty, tx]) / tn


def surface_point(s, th, P=None):
    q, _, n = plan_at(s, P); b, z = _bz(th)
    return np.array([q[0] + b * n[0], q[1] + b * n[1], z])


def surface_normal(s, th):
    _, _, n = plan_at(s); db, dz = _bz_d(th)
    v = np.array([dz * n[0], dz * n[1], -db]); return v / np.linalg.norm(v)


def stations(P=None, split=False):
    P = P or PLAN
    S = [P["s_tip"] * (i - (NST - 1) / 2) / ((NST - 1) / 2) for i in range(NST)]
    if split:
        S[NST // 2] = None
    return S


def lattice(P=None, split=False):
    """nodes {key: point}, members [{a, b, d, role}]: stringers (6 mm tube) along the planform at each level, ribs (3 mm)
    up each station, one 3 mm diagonal a cell, the rear half the front's mirror. split: two quarter shells, the middle
    station doubled into 'r4' (rear quarter, SPLIT behind x 0) and 'f4' (front quarter, SPLIT ahead)"""
    P = P or PLAN
    S = stations(P)
    cols = list(range(NST))
    keyof = {i: i for i in cols}
    nodes = {}
    for i, s in enumerate(S):
        for j, th in enumerate(THETA):
            if split and i == NST // 2:
                nodes[("r4", j)] = surface_point(s - SPLIT, th, P); nodes[("f4", j)] = surface_point(s + SPLIT, th, P)
            else:
                nodes[(i, j)] = surface_point(s, th, P)
    mid = NST // 2

    def k(i, j, side=None):
        if split and i == mid:
            return ("f4", j) if side == "f" else ("r4", j)
        return (i, j)
    mem = []
    nf, ns = NST - 1, len(THETA) - 1
    for j in range(len(THETA)):
        for i in range(nf):
            if split and i == mid - 1:
                mem.append(dict(a=k(i, j), b=k(i + 1, j, "r"), d=6.0, role="stringer"))
            elif split and i == mid:
                mem.append(dict(a=k(i, j, "f"), b=k(i + 1, j), d=6.0, role="stringer"))
            else:
                mem.append(dict(a=k(i, j), b=k(i + 1, j), d=6.0, role="stringer"))
    for i in range(NST):
        for j in range(ns):
            for side in (("r", "f") if split and i == mid else (None,)):
                mem.append(dict(a=k(i, j, side), b=k(i, j + 1, side), d=3.0, role="rib"))
    for b in range(nf):
        for j in range(ns):
            if b < nf / 2:
                a_, b_ = k(b, j, "f"), k(b + 1, j + 1, "r")
            else:
                a_, b_ = k(b + 1, j, "f"), k(b, j + 1, "r")
            mem.append(dict(a=a_, b=b_, d=3.0, role="diagonal"))
    return nodes, mem


def _lattice_pts(nodes, mem, step=8.0):
    P = [nodes[k] for k in nodes]
    for m in mem:
        p, q = nodes[m["a"]], nodes[m["b"]]
        for u in np.linspace(0, 1, max(2, int(np.linalg.norm(q - p) / step) + 1)):
            P.append(p + u * (q - p))
    return np.array(P)


def plan_pick(log=print):
    """the superellipse planform with the least rod (6 mm weighted x3) whose lattice keeps WASH_MARGIN + PART_R outside the
    wash, HIT_ROOM outside the tip circles at the prop plane, 30 off the core's boxes, tips NOSE_AHEAD ahead of the FS3 face"""
    global PLAN
    best = None; n_ok = 0
    for n in (2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0):
        for ys in PROP_A + R_PROP + np.arange(10.0, 140.0, 4.0):
            for xf in FS3_FACE + NOSE_AHEAD + np.arange(0.0, 140.0, 4.0):
                P = _plan(xf, ys, n, N=801)
                if P["x"][-1] < FS3_FACE + NOSE_AHEAD:
                    continue
                nodes, mem = lattice(P)
                L = _lattice_pts(nodes, mem)
                if wash_clear(L).min() < WASH_MARGIN + PART_R or tip_room(L).min() < HIT_ROOM or box_dist(L).min() < 30.0:
                    continue
                n_ok += 1
                tot = sum(np.linalg.norm(nodes[m["a"]] - nodes[m["b"]]) * (3.0 if m["d"] == 6.0 else 1.0) for m in mem)
                if best is None or tot < best[0]:
                    best = (tot, xf, ys, n)
    if best is None:
        raise SystemExit("no planform clears the wash")
    PLAN = _plan(best[1], best[2], best[3])
    log(f"planform (gap {GAP:.0f}): {n_ok} clear; xf {best[1]:.0f} ys {best[2]:.0f} n {best[3]}, half arc {PLAN['s_tip']:.0f} mm")
    return PLAN


# ---------------------------------------------------------------- 3. layouts
DRX = [c for c in RS.CATALOG if c["pn"] == "BZ-05BS"]   # INJORA DRX 80 to 120 mm (P, S2): one 14 mm body, stroke 18 to 38
LIM = RS.LIMITER                                         # mm, the shock's internal limiter (E)
MOUNT_G = RS.MOUNT_G                                     # g, ball studs and clevis per shock (E)
STANDOFF_MAX = 14.0     # mm of post a core anchor may stand off its frame toward the shock (E)
LINK_L = 50.0           # mm, the stiff links that stand in for a hinge's bearings in the model (C)
K_RIGID = 2.0e6         # N/m, a hinge bearing or a ball-ended link (E; bumper.K_RIGID)
BEARING_G = 9.0         # g: the bearing node's boss, a flanged bushing and its share of the steel pin (E)
LINK_END_G = 2.5        # g, one RC ball cup with its ball stud (E)
WHEEL = dict(d=70.0, w=8.0, g=14.0, src="S9")            # Pololu 70 x 8 mm wheel with tyre, 14 g (P, S9)
AXLE_G, FORK_G = 4.0, 8.0                                # g: 3 mm D-shaft and two MR63 bearings (E); the printed fork (E)
STRUT_MIN = 12.0        # mm, a wheel strut shorter than this is printed into the fork (C)
CLEAR_GROUND = 10.0     # mm the core keeps off the floor with the wheels at full bump (DEFAULT)
TQ_SPLIT = SPLIT


def leg(a, b, kind, name, node=None):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return dict(a=a, b=b, kind=kind, name=name, L=float(np.linalg.norm(b - a)), node=node)


def hinge_links(p1, p2, tag):
    """a revolute joint through p1 and p2 as five stiff two-force links (three at p1, two at p2), core ends LINK_L away"""
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    a = (p2 - p1) / np.linalg.norm(p2 - p1)
    e1 = np.cross(a, [0, 0, 1.0])
    if np.linalg.norm(e1) < 0.2:
        e1 = np.cross(a, [1.0, 0, 0])
    e1 /= np.linalg.norm(e1); e2 = np.cross(a, e1)
    out = []
    for p, dirs, nm in ((p1, (e1, e2, a), "1"), (p2, (e1, e2), "2")):
        for n_, d in enumerate(dirs):
            out.append(leg(p - LINK_L * d, p, "rigid", f"{tag} bearing {nm}.{n_}"))
    return out


def jac(l, ref):
    u = (l["b"] - l["a"]) / max(l["L"], 1e-9); r = l["b"] - ref
    return np.concatenate([u, np.cross(r, u)])


def free_twist(links, ref):
    """the body's free motion left by its stiff links: (twist about ref, the second smallest singular value / the largest:
    > 0.02 means one free motion and no more)"""
    J = np.array([jac(l, ref) * np.array([1, 1, 1, 1e-2, 1e-2, 1e-2]) for l in links])
    _, s, Vt = np.linalg.svd(J)
    t = Vt[-1] * np.array([1, 1, 1, 1e-2, 1e-2, 1e-2])
    ss = np.concatenate([s, np.zeros(max(0, 6 - len(s)))])
    rot = np.linalg.norm(t[3:])
    t = t / rot if rot * 100 > np.linalg.norm(t[:3]) * 0.05 else t / np.linalg.norm(t[:3])
    return t, float(ss[-2] / ss[0])


def vel(t, p, ref):
    return t[:3] + np.cross(t[3:], np.asarray(p) - ref)


def _hub(node_p, z_wc):
    return np.array([node_p[0], node_p[1], z_wc])


def node_kind_points(nodes, keys):
    return [nodes[k] for k in keys]


LAYOUTS = dict(XL="one hinge along x, low and inboard", XH="one hinge along x, high", LK="five ball-ended links (slides up and in)",
               SQ="two quarter shells on semi-trailing arms", TQ="two quarter shells on trailing arms",
               SW="shell and wheel beam on one hinge line")


def struct_points():
    """core_b structure a bracket may grow from (C, e7dfab2c): the side frame's nodes, the front and back pods' corners, the
    pack collars' rims (left half). The motor pods are left out: a bracket from them would cross the wash"""
    P = [(x, Y_SIDE, z) for x in (-SIDE_X, 0.0, SIDE_X) for z in SIDE_Z]
    for nm in ("front_pod", "back"):
        c, s = BOXES[nm]
        for sx in (-0.5, 0.5):
            for sy in (0.5,):
                for sz in (-0.5, 0.5):
                    P.append((c[0] + sx * s[0], c[1] + sy * s[1], c[2] + sz * s[2]))
    for z in (-97.0, -47.0, 3.0):
        P.append((0.0, 30.0, z))
    return np.array(P)


STRUCT = None
BRACKET_MAX = 160.0     # mm, the longest core bracket allowed to reach an anchor or a bearing (DEFAULT)
BRACKET_G_MM, BRACKET_G0 = 0.06, 6.0   # g per mm (a braced pair of 6 x 4 tubes) and an end node, a core bracket (E)


def bracket_len(p):
    global STRUCT
    if STRUCT is None:
        STRUCT = struct_points()
    return float(np.linalg.norm(STRUCT - np.asarray(p), axis=1).min())


def seg_clear(a, b, need):
    P = np.array([a + u * (b - a) for u in np.linspace(0, 1, max(3, int(np.linalg.norm(b - a) / 5) + 2))])
    return wash_clear(P).min() >= need and box_dist(P, skip=("side_frame",)).min() >= 4.0


def place_shock(p, v, name, node, ext=None):
    """an RC shock on the body point p that moves with velocity v (per unit of the free motion) when the wheels rise: its
    core end ahead of the motion, the line within 36 deg of it, clear of the wash and the core's boxes, its core end within
    BRACKET_MAX of core_b's structure. The best lines up with the motion, then the shortest bracket. None if none fits"""
    p = np.asarray(p, float); vh = v / np.linalg.norm(v)
    e1 = np.cross(vh, [0, 0, 1.0])
    if np.linalg.norm(e1) < 0.2:
        e1 = np.cross(vh, [1.0, 0, 0])
    e1 /= np.linalg.norm(e1); e2 = np.cross(vh, e1)
    best = None
    for tilt in (0.0, 12.0, 24.0, 36.0):
        for az in ((0.0,) if tilt == 0 else range(0, 360, 45)):
            t_, a_ = math.radians(tilt), math.radians(az)
            u = vh * math.cos(t_) + math.sin(t_) * (math.cos(a_) * e1 + math.sin(a_) * e2)
            for s in DRX:
                if ext is not None and s["ext"] != ext:
                    continue
                a = p + u * s["ext"]
                if not seg_clear(a, p, WASH_MARGIN + PART_R):
                    continue
                br = bracket_len(a)
                if br > BRACKET_MAX:
                    continue
                key = (math.cos(t_) - br / 600.0, s["stroke"])
                if best is None or key > best[0]:
                    best = (key, a, s, br)
    if best is None:
        return None
    _, a, s, br = best
    l = leg(a, p, "shock", name, node)
    l.update(shock=s, sc=s["stroke"] - LIM, se=0.0, topped=True, bracket=round(br, 1))
    return l


def mirror_leg(l, name):
    M = np.array([-1.0, 1.0, 1.0])
    m = dict(l); m["a"] = l["a"] * M; m["b"] = l["b"] * M; m["name"] = name
    if isinstance(l.get("node"), tuple) and isinstance(l["node"][0], int):
        m["node"] = (NST - 1 - l["node"][0], l["node"][1])
    return m


def _bearing_x(y, z, x0, sgn):
    """the bearing's x from x0 outward (sgn) until it is WASH_MARGIN + PART_R outside the wash and off the core's boxes"""
    x = x0
    for _ in range(80):
        if wash_clear([[x, y, z]])[0] >= WASH_MARGIN + PART_R and box_dist([[x, y, z]], skip=("side_frame",))[0] >= 8.0:
            return x
        x += sgn * 5.0
    return None


def variants(lay):
    """the variants of one layout (C)"""
    V = []
    ys = (Y_TIP, Y_TIP + 80.0, Y_TIP + 140.0)
    if lay == "XL":
        for yh in ys:
            for zh in (-150.0, -180.0, -210.0):
                for xb in ("pod", "tip"):
                    for sn in ((3, 0), (3, 1), (3, 2)):
                        for ext in (90, 120):
                            for wst in (2, 3):
                                V.append(dict(yh=yh, zh=zh, xb=xb, sn=sn, ext=ext, wst=wst))
    elif lay == "SW":
        for yh in ys:
            for zh in (-150.0, -180.0, -210.0):
                for xb in ("pod", "tip"):
                    for ext in (90, 120):
                        for wst in (2, 3):
                            V.append(dict(yh=yh, zh=zh, xb=xb, sn=(4, 1), ext=ext, wst=wst))
    elif lay == "XH":
        for yh in ys:
            for zh in (60.0, 90.0):
                for sa in ((3, 0), (3, 1)):
                    for sb in ((3, 2), (2, 2)):
                        for ext in (90, 120):
                            V.append(dict(yh=yh, zh=zh, xb="tip", sa=sa, sb=sb, ext=ext, wst=2))
    elif lay == "LK":
        for ph in (35.0, 45.0, 55.0):
            for al in (20.0, 35.0):
                for sn in ((3, 0), (3, 1), (3, 2)):
                    for ext in (90, 120):
                        for wst in (2, 3):
                            V.append(dict(ph=ph, al=al, sn=sn, ext=ext, wst=wst))
    elif lay == "SQ":
        for yi in (200.0, 240.0):
            for zi in (-140.0, -180.0):
                for yo in (Y_TIP, Y_TIP + 60.0):
                    for zo in (-150.0, -190.0):
                        for sn in ((5, 0), (5, 1), (6, 1)):
                            for ext in (90, 120):
                                for wst in (6, 7):
                                    V.append(dict(yi=yi, zi=zi, yo=yo, zo=zo, sn=sn, ext=ext, wst=wst))
    elif lay == "TQ":
        for zt in (-130.0, -170.0):
            for sn in ((6, 0), (6, 1), (7, 1)):
                for ext in (90, 120):
                    for wst in (6, 7):
                        V.append(dict(zt=zt, sn=sn, ext=ext, wst=wst))
    return V


def build(lay, v):
    """one variant as moving bodies, each: name, nodes, mem (shell, arms, struts), links (stiff), shock requests, wheels.
    finish_bodies() works out the free motion and places the shocks along it. None when it cannot be built"""
    split = lay in ("SQ", "TQ")
    nodes, mem = lattice(split=split)
    nodes = {k: np.array(p, float) for k, p in nodes.items()}
    bodies = []

    def body(name, keys):
        ks = set(keys)
        return dict(name=name, nodes={k: nodes[k] for k in ks}, mem=[dict(m) for m in mem if m["a"] in ks and m["b"] in ks],
                    links=[], shocks=[], req=[], wheels=[])

    def add_arm(b, key, p, to_keys, d=6.0):
        b["nodes"][key] = np.asarray(p, float)
        for k in to_keys:
            b["mem"].append(dict(a=key, b=k, d=d, role="arm"))

    if lay in ("XL", "SW", "XH"):
        sh = body("shell", list(nodes))
        zh, yh = v["zh"], v["yh"]
        lvl = 2 if lay == "XH" else 0
        x0 = BOXES["front_pod"][0][0] if v["xb"] == "pod" else None
        for f, (ia, ib) in ((1, (NST - 2, NST - 1)), (-1, (1, 0))):
            x = _bearing_x(yh, zh, f * x0 if x0 is not None else nodes[(ia, lvl)][0], f)
            if x is None:
                return None
            add_arm(sh, ("brg", f), (x, yh, zh), [(ia, lvl), (ib, lvl), (ia, 1)])
        p1, p2 = sh["nodes"][("brg", 1)], sh["nodes"][("brg", -1)]
        sh["links"] = hinge_links(p1, p2, "hinge")
        sh["axis"] = (p1, p2)
        if lay == "XH":
            sh["req"].append(dict(node=(NST - 1 - v["sa"][0], v["sa"][1]), name="shock front", sense=1, ext=v["ext"]))
            sh["req"].append(dict(node=(v["sb"][0], v["sb"][1]), name="shock rear", sense=1, ext=v["ext"]))
        elif lay == "SW":
            sh["req"].append(dict(node=v["sn"], name="shock shell", sense=1, ext=v["ext"]))
        else:
            sh["req"].append(dict(node=(NST - 1 - v["sn"][0], v["sn"][1]), name="shock front", sense=1, ext=v["ext"]))
            sh["req"].append(dict(mirror="shock front", name="shock rear"))
        bodies.append(sh)
        if lay == "SW":
            wb = dict(name="wheel beam", nodes={}, mem=[], links=[], shocks=[], req=[], wheels=[])
            for f in (1, -1):
                i = NST - 1 - v["wst"] if f == 1 else v["wst"]
                wb["nodes"][("whn", f)] = nodes[(i, 0)] + np.array([0.0, -25.0, -20.0])
            wb["nodes"][("brg", 1)] = p1 + np.array([-14.0, 0, 0]); wb["nodes"][("brg", -1)] = p2 + np.array([14.0, 0, 0])
            for f in (1, -1):
                wb["mem"].append(dict(a=("brg", f), b=("whn", f), d=6.0, role="arm"))
            wb["nodes"][("whm", 0)] = nodes[(NST // 2, 0)] + np.array([0.0, -25.0, -20.0])   # bowed out under the shell's bottom
            wb["mem"].append(dict(a=("whn", 1), b=("whm", 0), d=6.0, role="beam"))
            wb["mem"].append(dict(a=("whm", 0), b=("whn", -1), d=6.0, role="beam"))
            wb["links"] = hinge_links(wb["nodes"][("brg", 1)], wb["nodes"][("brg", -1)], "beam hinge")
            wb["axis"] = (wb["nodes"][("brg", 1)], wb["nodes"][("brg", -1)])
            wb["req"].append(dict(node=("whm", 0), name="shock wheel beam", sense=1, ext=v["ext"]))
            for f in (1, -1):
                wb["wheels"].append(dict(node=("whn", f)))
            bodies.append(wb)
        else:
            for f in (1, -1):
                sh["wheels"].append(dict(node=(NST - 1 - v["wst"] if f == 1 else v["wst"], 0)))
    elif lay == "LK":
        sh = body("shell", list(nodes))
        ph = math.radians(v["ph"]); n_ = np.array([0.0, math.sin(ph), math.cos(ph)])
        links = []
        for f, ia in ((1, NST - 2), (-1, 1)):
            lo, hi = nodes[(ia, 0)], nodes[(ia, 2)]
            links.append(leg(lo - 70.0 * n_, lo, "rigid", f"link lower {'front' if f > 0 else 'rear'}"))
            al = math.radians(v["al"]) * f
            u = n_ * math.cos(al) + np.array([1.0, 0, 0]) * math.sin(al)
            links.append(leg(hi - 70.0 * u, hi, "rigid", f"link upper {'front' if f > 0 else 'rear'}"))
        tip = nodes[(NST - 1, 0)]
        links.append(leg(tip - 60.0 * np.array([1.0, 0, 0]), tip, "rigid", "link fore-aft"))
        for l in links:
            if not seg_clear(l["a"], l["b"], WASH_MARGIN + 4.0):
                return None
        sh["links"] = links
        sh["req"].append(dict(node=(NST - 1 - v["sn"][0], v["sn"][1]), name="shock front", sense=1, ext=v["ext"]))
        sh["req"].append(dict(mirror="shock front", name="shock rear"))
        for f in (1, -1):
            sh["wheels"].append(dict(node=(NST - 1 - v["wst"] if f == 1 else v["wst"], 0)))
        bodies.append(sh)
    elif lay in ("SQ", "TQ"):
        for f in (1, -1):
            mk = "f4" if f == 1 else "r4"
            keys = [k for k in nodes if k[0] == mk or (isinstance(k[0], int) and (k[0] > NST // 2 if f == 1 else k[0] < NST // 2))]
            q = body("front quarter" if f == 1 else "rear quarter", keys)
            ia, ib = (NST - 2, NST - 1) if f == 1 else (1, 0)
            if lay == "SQ":
                pi = np.array([f * 6.0, v["yi"], v["zi"]])
                if wash_clear([pi])[0] < WASH_MARGIN + PART_R:
                    return None
                xo = _bearing_x(v["yo"], v["zo"], nodes[(ia, 0)][0], f)
                if xo is None:
                    return None
                po = np.array([xo, v["yo"], v["zo"]])
                add_arm(q, ("brg", "in"), pi, [(mk, 0), (mk, 1)])
                add_arm(q, ("brg", "out"), po, [(ia, 0), (ib, 0), (ia, 1)])
                q["links"] = hinge_links(po, pi, f"{'front' if f > 0 else 'rear'} hinge")
                q["axis"] = (po, pi)
            else:
                y1, y2 = Y_SIDE - 70.0, nodes[(mk, 0)][1] - 25.0
                p1, p2 = np.array([f * 6.0, y1, v["zt"]]), np.array([f * 6.0, y2, v["zt"]])
                if wash_clear([p1, p2]).min() < WASH_MARGIN + PART_R:
                    return None
                add_arm(q, ("brg", "in"), p1, [(mk, 0), (mk, 1)])
                add_arm(q, ("brg", "out"), p2, [(mk, 0), (mk, 1)])
                q["links"] = hinge_links(p1, p2, f"{'front' if f > 0 else 'rear'} trailing pivot")
                q["axis"] = (p1, p2)
            if f == 1:
                q["req"].append(dict(node=(v["sn"][0], v["sn"][1]), name="shock front", sense=1, ext=v["ext"]))
            else:
                q["req"].append(dict(mirror="shock front", name="shock rear"))
            q["wheels"].append(dict(node=(v["wst"] if f == 1 else NST - 1 - v["wst"], 0)))
            bodies.append(q)
    return finish_bodies(lay, v, bodies)


def finish_bodies(lay, v, bodies):
    """the free motion (one, signed so the wheels rise), the shocks placed along it, the wheels' hubs at one height so the
    core keeps CLEAR_GROUND off the floor at full bump, the masses. None if a check fails"""
    placed = {}
    for b in bodies:
        b["ref"] = np.mean(np.array(list(b["nodes"].values())), axis=0)
        t, sep = free_twist(b["links"], b["ref"])
        if sep < 0.02:
            return None
        if b["wheels"]:
            probe = np.mean([b["nodes"][w["node"]] for w in b["wheels"]], axis=0)
        else:
            probe = np.mean([b["nodes"][r["node"]] for r in b["req"] if "node" in r], axis=0)
        if vel(t, probe, b["ref"])[2] < 0:
            t = -t
        b["t"], b["sep"] = t, sep
    for b in bodies:
        for r in b["req"]:
            if "mirror" in r:
                continue
            p = b["nodes"][r["node"]]
            s_ = place_shock(p, r["sense"] * vel(b["t"], p, b["ref"]), r["name"], r["node"], r.get("ext"))
            if s_ is None:
                return None
            s_["sense"] = r["sense"]
            b["shocks"].append(s_); placed[r["name"]] = s_
    for b in bodies:
        for r in b["req"]:
            if "mirror" not in r:
                continue
            src = placed[r["mirror"]]
            m = mirror_leg(src, r["name"])
            if not (seg_clear(m["a"], m["b"], WASH_MARGIN + PART_R) and bracket_len(m["a"]) <= BRACKET_MAX):
                p = b["nodes"][m["node"]]
                m = place_shock(p, src["sense"] * vel(b["t"], p, b["ref"]), r["name"], m["node"], src["shock"]["ext"])
                if m is None:
                    return None
            m["bracket"] = round(bracket_len(m["a"]), 1)
            b["shocks"].append(m)
    for b in bodies:
        b["ell"] = [float(-jac(s, b["ref"]) @ b["t"]) for s in b["shocks"]]
        if min(b["ell"]) <= 1e-3:
            return None
        pos = [s["sc"] / e for s, e in zip(b["shocks"], b["ell"]) if e > 0]
        neg = [s["sc"] / -e for s, e in zip(b["shocks"], b["ell"]) if e < 0]
        b["phi_max"] = min(pos) if pos else 0.0
        b["phi_min"] = -min(neg) if neg else 0.0
    allw = [(b, w) for b in bodies for w in b["wheels"]]
    tw = max(vel(b["t"], b["nodes"][w["node"]], b["ref"])[2] * b["phi_max"] for b, w in allw)
    lows = [CORE_LOW] + [(l["a"] if "link" in l["name"] else l["b"])[2] - 8.0 for b in bodies for l in b["links"]]
    lows += [s["a"][2] - 6.0 for b in bodies for s in b["shocks"]]
    z_ground = min(lows) - CLEAR_GROUND - tw
    z_wc = z_ground + WHEEL["d"] / 2
    for b, w in allw:
        p = b["nodes"][w["node"]]
        hub = np.array([p[0], p[1], z_wc]); top = z_wc + WHEEL["d"] / 2 + 6.0
        w["c"] = hub; w["strut"] = max(0.0, p[2] - top)
        if w["strut"] >= STRUT_MIN:
            kk = ("fork", w["node"])
            b["nodes"][kk] = np.array([p[0], p[1], top])
            b["mem"].append(dict(a=w["node"], b=kk, d=6.0, role="strut"))
            w["fork"] = kk
        elif p[2] < top - 1e-6:
            return None
    brk = []
    for b in bodies:
        for m in b["mem"]:
            m["p"], m["q"] = b["nodes"][m["a"]], b["nodes"][m["b"]]
            m["L"] = float(np.linalg.norm(m["q"] - m["p"]))
        b["mass"] = body_mass(b)
        for k, p in b["nodes"].items():
            if isinstance(k[0], str) and k[0] == "brg":
                brk.append(bracket_len(p))
        for l in b["links"]:
            if "link" in l["name"]:
                brk.append(bracket_len(l["a"]))
        brk += [s["bracket"] for s in b["shocks"]]
    return dict(lay=lay, v=v, bodies=bodies, z_ground=z_ground, z_wc=z_wc, wheel_travel=tw,
                brackets=[round(x, 1) for x in brk], bracket_g=round(sum(BRACKET_G0 + BRACKET_G_MM * x for x in brk), 1))


def body_mass(b):
    """rods cut between socket bottoms, nodes, bearings, shock (half: its body end rides the core... counted whole here, on
    the side's total), wheels with forks: g; CG mm; inertia kg m2 (the moving body's own, shocks excluded)"""
    pts, ms = [], []
    for m in b["mem"]:
        cut = max(m["L"] - 2 * SOCK_BOTTOM[m["d"]], 1.0)
        g = cut * (TUBE6_G if m["d"] == 6.0 else ROD3_G)
        pts.append((m["p"] + m["q"]) / 2); ms.append(g)
    for k, p in b["nodes"].items():
        g = BEARING_G if (isinstance(k[0], str) and k[0] == "brg") else (FORK_G if k[0] == "fork" else NODE_G)
        pts.append(p); ms.append(g)
    for w in b["wheels"]:
        pts.append(w["c"]); ms.append(WHEEL["g"] + AXLE_G + (0.0 if w.get("fork") else FORK_G))
    for s in b["shocks"]:
        pts.append(s["b"]); ms.append((s["shock"]["mass"] + MOUNT_G) / 2)
    for l in b["links"]:
        if "link" in l["name"]:
            pts.append((l["a"] + l["b"]) / 2); ms.append(LINK_END_G + l["L"] * TUBE6_G / 2)
    pts, ms = np.array(pts), np.array(ms)
    M = float(ms.sum()); cg = (ms[:, None] * pts).sum(0) / M
    I = np.zeros((3, 3))
    for p, m in zip(pts, ms):
        r = (p - cg) / 1000.0
        I += m / 1000.0 * (r @ r * np.eye(3) - np.outer(r, r))
    return dict(g=M, cg=cg, I=I + np.eye(3) * 2e-6)


def side_mass(L):
    """grams a side: the moving bodies, shocks' other halves, links' other halves (E for the core's brackets: not counted)"""
    g = sum(b["mass"]["g"] for b in L["bodies"])
    g += sum((s["shock"]["mass"] + MOUNT_G) / 2 for b in L["bodies"] for s in b["shocks"])
    g += sum(LINK_END_G + l["L"] * TUBE6_G / 2 for b in L["bodies"] for l in b["links"] if "link" in l["name"])
    return g


def segs_of(L):
    """every bumper part as segments with a width: shell, arms, struts, shocks, links, wheels (for the wash and sweeps)"""
    S = []
    for b in L["bodies"]:
        for m in b["mem"]:
            S.append((m["p"], m["q"], m["d"] if m["role"] in ("stringer", "rib", "diagonal") else 12.0, m["role"], b["name"]))
        for s in b["shocks"]:
            S.append((s["a"], s["b"], 2 * PART_R, "shock", b["name"]))
        for l in b["links"]:
            if "link" in l["name"]:
                S.append((l["a"], l["b"], 8.0, "link", b["name"]))
        for w in b["wheels"]:
            c = w["c"]
            S.append((c - np.array([WHEEL["d"] / 2, 0, 0]), c + np.array([WHEEL["d"] / 2, 0, 0]), 12.0, "wheel", b["name"]))
    return S


def seg_pts(S, step=4.0):
    P, W, K = [], [], []
    for p, q, d, kind, _ in S:
        for u in np.linspace(0, 1, int(np.linalg.norm(q - p) / step) + 2):
            P.append(p + u * (q - p)); W.append(d); K.append(kind)
    return np.array(P), np.array(W), np.array(K)


def wash_report(L, pitch=2.0):
    """the nearest each kind of part comes to the wash edge (mm, + outside) and the share of the two left discs' flow that
    passes through parts inside the wash (samples inside a tube mapped to its disc by R / r_wash)"""
    P, W, K = seg_pts(segs_of(L), step=pitch)
    c = wash_clear(P) - W / 2
    near = {k: round(float(c[K == k].min()), 1) for k in sorted(set(K))}
    grid = np.arange(-R_PROP, R_PROP, pitch); GX, GY = np.meshgrid(grid, grid, indexing="ij"); inside = GX ** 2 + GY ** 2 < R_PROP ** 2
    tot = 0.0
    for (cx, cy) in PROPS:
        if cy < 0:
            continue
        cov = np.zeros_like(inside)
        rw = wash_r(P[:, 2]); dx, dy = P[:, 0] - cx, P[:, 1] - cy
        for i in np.where(np.hypot(dx, dy) - W / 2 < rw)[0]:
            sc = R_PROP / rw[i]
            cov |= (GX - dx[i] * sc) ** 2 + (GY - dy[i] * sc) ** 2 < (W[i] / 2 * sc) ** 2
        tot += float((cov & inside).sum())
    return dict(nearest_mm=near, blockage_pct=round(100 * tot / (2 * float(inside.sum())), 2))


def moved_pt(p, b, phi):
    """a body point after the free motion phi (rad for a hinge, mm for the link set): exact rotation about the hinge axis"""
    p = np.asarray(p, float)
    w = b["t"][3:]; nw = float(np.linalg.norm(w))
    if "axis" in b and nw > 1e-9:
        a = w / nw; th = phi * nw; p1 = b["axis"][0]; r = p - p1
        return p1 + r * math.cos(th) + np.cross(a, r) * math.sin(th) + a * (a @ r) * (1 - math.cos(th))
    return p + b["t"][:3] * phi


_CORE_TREE = None


def sweep_check(L):
    """the moving parts at full stroke both ways: nearest to the core's boxes and the prop discs (mm)"""
    global _CORE_TREE
    if _CORE_TREE is None:
        from scipy.spatial import cKDTree
        _CORE_TREE = cKDTree(core_points(step=10.0))
    tr = _CORE_TREE
    worst = 1e9
    for b in L["bodies"]:
        pts = [p for m in b["mem"] if m["role"] in ("stringer", "rib", "diagonal") for p in (m["p"], m["q"], (m["p"] + m["q"]) / 2)]
        pts += [w["c"] for w in b["wheels"]]
        for ph in (b["phi_max"], b["phi_min"]):
            if ph == 0.0:
                continue
            Q = np.array([moved_pt(p, b, ph) for p in pts])
            worst = min(worst, float(tr.query(Q)[0].min()) - 10.0)
    return worst


# ---------------------------------------------------------------- 4. cases and the impact model
V_HIT = 1.5             # m/s free-flight hit (coordinator's brief)
V_FALL = math.sqrt(2 * G0 * 0.30)   # 2.43 m/s, a 30 cm fall (C)
R_POST = 60.0           # mm, a 120 mm post or trunk (E)
R_FLAT = 1.0e5          # mm: a flat floor or wall as a 100 m sphere (C)
K_IMP = 3.0e5           # N/m, rod or tyre on the obstacle (E)
MU = 0.5                # friction (E)
F_PRESS = 150.0         # N, the static press (E)


def cases(L):
    """(name, short, body name or None, contact point, force direction on the shell, obstacle, speed, gravity, sym)"""
    PL = PLAN; C = []
    S = stations(PLAN)
    q_split = L["lay"] in ("SQ", "TQ")

    def surf(i, th):
        s = S[i] if S[i] is not None else 0.0
        if q_split and i == NST // 2:
            s += SPLIT
        return surface_point(s, th), surface_normal(s, th)

    def add(name, short, p, d, obst="post", v=V_HIT, grav=0.0, sym=None, check=False):
        d = np.asarray(d, float); d /= np.linalg.norm(d)
        C.append(dict(name=name, short=short, p=None if p is None else np.asarray(p, float), d=d, obst=obst, v=v, grav=grav, sym=sym, check=check))
    p, n = surf(4, 0.0); add("side, straight in at the centre", "side centre", p, -n, check=True)
    p, n = surf(6, 0.0); add("side, straight in off centre (front)", "side off centre", p, -n)
    p, n = surf(4, 0.0)
    d = -math.cos(math.radians(60)) * n - math.sin(math.radians(60)) * np.array([1.0, 0, 0])
    add("side, glancing 30 deg to the face, sliding aft", "glancing 30", p, d)
    p, n = surf(4, 60.0); add("top edge, straight in", "top edge", p, -n)
    p, n = surf(4, -60.0); add("bottom edge, straight in", "bottom edge", p, -n)
    p, _ = surf(5, -60.0); add("below: a post under the shell's bottom", "below", p, [0, 0, 1.0], check=True)
    p, n = surf(NST - 2, 0.0); add("front corner, 45 deg", "front corner", p, -n)
    p, _ = surf(NST - 1, 0.0); add("nose, straight back at the left tip", "nose", p, [-1.0, 0, 0], check=True)
    p, _ = surf(0, 0.0); add("tail, straight forward at the left tip", "tail", p, [1.0, 0, 0])
    add("30 cm drop onto the wheels", "drop on wheels", None, [0, 0, 1.0], obst="flat", v=V_FALL, grav=G0, sym="drop")
    p, n = surf(4, 0.0); add("30 cm fall onto the side", "side fall", p, [0, -1.0, 0], obst="flat", v=V_FALL, grav=G0)
    add("front wall at 1.5 m/s", "front wall", None, [-1.0, 0, 0], obst="flat", sym="front")
    return C


def body_for(L, cs):
    """the body a case loads: the wheels' body for the drop, else the one nearest the contact"""
    if cs["short"] == "drop on wheels":
        return [b for b in L["bodies"] if b["wheels"]][0]
    if cs["p"] is None:
        return max(L["bodies"], key=lambda b: max(p @ -cs["d"] for p in b["nodes"].values()))
    return min(L["bodies"], key=lambda b: min(np.linalg.norm(p - cs["p"]) for p in b["nodes"].values()))


def samples(b, step=8.0):
    P, D = [], []
    for m in b["mem"]:
        if m["role"] not in ("stringer", "rib", "diagonal", "beam"):
            continue
        n = max(2, int(m["L"] / step) + 1)
        for u in np.linspace(0, 1, n):
            P.append(m["p"] + u * (m["q"] - m["p"])); D.append(m["d"])
    for w in b["wheels"]:
        P.append(w["c"]); D.append(WHEEL["d"])
    return np.array(P), np.array(D)


def core_body(L, b, cs, cp):
    """the core and every body riding with it in this instance: mass, CG, inertia, the locks of a symmetric share.
    Not symmetric: the whole drone less this body. The drop onto the wheels: the drone's share per wheel-carrying body (a
    half for one body a side, a quarter for two), only up and down free, roll and yaw locked (pitch too for a quarter).
    The front wall: the left half, fore and aft and up and down free, pitch free (E)"""
    m_side = side_mass(L) / 1000.0; Mt = M_CORE + 2 * m_side
    mb = b["mass"]["g"] / 1000.0
    a = (2 * PROP_A + 2 * R_PROP) * 0.8 / 1000.0; c = 0.16
    if not cs["sym"]:
        others = [x for x in L["bodies"] if x is not b]
        M = Mt - mb
        cg = (M_CORE * CG_CORE + m_side * np.array([0.0, -PLAN["ys"], Z0])
              + sum(x["mass"]["g"] / 1000.0 * x["mass"]["cg"] for x in others)) / (M_CORE + m_side + sum(x["mass"]["g"] for x in others) / 1000.0)
        I = M / 12 * np.diag([a * a + c * c, a * a + c * c, 2 * a * a])
        return dict(m=M, cg=cg, I=I, lock_t=np.ones(3), lock_r=np.ones(3), pts=cp, fc=np.array(BOXES["back"][0], float))
    if cs["sym"] == "drop":
        n = 2 * len([x for x in L["bodies"] if x["wheels"]])
        lock_t, lock_r = np.array([0.0, 0.0, 1.0]), (np.array([0.0, 1.0, 0.0]) if n == 2 else np.zeros(3))
    else:
        n = 2
        lock_t, lock_r = np.array([1.0, 0.0, 1.0]), np.array([0.0, 1.0, 0.0])
    M = Mt / n - mb
    I = M / 12 * np.diag([a * a + c * c, a * a + c * c, 2 * a * a])
    return dict(m=M, cg=np.array([0.0, 0.0, CG_CORE[2]]), I=I, lock_t=lock_t, lock_r=lock_r, pts=cp, fc=np.array(BOXES["back"][0], float))


def make_inst(L, cs, tune, cp, Ns=150, Nc=260):
    b = body_for(L, cs)
    SP, SD = samples(b)
    R = R_POST if cs["obst"] == "post" else R_FLAT
    d = cs["d"]
    if cs["p"] is None:
        i0 = int(np.argmax(SP @ -d)); p = SP[i0]
    else:
        p = cs["p"]

    def gap(c):
        return (np.linalg.norm(SP - c, axis=1) - SD / 2 - R).min()
    c0 = p - d * (R + 3.5)
    while gap(c0) < 5.0:
        c0 = c0 - d * 20.0
    for _ in range(80):
        g = gap(c0)
        if g < 0.8:
            break
        c0 = c0 + d * (g - 0.5)
    i_s = np.argsort(np.linalg.norm(SP - c0, axis=1))[:Ns]
    SPs, SDs = SP[i_s], SD[i_s]
    if len(i_s) < Ns:     # a body with few contact points (the wheel beam): padded with points far off the obstacle, never touching
        pad = np.repeat((c0 + d * 3.0 * R)[None, :], Ns - len(i_s), axis=0)
        SPs, SDs = np.vstack([SPs, pad]), np.concatenate([SDs, np.zeros(Ns - len(i_s))])
    i_c = np.argsort(np.linalg.norm(cp - c0, axis=1))[:Nc]
    co = core_body(L, b, cs, cp)
    legs = b["links"] + b["shocks"]
    F0 = np.array([tune["F0"].get(l["name"], 0.0) if l["kind"] == "shock" else 0.0 for l in legs])
    return dict(legs=legs, tune=tune, F0=F0, core_cg=co["cg"], shell_cg=b["mass"]["cg"], Mc=co["m"], ms=b["mass"]["g"] / 1000.0,
                Ic=co["I"], Is=b["mass"]["I"], v=-cs["v"] * d, grav=-cs["grav"] * d if cs["grav"] else np.zeros(3),
                lock_t=co["lock_t"], lock_r=co["lock_r"], ball=c0, R=R, samples=SPs, sample_d=SDs, core_pts=cp[i_c],
                fc=co["fc"], case=cs["short"], body=b["name"], press_p=np.asarray(p, float), press_n=-d,
                t_end=0.09 if cs["obst"] == "flat" else 0.05)


def impact(insts, dt=2.0e-5):
    """the two-body model (bumper.impact's, with gravity, per-instance obstacles, sym locks and rising-rate springs): every
    member a two-force link (stiff: a hinge bearing or a ball-ended link) or an RC shock (preload F0, rate k up to the knee
    then k_end, the stops at full stroke and full droop, an orifice damper c). Peaks out"""
    B = len(insts); nm = max(len(s["legs"]) for s in insts)
    A = np.zeros((B, nm, 3)); Bp = np.zeros((B, nm, 3)); L0 = np.ones((B, nm)); kind = np.zeros((B, nm), int)
    k1 = np.zeros((B, nm)); k2 = np.zeros((B, nm)); xk = np.full((B, nm), 9.0); cc = np.zeros((B, nm)); F0 = np.zeros((B, nm))
    sc = np.full((B, nm), 9.0); se = np.full((B, nm), 9.0)
    for b, s in enumerate(insts):
        tu = s["tune"]
        for j, l in enumerate(s["legs"]):
            A[b, j] = (l["a"] - s["core_cg"]) / 1000; Bp[b, j] = (l["b"] - s["shell_cg"]) / 1000; L0[b, j] = l["L"] / 1000
            kind[b, j] = 1 if l["kind"] == "shock" else 2
            if l["kind"] == "shock":
                k1[b, j] = tu["k"] * 1000; k2[b, j] = tu.get("k_end", tu["k"]) * 1000
                xk[b, j] = tu.get("knee", 1.0) * l["sc"] / 1000; cc[b, j] = tu["c"]; F0[b, j] = s["F0"][j]
                sc[b, j] = l["sc"] / 1000; se[b, j] = l["se"] / 1000
    Mc = np.array([s["Mc"] for s in insts]); ms = np.array([s["ms"] for s in insts])
    Ic = np.array([s["Ic"] for s in insts]); Is = np.array([s["Is"] for s in insts])
    Ici, Isi = np.linalg.inv(Ic), np.linalg.inv(Is)
    xc0 = np.array([s["core_cg"] for s in insts]) / 1000; xs0 = np.array([s["shell_cg"] for s in insts]) / 1000
    xc, xs = xc0.copy(), xs0.copy()
    Rc = np.tile(np.eye(3), (B, 1, 1)); Rs = Rc.copy()
    vc = np.array([s["v"] for s in insts], float); vs = vc.copy(); wc = np.zeros((B, 3)); ws = np.zeros((B, 3))
    gv = np.array([s["grav"] for s in insts], float)
    LT = np.array([s["lock_t"] for s in insts]); LR = np.array([s["lock_r"] for s in insts])
    vlock = vc * (1 - LT)
    ball = np.array([s["ball"] for s in insts]) / 1000; Rob = np.array([s["R"] for s in insts]) / 1000
    SP = np.array([s["samples"] for s in insts]) / 1000 - xs0[:, None, :]
    SR = np.array([s["sample_d"] for s in insts]) / 1000
    CP = np.array([s["core_pts"] for s in insts]) / 1000 - xc0[:, None, :]
    fcg = np.array([s["fc"] - s["core_cg"] for s in insts]) / 1000
    n_it = int(max(s["t_end"] for s in insts) / dt)
    out = dict(g=np.zeros(B), comp=np.zeros((B, nm)), ext=np.zeros((B, nm)), f=np.zeros((B, nm)), fmin=np.zeros((B, nm)),
               contact=np.zeros(B), touch=np.zeros(B, bool), gap=np.full(B, 1e9), deep=np.full(B, -1e9), core_F=np.zeros(B),
               phi_pk=np.zeros(B))
    pp = np.array([s["press_p"] - s["shell_cg"] for s in insts]) / 1000; pn = np.array([s["press_n"] for s in insts])
    is_sh, is_rg = kind == 1, kind == 2
    off0 = xs0 - xc0
    for it in range(n_it):
        pa = xc[:, None, :] + np.einsum("bij,bmj->bmi", Rc, A)
        rb = np.einsum("bij,bmj->bmi", Rs, Bp); pb = xs[:, None, :] + rb
        va = vc[:, None, :] + np.cross(wc[:, None, :], pa - xc[:, None, :]); vb = vs[:, None, :] + np.cross(ws[:, None, :], rb)
        dvec = pb - pa; Ln = np.linalg.norm(dvec, axis=2) + 1e-12; u = dvec / Ln[..., None]
        Ldot = np.einsum("bmi,bmi->bm", vb - va, u)
        dL = L0 - Ln
        spring = F0 + k1 * dL + (k2 - k1) * np.maximum(0.0, dL - xk)
        fs = np.where(dL > -1e-6, np.maximum(0.0, spring), 0.0) + cc * (-Ldot) * np.abs(Ldot)
        fs = fs + np.where(dL > sc, 4e5 * (dL - sc) + 4e6 * np.maximum(0, dL - sc - 0.004), 0.0)
        fs = fs - np.where(-dL > se, 4e5 * (-dL - se) + 4e6 * np.maximum(0, -dL - se - 0.002) + 200.0 * np.maximum(0, -Ldot), 0.0)
        fr = K_RIGID * dL - 300.0 * Ldot
        f = np.where(is_sh, fs, np.where(is_rg, fr, 0.0))
        Fb = f[..., None] * u
        rsp = np.einsum("bij,bkj->bki", Rs, SP); sp = xs[:, None, :] + rsp
        dv = sp - ball[:, None, :]; dist = np.linalg.norm(dv, axis=2) + 1e-12; nrm = dv / dist[..., None]
        pen = Rob[:, None] + SR / 2 - dist
        vsp = vs[:, None, :] + np.cross(ws[:, None, :], rsp)
        vn = np.einsum("bki,bki->bk", vsp, nrm)
        Fn = np.where(pen > 0, np.maximum(0.0, K_IMP * pen - 60.0 * vn), 0.0)
        vt = vsp - vn[..., None] * nrm; vtn = np.linalg.norm(vt, axis=2) + 1e-9
        ncon = np.maximum(1, (pen > 0).sum(1))[:, None]
        Ft = -np.minimum(MU * Fn * np.minimum(1.0, vtn / 0.05), 0.2 * ms[:, None] * vtn / dt / ncon)[..., None] * vt / vtn[..., None]
        Fcon = Fn[..., None] * nrm + Ft
        Fs_tot = Fb.sum(1) + Fcon.sum(1) + ms[:, None] * gv; Ts = np.cross(rb, Fb).sum(1) + np.cross(rsp, Fcon).sum(1)
        Fc_on = -Fb; Fc_tot = Fc_on.sum(1) + Mc[:, None] * gv; Tc = np.cross(pa - xc[:, None, :], Fc_on).sum(1)
        ac = Fc_tot / Mc[:, None]
        vc = (vc + ac * dt) * LT + vlock; xc = xc + vc * dt
        vs = vs + Fs_tot / ms[:, None] * dt; xs = xs + vs * dt
        alc = None
        for which in (0, 1):
            R_, w, Ib, Ibi, Tq = (Rc, wc, Ic, Ici, Tc) if which == 0 else (Rs, ws, Is, Isi, Ts)
            Iw = np.einsum("bij,bjk,blk->bil", R_, Ib, R_); Iwi = np.einsum("bij,bjk,blk->bil", R_, Ibi, R_)
            al = np.einsum("bij,bj->bi", Iwi, Tq - np.cross(w, np.einsum("bij,bj->bi", Iw, w)))
            w2 = w + al * dt
            if which == 0:
                w2 = w2 * LR; al = al * LR
            th = np.linalg.norm(w2, axis=1) * dt
            k_ = w2 / (np.linalg.norm(w2, axis=1, keepdims=True) + 1e-15)
            Kx = np.zeros((B, 3, 3)); Kx[:, 0, 1] = -k_[:, 2]; Kx[:, 0, 2] = k_[:, 1]; Kx[:, 1, 0] = k_[:, 2]
            Kx[:, 1, 2] = -k_[:, 0]; Kx[:, 2, 0] = -k_[:, 1]; Kx[:, 2, 1] = k_[:, 0]
            Rd = np.eye(3) + np.sin(th)[:, None, None] * Kx + (1 - np.cos(th))[:, None, None] * Kx @ Kx
            if which == 0:
                wc = w2; Rc = Rd @ Rc; alc = al
            else:
                ws = w2; Rs = Rd @ Rs
        rf = np.einsum("bij,bj->bi", Rc, fcg)
        afc = ac - gv + np.cross(alc, rf) + np.cross(wc, np.cross(wc, rf))
        out["g"] = np.maximum(out["g"], np.linalg.norm(afc, axis=1) / G0)
        out["comp"] = np.maximum(out["comp"], np.where(is_sh, dL, 0.0))
        out["ext"] = np.maximum(out["ext"], np.where(is_sh, -dL, 0.0))
        out["f"] = np.maximum(out["f"], f); out["fmin"] = np.minimum(out["fmin"], f)
        out["contact"] = np.maximum(out["contact"], np.linalg.norm(Fcon.sum(1), axis=1))
        out["core_F"] = np.maximum(out["core_F"], np.linalg.norm(Fc_on.sum(1), axis=1))
        if it % 10 == 0:
            Rrel = np.einsum("bji,bjk->bik", Rc, Rs)
            rel_x = np.einsum("bji,bj->bi", Rc, xs - xc) - off0
            dpp = rel_x + np.einsum("bij,bj->bi", Rrel, pp) - pp
            out["deep"] = np.maximum(out["deep"], -(dpp * pn).sum(1))
            out["phi_pk"] = np.maximum(out["phi_pk"], np.degrees(np.arccos(np.clip((np.trace(Rrel, axis1=1, axis2=2) - 1) / 2, -1, 1))))
            cpw = xc[:, None, :] + np.einsum("bij,bkj->bki", Rc, CP)
            out["touch"] |= (np.linalg.norm(cpw - ball[:, None, :], axis=2) < Rob[:, None]).any(1)
            a2 = (sp ** 2).sum(2)[:, :, None] + (cpw ** 2).sum(2)[:, None, :] - 2 * np.einsum("bki,bli->bkl", sp, cpw)
            out["gap"] = np.minimum(out["gap"], (np.sqrt(np.maximum(a2.min(2), 0.0)) - SR / 2).min(1) * 1000)
    return out


def judge(out, insts):
    rows = []
    for b, s in enumerate(insts):
        use = 0.0; sF, bF = [], []
        for j, l in enumerate(s["legs"]):
            if l["kind"] == "shock":
                use = max(use, 1000 * out["comp"][b, j] / l["sc"]); sF.append(round(float(out["f"][b, j]), 1))
            else:
                bF.append(round(float(max(out["f"][b, j], -out["fmin"][b, j])), 1))
        rows.append(dict(case=s["case"], body=s["body"], g=round(float(out["g"][b]), 1), use=round(float(use), 2),
                         touch=bool(out["touch"][b]), gap=round(float(out["gap"][b]), 1), contact=round(float(out["contact"][b]), 1),
                         stroke=round(float(out["deep"][b] * 1000), 1), turn_deg=round(float(out["phi_pk"][b]), 2),
                         shock_F=sF, link_F=bF, link_F_max=max(bF) if bF else 0.0,
                         ok=bool(use <= 1.0 and not out["touch"][b] and out["gap"][b] > 2.0)))
    return rows


# ---------------------------------------------------------------- 5. springs: preload from the wheel load, tunes
PRE = 1.5               # the springs' preload holds this many times the drone's weight on the wheels before they move (DEFAULT)
TUNE_K = (0.6, 1.0, 1.5, 2.5, 4.0, 6.0, 9.0, 13.0)    # N/mm per shock, linear (C: the sweep; 0.6 is a stock RC spring, S8)
TUNE_C = (20.0, 45.0)                        # N s2/m2 at the shaft, orifice dampers


def static_moment(L):
    """the generalized force the drone's weight puts on each wheel-carrying body at rest (N mm per rad, or N for the link
    set), all wheels sharing the weight equally (the CG on the thrust axis, C)"""
    nw = 2 * sum(len(b["wheels"]) for b in L["bodies"])
    W = (M_CORE + 2 * side_mass(L) / 1000.0) * G0
    return {b["name"]: sum(W / nw * vel(b["t"], w["c"], b["ref"])[2] for w in b["wheels"]) for b in L["bodies"]}


def preload_for(L, pre=PRE):
    """each shock's preload: the bodies with wheels hold pre x their weight share before moving; a body without wheels
    (the SW shell) and the high hinge's opposing shock get the same preload force as their partner (E)"""
    Q = static_moment(L); F0 = {}
    for b in L["bodies"]:
        pos = [(s, e) for s, e in zip(b["shocks"], b["ell"]) if e > 0]
        neg = [(s, e) for s, e in zip(b["shocks"], b["ell"]) if e < 0]
        Mq = pre * Q[b["name"]]
        f = Mq / sum(e for _, e in pos) if Q[b["name"]] > 0 else 20.0
        for s, _ in pos:
            F0[s["name"]] = round(float(f), 2)
        for s, e in neg:
            F0[s["name"]] = round(float(f * sum(e_ for _, e_ in pos) / len(neg) / -e), 2)
    if not any(b["wheels"] for b in L["bodies"] if b["name"] == "shell") and L["lay"] == "SW":
        wb = [b for b in L["bodies"] if b["wheels"]][0]
        for s in [b for b in L["bodies"] if b["name"] == "shell"][0]["shocks"]:
            F0[s["name"]] = F0[wb["shocks"][0]["name"]]
    return F0


def screen_row(L, CS):
    """the static screen of one variant: levers, the travel each case gets before a shock bottoms, the share of each hit
    along the free motion, the drone's sag, mass, wash, swept clearance"""
    rows = {}
    for cs in CS:
        b = body_for(L, cs)
        p = cs["p"] if cs["p"] is not None else (max(b["nodes"].values(), key=lambda q: q @ -cs["d"]) if cs["short"] != "drop on wheels" else b["wheels"][0]["c"])
        vp = vel(b["t"], p, b["ref"])
        lam = float(np.linalg.norm(vp)); share = float(abs(cs["d"] @ vp) / max(lam, 1e-9))
        ph = b["phi_max"] if cs["d"] @ vp >= 0 else -b["phi_min"]
        rows[cs["short"]] = dict(lever=round(lam, 1), along=round(share, 2), travel=round(float(abs(cs["d"] @ vp) * ph), 1))
    W = wash_report(L, pitch=3.0)
    return dict(cases=rows, mass_g=round(side_mass(L), 1), bracket_g=L["bracket_g"], brackets=L["brackets"], wash=W, sweep_mm=round(sweep_check(L), 1),
                ground_z=round(L["z_ground"], 1), wheel_travel=round(L["wheel_travel"], 1))


def screen_score(sr):
    """rank for flying: every part out of the wash, no sweep into the core or props; then the least side travel among the
    side and below hits (the softest weakest case), then mass"""
    ok = min(sr["wash"]["nearest_mm"].values()) >= WASH_MARGIN - 0.5 and sr["sweep_mm"] > 0.0
    keys = ("side centre", "bottom edge", "below", "top edge")
    tmin = min(sr["cases"][k]["travel"] for k in keys)
    return (ok, round(tmin / 5.0), -(sr["mass_g"] + sr["bracket_g"]))


# ---------------------------------------------------------------- 6. drivers
def screen(lays=None, log=print):
    plan_pick(log)
    out = {}
    for lay in (lays or LAYOUTS):
        V = variants(lay); rows = []
        for v in V:
            L = build(lay, v)
            if L is None:
                continue
            CS = cases(L)
            sr = screen_row(L, CS); sr["v"] = v
            rows.append(sr)
        rows.sort(key=lambda r: screen_score(r), reverse=True)
        out[lay] = rows
        log(f"{lay}: {len(V)} variants, {len(rows)} built, {sum(screen_score(r)[0] for r in rows)} clear")
        for r in rows[:2]:
            log(f"   {r['v']} mass {r['mass_g']} brk {r['bracket_g']} sweep {r['sweep_mm']} wash {r['wash']['nearest_mm']} "
                f"{ {k: v['travel'] for k, v in r['cases'].items()} }")
    return out


def _pool_impact(chunk):
    return judge(impact(chunk), chunk)


def fly(lay, outdir, n_var=4, procs=4, batch=24, smoke=False, log=print):
    """screen one layout, fly its best variants over the rate and damper grid on every case, then the spring options on its
    best tune. Writes outdir/fly_<lay>.json"""
    t0 = time.time()
    os.makedirs(outdir, exist_ok=True)
    plan_pick(log)
    cp = core_points()
    V = variants(lay); built = []
    for v in V:
        L = build(lay, v)
        if L is None:
            continue
        sr = screen_row(L, cases(L)); built.append((screen_score(sr), sr, v))
    built.sort(key=lambda r: r[0], reverse=True)
    fin = []
    for r in built:      # the best, then the next best that differs from each one picked in two or more of its geometry
        geo = {k: x for k, x in r[2].items() if k not in ("wst", "ext")}
        if all(sum(geo[k] != f[2][k] for k in geo) >= 2 for f in fin):
            fin.append(r)
        if len(fin) >= (1 if smoke else n_var):
            break
    log(f"{lay}: {len(V)} variants, {len(built)} built; flying {len(fin)}")
    top_rows = [dict(v=v, score=list(sc), mass_g=sr["mass_g"], bracket_g=sr["bracket_g"], sweep_mm=sr["sweep_mm"],
                     wash=sr["wash"], ground_z=sr["ground_z"], wheel_travel=sr["wheel_travel"],
                     travel={k: c["travel"] for k, c in sr["cases"].items()}) for sc, sr, v in built[:12]]
    base = dict(lay=lay, label=LAYOUTS[lay], gap=GAP, plan=dict(xf=PLAN["xf"], ys=PLAN["ys"], n=PLAN["n"]), n_variants=len(V),
                n_built=len(built), n_clear=sum(1 for sc, _, _ in built if sc[0]), screen_top=top_rows)
    if not fin:
        J_ = dict(base, flown=[], springs=[], seconds=round(time.time() - t0),
                  note="no variant could be built: no shock fits along the free motion, clear of the wash, near the core")
        json.dump(J_, open(os.path.join(outdir, f"fly_{lay}.json"), "w"), indent=1, default=_np)
        log(f"{lay}: nothing to fly")
        return J_
    res = []
    from multiprocessing import Pool
    pool = Pool(procs) if procs > 1 else None

    def run(insts):
        order = sorted(range(len(insts)), key=lambda i: insts[i]["t_end"])
        srt = [insts[i] for i in order]
        chunks = [srt[i:i + batch] for i in range(0, len(srt), batch)]
        J = (pool.map(_pool_impact, chunks) if pool else [_pool_impact(c) for c in chunks])
        flat = [r for c in J for r in c]
        res = [None] * len(insts)
        for i, r in zip(order, flat):
            res[i] = r
        return res

    for _, sr, v in fin:
        L = build(lay, v); CS = cases(L)
        if smoke:
            CS = CS[:2] + CS[-3:-2]
        F0 = preload_for(L)
        insts = []
        for k in ((4.0,) if smoke else TUNE_K):
            for c in ((30.0,) if smoke else TUNE_C):
                tune = dict(label=f"linear {k} N/mm", k=k, c=c, F0=F0, pre=PRE)
                for cs in CS:
                    s = make_inst(L, cs, tune, cp)
                    if smoke:
                        s["t_end"] = 0.004
                    insts.append(s)
        J = run(insts)
        tunes = []
        for i in range(0, len(J), len(CS)):
            rr = J[i:i + len(CS)]; tu = insts[i]["tune"]
            tunes.append(dict(k=tu["k"], c=tu["c"], label=tu["label"], n_ok=sum(r["ok"] for r in rr), n=len(rr),
                              g_max=max(r["g"] for r in rr), use_max=max(r["use"] for r in rr), rows=rr))
        best = max(tunes, key=lambda t: (t["n_ok"], -t["k"], -t["g_max"]))
        res.append(dict(v=v, screen=sr, F0=F0, tunes=tunes, best=dict(k=best["k"], c=best["c"], n_ok=best["n_ok"], n=best["n"],
                                                                         g_max=best["g_max"])))
        log(f"  {v}: best {best['label']} c {best['c']}: {best['n_ok']}/{best['n']} ok, g {best['g_max']} "
            f"({time.time() - t0:.0f} s)")
    # the spring options on this layout's best variant and rate
    top = max(res, key=lambda r: (r["best"]["n_ok"], -r["best"]["k"], -r["best"]["g_max"]))
    L = build(lay, top["v"]); CS = cases(L)
    if smoke:
        CS = CS[:2]
    opts = spring_options(top["best"]["k"], top["best"]["c"])
    insts = []
    for o in (opts[:1] if smoke else opts):
        F0 = preload_for(L, o["pre"])
        tune = dict(o, F0=F0)
        for cs in CS:
            s = make_inst(L, cs, tune, cp)
            if smoke:
                s["t_end"] = 0.004
            insts.append(s)
    J = run(insts)
    springs = []
    for i in range(0, len(J), len(CS)):
        rr = J[i:i + len(CS)]; tu = insts[i]["tune"]
        springs.append(dict({k: v for k, v in tu.items() if k != "F0"}, F0=tu["F0"], n_ok=sum(r["ok"] for r in rr), n=len(rr),
                            g_max=max(r["g"] for r in rr), use_max=max(r["use"] for r in rr), rows=rr))
    if pool:
        pool.close()
    J_ = dict(base, flown=res, springs=springs, seconds=round(time.time() - t0))
    json.dump(J_, open(os.path.join(outdir, f"fly_{lay}.json"), "w"), indent=1, default=_np)
    log(f"{lay} done in {time.time() - t0:.0f} s")
    return J_


def spring_options(k, c):
    """the spring options flown on a layout's best rate (C): linear at that rate with three preloads; dual rate (a soft
    first stage to half stroke, then stiff); rising (a bump stop over the last quarter); and a softer spring with a bump stop"""
    o = []
    for pre in (1.0, 1.5, 2.5):
        o.append(dict(label=f"linear {k} N/mm, preload {pre} x weight", kind="linear", k=k, c=c, pre=pre))
    o.append(dict(label=f"dual rate {round(k * 0.5, 2)} then {round(k * 2, 2)} N/mm at half stroke", kind="dual", k=round(k * 0.5, 2),
                  k_end=round(k * 2.0, 2), knee=0.5, c=c, pre=1.5))
    o.append(dict(label=f"{k} N/mm with a bump stop (+{round(k * 5, 1)} N/mm, last quarter)", kind="bump", k=k, k_end=round(k * 6.0, 2),
                  knee=0.75, c=c, pre=1.5))
    o.append(dict(label=f"{round(k * 0.6, 2)} N/mm with a bump stop (+{round(k * 4, 1)} N/mm, last third)", kind="bump soft",
                  k=round(k * 0.6, 2), k_end=round(k * 4.6, 2), knee=0.67, c=c, pre=1.5))
    return o


def _np(o):
    if hasattr(o, "tolist"):
        return o.tolist()
    raise TypeError(type(o).__name__)


if __name__ == "__main__":
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    cmd = sys.argv[1] if len(sys.argv) > 1 else "screen"
    if cmd == "screen":
        R = screen([x for x in (_arg("--lay") or "").split(",") if x] or None)
        if "--save" in sys.argv:
            os.makedirs(OUTDIR, exist_ok=True)
            json.dump(R, open(os.path.join(OUTDIR, "screen.json"), "w"), indent=1, default=_np)
    elif cmd == "fly":
        fly(_arg("--lay"), _arg("--out"), procs=int(_arg("--procs", "4")), smoke="--smoke" in sys.argv)
    elif cmd == "finish":
        import swing_finish
        swing_finish.main()
