"""The Conquest core, open props (Spark 5 Dec call: no ducts, rings or prop guards; the props spaced out, the tip gap a parameter,
geom.GAP). The pack upright in the middle with the power deck on its cap, the Tianmu FS3 lidar at the front, the Pi 5 with its
GMSL deserializer HAT and the 12 V buck at the back to balance it, carbon arms. Two side frames outside the slipstream carry the
side bumpers' ball studs (hardpoints.json), braced into the pack tower along x = 0 between the props. Only the arms and 3 mm
rods sit in the props' wash.

Draws every printed part (manifold3d), places V2's bought parts (motors, props, pack, electronics, cameras) and the FS3 and HAT
placeholders by pose, writes the assembly, the hard points and the mass / CG / hover summary, and runs nox/solid_check.py on
every printed file (DEFAULT pitch 0.25; --no-check to skip).

    python3 -m duet.conquest.core_b.design [--no-check]          (CB_GAP=<mm> sets the tip gap, DEFAULT 38)

Frame: x nose, y left, z up, prop plane z 0, thrust centre the origin; mm, g, N. Tags: C drawn here, M mesh, E estimate, P measured.
"""
import json, math, os, subprocess, sys
import numpy as np
import manifold3d as mf
import trimesh

from duet.conquest.core_b import geom as G
from duet.tests import propulsion as PR

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
REL = "duet/conquest/core_b"
V2 = "duet/overseer"
MESH = os.path.join(HERE, "meshes")
RHO = 1.21e-3                        # PCTG g / mm3 (duet/lib/materials.py)
RHO_CF = 1.55e-3                     # carbon g / mm3 (E, as duet/lib/design.py)
SEG = 48

# structure (frame_open.py checks it, DEFAULT; alternatives in NOTES.md)
STRUCT = dict(arm="6x4", arm_brace="6x4", spine="6x4", pod_brace="6x4", pod_rod="3", side="6x4", side_rod="3", tower="6x4t")
# 6x4t: a 6 x 4 tube that runs through the tower's collars (bonded the collar's height, 14), one piece from the low collar to the cap
TUBE = {"6x4": dict(d=6.0, di=4.0, bore=6.2, wall=3.0, depth=24.0, back=6.0), "3": dict(d=3.0, di=0.0, bore=3.2, wall=2.4, depth=15.0, back=6.0),
        "6x4t": dict(d=6.0, di=4.0, bore=6.2, wall=3.0, depth=7.0, back=0.0)}
INSERT = dict(hole=4.0, depth=6.0, boss=14.0)     # Ruthex M3 heat-set insert (V2's: Ø4.0 x 5.7, E)
NODE_R = 10.0                                     # the side frames' printed nodes: a Ø20 ball (C)
STUD_L = 18.0                                     # a ball stud's boss face from its base point (C)

# the lidar: Tianmu FS3 solid-state, 180 x 135 deg field, 0.15 to 20 m, <= 160 g, < 7 W at 9 to 16 V, HSMT / GMSL out (Tianmu's spec
# sheet, E until measured). No drawing yet: a placeholder box the size of comparable 180 deg short-range units (Hesai FTX class),
# E; swap for Tianmu's outline when Spark has it. Aimed level forward (DEFAULT): its field is az +-90, el +-67.5 about +x.
FS3 = dict(name="Tianmu FS3 (placeholder)", g=160.0, depth=50.0, width=90.0, height=60.0, z=-25.0, fov=(180.0, 135.0), W=7.0)
HAT = dict(name="Waveshare MAX9296 GMSL HAT", g=41.0, size=(65.0, 56.5, 18.0))     # MAX9296A, 2 FAKRA Z in, 22-pin CSI to the Pi (E)
GMSL_CABLE_G = 25.0                                  # HSMT to FAKRA Z coax, about 0.6 m along the spines (E)

# the side bumpers' ball studs (DEFAULT until the bumper worker writes its new points): the eight of
# duet/conquest/side_bumper/hardpoints_needed.json (5 Dec 08:11, left side; the right is the mirror) with their lines of action and
# loads, moved onto the side frames: the inner four on the end nodes, the outer four on the mid nodes (12 to each side of x 0)
BUMPER_SRC = "duet/conquest/side_bumper/hardpoints_needed.json (5 Dec 08:11)"
STUDS = [  # name, node (left side), base x offset, toward_shell (left), load_peak_N, load_static_N
    ("inner upper front", "front high", 0.0, (-0.673, -0.46, 0.579), 118.8, 93.4),
    ("inner upper rear", "rear high", 0.0, (0.673, -0.46, 0.579), 125.5, 93.4),
    ("inner lower front", "front low", 0.0, (-0.673, -0.46, -0.579), 118.9, 93.4),
    ("inner lower rear", "rear low", 0.0, (0.673, -0.46, -0.579), 125.4, 93.4),
    ("outer upper front", "mid high", 12.0, (0.157, 0.976, 0.151), 231.0, 44.0),
    ("outer upper rear", "mid high", -12.0, (-0.157, 0.976, 0.151), 231.0, 44.0),
    ("outer lower front", "mid low", 12.0, (0.157, 0.976, -0.151), 230.6, 44.0),
    ("outer lower rear", "mid low", -12.0, (-0.157, 0.976, -0.151), 230.6, 44.0),
]
BAR_PEAK_N = 86.4      # the anti-tilt bar's bearing blocks, on the inner studs' pads (the bumper's file), either way along the stud


# ---------------------------------------------------------------- manifold helpers
def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return mf.Manifold.cube((hi - lo).tolist()).translate(lo.tolist())


def cyl(a, b, r, seg=SEG):
    a, b = np.asarray(a, float), np.asarray(b, float); d = b - a; L = float(np.linalg.norm(d))
    m = mf.Manifold.cylinder(L, r, r, seg)
    z = np.array([0, 0, 1.0]); u = d / L
    v = np.cross(z, u); s = np.linalg.norm(v); c = float(z @ u)
    if s < 1e-9:
        R = np.eye(3) if c > 0 else np.diag([1, -1, -1.0])
    else:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + vx @ vx * ((1 - c) / s ** 2)
    T = np.c_[R, a]
    return m.transform(T.tolist())


def ball(c, r):
    return mf.Manifold.sphere(r, 48).translate(list(map(float, c)))


def union(ms):
    ms = [m for m in ms if m is not None]
    return mf.Manifold.batch_boolean(ms, mf.OpType.Add) if len(ms) > 1 else ms[0]


def diff(a, bs):
    bs = [b for b in bs if b is not None]
    return a - mf.Manifold.batch_boolean(bs, mf.OpType.Add) if bs else a


def tm(m):
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)


def Rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def Tr(x, y, z):
    T = np.eye(4); T[:3, 3] = [x, y, z]; return T


def unit(v):
    v = np.asarray(v, float); return v / np.linalg.norm(v)


# ---------------------------------------------------------------- sockets: every carbon member's ends drawn in its parts
MEMBERS = []          # dict(name, kind, a, b, part_a, part_b, role)


def member(name, kind, a, b, part_a, part_b, role):
    MEMBERS.append(dict(name=name, kind=kind, a=np.asarray(a, float), b=np.asarray(b, float), part_a=part_a, part_b=part_b, role=role))


def sockets_of(part):
    """bosses and bores of every member end in this part: (boss, bore)"""
    boss, bore = [], []
    for m in MEMBERS:
        for end, other, p in (("a", "b", "part_a"), ("b", "a", "part_b")):
            if m[p] != part:
                continue
            t = TUBE[m["kind"]]; P = m[end]; Q = m[other]; u = (Q - P) / np.linalg.norm(Q - P)
            mouth = P + u * t["depth"]
            boss.append(cyl(P - u * t["back"], mouth, t["bore"] / 2 + t["wall"], 32))
            bore.append(cyl(P - u * 0.01, mouth + u * 3.0, t["bore"] / 2, 32))
    return boss, bore


def insert_hole(p, n, depth=INSERT["depth"]):
    p, n = np.asarray(p, float), np.asarray(n, float); n = n / np.linalg.norm(n)
    return cyl(p - n * depth, p + n * 2.0, INSERT["hole"] / 2, 24)


def offsets(dirs, radii, base):
    """socket bottoms' distance from a node centre, one per axis: at least base, and far enough out that neighbouring bores keep
    2.5 mm of wall between them where they start (they part as they go out)"""
    n = len(dirs); out = [base] * n
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            th = math.acos(float(np.clip(np.dot(dirs[i], dirs[j]), -1, 1)))
            if th < math.radians(150):
                out[i] = max(out[i], (radii[i] + radii[j] + 2.5) / max(math.sin(min(th, math.pi / 2)), 0.05))
    return out


# ---------------------------------------------------------------- parts
TOWER_XY = (31.5, 16.5)            # the tower's corner tubes: off the diagonals, where the arms run, 3 clear of the pack (C)
DECK_Z = G.Z_PACK_TOP + 10.5       # the power deck's top face (C)


POD_BRACE_Y = (22.0, 6.0)          # the pod braces' y at the low collar (most) and at the pod (C)


def pod_brace_y(xp, x0=40.0):
    """the pod braces splay to +-22 at the low collar (a triangle against the pods' sideways rock, frame_open.py) unless that
    puts a 6 x 4 inside the discs + WASH_MARGIN where the brace passes between them (x = A): then less, down to parallel"""
    lim = (G.A - G.R) - G.WASH_MARGIN - TUBE["6x4"]["d"] / 2          # the corridor's half width at x = A
    t = (G.A - x0) / (abs(xp) - x0)                                  # where along the brace x = A
    yc = (lim - t * POD_BRACE_Y[1]) / (1 - t)
    return float(np.clip(yc, POD_BRACE_Y[1], POD_BRACE_Y[0]))


def motor_pod(k):
    """the motor's mount under V2's PCTG-CF motor plate: a hub, four M3 insert bosses under the plate's lugs, the members' sockets
    (the arm, the pod rod, the side frame's rod)"""
    mx, my = G.MOTORS[k]
    z0, z1 = G.Z_ARM - 12.0, G.Z_PLATE[0]          # down to -59: the arm brace's socket under the arm's
    body = [cyl((mx, my, z0), (mx, my, z1), 15.0, 64)]
    holes = [cyl((mx, my, z0 - 1), (mx, my, z1 + 1), 5.0, 32)]       # the shaft's c-clip and the leads' pass
    R3 = np.array(PLATE_POSE[k])[:3, :3]
    for ang in (45.0, 135.0, -135.0, -45.0):
        e = R3 @ np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang)), 0.0])
        c = np.array([mx, my, z1]) + 21.0 * e
        body.append(cyl(c - [0, 0, 12.0], c, 6.0, 32))
        body.append(cyl(np.array([mx, my, z1 - 12.0]), c - [0, 0, 6.0], 3.5, 24))
        holes.append(insert_hole(c, [0, 0, 1.0]))
    return body, holes


def collar(level):
    """a pack tower collar: a square ring round the upright pack (47 x 48, 1.3 clearance a side), wall 4.0 (a 3.0 ring is a neck
    between the sockets' bosses: solid check), pads at the corner rods and at the members' sockets"""
    z = G.Z_COLLAR[level]; h = 14.0; w = 4.0
    wi, li = G.PACK_W / 2 + 1.3, G.PACK_H / 2 + 1.3
    body = [box((-li - w, -wi - w, z - h / 2), (li + w, wi + w, z + h / 2))]
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        cx, cy = sx * TOWER_XY[0], sy * TOWER_XY[1]
        if level == "low":                                            # the arm braces' corner pads (on the diagonals)
            body.append(cyl((sx * 24.0, sy * 24.0, z), (sx * 33.0, sy * 33.0, z), 6.0, 32))
        body.append(box((min(sx * li, cx + sx * 6.5), cy - 6.5, z - h / 2), (max(sx * li, cx + sx * 6.5), cy + 6.5, z + h / 2)))
    for sg in (-1, 1):
        yb = 6.1 if level != "low" else POD_BRACE_Y[0] + 6.1
        body.append(box((min(sg * li, sg * 40.0), -yb, z - h / 2), (max(sg * li, sg * 40.0), yb, z + h / 2)))   # spines / pod braces (x)
        body.append(box((-6.1, min(sg * wi, sg * 40.0), z - h / 2), (6.1, max(sg * wi, sg * 40.0), z + h / 2)))   # the side tubes' pads (y)
    return body, [box((-li, -wi, z - h), (li, wi, z + h))]


def pack_cap():
    """the tower's cap over the upright pack: a 3.0 plate holding the drone's XT60W-M (the pack's plug mates on the way up), four
    posts on the corner rods and the power deck over it (4-in-1 ESC board, FC, UBEC, cap, RX, switch: the motor leads run out
    evenly to the four arms)"""
    z0 = G.Z_PACK_TOP + 0.5
    plate = box((-35.0, -33.5, z0), (35.0, 33.5, z0 + 3.0))
    deck = box((-50.0, -33.5, DECK_Z - 3.0), (50.0, 33.5, DECK_Z))
    posts = [box((sx * TOWER_XY[0] - 6.5, sy * TOWER_XY[1] - 6.5, z0 - 6.0), (sx * TOWER_XY[0] + 6.5, sy * TOWER_XY[1] + 6.5, DECK_Z - 1.0))
             for sx in (-1, 1) for sy in (-1, 1)]
    # 4 x 5 ribs tie the four posts (a 3.0 plate alone is a neck between the posts: solid check), clear of the XT60 pair (x -28..0)
    ribs = [box((-TOWER_XY[0], sy * TOWER_XY[1] - 2.0, z0), (TOWER_XY[0], sy * TOWER_XY[1] + 2.0, z0 + 5.0)) for sy in (-1, 1)]
    ribs += [box((min(sx * (TOWER_XY[0] - 2), sx * (TOWER_XY[0] + 2)), -TOWER_XY[1], z0), (max(sx * (TOWER_XY[0] - 2), sx * (TOWER_XY[0] + 2)), TOWER_XY[1], z0 + 5.0)) for sx in (-1, 1)]
    hole = box((-6.0, -9.0, z0 - 1), (6.0, 9.0, z0 + 4))
    wires = box((-30.0, -12.0, DECK_Z - 4.0), (14.0, 12.0, DECK_Z + 1.0))       # the XT60 pair and its leads up through the deck
    tubes = [cyl((sx * TOWER_XY[0], sy * TOWER_XY[1], z0 - 7.0), (sx * TOWER_XY[0], sy * TOWER_XY[1], G.Z_PACK_TOP + 7.0), TUBE["6x4t"]["bore"] / 2, 32)
             for sx in (-1, 1) for sy in (-1, 1)]                     # the tower tubes run up the posts to z 42
    return [plate, deck] + posts + ribs, [hole, wires] + tubes


def front_pod():
    """the lidar's plate behind its back face (4 x M3 on a Ø51 circle: a placeholder pattern until Tianmu's drawing), a rib, the
    spines' and the rods' sockets"""
    n = L2_N; c = L2_BASE - n * 2.5
    u = np.array([0, 1.0, 0]); w = np.cross(n, u)
    plate = cyl(c - n * 2.0, c + n * 2.0, 32.0, 96)
    holes = []
    for k in range(4):
        ang = math.radians(45 + 90 * k)
        p = c + 25.5 * (math.cos(ang) * u + math.sin(ang) * w)
        holes.append(cyl(p - n * 4, p + n * 4, 1.7, 20))
    ribs = [box((L2_BASE[0] - 32, -3, G.Z_ARM - 5), (L2_BASE[0] - 1.0, 3, 8.0)),
            box((L2_BASE[0] - 32, -14, G.Z_ARM - 5), (L2_BASE[0] - 18, 14, G.Z_ARM + 5)),     # the rods' cross web
            box((L2_BASE[0] - 32, -12, G.Z_ARM - 14), (L2_BASE[0] - 14, 12, G.Z_ARM - 4))]     # the braces' lug
    return [plate] + ribs, holes


def back_pod():
    """the Pi's tray: floor under the Pi (its GMSL HAT stacked on it, the buck and the flow sensor under the floor), side posts,
    the front web with the spines' and rods' sockets"""
    x0, x1 = ELEC_X[0] - 4.0, ELEC_X[1] + 4.0
    body = [box((x0, -35, -68.5), (x1 + 6, 35, -65.5)),                  # floor (the Pi's posts stand on it)
            box((x1, -18, -68.5), (x1 + 6, 18, 8.0))]                     # front web, 4 ahead of the Pi
    for sy in (-1, 1):
        for xx in (x0, x1 - 52):
            body.append(box((xx, min(sy * 31, sy * 35), -68.5), (xx + 4, max(sy * 31, sy * 35), -41.0)))
    return body, []


def side_node(name, centre, studs, cam=None):
    """a side frame's printed node: a Ø20 ball (a capsule along x where two studs sit), the members' sockets, each ball stud's
    Ø14 boss with an M3 heat-set insert at its face, and the side camera's tab on the mid low nodes"""
    c = np.asarray(centre, float)
    xs = [s["base"][0] - c[0] for s in studs] + [0.0]
    body = [ball(c, NODE_R)]
    if max(xs) - min(xs) > 1:
        body += [cyl(c + [min(xs), 0, 0], c + [max(xs), 0, 0], NODE_R, 48), ball(c + [min(xs), 0, 0], NODE_R), ball(c + [max(xs), 0, 0], NODE_R)]
    holes = []
    for s in studs:
        b = np.asarray(s["base"], float); d = unit(s["dir"])
        body.append(cyl(b, b + d * STUD_L, INSERT["boss"] / 2, 40))
        holes.append(insert_hole(b + d * STUD_L, d))
    if cam is not None:
        body.append(box((c[0] - 8, c[1] - 4, cam), (c[0] + 8, c[1] + 4, c[2])))
    return body, holes


# ---------------------------------------------------------------- bought parts from V2 (by pose)
def v2_parts():
    return {p["name"]: p for p in json.load(open(os.path.join(ROOT, V2, "overseer_duet.assembly.json")))["parts"]}


def posed(p, T):
    P0 = np.array(p["pose"]) if p.get("pose") else np.eye(4)
    return (T @ P0).round(6).tolist()


def fs3_box(xc):
    h = np.array([FS3["depth"], FS3["width"], FS3["height"]]) / 2
    return trimesh.creation.box(extents=2 * h, transform=Tr(xc, 0, FS3["z"]))


def plan_clear(P):
    """least plan distance from these points to the four discs' edge (negative: over a disc)"""
    best = 1e9
    for mx, my in G.MOTORS:
        best = min(best, float((np.hypot(P[:, 0] - mx, P[:, 1] - my) - G.R).min()))
    return best


LIDAR_OPT_BEHIND_FACE = 3.0          # the FS3's optical centre behind its face (E, until Tianmu's drawing)


def l2_place():
    """the lidar's box centre x: the least that keeps it WASH_MARGIN outside the discs in plan and puts its optical centre 5 ahead
    of the front props' tips, so its 180 deg field (az +-90) has the props behind it"""
    m = fs3_box(0.0)
    pts = np.vstack([m.sample(4000), m.vertices])
    dx = max(150.0, G.A + G.R + 5.0 + LIDAR_OPT_BEHIND_FACE - FS3["depth"] / 2)
    while plan_clear(pts + [dx, 0, 0]) < G.WASH_MARGIN:
        dx += 0.5
    return dx, plan_clear(pts + [dx, 0, 0])


# ---------------------------------------------------------------- build
PLATE_POSE = {}
L2_BASE = None; L2_N = None; ELEC_X = None
BACK = ["Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)", "buck 12 V", "flow MTF-02P", "flow clip"]
DECK = ["power board", "power board keep-out", "FC MicoAir743-Lite", "UBEC 5 V", "ESC cap", "RX XR2", "light switch", "wires and plugs"]


def elec_least():
    """the back electronics' least x offset (as far forward as keeps them WASH_MARGIN outside the discs in plan)"""
    V2P = v2_parts(); pts = []
    for nm in BACK:
        p = V2P[nm]; m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh"); m.apply_transform(np.array(posed(p, Rz(180))))
        pts.append(np.vstack([m.vertices, m.sample(1500)]))
    P = np.vstack(pts)
    xe = -150.0
    while plan_clear(P + [xe, 0, 0]) < G.WASH_MARGIN + 8.0:            # + the back pod's floor and posts round them
        xe -= 0.5
    return xe


def side_layout(sy):
    """the side frame's nodes and members (left sy +1, right -1): a planar frame in y = sy * Y_SIDE, nodes at x 0 and +-X_SIDE,
    two levels; three 6 x 4 tubes along x = 0 into the tower (mid low to the mid collar, mid high to the top collar and down to
    the low collar), 3 mm rods from the low end nodes to the near motor pods"""
    side = "left" if sy > 0 else "right"
    Y = sy * G.Y_SIDE; zl, zh = G.Z_SIDE
    N = {f"{pos} {lev}": np.array([x, Y, z]) for pos, x in (("front", G.X_SIDE), ("mid", 0.0), ("rear", -G.X_SIDE))
         for lev, z in (("low", zl), ("high", zh))}
    nm = lambda k: f"side node {side} {k}"
    km = {1: 0, 2: 1, 3: 2, 4: 3}
    mot_f = 1 if sy > 0 else 4; mot_r = 2 if sy > 0 else 3
    M = [("front low", "mid low", "6x4"), ("mid low", "rear low", "6x4"), ("front high", "mid high", "6x4"),
         ("mid high", "rear high", "6x4"), ("front low", "front high", "6x4"), ("rear low", "rear high", "6x4"),
         ("mid low", "mid high", "6x4"), ("front low", "mid high", "6x4"), ("rear low", "mid high", "6x4")]
    core = [("mid low", "collar mid", np.array([0, sy * 34.0, G.Z_COLLAR["mid"]]), "6x4"),
            ("mid high", "collar top", np.array([0, sy * 34.0, G.Z_COLLAR["top"]]), "6x4"),
            ("mid high", "collar low", np.array([0, sy * 34.0, G.Z_COLLAR["low"]]), "6x4"),
            ("front low", f"motor pod {mot_f}", None, "3"), ("rear low", f"motor pod {mot_r}", None, "3")]
    return side, N, nm, M, core, km, (mot_f, mot_r)


def build(check=True, x_elec=None, l2_extra=0.0):
    global L2_BASE, L2_N, ELEC_X
    os.makedirs(MESH, exist_ok=True)
    for f in os.listdir(MESH):
        if f.endswith(".stl"):
            os.remove(os.path.join(MESH, f))
    MEMBERS.clear()
    V2P = v2_parts()
    parts = []
    printed = {}

    def add(name, group, mass, mesh, pose=None, **kw):
        row = dict(name=name, group=group, mass_g=round(float(mass), 2), pose=pose, mesh=mesh)
        row.update(kw); parts.append(row)

    # --- motors, props, plates (V2's meshes moved out by (A - 133.35) on each axis)
    for k, (mx, my) in enumerate(G.MOTORS):
        d = np.array([mx - np.sign(mx) * G.V2_A, my - np.sign(my) * G.V2_A, 0])
        T = Tr(*d)
        for nm, grp in ((f"motor {k + 1}", "props"), (f"prop {k + 1} (1045 swept)", "props")):
            p = V2P[nm]; add(nm, grp, p["mass_g"], p["mesh"], posed(p, T), tag=p.get("tag", "C"), material="bought",
                             cg=(np.array(p["cg"]) + d).round(2).tolist())
        p = V2P[f"motor plate {k + 1}"]
        PLATE_POSE[k] = posed(p, T)
        add(f"motor plate {k + 1}", "core", p["mass_g"], p["mesh"], PLATE_POSE[k], tag="M", material="pctg_cf", printed=True)

    # --- the pack upright in the centre (Ry -90, centred), its plug and the drone's XT60W-M on the tower's cap
    c_old = np.array([-110.95, 0.0, -104.0])
    Ry = np.array([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    c_rot = (Ry[:3, :3] @ c_old)
    zc = (G.Z_PACK_BOT + G.Z_PACK_TOP) / 2
    TP = Tr(-c_rot[0], -c_rot[1], zc - c_rot[2]) @ Ry
    for nm, grp in (("battery Zeee 4S 5200", "pack"), ("XT60W-F plug (pack's own)", "pack"), ("XT60W-M (drone side)", "electronics")):
        p = V2P[nm]
        cg = (TP @ np.r_[p["cg"], 1.0])[:3].round(2).tolist()
        add(nm, grp, p["mass_g"], p["mesh"], posed(p, TP), tag=p.get("tag", "C"), material="bought", cg=cg, swap=p.get("swap", False))

    # --- the lidar ahead, clear of the discs
    dxL, clrL = l2_place()
    dxL += l2_extra; clrL += l2_extra
    fpath = os.path.join(MESH, "fs3_placeholder.stl"); fs3_box(0.0).export(fpath)
    add(FS3["name"], "sensors", FS3["g"], f"{REL}/meshes/fs3_placeholder.stl", Tr(dxL, 0, 0).round(6).tolist(), tag="E",
        material="bought", cg=[round(dxL, 2), 0.0, FS3["z"]],
        note="Tianmu FS3 solid-state lidar, 180 x 135 deg, <= 160 g, < 7 W on the 12 V buck, HSMT to the GMSL HAT; box E until "
             "Tianmu's drawing")
    L2_BASE = np.array([dxL - FS3["depth"] / 2, 0.0, FS3["z"]]); L2_N = np.array([1.0, 0.0, 0.0])

    # --- electronics: the back (Pi 5 + GMSL HAT, 12 V buck, flow sensor) turned 180 (Pi ports aft); the power deck on the cap
    if x_elec is None:
        x_elec = elec_least()
    TE = Tr(x_elec, 0, 0) @ Rz(180)
    lo = []
    for nm in BACK:
        p = V2P[nm]
        T = (Tr(0, 0, -2.5) @ TE) if nm == "buck 12 V" else TE
        m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh"); m.apply_transform(np.array(posed(p, T)))
        lo.append(m.bounds)
        add(nm, "electronics", p["mass_g"], p["mesh"], posed(p, T), tag=p.get("tag", "C"),
            material=p.get("material", "bought"), cg=(T @ np.r_[p["cg"], 1.0])[:3].round(2).tolist(),
            printed=bool(p.get("printed")), opacity=p.get("opacity"))
        if nm == "Pi 5 + Active Cooler":
            pb = m.bounds
    lo = np.array(lo); ELEC_X = (float(lo[:, 0, 0].min()), float(lo[:, 1, 0].max()))
    hs = np.array(HAT["size"]); hc = np.array([(pb[0, 0] + pb[1, 0]) / 2, (pb[0, 1] + pb[1, 1]) / 2, pb[1, 2] + 2.0 + hs[2] / 2])
    trimesh.creation.box(extents=hs).export(os.path.join(MESH, "gmsl_hat_placeholder.stl"))
    add(HAT["name"], "electronics", HAT["g"], f"{REL}/meshes/gmsl_hat_placeholder.stl", Tr(*hc).round(6).tolist(), tag="E",
        material="bought", cg=np.round(hc, 2).tolist(), note="MAX9296A deserializer HAT on the Pi 5 (5 V), FAKRA Z from the FS3, "
        "22-pin CSI to the Pi; box E")
    los = []
    for nm in DECK[:-1]:
        p = V2P[nm]; m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh"); m.apply_transform(np.array(posed(p, np.eye(4))))
        los.append(m.bounds)
    los = np.array(los); g0 = np.r_[(los[:, 0, :2].min(0) + los[:, 1, :2].max(0)) / 2, los[:, 0, 2].min()]
    TD = Tr(-g0[0], -g0[1], DECK_Z + 0.5 - g0[2])
    for nm in DECK:
        p = V2P[nm]
        if nm == "wires and plugs":
            add(nm, "electronics", p["mass_g"], None, None, tag="E", material="bought", cg=[0.0, 0.0, DECK_Z + 6.0],
                note="the harness, lumped at the power deck (the motor leads to the four pods, the pack lead, the Pi's 5 V)")
            continue
        add(nm, "electronics", p["mass_g"], p["mesh"], posed(p, TD), tag=p.get("tag", "C"),
            material=p.get("material", "bought"), cg=(TD @ np.r_[p["cg"], 1.0])[:3].round(2).tolist(),
            printed=bool(p.get("printed")), opacity=p.get("opacity"))
    add("GMSL cable (HSMT to FAKRA Z)", "electronics", GMSL_CABLE_G, None, None, tag="E", material="bought",
        cg=[round((L2_BASE[0] + ELEC_X[1]) / 2, 1), 0.0, float(G.Z_ARM)], note="about 0.6 m along the spines (E)")

    # --- members (carbon): socket bottoms as their ends
    zf, zt = G.Z_COLLAR["mid"], G.Z_COLLAR["top"]
    pod_ends = {}            # motor pod k -> list of (direction, radius, name, other end point, kind, other part, role)
    for k, (mx, my) in enumerate(G.MOTORS):
        e = np.array([mx, my]) / np.hypot(mx, my)
        member(f"arm {k + 1}", STRUCT["arm"], (e[0] * 36, e[1] * 36, zf), (mx - e[0] * 13, my - e[1] * 13, zf), "collar mid", f"motor pod {k + 1}", "arm")
    for jn, sgn, pod in (("front", 1, "front pod"), ("back", -1, "back pod")):
        xb = L2_BASE[0] - 7.0 if sgn > 0 else ELEC_X[1] + 7.0
        for z, col in ((zf, "collar mid"), (zt, "collar top")):
            member(f"{jn} spine {'low' if z == zf else 'high'}", STRUCT["spine"], (sgn * 34.0, 0, z), (xb, 0, z), col, pod, "spine")
    # pod rods: each pod to its two near motor pods (lateral bracing of the pods, the motors tied fore and aft), 3 mm
    for k, (mx, my) in enumerate(G.MOTORS):
        pod = "front pod" if mx > 0 else "back pod"
        tgt = np.array((L2_BASE[0] - 25.0, np.sign(my) * 9.0, zf) if mx > 0 else (ELEC_X[1] + 7.0, np.sign(my) * 12.0, zf))
        pod_ends.setdefault(k, []).append((f"{pod} rod {k + 1}", STRUCT["pod_rod"], tgt, pod, "pod rod"))
    # arm braces: a 6 x 4 tube under each arm (a 3 mm rod buckles under 50 N handling at the pod: frame_open.py), from the low collar's corner up to the motor pod under the arm's socket (a triangle in
    # the arm's vertical plane, in the arm's plan shadow: core A's a4, V2's arm), and a 6 x 4 brace under each pod's spines
    for k, (mx, my) in enumerate(G.MOTORS):
        e = np.array([mx, my]) / np.hypot(mx, my)
        member(f"arm brace {k + 1}", STRUCT["arm_brace"], (e[0] * 44, e[1] * 44, G.Z_COLLAR["low"]),
               (mx - e[0] * 12, my - e[1] * 12, G.Z_ARM - 10.0), "collar low", f"motor pod {k + 1}", "arm brace")
    for sy in (1, -1):
        for nm_, sg, P in (("front", 1, (L2_BASE[0] - 26.0, sy * POD_BRACE_Y[1], G.Z_ARM - 11.0)),
                           ("back", -1, (ELEC_X[1] + 7.0, sy * POD_BRACE_Y[1], -64.0))):
            yc = pod_brace_y(P[0])
            member(f"{nm_} pod brace {'left' if sy > 0 else 'right'}", STRUCT["pod_brace"], (sg * 40.0, sy * yc, G.Z_COLLAR["low"]), P,
                   "collar low", f"{nm_} pod", "pod brace")
    # side frames
    SIDE = {}
    for sy in (1.0, -1.0):
        side, N, nm, M, core, km, mots = side_layout(sy)
        SIDE[side] = N
        axes = {k: [] for k in N}                    # node -> [(dir, radius, tag)]
        for a_, b_, kind in M:
            axes[a_].append((unit(N[b_] - N[a_]), TUBE[kind]["bore"] / 2, ("m", a_, b_, kind)))
            axes[b_].append((unit(N[a_] - N[b_]), TUBE[kind]["bore"] / 2, ("m", b_, a_, kind)))
        for a_, part, P, kind in core:
            if P is None:
                k = int(part.split()[-1]) - 1
                P = np.array([G.MOTORS[k][0], G.MOTORS[k][1], zf])
            axes[a_].append((unit(P - N[a_]), TUBE[kind]["bore"] / 2, ("c", a_, part, kind, P)))
        studs = {k: [] for k in N}
        for name, node, bx, d, pk, st in STUDS:
            d = np.array(d) * [1, sy, 1]
            studs[node].append(dict(name=name, base=N[node] + [bx, 0, 0], dir=d, peak=pk, static=st))
            axes[node].append((unit(d), INSERT["hole"] / 2, ("s",)))
        ends = {}
        for k, ax in axes.items():
            off = offsets([a[0] for a in ax], [a[1] for a in ax], NODE_R + 2.0)
            for (d, r, tag), o in zip(ax, off):
                if tag[0] in ("m", "c"):
                    ends[(k, tag[2])] = N[k] + d * o
        for a_, b_, kind in M:
            member(f"side {side} {a_} to {b_}", kind, ends[(a_, b_)], ends[(b_, a_)], nm(a_), nm(b_), "side")
        for a_, part, P, kind in core:
            if part.startswith("motor pod"):
                k = int(part.split()[-1]) - 1
                pod_ends.setdefault(k, []).append((f"side rod {side} {a_}", kind, ends[(a_, part)], nm(a_), "side rod"))
            else:
                member(f"side {side} {a_} to {part}", kind, P, ends[(a_, part)], part, nm(a_), "side")
        SIDE[side + " studs"] = studs
    # the motor pods' rods: socket bottoms off the hub far enough to clear the arm's bore
    for k, lst in pod_ends.items():
        mx, my = G.MOTORS[k]; c = np.array([mx, my, zf])
        arm = [m_ for m_ in MEMBERS if m_["name"] == f"arm {k + 1}"][0]
        dirs = [unit(arm["a"] - arm["b"])] + [unit(np.asarray(t[2]) - c) for t in lst]
        radii = [TUBE["6x4"]["bore"] / 2] + [TUBE[t[1]]["bore"] / 2 for t in lst]
        off = offsets(dirs, radii, 13.0)
        for (nm_, kind, P, other, role), d, o in zip(lst, dirs[1:], off[1:]):
            member(nm_, kind, c + d * o, P, f"motor pod {k + 1}", other, role)
    for i, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        c = np.array([sx * TOWER_XY[0], sy * TOWER_XY[1]])
        for lo_, hi_ in (("low", "mid"), ("mid", "top")):
            member(f"tower tube {i + 1} {lo_}-{hi_}", STRUCT["tower"], (c[0], c[1], G.Z_COLLAR[lo_] - (3.0 if lo_ == "low" else 0.0)),
                   (c[0], c[1], G.Z_COLLAR[hi_]), f"collar {lo_}", f"collar {hi_}", "tower")
        member(f"tower tube {i + 1} top-cap", STRUCT["tower"], (c[0], c[1], G.Z_COLLAR["top"]),
               (c[0], c[1], G.Z_PACK_TOP + 7.0), "collar top", "pack cap", "tower")

    # --- cameras: the sides under the side frames' mid low nodes, the rear behind the back pod
    cams = {}
    for nm, sy in (("camera left", 1.0), ("camera right", -1.0)):
        p = V2P[nm]; c0 = np.array(p["cg"])
        tgt = np.array([0.0, sy * G.Y_SIDE, G.Z_SIDE[0] - 30.0])
        T = Tr(*(tgt - c0))
        m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh"); m.apply_transform(np.array(posed(p, T)))
        cams["left" if sy > 0 else "right"] = float(m.bounds[1, 2])
        add(nm, "sensors", p["mass_g"], p["mesh"], posed(p, T), tag="C", material="bought", cg=tgt.round(2).tolist())
    p = V2P["camera rear"]; T = Tr(ELEC_X[0] - 12.0 - (-274.9), 0, 0)
    add("camera rear", "sensors", p["mass_g"], p["mesh"], posed(p, T), tag="C", material="bought",
        cg=(T @ np.r_[p["cg"], 1.0])[:3].round(2).tolist())

    # --- printed parts
    def save(name, man, group, note, material="pctg"):
        path = os.path.join(MESH, name.replace(" ", "_") + ".stl")
        tm(man).export(path)
        mass = float(man.volume()) * RHO
        printed[name] = dict(path=path, mass=mass)
        add(name, group, mass, f"{REL}/meshes/{os.path.basename(path)}", None, tag="C", material=material, printed=True,
            note=note, print_file=f"{REL}/meshes/{os.path.basename(path)}")
        return mass

    for k in range(4):
        body, holes = motor_pod(k)
        boss, bore = sockets_of(f"motor pod {k + 1}")
        save(f"motor pod {k + 1}", diff(union(body + boss), holes + bore), "pods",
             "the motor's mount under V2's plate: hub, four M3 inserts, the arm, pod rod and side rod sockets")
    for lev in ("low", "mid", "top"):
        body, holes = collar(lev)
        boss, bore = sockets_of(f"collar {lev}")
        save(f"collar {lev}", diff(union(body + boss), holes + bore), "core", f"the pack tower's {lev} collar")
    body, holes = pack_cap()
    boss, bore = sockets_of("pack cap")
    save("pack cap", diff(union(body + boss), holes + bore), "core",
         "the tower's cap and the power deck: the drone's XT60W-M over the upright pack, the ESC board and FC on top")
    body, holes = front_pod()
    boss, bore = sockets_of("front pod")
    save("front pod", diff(union(body + boss), holes + bore), "pods",
         "the lidar's plate (placeholder M3 pattern until Tianmu's drawing), the spines' and rods' sockets")
    body, holes = back_pod()
    boss, bore = sockets_of("back pod")
    save("back pod", diff(union(body + boss), holes + bore), "pods",
         "the Pi's tray (the GMSL HAT on the Pi, the buck and flow sensor under): floor, posts, the spines' and rods' web")
    for side in ("left", "right"):
        N = SIDE[side]; studs = SIDE[side + " studs"]
        for k, c in N.items():
            nm = f"side node {side} {k}"
            cam = cams[side] if k == "mid low" else None
            body, holes = side_node(nm, c, studs[k], cam)
            boss, bore = sockets_of(nm)
            save(nm, diff(union(body + boss), holes + bore), "core",
                 "a side frame node: the tubes' sockets" + (", ball studs for the side bumper's shocks" if studs[k] else "")
                 + (", the side camera's tab" if cam is not None else ""))

    # carbon: one mesh per kind and role
    groups = {}
    for m_ in MEMBERS:
        groups.setdefault((m_["kind"], m_["role"]), []).append(m_)
    carbon_rows = []
    for (kind, role), ms in groups.items():
        t = TUBE[kind]
        man = union([cyl(m_["a"], m_["b"], t["d"] / 2, 20) for m_ in ms])
        L = sum(float(np.linalg.norm(m_["b"] - m_["a"])) for m_ in ms)
        g = L * math.pi / 4 * (t["d"] ** 2 - t["di"] ** 2) * RHO_CF + 0.08 * 2 * len(ms)
        nm = f"carbon {'6 x 4 tube' if kind == '6x4' else '3 mm rod'}: {role}s ({len(ms)})"
        path = os.path.join(MESH, f"carbon_{kind}_{role.replace(' ', '_')}.stl"); tm(man).export(path)
        add(nm, "carbon", g, f"{REL}/meshes/{os.path.basename(path)}", None, tag="C", material="carbon")
        for m_ in ms:
            carbon_rows.append(dict(name=m_["name"], section=kind, role=role, a=m_["part_a"], b=m_["part_b"],
                                    ends=[m_["a"].round(2).tolist(), m_["b"].round(2).tolist()],
                                    exposed_mm=round(float(np.linalg.norm(m_["b"] - m_["a"])), 1),
                                    cut_mm=round(float(np.linalg.norm(m_["b"] - m_["a"])), 1)))
    studs_out = {s: SIDE[s + " studs"] for s in ("left", "right")}
    return parts, printed, carbon_rows, dict(l2_dx=dxL, l2_clear=clrL, x_elec=x_elec, elec_x=ELEC_X, studs=studs_out)


def mass_cg(parts):
    M = 0.0; S = np.zeros(3); Mp = 0.0; Sp = np.zeros(3)
    for p in parts:
        g = p["mass_g"]
        if p.get("cg") is not None:
            c = np.array(p["cg"], float)
        else:
            m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh")
            if p.get("pose"):
                m.apply_transform(np.array(p["pose"]))
            c = m.center_mass if m.is_volume else m.bounds.mean(0)
            p["cg"] = np.round(c, 2).tolist()
        M += g; S += g * c
        if not p.get("swap"):
            Mp += g; Sp += g * c
    return M, S / M, Mp, Sp / Mp


def balance(iters=4):
    """the lidar and the back electronics start at their least places (the lidar's optical centre ahead of the front tips, the
    electronics WASH_MARGIN outside the discs); the lidar goes forward if the tail is heavy, the electronics go back if the nose
    is, a few secant steps to x CG 0; the pack is on the axis, so pack out holds too"""
    xe0 = elec_least()
    parts, *_ = build(check=False, x_elec=xe0)
    M, cg, *_ = mass_cg(parts)
    if cg[0] <= 0:
        front = sum(p["mass_g"] for p in parts if p["name"] in (FS3["name"], "front pod"))
        var, x, kw = "l2", max(0.0, -cg[0] * M / front), lambda v: dict(x_elec=xe0, l2_extra=v)
    else:
        back = sum(p["mass_g"] for p in parts if p["name"] in BACK + [HAT["name"], "back pod", "camera rear"])
        var, x, kw = "xe", xe0 - cg[0] * M / back, lambda v: dict(x_elec=v)
    xp, fp = (0.0 if var == "l2" else xe0), cg[0]
    for _ in range(iters):
        parts, *_ = build(check=False, **kw(x))
        M, cg, *_ = mass_cg(parts)
        if abs(cg[0]) < 0.05 or abs(cg[0] - fp) < 1e-6:
            break
        x, xp, fp = x - cg[0] * (x - xp) / (cg[0] - fp), x, cg[0]
    return (x, xe0) if var == "l2" else (0.0, x)


def wash_share():
    """blocked share of the four discs (plan; members under the props, the motor's own shadow r < 16 left out), x 0.87 as its
    thrust loss (structure.py's rule, E)"""
    area = 0.0
    for m in MEMBERS:
        a, b = m["a"], m["b"]
        if max(a[2], b[2]) > -8 or m["role"] == "arm brace":       # the arm braces run straight under the arms (their plan shadow)
            continue
        t = np.linspace(0, 1, 400); P = a[None, :2] + t[:, None] * (b - a)[None, :2]
        inside = np.zeros(len(t), bool)
        for mx, my in G.MOTORS:
            r = np.hypot(P[:, 0] - mx, P[:, 1] - my)
            inside |= (r < G.R) & (r > 16.0)
        area += TUBE[m["kind"]]["d"] * np.linalg.norm((b - a)[:2]) * inside.mean()
    share = area / (4 * math.pi * G.R ** 2)
    return share, 0.87 * share


def stud_frame():
    try:
        return json.load(open(os.path.join(HERE, "results/frame_open.json")))
    except Exception:
        return {}


def hardpoints(info):
    """the side bumpers' ball studs on the side frames: M3 heat-set insert at each Ø14 boss's face, the line of action and loads
    from the bumper's file, the frame model's index under each peak load (frame_open.py)"""
    fr = stud_frame().get("studs", {})
    out = []
    for side, studs in info["studs"].items():
        for node, lst in studs.items():
            for s in lst:
                d = unit(s["dir"]); face = np.asarray(s["base"]) + d * STUD_L
                nm = f"{side} {s['name']}"
                out.append(dict(name=nm, side=side, part=f"side node {side} {node}", at=np.round(face, 2).tolist(),
                                base=np.round(s["base"], 2).tolist(), toward_shell=np.round(d, 3).tolist(),
                                load_dir_on_core=np.round(-d, 3).tolist(), load_peak_N=s["peak"], load_static_N=s["static"],
                                kind="M3 ball stud in an M3 heat-set insert (Ø4.0 x 6) at the face of a Ø14 boss, 18 from the node's centre",
                                frame_index_at_peak=fr.get(nm, {}).get("index"), tag="C (positions), loads E/F from the bumper",
                                bar_block=("the anti-tilt bar's bearing block sits on this pad too, %.1f N either way along the stud (the "
                                           "bumper's file)" % BAR_PEAK_N) if s["name"].startswith("inner") else None))
    return dict(source=BUMPER_SRC + ": the eight studs and their loads; positions moved onto the open core's side frames (DEFAULT "
                "until the bumper worker writes new ones: it is moving the shells outward, clear of the wash)",
                frame="each side: a planar frame of 6 x 4 tubes in the plane y = +-%.1f, nodes at x 0 and +-%.0f, z %.2f and %.2f; "
                      "three 6 x 4 tubes along x = 0 between the props into the pack tower's collars, 3 mm rods from the low end "
                      "nodes to the near motor pods" % (G.Y_SIDE, G.X_SIDE, *G.Z_SIDE),
                clear_of_wash_mm=round(min(G.wash_gap(p["at"][0], p["at"][1]) for p in out), 1),
                keep_clear_note="the shell's rods to the core: 32 mm at rest, 25.6 in hits (the bumper's file); the side frames' "
                                "outer faces are at y +-%.1f" % (G.Y_SIDE + NODE_R),
                count=len(out), points=out)


SPACING = os.path.join(ROOT, "duet/conquest/spacing/spacing.json")


def spacing_loss(gap=None):
    """the props' interaction loss at equal power for this gap on a square X, read off duet/conquest/spacing/spacing.json's curve
    (published hover tests, E; aero.py's open-prop numbers are not used: spacing.json's aero_py_check), with the extra mass the
    wider frame costs against a 0 mm gap (spacing.py's own frame estimate, E)"""
    gap = G.GAP if gap is None else gap
    try:
        d = json.load(open(SPACING))
    except Exception:
        return dict(note="spacing.json not found")
    cv = d["curve"]; xs = [c["gap_mm"] for c in cv]
    out = {b: round(float(np.interp(gap, xs, [c["X_loss_pct"][b] for c in cv])), 2) for b in ("central", "low", "high")}
    if abs(gap - d["pick"]["gap_mm"]) < 0.5:
        out = dict(d["pick"]["loss_pct"])           # the pick's own rounded numbers
    return dict(loss_pct=out, extra_mass_vs_0_gap_g=round(float(np.interp(gap, xs, [c["extra_mass_X_g"] for c in cv])), 1),
                hover_optimum=d.get("hover_optimum_central"), tag="E",
                source="duet/conquest/spacing/spacing.json curve (published hover tests), interpolated at the gap")


def summary(parts, M, cg, Mp, cgp):
    """mass and hover against V2, the V2 page's method (duet/tests/propulsion.py); the arms' and rods' blockage as the cage factor"""
    share, wash = wash_share()
    inter = spacing_loss()
    cage = 1.0 / ((1 - wash) * (1 - inter.get("loss_pct", {}).get("central", 0.0) / 100))
    T = PR.load_tables()["tables"]["x2216_880_1045"]
    hv = PR.hover(T, M, 4, cage, 24.0, 14.8, 76.96, 0.8, 880)
    groups = {}
    for p in parts:
        groups[p["group"]] = groups.get(p["group"], 0.0) + p["mass_g"]
    span = 2 * G.A + G.D
    return dict(mass_g=dict(value=round(M, 1), tag="C/E", by_group={k: round(v, 1) for k, v in groups.items()}),
                cg_pack_in=dict(value=np.round(cg, 2).tolist(), horizontal_mm=round(float(np.hypot(cg[0], cg[1])), 2), tag="C/E"),
                cg_pack_out=dict(value=np.round(cgp, 2).tolist(), horizontal_mm=round(float(np.hypot(cgp[0], cgp[1])), 2), tag="C/E"),
                props=dict(gap_tip_to_tip_mm=G.GAP, gap_D=round(G.GAP / G.D, 3), spacing_mm=G.S, motor_diagonal_mm=round(2 * math.sqrt(2) * G.A, 1),
                           prop_span_mm=span, tag="C", note="the gap is a parameter (CB_GAP, geom.py)"),
                interaction=inter,
                wash_blocked_share=round(share, 4), wash_loss=round(wash, 4), cage_thrust_factor=round(cage, 4),
                hover_min=dict(value=round(hv["hover_min"], 2), tag="E", hover_W=round(hv["W_pack"], 1), rpm=round(hv["rpm"])),
                v2=dict(mass_g=2353.9, hover_min=8.68, tag="E", source="duet/results/overseer_duet.json T1, T2"))


def pack_places():
    """upright in the middle vs flat under (along x), on the open core: both stay outside the discs in plan, so the earlier
    comparison's other terms decide (results/pack_place.json, ducted study: pack-only grams and height)"""
    up = G.wash_gap(G.PACK_H / 2, G.PACK_W / 2)
    under = G.wash_gap(G.PACK_L / 2, G.PACK_W / 2)
    return dict(upright=dict(clear_of_discs_mm=round(up, 1), z=[G.Z_PACK_BOT, G.Z_PACK_TOP], pack_only_g=42.0, height_mm=141.5),
                under_x=dict(clear_of_discs_mm=round(under, 1), z=[-128.0, -80.0], pack_only_g=105.0, height_mm=152.0),
                pick="upright (DEFAULT): no blockage either way; 63 g lighter and 10 mm lower overall; the CG stays on the axis "
                     "pack in and out", tag="C (clearances), M/E (grams, heights: the ducted study's pack_place.py)")


def write_assembly(parts, carbon, M, cg, summ, info):
    props = [dict(centre=[mx, my, 0.0], axis=[0, 0, 1], r_mm=G.R, half_t_mm=7.0, motor=f"motor {k + 1}") for k, (mx, my) in enumerate(G.MOTORS)]
    asm = dict(name="conquest_core_b", machine="conquest",
               title="The Conquest core: four open props spaced out, the pack upright in the middle, bumper side frames",
               cg_ref=[0.0, 0.0, 0.0], thrust_axis=[0, 0, 1], cg_tol_mm=3.0,
               openings=[dict(part="battery Zeee 4S 5200", axis=[0, 0, -1], note="the pack swaps straight down out of the tower"),
                         dict(part=FS3["name"], axis=[1.0, 0.0, 0.0], fov_deg=list(FS3["fov"]),
                              note="180 x 135 deg about +x (az +-90, el +-67.5): fs3_field.py")],
               parts=parts, props=props,
               propulsion=dict(motor="SunnySky X2216 II 880KV", kv=880, prop="1045", cells=4, pack_mAh=5200, pack_Wh=76.96,
                               chemistry="lipo", cage_thrust_factor=summ["cage_thrust_factor"],
                               note="cage factor = 1 / ((1 - the arms' and rods' blockage) x (1 - the props' interaction loss)): design.py wash_share and spacing_loss (E)"),
               mass_total_g=round(M, 1), cg=np.round(cg, 2).tolist(), carbon=carbon, hardpoints=f"{REL}/hardpoints.json",
               design_params=dict(D=G.D, R=G.R, GAP=G.GAP, A=G.A, SPACING=G.S, WASH_MARGIN=G.WASH_MARGIN, Z_ARM=G.Z_ARM,
                                  PACK_Z=[G.Z_PACK_BOT, G.Z_PACK_TOP], STRUCT=STRUCT, X_ELEC=round(float(info["x_elec"]), 2),
                                  LIDAR_X=info["l2_dx"], SIDE=dict(Y=round(G.Y_SIDE, 2), X=G.X_SIDE, Z=list(G.Z_SIDE))),
               summary=summ)
    json.dump(asm, open(os.path.join(HERE, "conquest_core_b.assembly.json"), "w"), indent=1, default=float)


def solid_checks(printed, jobs=2):
    """nox/solid_check.py on every printed file (nice 10); results/solid_check.json"""
    import concurrent.futures as cf
    files = sorted({v["path"] for v in printed.values()})
    only = os.environ.get("CB_ONLY")
    if only:
        files = [f for f in files if any(o in f for o in only.split(","))]

    def one(f):
        r = subprocess.run(["nice", "-n", "10", sys.executable, os.path.join(ROOT, "nox/solid_check.py"), f],
                           capture_output=True, text=True)
        txt = (r.stdout + r.stderr).strip()
        return os.path.relpath(f, ROOT), ("PASS" if "PASS" in txt and "FAIL" not in txt else "FAIL"), txt[-700:]
    with cf.ThreadPoolExecutor(jobs) as ex:
        res = list(ex.map(one, files))
    path = os.path.join(HERE, "results/solid_check.json")
    old = json.load(open(path)) if (only and os.path.exists(path)) else {}
    old.update({f: dict(result=r, info=i) for f, r, i in res})
    json.dump(old, open(path, "w"), indent=1)
    return old


def main():
    check = "--no-check" not in sys.argv
    if os.environ.get("CB_L2X"):
        l2x, x_e = float(os.environ["CB_L2X"]), float(os.environ["CB_XELEC"])
    else:
        l2x, x_e = balance()
    parts, printed, carbon, info = build(check, x_elec=x_e, l2_extra=round(l2x, 1))
    M, cg, Mp, cgp = mass_cg(parts)
    print(f"mass {M:.1f} g, CG {np.round(cg, 2)}, pack out {Mp:.1f} g CG {np.round(cgp, 2)}; x_elec {x_e:.1f}; lidar x {info['l2_dx']} (+{l2x:.1f})")
    for k, v in printed.items():
        print(f"  {k:32s} {v['mass']:6.1f} g")
    json.dump(dict(parts=parts, carbon=carbon, info={k: v for k, v in info.items() if k != "studs"}, mass=M, cg=cg.tolist()),
              open(os.path.join(HERE, "results/build.json"), "w"), indent=1, default=float)
    summ = summary(parts, M, cg, Mp, cgp)
    summ["lidar"] = dict(name=FS3["name"], centre_x_mm=round(info["l2_dx"], 1), forward_of_least_clear_mm=round(l2x, 1),
                         x_elec=round(x_e, 1), clear_of_discs_mm=round(float(info["l2_clear"]), 1), tag="C")
    summ["pack_place"] = pack_places()
    write_assembly(parts, carbon, M, cg, summ, info)
    json.dump(hardpoints(info), open(os.path.join(HERE, "hardpoints.json"), "w"), indent=1, default=float)
    print(json.dumps(summ, indent=1, default=float))
    if check:
        sc = solid_checks(printed)
        bad = [f for f, r in sc.items() if r["result"] != "PASS"]
        print("solid check:", len(sc) - len(bad), "PASS of", len(sc), "; FAIL:", bad)


if __name__ == "__main__":
    main()
