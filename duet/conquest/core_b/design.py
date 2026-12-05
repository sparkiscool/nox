"""The Conquest core (Spark 5 Dec): four ducted props packed tight, the pack upright in the diamond between the ducts, the L2 at the
front, the electronics at the back to balance it, ducts and carbon tubes for structure, hard points on both sides for the side
bumper shells.

Draws every printed part (manifold3d), places V2's bought parts (motors, props, pack, L2, V1 electronics models, cameras) by pose
on V2's own meshes, writes the assembly, the hard points and the mass / CG / hover summary, and runs nox/solid_check.py on every
printed file (DEFAULT pitch 0.25; --no-check to skip).

    python3 -m duet.conquest.core_b.design [--no-check]

Frame: x nose, y left, z up, prop plane z 0, thrust centre the origin; mm, g, N. Tags: C drawn here, M mesh, E estimate, P measured.
"""
import json, math, os, subprocess, sys
import numpy as np
import manifold3d as mf
import trimesh

from duet.conquest.core_b import geom as G
from duet.conquest.core_b import aero
from duet.tests import propulsion as PR

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
REL = "duet/conquest/core_b"
V2 = "duet/overseer"
MESH = os.path.join(HERE, "meshes")
RHO = 1.21e-3                        # PCTG g / mm3 (duet/lib/materials.py)
RHO_CF = 1.55e-3                     # carbon g / mm3 (E, as duet/lib/design.py)
SEG = 48

# structure (structure.py's pick, DEFAULT; the alternatives are in NOTES.md)
STRUCT = dict(arm="6x4", side_strut="3", under="6x4", junc_strut=None, pod_brace="3", tower_rod="3")
TUBE = {"6x4": dict(d=6.0, di=4.0, bore=6.2, wall=3.0, depth=24.0), "3": dict(d=3.0, di=0.0, bore=3.2, wall=2.4, depth=15.0)}
INSERT = dict(hole=4.0, depth=6.0, boss=14.0)     # Ruthex M3 heat-set insert (V2's: Ø4.0 x 5.7, E)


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


def Mx():
    return np.diag([1.0, -1, 1, 1])


def jets(zlo=-400.0, zhi=400.0, r=G.RI):
    """the four ducts' insides and their jets (no printed part may enter)"""
    return union([cyl((mx, my, zlo), (mx, my, zhi), r, 180) for mx, my in G.MOTORS])


def skins(r=G.RO + 0.2):
    """the four ducts' outer walls over their depth (lips to the throat's top)"""
    return union([cyl((mx, my, G.Z_DBOT - 1.0), (mx, my, G.Z_LIPTOP + 1.0), r, 180) for mx, my in G.MOTORS])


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
            boss.append(cyl(P - u * 2.4, mouth, t["bore"] / 2 + t["wall"], 32))
            bore.append(cyl(P - u * 0.01, mouth + u * 3.0, t["bore"] / 2, 32))
    return boss, bore


def insert_hole(p, n, depth=INSERT["depth"]):
    p, n = np.asarray(p, float), np.asarray(n, float); n = n / np.linalg.norm(n)
    return cyl(p - n * depth, p + n * 2.0, INSERT["hole"] / 2, 24)


# ---------------------------------------------------------------- the duct quarters
def duct_profile(lip=True):
    pts = []
    sk = mf.CrossSection.square([G.WALL, G.H_DUCT]).translate([G.RI, G.Z_DBOT])
    parts = [sk]
    if lip:
        cx, cz = G.RI + G.LIP, G.Z_THROAT
        th = np.linspace(math.pi / 2, math.pi, 24)
        outer = [(cx + G.LIP * math.cos(t), cz + G.LIP * math.sin(t)) for t in th]
        inner = [(cx + (G.LIP - G.WALL) * math.cos(t), cz + (G.LIP - G.WALL) * math.sin(t)) for t in th[::-1]]
        parts.append(mf.CrossSection([outer + inner]))
    cs = parts[0]
    for p in parts[1:]:
        cs = cs + p
    return cs


def duct_quarter(inner=False):
    """one 90 deg piece of a duct, in the duct's own frame (centre at the origin), from 0 to 90 deg"""
    m = duct_profile().revolve(360, 90.0)
    if inner:
        # the diamond-side quarter (180..270 in place): the lip cut back round the pack tower (radius TOWER_R about the drone's
        # centre, which sits at (-A, -A) from this duct when the piece is turned to 180..270); built here at 0..90 so the
        # tower sits at (+A, +A) in this frame
        m = m - cyl((G.A, G.A, G.Z_THROAT + 0.6), (G.A, G.A, 60.0), G.TOWER_R + 2.0, 96)
    return m


# ---------------------------------------------------------------- parts (each in the drone frame, one per print file)
def junction_front():
    """the front junction, between ducts 1 and 4 at (A, 0): a foot bar under the ducts (below their bottoms, between the jets),
    two posts in the V notches bonded to both skins, top stubs at the spines' level; sockets: tower spines (inner), pod spines
    (outer), the pod braces' ends stay on the end splices. Drawn at the front; the back, left and right are the same part turned."""
    a = G.A
    zf, zt = G.Z_ARM, 3.0
    body = [box((a - 60, -3.5, zf - 6.0), (a + 60, 3.5, zf + 6.0))]
    for sg in (-1.0, 1.0):
        body.append(box((a + sg * 51 - 3.5, -16, zf), (a + sg * 51 + 3.5, 16, zt + 5.0)))
    m = union(body)
    m = diff(m, [jets(), skins(), box((a - 80, -40, G.Z_THROAT), (a + 80, 40, 80))])
    return m


def splice(kind):
    """an outer splice at a duct's side (kind 'side', at (A, A + RO)) or end (kind 'end', at (A + RO, A)), drawn on duct 1:
    a post bonded to the skin's outside, a foot below the duct bottom with the motor strut's socket facing in and a hard point
    facing out, a top pad with a hard point at the spines' level (side) or the pod brace socket (end)"""
    a = G.A
    if kind == "side":
        n = np.array([0, 1.0, 0]); t = np.array([1.0, 0, 0]); p0 = np.array([a, a + G.RO, 0])
    else:
        n = np.array([1.0, 0, 0]); t = np.array([0, 1.0, 0]); p0 = np.array([a + G.RO, a, 0])
    zf, zt = G.Z_ARM, 3.0
    c_in = p0 - n * (G.RO - G.RI)                       # the duct's inner face
    def obox(c, du, dn, z0, z1):
        lo = c - t * du + n * 0 + np.array([0, 0, z0]); hi = c + t * du + n * dn + np.array([0, 0, z1])
        return box(np.minimum(lo, hi), np.maximum(lo, hi))
    body = [obox(p0, 7.0, 9.0, zf - 7.0, zt + 7.0),                 # the post on the skin
            obox(c_in, 9.0, 20.0, zf - 7.0, zf + 7.0)]               # the foot (under the duct)
    holes = [insert_hole(p0 + n * 9.0 + np.array([0, 0, zt]), n), insert_hole(c_in + n * 20.0 + np.array([0, 0, zf]), n)]
    body.append(cyl(p0 + n * 6.0 + [0, 0, zt], p0 + n * 9.0 + [0, 0, zt], INSERT["boss"] / 2, 40))
    m = union(body)
    m = diff(m, [jets(), cyl((a, a, G.Z_DBOT - 0.5), (a, a, G.Z_LIPTOP + 2), G.RO + 0.15, 180)] + holes)
    return m


def motor_pod(k):
    """the motor's mount under V2's PCTG-CF motor plate: a hub, four M3 insert bosses under the plate's lugs, the members'
    sockets (X arm in, side strut out, under-brace down-in)"""
    mx, my = G.MOTORS[k]
    z0, z1 = G.Z_ARM - 8.0, G.Z_PLATE[0]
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
    """a pack tower collar: a square ring round the upright pack (47 x 48, 1.3 clearance a side), wall 3.0, the corner rods'
    sockets and the members' sockets"""
    z = G.Z_COLLAR[level]; h = 14.0
    wi, li = G.PACK_W / 2 + 1.3, G.PACK_H / 2 + 1.3
    ring = box((-li - 3, -wi - 3, z - h / 2), (li + 3, wi + 3, z + h / 2)) - box((-li, -wi, z - h), (li, wi, z + h))
    return [ring], []


def pack_cap():
    """the tower's cap over the upright pack: a 3.0 plate holding the drone's XT60W-M (the pack's plug mates on the way up)"""
    z0 = G.Z_PACK_TOP + 0.5
    plate = box((-33.0, -33.5, z0), (33.0, 33.5, z0 + 3.0))
    hole = box((-6.0, -9.0, z0 - 1), (6.0, 9.0, z0 + 4))
    return [plate], [hole]


def front_pod():
    """the L2's plate (4 x M3 on its Ø51 bolt circle, behind its base plane) and the two pod spines' sockets"""
    n = L2_N; c = L2_BASE - n * 2.5
    u = np.array([0, 1.0, 0]); w = np.cross(n, u)
    plate = cyl(c - n * 2.0, c + n * 2.0, 32.0, 96)
    holes = []
    for k in range(4):
        ang = math.radians(45 + 90 * k)
        p = c + 25.5 * (math.cos(ang) * u + math.sin(ang) * w)
        holes.append(cyl(p - n * 4, p + n * 4, 1.7, 20))
    ribs = [box((L2_BASE[0] - 32, -3, G.Z_ARM - 5), (L2_BASE[0] - 8, 3, 8.0))]
    return [plate] + ribs, holes


def back_pod():
    """the electronics tray: floor under the Pi, shelf for the power deck, four posts, the spines' wall at its front"""
    x0, x1 = ELEC_X[0] - 4.0, ELEC_X[1] + 4.0
    body = [box((x0, -33, -68.0), (x1, 33, -65.5)),                      # floor (the Pi's posts stand on it)
            box((x0, -33, -43.5), (x1 - 46, 33, -41.0)),                 # shelf (UBEC, cap, RX, switch)
            box((x1 - 4, -8, G.Z_ARM - 7), (x1, 8, 8.0))]                 # front web: the spines' sockets
    for sy in (-1, 1):
        for xx in (x0, x1 - 52):
            body.append(box((xx, sy * 33 - (4 if sy > 0 else 0), -68.5), (xx + 4, sy * 33 + (0 if sy > 0 else 4), -41.0)))
    return body, []


# ---------------------------------------------------------------- bought parts from V2 (by pose)
def v2_parts():
    return {p["name"]: p for p in json.load(open(os.path.join(ROOT, V2, "overseer_duet.assembly.json")))["parts"]}


def posed(p, T):
    P0 = np.array(p["pose"]) if p.get("pose") else np.eye(4)
    return (T @ P0).round(6).tolist()


def l2_place():
    """the L2 moved forward from V2's place until its body clears the ducts (skins, lips, jets) by 5 mm or more"""
    V2P = v2_parts()["Unitree L2"]
    m = trimesh.load(os.path.join(ROOT, V2P["mesh"]), force="mesh")
    pts = np.vstack([m.sample(4000, ), m.vertices])
    def clear(dx):
        P = pts + [dx, 0, 0]; best = 1e9
        for mx, my in G.MOTORS:
            r = np.hypot(P[:, 0] - mx, P[:, 1] - my)
            env = np.where(P[:, 2] > G.Z_THROAT, G.RI + G.LIP + 0.5, np.where(P[:, 2] >= G.Z_DBOT, G.RO, G.RI))
            ok = (P[:, 2] > G.Z_LIPTOP + 1)
            gap = np.where(ok, 1e9, r - env)
            best = min(best, float(gap.min()))
        return best
    dx = 0.0
    while clear(dx) < 5.0:
        dx += 0.5
    return dx, clear(dx)


# ---------------------------------------------------------------- build
PLATE_POSE = {}
L2_BASE = None; L2_N = None; ELEC_X = None


def build(check=True, x_elec=None):
    global L2_BASE, L2_N, ELEC_X
    os.makedirs(MESH, exist_ok=True)
    MEMBERS.clear()
    V2P = v2_parts()
    parts = []                                              # assembly rows
    printed = {}                                            # name -> (manifold, mass)

    def add(name, group, mass, mesh, pose=None, **kw):
        row = dict(name=name, group=group, mass_g=round(float(mass), 2), pose=pose, mesh=mesh)
        row.update(kw); parts.append(row)

    # --- motors, props, plates (V2's meshes moved in by (A - 133.35) on each axis)
    for k, (mx, my) in enumerate(G.MOTORS):
        d = np.array([mx - np.sign(mx) * G.V2_A, my - np.sign(my) * G.V2_A, 0])
        T = Tr(*d)
        for nm, grp in ((f"motor {k + 1}", "props"), (f"prop {k + 1} (1045 swept)", "props")):
            p = V2P[nm]; add(nm, grp, p["mass_g"], p["mesh"], posed(p, T), tag=p.get("tag", "C"), material="bought",
                             cg=(np.array(p["cg"]) + d).round(2).tolist())
        p = V2P[f"motor plate {k + 1}"]
        PLATE_POSE[k] = posed(p, T)
        add(f"motor plate {k + 1}", "core", p["mass_g"], p["mesh"], PLATE_POSE[k], tag="M", material="pctg_cf", printed=True)

    # --- the pack upright in the diamond (Ry -90, centred), its plug and the drone's XT60W-M on the tower's cap
    c_old = np.array([-110.95, 0.0, -104.0])
    Ry = np.array([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    c_rot = (Ry[:3, :3] @ c_old)
    zc = (G.Z_PACK_BOT + G.Z_PACK_TOP) / 2
    TP = Tr(-c_rot[0], -c_rot[1], zc - c_rot[2]) @ Ry
    for nm, grp in (("battery Zeee 4S 5200", "pack"), ("XT60W-F plug (pack's own)", "pack"), ("XT60W-M (drone side)", "electronics")):
        p = V2P[nm]
        cg = (TP @ np.r_[p["cg"], 1.0])[:3].round(2).tolist()
        add(nm, grp, p["mass_g"], p["mesh"], posed(p, TP), tag=p.get("tag", "C"), material="bought", cg=cg, swap=p.get("swap", False))

    # --- the L2 forward to clear the ducts
    dxL, clrL = l2_place()
    TL = Tr(dxL, 0, 0)
    p = V2P["Unitree L2"]
    add("Unitree L2", "sensors", p["mass_g"], p["mesh"], posed(p, TL), tag="C", material="bought",
        cg=(np.array(p["cg"]) + [dxL, 0, 0]).round(2).tolist())
    L2_BASE = np.array([231.85 + dxL, 0.0, -20.0]); L2_N = np.array([math.cos(math.radians(15)), 0, -math.sin(math.radians(15))])

    # --- electronics: V2's power deck and Pi turned 180 deg (Pi ports aft), moved to the back pod; x_elec balances the drone
    ELEC = ["Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)", "power board", "power board keep-out", "FC MicoAir743-Lite",
            "UBEC 5 V", "ESC cap", "RX XR2", "light switch", "buck 12 V", "flow MTF-02P", "flow clip", "wires and plugs"]
    if x_elec is None:
        x_elec = -262.0
    TE = Tr(x_elec, 0, 0) @ Rz(180)
    lo = []
    for nm in ELEC:
        p = V2P[nm]
        m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh"); m.apply_transform(np.array(posed(p, TE)))
        lo.append(m.bounds)
        add(nm, "electronics", p["mass_g"], p["mesh"], posed(p, TE), tag=p.get("tag", "C"),
            material=p.get("material", "bought"), cg=(TE @ np.r_[p["cg"], 1.0])[:3].round(2).tolist(),
            printed=bool(p.get("printed")), opacity=p.get("opacity"))
    lo = np.array(lo); ELEC_X = (float(lo[:, 0, 0].min()), float(lo[:, 1, 0].max()))

    # --- cameras: sides at the side junctions, rear at the back pod
    for nm, T in (("camera left", Tr(-28.13, -30.0, 0)), ("camera right", Tr(-28.13, 30.0, 0)),
                  ("camera rear", Tr(ELEC_X[0] - 12.0 - (-274.9), 0, 0))):
        p = V2P[nm]
        add(nm, "sensors", p["mass_g"], p["mesh"], posed(p, T), tag="C", material="bought",
            cg=(T @ np.r_[p["cg"], 1.0])[:3].round(2).tolist())

    # --- members (carbon): socket bottoms as their ends
    a = G.A; zf, zt = G.Z_ARM, 3.0
    for k, (mx, my) in enumerate(G.MOTORS):
        e = np.array([mx, my]) / np.hypot(mx, my)
        sx, sy = np.sign(mx), np.sign(my)
        member(f"arm {k + 1}", STRUCT["arm"], (e[0] * 36, e[1] * 36, zf), (mx - e[0] * 13, my - e[1] * 13, zf), "collar mid", f"motor pod {k + 1}", "arm")
        if STRUCT.get("side_strut"):
            member(f"side strut {k + 1}", STRUCT["side_strut"], (mx, my + sy * 12, zf), (mx, sy * (a + G.RI + 2.0), zf),
                   f"motor pod {k + 1}", f"side splice {k + 1}", "arm")
        if STRUCT.get("under"):
            member(f"under-brace {k + 1}", STRUCT["under"], (e[0] * 34, e[1] * 34, G.Z_COLLAR["low"]),
                   (mx - e[0] * 13, my - e[1] * 13, zf - 7.0), "collar low", f"motor pod {k + 1}", "arm")
    for jn, (jx, jy) in G.J.items():
        u = np.array([jx, jy, 0]) / a
        for z, col in ((zf, "collar mid"), (zt, "collar top")):
            member(f"spine {jn} {'low' if z == zf else 'high'}", "6x4", u * 34 + [0, 0, z], u * (a - 72 + 24) + [0, 0, z],
                   col, f"junction {jn}", "spine")
    for jn, sgn, pod in (("front", 1, "front pod"), ("back", -1, "back pod")):
        for z in (zf, zt):
            if pod == "front":
                xb = L2_BASE[0] - 5.0 + (z - L2_BASE[2]) * math.tan(math.radians(15)) - 28.0
            else:
                xb = ELEC_X[1] + 4.0 - 28.0 + 28.0
            member(f"{jn} pod spine {'low' if z == zf else 'high'}", "6x4", (sgn * (a + 72 - 24), 0, z),
                   (xb if pod == "front" else -(-xb), 0, z), f"junction {jn}", pod, "pod")
    for k, (mx, my) in enumerate(G.MOTORS):
        if STRUCT.get("pod_brace"):
            pod = "front pod" if mx > 0 else "back pod"
            tgt = (L2_BASE[0] - 25.0, np.sign(my) * 6.0, zf) if mx > 0 else (ELEC_X[1] - 10.0, np.sign(my) * 24.0, zf)
            member(f"{pod} brace {k + 1}", STRUCT["pod_brace"], (mx + np.sign(mx) * (G.RI + 4.0), my, zf), tgt,
                   f"end splice {k + 1}", pod, "pod")
    for i, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        c = np.array([sx * 30.0, sy * 30.5])
        for lo_, hi_ in (("low", "mid"), ("mid", "top")):
            member(f"tower rod {i + 1} {lo_}-{hi_}", STRUCT["tower_rod"], (c[0], c[1], G.Z_COLLAR[lo_] + 1.0),
                   (c[0], c[1], G.Z_COLLAR[hi_] - 1.0), f"collar {lo_}", f"collar {hi_}", "tower")
        member(f"tower rod {i + 1} top-cap", STRUCT["tower_rod"], (c[0], c[1], G.Z_COLLAR["top"] + 1.0),
               (c[0], c[1], G.Z_PACK_TOP + 2.0), "collar top", "pack cap", "tower")

    # --- printed parts
    def save(name, man, group, note, count_pose=None, material="pctg", print_down=None):
        path = os.path.join(MESH, name.replace(" ", "_") + ".stl")
        t = tm(man); t.export(path)
        mass = float(man.volume()) * RHO
        printed[name] = dict(path=path, mass=mass)
        for nm, pose in (count_pose or [(name, None)]):
            add(nm, group, mass, f"{REL}/meshes/{os.path.basename(path)}", pose, tag="C", material=material, printed=True,
                note=note, print_file=f"{REL}/meshes/{os.path.basename(path)}")
        return mass

    # duct quarters: plain (12) and diamond-side (4)
    q = duct_quarter(); qi = duct_quarter(inner=True)
    plain, inner = [], []
    for k, (mx, my) in enumerate(G.MOTORS):
        base = 0 if (mx > 0 and my > 0) else 90 if (mx < 0 and my > 0) else 180 if (mx < 0 and my < 0) else 270
        for j in range(4):
            ang = base + 90 * j
            pose = (Tr(mx, my, 0) @ Rz(ang)).round(6).tolist()
            (inner if j == 2 else plain).append((f"duct {k + 1} quarter {j + 1}", pose))
    save("duct quarter", q, "core", "a 90 deg piece of a duct: 2.0 skin, quarter-round lip r 15; 12 printed", plain)
    save("duct quarter inner", qi, "core", "the diamond-side quarter, the lip cut back round the pack tower; 4 printed", inner)

    # junctions (front drawn, the others turned), with their members' sockets
    jbase = junction_front()
    for jn, ang in (("front", 0), ("left", 90), ("back", 180), ("right", 270)):
        boss, bore = sockets_of(f"junction {jn}")
        m = diff(union([jbase.transform(Rz(ang)[:3, :].tolist())] + boss), bore + [jets()])
        save(f"junction {jn}", m, "core", "the shared joint of two ducts: foot bar under them, posts in the notches bonded to both skins, the spines' sockets")
    # splices
    for k, (mx, my) in enumerate(G.MOTORS):
        M_ = np.diag([np.sign(mx), np.sign(my), 1.0, 1.0])
        for kind in ("side", "end"):
            base = splice(kind)
            if np.linalg.det(M_[:3, :3]) < 0:
                base = base.transform(M_[:3, :].tolist())
            else:
                base = base.transform(M_[:3, :].tolist())
            boss, bore = sockets_of(f"{kind} splice {k + 1}")
            m = diff(union([base] + boss), bore + [jets(r=G.RI - 0.01) if False else None])
            save(f"{kind} splice {k + 1}", m, "core", f"the {kind} splice of duct {k + 1}: joins two quarters, bonded on the skin; "
                 + ("two side hard points (M3 inserts), the motor strut's socket" if kind == "side" else "one side hard point, the pod brace's socket"))
    # motor pods
    for k in range(4):
        body, holes = motor_pod(k)
        boss, bore = sockets_of(f"motor pod {k + 1}")
        save(f"motor pod {k + 1}", diff(union(body + boss), holes + bore), "pods", "the motor's mount under V2's plate: hub, four M3 inserts, the arm sockets")
    # collars
    for lev in ("low", "mid", "top"):
        body, holes = collar(lev)
        boss, bore = sockets_of(f"collar {lev}")
        save(f"collar {lev}", diff(union(body + boss), holes + bore), "core", f"the pack tower's {lev} collar")
    body, holes = pack_cap()
    boss, bore = sockets_of("pack cap")
    save("pack cap", diff(union(body + boss), holes + bore), "core", "the tower's cap: holds the drone's XT60W-M over the upright pack")
    # pods
    body, holes = front_pod()
    boss, bore = sockets_of("front pod")
    save("front pod", diff(union(body + boss), holes + bore + [jets(), skins()]), "pods", "the L2's plate on its Ø51 M3 circle, the pod spines' sockets")
    body, holes = back_pod()
    boss, bore = sockets_of("back pod")
    save("back pod", diff(union(body + boss), holes + bore + [jets(), skins()]), "pods", "the electronics tray: floor, shelf, posts, the spines' wall")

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
        nm = f"carbon {'6 x 4 tube' if kind == '6x4' else '3 mm rod'}: {role} ({len(ms)})"
        path = os.path.join(MESH, f"carbon_{kind}_{role}.stl"); tm(man).export(path)
        add(nm, "carbon", g, f"{REL}/meshes/{os.path.basename(path)}", None, tag="C", material="carbon")
        for m_ in ms:
            carbon_rows.append(dict(name=m_["name"], section=kind, role=role, a=m_["part_a"], b=m_["part_b"],
                                    ends=[m_["a"].round(2).tolist(), m_["b"].round(2).tolist()],
                                    exposed_mm=round(float(np.linalg.norm(m_["b"] - m_["a"])), 1),
                                    cut_mm=round(float(np.linalg.norm(m_["b"] - m_["a"])), 1)))
    return parts, printed, carbon_rows, dict(l2_dx=dxL, l2_clear=clrL, x_elec=x_elec, elec_x=ELEC_X)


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


def balance():
    """x_elec so the CG sits on the thrust axis (x) with the pack in (CG x is linear in x_elec: two builds); the pack is on the
    axis, so pack out holds too"""
    xs, cs = [-262.0, -292.0], []
    for x in xs:
        parts, *_ = build(check=False, x_elec=x)
        cs.append(mass_cg(parts)[1][0])
    return xs[0] - cs[0] * (xs[1] - xs[0]) / (cs[1] - cs[0])


def hardpoints(parts):
    """the side bumpers' mounts: M3 heat-set inserts (Ø4.0 x 6 in a Ø14 boss), each with its outward normal; the load each is
    checked for is structure.py's bumper case (711 N in the side plane: straight in, 30 deg up, 30 deg down, E)"""
    out = []
    a = G.A
    for k, (mx, my) in enumerate(G.MOTORS):
        sy = float(np.sign(my)); sx = float(np.sign(mx))
        side = "left" if sy > 0 else "right"
        for lev, p in (("top", (mx, sy * (a + G.RO + 9.0), 3.0)), ("foot", (mx, sy * (a + G.RI + 20.0), G.Z_ARM))):
            out.append(dict(name=f"{side} side splice {k + 1} {lev}", part=f"side splice {k + 1}", at=[round(float(v), 2) for v in p],
                            normal=[0.0, sy, 0.0], kind="M3 insert, Ø14 boss", side=side,
                            path="post on the duct skin, foot to the motor strut and the motor pod, the X arm to the tower"))
        p = (mx + sx * (G.RI + 20.0), my, G.Z_ARM)
        out.append(dict(name=f"{side} end splice {k + 1} foot", part=f"end splice {k + 1}", at=[round(float(v), 2) for v in p],
                        normal=[0.0, sy, 0.0], kind="M3 insert, Ø14 boss", side=side,
                        path="foot to the pod brace and the duct ring (structure.py checks it sideways)"))
    return dict(tags="positions C, loads E", count=len(out),
                load_case="711 N (E) into one mount, in the side plane: straight in, 30 deg up, 30 deg down (structure.py bumper "
                          "case); two side bumper shells, left and right (Spark 5 Dec)", points=out)


def summary(parts, M, cg, Mp, cgp):
    """mass and hover against V2, the V2 page's method (duet/tests/propulsion.py), the duct's thrust and the arm blockage as the
    cage factor"""
    name, h, rl, Ld, th = aero.PICK
    Gd = aero.duct_G(h, rl, Ld, th, G.TIP, G.S)
    Gd = float(Gd[0] if isinstance(Gd, (tuple, list)) else Gd)
    try:
        st = json.load(open(os.path.join(HERE, "results/structure.json")))
        pick = [r for r in st.get("options", st.get("arms", [])) if r.get("picked")]
        wash = (pick[0]["wash_loss_pct"] if pick else 1.5) / 100.0
    except Exception:
        wash = 0.015
    cage = 1.0 / (Gd * (1 - wash))
    T = PR.load_tables()["tables"]["x2216_880_1045"]
    hv = PR.hover(T, M, 4, cage, 24.0, 14.8, 76.96, 0.8, 880)
    m_duct = 4 * aero.duct_mass(G.RI, h, rl, Ld, th)
    hv_open = PR.hover(T, M - m_duct, 4, 1.0 / (1 - wash), 24.0, 14.8, 76.96, 0.8, 880)
    groups = {}
    for p in parts:
        groups[p["group"]] = groups.get(p["group"], 0.0) + p["mass_g"]
    return dict(mass_g=dict(value=round(M, 1), tag="C/E", by_group={k: round(v, 1) for k, v in groups.items()}),
                cg_pack_in=dict(value=np.round(cg, 2).tolist(), horizontal_mm=round(float(np.hypot(cg[0], cg[1])), 2), tag="C/E"),
                cg_pack_out=dict(value=np.round(cgp, 2).tolist(), horizontal_mm=round(float(np.hypot(cgp[0], cgp[1])), 2), tag="C/E"),
                duct=dict(name=name, thrust_at_equal_power=round(Gd, 3), tag="E"), wash_loss=round(wash, 4),
                cage_thrust_factor=round(cage, 4),
                hover_min=dict(value=round(hv["hover_min"], 2), tag="E", hover_W=round(hv["W_pack"], 1), rpm=round(hv["rpm"])),
                hover_min_ducts_off=dict(value=round(hv_open["hover_min"], 2), tag="E", note="the same core with the ducts' grams and thrust off"),
                v2=dict(mass_g=2353.9, hover_min=8.68, tag="E", source="duet/results/overseer_duet.json T1, T2"))


def write_assembly(parts, carbon, M, cg, summ, info):
    props = [dict(centre=[mx, my, 0.0], axis=[0, 0, 1], r_mm=G.R, half_t_mm=7.0, motor=f"motor {k + 1}",
                  duct=dict(r_in=G.RI, wall=G.WALL, z=[G.Z_DBOT, G.Z_THROAT], lip_r=G.LIP)) for k, (mx, my) in enumerate(G.MOTORS)]
    asm = dict(name="conquest_core_b", machine="conquest",
               title="The Conquest core: four ducted props packed tight, the pack upright in the centre",
               cg_ref=[0.0, 0.0, 0.0], thrust_axis=[0, 0, 1], cg_tol_mm=3.0,
               openings=[dict(part="battery Zeee 4S 5200", axis=[0, 0, -1], note="the pack swaps straight down out of the tower"),
                         dict(part="Unitree L2", axis=[0.9659, 0.0, -0.2588], half_angle_deg=90.0,
                              note="the forward hemisphere, 15 deg down: nothing of the drone ahead of its base plane")],
               parts=parts, props=props,
               propulsion=dict(motor="SunnySky X2216 II 880KV", kv=880, prop="1045", cells=4, pack_mAh=5200, pack_Wh=76.96,
                               chemistry="lipo", cage_thrust_factor=summ["cage_thrust_factor"],
                               note="cage factor = 1 / (duct thrust at equal power x (1 - arm blockage)), aero.py and structure.py (E)"),
               mass_total_g=round(M, 1), cg=np.round(cg, 2).tolist(), carbon=carbon, hardpoints=f"{REL}/hardpoints.json",
               design_params=dict(D=G.D, R=G.R, TIP=G.TIP, RI=G.RI, WALL=G.WALL, A=G.A, SPACING=G.S, TIP_TO_TIP=G.TIP_TO_TIP,
                                  Z_THROAT=G.Z_THROAT, H_DUCT=G.H_DUCT, LIP=G.LIP, Z_ARM=G.Z_ARM,
                                  PACK_Z=[G.Z_PACK_BOT, G.Z_PACK_TOP], STRUCT=STRUCT, X_ELEC=round(float(info["x_elec"]), 2),
                                  L2_DX=info["l2_dx"]),
               summary=summ)
    json.dump(asm, open(os.path.join(HERE, "conquest_core_b.assembly.json"), "w"), indent=1, default=float)


def solid_checks(printed, jobs=2):
    """nox/solid_check.py on every printed file, two at a time (nice 15); results/solid_check.json"""
    import concurrent.futures as cf
    files = sorted({v["path"] for v in printed.values()})
    only = os.environ.get("CB_ONLY")
    if only:
        files = [f for f in files if any(o in f for o in only.split(","))]

    def one(f):
        r = subprocess.run(["nice", "-n", "15", sys.executable, os.path.join(ROOT, "nox/solid_check.py"), f],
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
    x_e = float(os.environ["CB_XELEC"]) if os.environ.get("CB_XELEC") else balance()
    parts, printed, carbon, info = build(check, x_elec=x_e)
    M, cg, Mp, cgp = mass_cg(parts)
    print(f"mass {M:.1f} g, CG {np.round(cg, 2)}, pack out {Mp:.1f} g CG {np.round(cgp, 2)}; x_elec {x_e:.1f}; L2 dx {info['l2_dx']}")
    for k, v in printed.items():
        print(f"  {k:28s} {v['mass']:6.1f} g")
    json.dump(dict(parts=parts, carbon=carbon, info=info, mass=M, cg=cg.tolist()), open(os.path.join(HERE, "results/build.json"), "w"), indent=1, default=float)
    summ = summary(parts, M, cg, Mp, cgp)
    summ["l2"] = dict(moved_forward_mm=info["l2_dx"], clear_of_ducts_mm=round(float(info["l2_clear"]), 1), tag="C")
    write_assembly(parts, carbon, M, cg, summ, info)
    json.dump(hardpoints(parts), open(os.path.join(HERE, "hardpoints.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1, default=float))
    if check:
        sc = solid_checks(printed)
        bad = [f for f, r in sc.items() if r["result"] != "PASS"]
        print("solid check:", len(sc) - len(bad), "PASS of", len(sc), "; FAIL:", bad)


if __name__ == "__main__":
    main()
