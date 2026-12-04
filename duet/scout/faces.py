"""Raised bumper faces and full uncut domes (step 25, Spark 4 Dec: "okay lets use those designs for the new v2 for both drones,
keep in mind we need to stay as conpact and lightweight as possible still"; the bumper research's pick, project folder
duet/bumper-research README "The pick" 1 and "Bumpers"). The face (a 45 deg dish), the insert and the washer ring come from the
bumper worker's spec, duet/bumpers/interface.json v2 ("face", "insert", "scout"); this module draws them on the build's nodes.

Frame of every function here: the node centre at the origin, z the bumper axis (away from the drone).

The face: a flat floor at z_f (r <= floor_r 6.5), a 45 deg cone up and out to the face edge (r 8.5) at z_b = z_f + 2.0, the
pedestal (a 2.0 land round the edge) with its side straight down 1.0 and a 45 deg cone in to the node body; a Ruthex M3 insert under the floor (pilot 4.0 x 7,
3.0 of PCTG round it), a PCTG washer ring on the floor (od 8, bore 4.0, 2.2 tall). Nothing of the node over the dome's underside
(flat on the floor, then 45 deg up and out) inside the dome's footprint.

The dome is drawn by duet/bumpers. Until its file lands, `dome_solid` is a stand-in from the spec's ring numbers (sphere R,
crown H over z_b, gyroid rho) on that underside, with the hole round the ring, the TPU shelf under the washer and the screw's
counterbore: its mass, crush law and contact reach are E (the column model of duet/lib/bumper.py on the dish). Lengths C.
"""
import os, json
import numpy as np

from duet.lib import geom as G
from duet.lib import bumper as BU
from duet.lib import dome_model as DM

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SPEC = os.path.join(ROOT, "duet", "bumpers", "interface.json")
SEG = 72
RING_GAP = 0.2               # the dome's hole round the PCTG washer ring (radial)
CB_R = 12.0 / 2 + 0.5        # the dome's counterbore over the 12 x 1 washer (washer + 0.5 a side, as bumper.py)
SHELF = 0.2                  # the TPU shelf stands this far over the ring's top (its squeeze under the washer)
WASHER_T, HEAD_H = 1.0, 1.65  # M3 x 12 x 1 washer, M3 button head (ISO 7380)
SCREW = "M3 x 8 button (ISO 7380)"
WASHER = "M3 washer 12 x 1"
INSERT = "M3 heat-set insert"
ROOM_H = 40.0                # the dome's room over the floor (past any crown)
LAND = 2.0                   # the pedestal's flat land round the dish edge (4 Dec): with the side at the edge itself (r 8.5) the
#                              45 deg dish left a knife rim, 0 to 1.0 thick (0.7 normal), and every faced node failed the solid
#                              check (a 1.0 wall, loose specks); 2.0 out, the rim is 2.1 thick normal to the dish (Hard rules: nothing
#                              under 2.0). The dome's underside stays the spec's (45 deg from the floor's edge), clear of the land.


def spec():
    """the bumper worker's face spec, the Scout's part of it: face, insert, washer ring, rings (dome numbers), nodes by name"""
    J = json.load(open(SPEC))
    return dict(face=J["face"], insert=J["insert"], ring=J["scout"]["washer_ring"], retention=J["scout"]["retention"],
                floor_over_bores=float(J.get("floor_over_bores", 2.0)), chosen=J["scout"].get("chosen_by_scout_worker") or {},
                rings=dict(T=J["domes"]["scout_T"], B=J["domes"]["scout_B"]),
                nodes={r["node"]: r for r in J["scout"]["nodes"]})


def dims(sp):
    F, I, W = sp["face"]["dish"], sp["insert"], sp["ring"]
    return dict(R_FLOOR=float(F["floor_r"]["scout"]), RISE=float(F["rise"]), R_FACE=float(F["face_r"]["scout"]),
                PILOT_D=float(I["pilot_d"]), PILOT_L=float(I["pilot_depth"]), BOSS=float(I["boss_wall"]),
                RING_OD=float(W["od"]), RING_ID=float(W["bore"]), RING_H=float(W["height_over_floor"]))


def z_pick(sp, n, mode="chosen"):
    """the floor's height: "chosen" the heights the Scout picked (the first spec's lowest, 4 Dec, DEFAULT), "lowest" the dish
    spec's own lowest, "today" over today's socket starts"""
    r = sp["nodes"][n]
    if mode == "today":
        return float(r["z_f"])
    if mode == "lowest":
        return float(r["lowest_if_sockets_move"]["z_f"])
    return float(sp["chosen"][n])


def seg_dist(a0, a1, b0, b1, n=40):
    t = np.linspace(0.0, 1.0, n)
    A = a0[None, :] + t[:, None] * (a1 - a0)[None, :]
    B = b0[None, :] + t[:, None] * (b1 - b0)[None, :]
    return float(np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=-1)))


def stop_for_insert(sp, zf, w, bore_r, depth, stop, step=0.25):
    """the least socket start (from the node centre, along the socket's unit axis w in the node frame) at or past `stop` that
    keeps the boss wall (3.0) between the insert's pilot and the bore"""
    d = dims(sp)
    p0, p1 = np.array([0.0, 0.0, zf - d["PILOT_L"]]), np.array([0.0, 0.0, zf])
    need = d["PILOT_D"] / 2 + d["BOSS"] + bore_r
    s = float(stop)
    while seg_dist(p0, p1, w * s, w * (s + depth)) < need:
        s += step
        assert s < stop + 20.0, "no socket start clears the insert"
    return s


def face_add(sp, zf, r_in=3.0):
    """the solid the face adds to the node: the pedestal (a flat land LAND wide round the face edge r 8.5 at z_b, its side
    straight down 1.0, then a 45 deg cone in to r_in) and the insert's boss (pilot + 3.0, down to the pilot's bottom + 3.0)"""
    d = dims(sp); zb = zf + d["RISE"]
    ro = d["R_FACE"] + LAND
    h = ro - r_in
    side = G.cyl([0, 0, zb - 1.0], [0, 0, zb], ro, seg=SEG)
    cone = G.cyl([0, 0, zb - 1.0 - h], [0, 0, zb - 1.0], r_in, ro, seg=SEG)
    boss = G.cyl([0, 0, zf - d["PILOT_L"] - d["BOSS"]], [0, 0, zf], d["PILOT_D"] / 2 + d["BOSS"], seg=48)
    return G.union([side, cone, boss])


def room(sp, zf, keep_r, down=0.0):
    """the dome's room: over the floor (r <= floor_r) and over the 45 deg cone up and out from it, inside r keep_r; `down`
    lowers it along the axis (a clearance check)"""
    d = dims(sp); z0 = zf - down
    h = keep_r - d["R_FLOOR"]
    return G.union([G.cyl([0, 0, z0], [0, 0, z0 + h], d["R_FLOOR"], keep_r, seg=SEG),
                    G.cyl([0, 0, z0 + h - 1e-3], [0, 0, z0 + ROOM_H], keep_r, seg=SEG)])


def face_cuts(sp, zf, keep_r):
    """the dish and the dome's room, and the insert's pilot"""
    d = dims(sp)
    pilot = G.cyl([0, 0, zf - d["PILOT_L"]], [0, 0, zf + 0.01], d["PILOT_D"] / 2, seg=32)
    return [room(sp, zf, keep_r), pilot]


def washer_ring(sp, zf):
    """the PCTG ring on the floor round the insert: the washer's stop (od 8, bore 4.0, 2.2 over the floor)"""
    d = dims(sp)
    return G.diff(G.cyl([0, 0, zf - 0.01], [0, 0, zf + d["RING_H"]], d["RING_OD"] / 2, seg=48),
                  [G.cyl([0, 0, zf - 1.0], [0, 0, zf + d["RING_H"] + 1.0], d["RING_ID"] / 2, seg=32)])


def dome_solid(sp, zf, ring):
    """the stand-in dome: the sphere R with its crown at z_b + H, on the dish's underside (flat on the floor to floor_r, then
    45 deg up and out), less the hole round the washer ring and the counterbore over the shelf"""
    d = dims(sp); zb = zf + d["RISE"]
    R, H = float(ring["R"]), float(ring["H"])
    ball = G.sphere([0, 0, zb + H - R], R, 120)
    under = G.union([G.cyl([0, 0, zf], [0, 0, zf + R + 2.0], d["R_FLOOR"], d["R_FLOOR"] + R + 2.0, seg=120)])
    body = ball ^ under
    return G.diff(body, [G.cyl([0, 0, zf - 1.0], [0, 0, zf + d["RING_H"] + SHELF], d["RING_OD"] / 2 + RING_GAP, seg=48),
                         G.cyl([0, 0, zf + d["RING_H"] + SHELF], [0, 0, zb + H + 2.0], CB_R, seg=64)])


def head_top(sp, zf):
    """the screw head's top over the node centre: the ring's top, the washer, the head"""
    return zf + dims(sp)["RING_H"] + WASHER_T + HEAD_H


def columns(sp, zf, ring, n=90):
    """the dome's TPU columns (the bumper column model): r, outer z, bottom z, hard (over the PCTG dish), rho"""
    d = dims(sp); zb = zf + d["RISE"]
    R, H, rho = float(ring["R"]), float(ring["H"]), float(ring["rho"])
    g = np.linspace(-R, R, n); dx = g[1] - g[0]
    x, y = np.meshgrid(g, g); x = x.ravel(); y = y.ravel(); r = np.hypot(x, y)
    zo = zb + H - R + np.sqrt(np.maximum(R * R - r * r, 0.0))
    zu = zf + np.maximum(r - d["R_FLOOR"], 0.0)                  # the floor, then the 45 deg underside
    keep = (r < R) & (zo > zu + 0.05) & (r >= CB_R)               # no TPU in the counterbore
    return dict(r=r[keep], zo=zo[keep], zb=zu[keep], hard=r[keep] <= d["R_FACE"], rho=np.full(int(keep.sum()), rho),
                dA=dx * dx, crown=zb + H)


def law_full(sp, zf, ring, n_w=70):
    """[(mm, N)] crown travel to force: the columns crushed in turn (bumper.py's law); the columns over the dish bottom on it,
    the rest (past the face edge) carry K_FREE of the plateau; the law stops where the crown meets the screw head"""
    c = columns(sp, zf, ring)
    sp_ = dict(mat="tpu")
    Hc = c["zo"] - c["zb"]
    i0 = int(np.argmin(c["r"]))
    w_end = min(0.95 * Hc[i0] + (c["crown"] - c["zo"][i0]), c["crown"] - head_top(sp, zf))
    out = []
    for w in np.linspace(0.0, w_end, n_w)[1:]:
        dd = w - (c["crown"] - c["zo"])
        m = dd > 0
        eps = np.clip(np.where(m, dd / Hc, 0.0), 0.0, 0.99)
        s = BU.stress(sp_, eps, c["rho"])
        sig = np.where(c["hard"], s, np.minimum(s, BU.K_FREE * BU.plateau(sp_, c["rho"])))
        out.append((float(w), float(np.sum(np.where(m, sig, 0.0)) * c["dA"])))
    return out


def law(sp, zf, ring, n=12):
    return [list(p) for p in DM.thin(law_full(sp, zf, ring), n)]


def mass(solid, ring, shelf_v):
    """grams (E): the lattice body at its infill with one wall of skin (bumper.py's rule), the shelf under the washer solid"""
    V, A = float(solid.volume()), float(solid.surface_area())
    rw = BU.RHO_TPU * 1e-3
    skin = min(A * BU.SKIN, V)
    return rw * (skin + (V - skin) * float(ring["rho"])) + rw * (1.0 - float(ring["rho"])) * shelf_v
