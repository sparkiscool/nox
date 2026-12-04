"""Raised-face domes and feet, v2 (bumper research pick, 4 Dec; Spark 4 Dec: "okay lets use those designs for the new v2 for
both drones, keep in mind we need to stay as conpact and lightweight as possible still").

One full uncut TPU dome (or foot) per node on a raised PCTG face beside the socket collars: no slot, no cut-to-fit. The node
keeps a flat face at z_f over its centre (z along the bumper axis, away from the drone), a shallow cup in it (pocket radius
R_POCKET, depth H_CUP) whose rim has a 45 deg undercut lip LIP wide: the dome's TPU plug snaps under it (side and peel
capture), M3 heat-set inserts (Ruthex M3 x 5.7, Ø4.0 x 7 deep, on hand) sit under the floor with a 3.0 wall. The dome's base
is the rim's top plane z_b = z_f + H_CUP, at least CLEAR over every socket collar inside the dome's footprint (so nothing is
ever cut out of it). Retention: Scout one M3 through a 12 x 1 washer on a solid TPU shelf, the washer landing on a PCTG ring
(the stop); Overseer two M3 through a printed PCTG perforated plate captured in the dome (pause and place), its standoffs
landing on the cup floor. The dome lets go (TPU shears over the washer or plate rim) before the insert pulls out of the node.

Every number here is C (drawn) or E (estimate) unless tagged; the frame of every function: node centre at the origin, z the
bumper axis.
"""
import math
import numpy as np

from duet.bumpers import drones as DR

# ---- the face (the node workers draw it; C)
H_CUP = 2.0          # cup depth: floor z_f, rim top z_b
R_POCKET = 8.2       # pocket radius (the plug is R_POCKET - PLUG_GAP)
PLUG_GAP = 0.2       # radial clearance plug to pocket
LIP = 1.0            # the rim's undercut lip, 45 deg underside, overhangs the plug by this
RIM_WALL = 2.0       # rim wall outside the pocket: face radius R_POCKET + RIM_WALL
R_FACE = R_POCKET + RIM_WALL
CLEAR = 0.5          # dome base over any collar or hub inside its footprint
# ---- inserts (Ruthex M3 x 5.7, nox/parts-list.md: Ø4.0 hole, 7 deep, on hand P)
PILOT_D, PILOT_L, BOSS_WALL = 4.0, 7.0, 3.0
FLOOR_OVER_BORE = 2.0  # PCTG between the cup floor and any socket bore under it
OS_INSERT_X = 5.0      # Overseer: two inserts at +-5.0 on the face (walls r 5 each: they meet on the axis)
# ---- the sockets after the research pick (landing path: depth x 1.5, walls 3.0); top nodes keep today's (E)
NEW_WALL, NEW_DEPTH = 3.0, 1.5

# ---- domes and feet per ring (C): R sphere, H crown over z_b, a footprint radius (45 deg chamfer down to it), infill
RINGS = dict(
    overseer=dict(T=dict(R=20.0, H=15.0, a=18.8, rho=0.20), B=dict(R=20.0, H=15.0, a=18.8, rho=0.25)),
    scout=dict(T=dict(R=18.0, H=13.0, a=15.6, rho=0.25), B=dict(R=21.0, H=15.0, a=18.2, rho=0.20)),
)


def collars(D, n, new=True):
    """[(local dir, outer r, mouth s, bore r, stop)] of node n; new: the research's landing-path sockets on bottom nodes"""
    nd = D["nodes"][n]
    out = []
    for d, b, w, dp, st in nd["sockets"]:
        if new and n.startswith("B"):
            w, dp = max(w, NEW_WALL), dp * NEW_DEPTH
        out.append((np.asarray(d, float), b / 2 + w, st + dp, b / 2, st, dp))
    # printed bars (no socket): drones.py collars with BAR_R
    for d, c, s1 in nd["collars"]:
        if abs(c - DR.BAR_R) < 1e-9:
            out.append((np.asarray(d, float), c, s1, 0.0, 0.0, 0.0))
    return out


def _cyl_points(d, r, L, n_t=40, n_a=36):
    d = d / np.linalg.norm(d)
    e = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.95 else np.cross(d, [1.0, 0, 0])
    e /= np.linalg.norm(e); f = np.cross(d, e)
    t = np.linspace(0, L, n_t)[:, None, None]; a = np.linspace(0, 2 * np.pi, n_a, endpoint=False)[None, :, None]
    P = t * d + r * (np.cos(a) * e + np.sin(a) * f)
    return P.reshape(-1, 3)


def top_within(D, n, rad, new=True, bores=False):
    """highest z of any collar (or, bores: socket bore) surface or the hub inside horizontal radius rad"""
    z = -np.inf                                      # the hub sits inside the PCTG pedestal (r < R_FACE): never a limit
    for d, c, s1, rb, st, dp in collars(D, n, new):
        if bores:
            if rb == 0:
                continue
            P = _cyl_points(d, rb, st + dp + 1.0)
            P = P[(P @ d) >= st]
        else:
            P = _cyl_points(d, c, s1)
        m = np.hypot(P[:, 0], P[:, 1]) <= rad
        if m.any():
            z = max(z, float(P[m, 2].max()))
    return z


def _seg_dist(a0, a1, b0, b1, n=30):
    t = np.linspace(0.0, 1.0, n)[:, None]
    A = a0 + t * (a1 - a0); B = b0 + t * (b1 - b0)
    return float(np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=-1)))


def insert_ok(D, n, zf, pts, new=True, pilot=(PILOT_D, PILOT_L)):
    """every insert's pilot (Ø4.0 x 7) keeps BOSS_WALL to every socket bore (capsule distance, E)"""
    PD, PL = pilot
    for x, y in pts:
        a0, a1 = np.array([x, y, zf - PL]), np.array([x, y, zf])
        for d, c, s1, rb, st, dp in collars(D, n, new):
            if rb == 0:
                continue
            if _seg_dist(a0, a1, d * st, d * (st + dp)) < PD / 2 + BOSS_WALL + rb:
                return False
    return True


def _pairs(r, ang):
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return [(r * c, r * s), (-r * c, -r * s)]


def candidates(d):
    """insert layouts tried on the face: Scout one M3 on the axis (the washer is centred in the plug); Overseer two M3 on a
    diameter, 4.5 to 6.0 off the axis, any angle (10 deg steps)"""
    if d == "scout":
        return [[(0.0, 0.0)]]
    return [_pairs(r, a) for r in (4.5, 5.0, 5.5, 6.0) for a in range(0, 180, 10)]


def blocking(D, n, zf, pts, new=True):
    """sockets whose bore comes within BOSS_WALL of an insert pilot at face height zf, and the stop (bore start from the node
    centre) each would need for the pilot to fit there"""
    out = []
    for k, (d, c, s1, rb, st, dp) in enumerate(collars(D, n, new)):
        if rb == 0:
            continue
        need = st
        while any(_seg_dist(np.array([x, y, zf - PILOT_L]), np.array([x, y, zf]), d * need, d * (need + dp)) < PILOT_D / 2 + BOSS_WALL + rb
                  for x, y in pts) and need < st + 30:
            need += 0.25
        if need > st:
            out.append(dict(socket=k, dir_world=np.round(D["nodes"][n]["Rm"] @ d, 3).tolist(), bore=round(2 * rb, 2),
                            stop_now=round(st, 2), stop_needed=round(need, 2)))
    return out


def face(D, n, new=True):
    """the face spec of node n: z_f (cup floor), z_b (rim top, the dome's base), insert positions (local), what set the
    height, the height the dome alone needs and what blocks it"""
    d = D["name"]; ring = RINGS[d][n[0]]
    zb_dome = top_within(D, n, ring["a"] + CLEAR, new) + CLEAR                     # dome base over every collar
    zf_floor = top_within(D, n, R_POCKET + 0.5, new, bores=True) + FLOOR_OVER_BORE   # cup floor over every bore
    zf0 = max(math.ceil(max(zb_dome - H_CUP, zf_floor) * 4) / 4, 0.0)
    best = None
    for pts in candidates(d):
        zf = zf0
        while not insert_ok(D, n, zf, pts, new):
            zf += 0.25
        if best is None or zf < best[0] - 1e-9:
            best = (zf, pts)
    zf, pts = best
    why = "the dome's base over the collars" if zf <= zf0 + 1e-9 else "the insert pilot's 3.0 wall to the socket bores"
    # the lowest the face could go if the node moved its socket starts out (the dome and the floor alone)
    pts0 = min(candidates(d), key=lambda P: sum(b["stop_needed"] - b["stop_now"] for b in blocking(D, n, zf0, P, new)))
    return dict(z_f=zf, z_b=zf + H_CUP, inserts_local=[[round(x, 2), round(y, 2)] for x, y in pts], set_by=why,
                z_b_needed_by_dome=round(zb_dome, 2), z_f_needed_by_floor=round(zf_floor, 2),
                lowest=dict(z_f=zf0, z_b=zf0 + H_CUP, inserts_local=[[round(x, 2), round(y, 2)] for x, y in pts0],
                            sockets_to_move=blocking(D, n, zf0, pts0, new)))
