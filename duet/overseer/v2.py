"""The V2 Overseer (row 29; Spark 4 Dec 03:47Z: "okay lets use those designs for the new v2 for both drones, keep in mind we need
to stay as conpact and lightweight as possible still"): the cage research's pick (/mnt/project-files/noxen/duet/bumper-research,
read only) built on row 27, with the electronics on Spark's mounts (duet/overseer/elec_layout.py, e5b798fd).

  a. the L2 60 back (base 231.85, 0, -20), fully inside the cage: a 4-rod 3 mm pyramid nose (scratch search nose3: 2.7 % of its
     field, E), the ring nodes behind its field, every ring rod 12 + 1.5 off the front props' band; the head on 3 mm rods
  b. the side cameras on the side walls between the props (out of the L2's field and the front props' wash: elec_layout's spot,
     41 back along the L2's axis, sat 111 off the front prop's axis, under its disc), 60 deg yaw as before, on his Ø12 x 8 insert
     bosses, each node on a tripod of 3 mm rods down to the rim
  c. sockets 1.5x deep, walls 3.0, on the landing path (every member at a bottom node, every cage-to-core and cage-to-carrier tie,
     the arms and chords)
  d. core and pods in PCTG (no PCTG-CF on the landing path); Spark's split (6 Dec): the core, every node, the pods and the head
     mount PCTG (3D-Fuel Pro PCTG), only the small bolt-on mounts (motor plates, flow clip) PCTG-CF (RANKI CF PCTG)
  e. a raised PCTG face with a 45 deg dish on every bumpered node (duet/bumpers/interface.json b0be70a8), 8 feet, top domes on
     T0, T3, T4, T7 and T1, T2, T5, T6 (the research: ceiling cover 56 % without them)
  g. the roof's pyramid to the core's top corners replaced by a V on the centre line (CTF, CTR): clear of the core's driver paths
  h. the pack's x balanced
  i. the core on Spark's mounts (elec_layout): Pi on Ø7 posts, the shelf with the stack's studs and Ø7 driver holes, UBEC and buck
     bays, his flow clip on two insert bosses; LED strips in place of the heads and clips

Every number is C (drawn), E (estimate) or M (measured) as tagged; the frame model's are F.
"""
import math
import os
import numpy as np

from duet.lib import geom as G
from duet.overseer import elec_layout as EL


def _d():
    from duet.overseer import design as d   # lazy: design imports this module at load
    return d


# the joint study's pick (duet/joints/STUDY.md, 4 Dec) as frame edits on the frame json (duet/joints/frames.py PICKS); None = off
JOINTS = None


# ------------------------------------------------------------------------------------------------ geometry of the front (C)
# nose3 (scratch, 4 Dec): the apex nose on the least blocked share with the L2 box + 3 and the front prop rims + 3 inside the
# hull, every ring node 2 deg (plus its node's angle) behind the field, every rod at a ring node 12 off the band (rod surface),
# B7 3 behind the B0-B6 line (in the bottom face: no rod from it up into the field); 2.72 % of the field (6000 rays, 8 mm node,
# E). The pair nose (two nodes 50 deg or more off the axis) read 4.3 to 4.9 %, a pair with a keel 5.0 to 5.3 %.
T0 = (255.5, 214.0, 37.0)
B0 = (211.5, 240.5, -121.0)
B7 = (208.5, 0.0, -121.0)
NA = (360.0, 0.0, -34.0)    # DEFAULT: the XB7 foot meets the ground first up to 37 deg nose down; at (420, 0, -40) the L2 field is 2.87 % (4.0 here) but the bare apex lands first past 27 deg
L2_BASE = (231.85, 0.0, -20.0)

# ------------------------------------------------------------------------------------------------ faces (duet/bumpers b0be70a8)
FACE = dict(r_floor=9.2, rise=2.0, r_face=11.2, clear=0.5, floor_over_bore=2.0, pilot_d=4.0, pilot_l=7.0, boss_wall=3.0,
            ins_x=5.0, move_max=6.5, ped_drop=2.0, ped_r=13.2)
# the pedestal (DEFAULT, 4 Dec, the solid check): r_face + 2.0 wide and straight down 2.0 to the floor's level before its 45 deg
# underside, so the dish's 45 deg wall keeps 2.0 of PCTG at the rim and 2.8 under the cone (the first cut, r 11.2 down 1.0, left a
# 1.0 ring between two parallel 45 deg cones and a knife edge at the rim: thin walls 0.87 to 1.12 on 12 nodes). Alternative: the
# face's rim on a TPU-side lip (duet/bumpers' plate wider) and the pedestal as was; it changes the b0be70a8 interface, so not taken
# duet/bumpers' OS1 picks (print_v2/choice.json at c65ee625): hex-core TPU 95A columns on the dish, the feet (B) a 14 x crown 21
# over the floor, core 20 % under a 5 mm cap at 15 % (dual rate), the tops (T) a 13 x crown 19, 20 %; the retention at 16c2f9a9: a
# PCTG stadium plate 21 x 11 x 2.4, its two Ø7.4 x 3.8 bosses through a 4.0 TPU shelf onto the floor, 2 x M3 x 12 button heads
# (heads' top 8.05 over the floor, tips 5.8 under it, inside the Ø4 x 7 pilots), release 796 N. Law, mass (TPU + plate + screws;
# the inserts are ours) and the revolved profile (r, z over the floor) from their duet/bumpers/v2.py run on scratch copies
# (scratch bu16/law16.py), E; R is a sphere through the crown for the hull checks' cap (inside the column: conservative)
RET16 = dict(screw="M3 x 12", head_over_floor=8.05, tip_under_floor=5.8, insert_g=0.30)
RINGS = dict(
    T=dict(a=13.0, top=19.0, R=20.0, rho=0.20, part_g=5.723, stroke=10.95,
           law=[[0.139, 45.7], [1.109, 207.5], [2.079, 221.5], [3.049, 225.5], [4.02, 226.0], [4.99, 226.5], [5.96, 227.0],
                [6.93, 227.5], [7.901, 228.0], [8.871, 343.1], [9.841, 2212.7], [10.95, 30459.8], [11.25, 121839.3]],
           prof=[[0.0, 0.0], [9.2, 0.0], [13.0, 3.8], [13.0, 16.0], [12.878, 16.845], [12.524, 17.622], [11.965, 18.267],
                 [11.246, 18.729], [10.427, 18.969], [10.0, 19.0], [0.0, 19.0]]),
    B=dict(a=14.0, top=21.0, R=20.0, rho=0.20, part_g=6.296, stroke=12.95,
           law=[[0.164, 40.6], [1.311, 150.7], [2.459, 165.7], [3.606, 169.1], [4.754, 249.9], [5.901, 250.9], [7.049, 251.5],
                [8.196, 252.1], [9.344, 252.7], [10.491, 331.6], [11.639, 2056.7], [12.95, 31999.2], [13.25, 127997.0]],
           prof=[[0.0, 0.0], [9.2, 0.0], [14.0, 4.8], [14.0, 18.0], [13.878, 18.845], [13.524, 19.622], [12.965, 20.267],
                 [12.246, 20.729], [11.427, 20.969], [11.0, 21.0], [0.0, 21.0]]))
RINGS = __import__("duet.overseer.tpu2", fromlist=["hook"]).hook(RINGS)   # TPU2=pick: the TPU2 field's feet (TPU_V2.md), unset: as is


def _ring(n):
    return RINGS["T" if n.startswith("T") else "B"]


def local_cols(D, n, v):
    """the node's sockets and printed bars in its face frame (z the bumper axis): (dir, collar r, mouth s, bore r, stop, depth, k)"""
    d = _d()
    Rm = G._rot_z_to(v); vv = np.asarray(v, float) / np.linalg.norm(v)
    stops = D.socket_stops(n, gap=d.KNOB["gap"])
    out = []
    for k, w, sec in D.dirs_at(n, printed=True):
        wl = Rm.T @ w
        if sec.get("printed"):
            m_ = D.members[k]; L_ = float(np.linalg.norm(D.nodes[m_["a"]]["p"] - D.nodes[m_["b"]]["p"]))
            out.append((wl, 0.5 * float(np.hypot(sec["w"], sec["h"])), L_, 0.0, 0.0, 0.0, k))
            continue
        horiz = abs(float(w @ vv)) < d.SOCKET_FX["horiz_cos"]          # the node prints dish up: a socket within 45 deg of the bed
        c = sec["bore"] / 2 + sec["wall"] + (d.SOCKET_FX["ecc"] + d.SOCKET_FX["grow"] if horiz else 0.0)   # has its teardrop collar
        out.append((wl, c, stops[k] + sec["depth"], sec["bore"] / 2, stops[k], sec["depth"], k))
    return Rm, out


def _cyl_pts(dv, r, s0, s1, n_t=30, n_a=32):
    dv = dv / np.linalg.norm(dv)
    e = np.cross(dv, [0, 0, 1.0]) if abs(dv[2]) < 0.95 else np.cross(dv, [1.0, 0, 0])
    e /= np.linalg.norm(e); f = np.cross(dv, e)
    t = np.linspace(s0, s1, n_t)[:, None, None]; a = np.linspace(0, 2 * np.pi, n_a, endpoint=False)[None, :, None]
    return (t * dv + r * (np.cos(a) * e + np.sin(a) * f)).reshape(-1, 3)


def dome_need(cols, ring):
    """lowest floor at which the dome's underside (flat to r_floor, then 45 deg up and out) keeps `clear` over every collar inside
    its footprint and outside the face (inside the face a collar is node PCTG under the dish: only its bore counts)"""
    a = ring["a"] + FACE["clear"]; need = -np.inf
    for dv, c, s1, rb, st, dp, k in cols:
        P = _cyl_pts(dv, c, 0.0, s1); r = np.hypot(P[:, 0], P[:, 1])
        m = (r <= a) & (r > FACE["r_face"])
        if m.any():
            need = max(need, float(np.max(P[m, 2] + FACE["clear"] - np.maximum(0.0, r[m] - FACE["r_floor"]))))
    return need


def floor_need(cols):
    """lowest floor that keeps floor_over_bore of PCTG over every bore under the face; a socket within 45 deg of the bed (the node
    prints dish up) has its +0.1 bore and its teardrop roof (SOCKET_FX tear_top) toward the dish, so its top counts from there"""
    fx = _d().SOCKET_FX
    z = -np.inf
    for dv, c, s1, rb, st, dp, k in cols:
        if rb == 0:
            continue
        if abs(float(dv[2])) < fx["horiz_cos"]:
            rb = rb + fx["horiz_add"] / 2 + fx["tear_top"]
        P = _cyl_pts(dv, rb, st, st + dp + 1.0); r = np.hypot(P[:, 0], P[:, 1])
        m = r <= FACE["r_face"] + 0.5
        if m.any():
            z = max(z, float(P[m, 2].max()))
    return z + FACE["floor_over_bore"]


def _seg_dist(a0, a1, b0, b1, n=24):
    t = np.linspace(0.0, 1.0, n)[:, None]
    A = a0 + t * (a1 - a0); B = b0 + t * (b1 - b0)
    return float(np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=-1)))


def _seg_seg(p0, p1, q0, q1):
    """exact distance between segments p0-p1 and q0-q1"""
    u, v, w0 = p1 - p0, q1 - q0, p0 - q0
    a, b, c, dd, e = u @ u, u @ v, v @ v, u @ w0, v @ w0
    den = a * c - b * b
    s = 0.0 if den < 1e-12 else float(np.clip((b * e - c * dd) / den, 0.0, 1.0))   # Ericson, Real-Time Collision Detection 5.1.9
    t = (b * s + e) / c
    if t < 0.0:
        t, s = 0.0, float(np.clip(-dd / a, 0.0, 1.0))
    elif t > 1.0:
        t, s = 1.0, float(np.clip((b - dd) / a, 0.0, 1.0))
    return float(np.linalg.norm(p0 + s * u - q0 - t * v))


def _pairs(ang):
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return [(FACE["ins_x"] * c, FACE["ins_x"] * s), (-FACE["ins_x"] * c, -FACE["ins_x"] * s)]


def _need_stop(cols, zf, pts):
    """{k: stop} each socket needs for the inserts' pilots (Ø4.0 x 7, 3.0 wall) at floor zf"""
    out = {}
    lim = FACE["pilot_d"] / 2 + FACE["boss_wall"]
    for dv, c, s1, rb, st, dp, k in cols:
        if rb == 0:
            continue
        need = st
        while need < st + 30 and any(_seg_dist(np.array([x, y, zf - FACE["pilot_l"]]), np.array([x, y, zf]), dv * need, dv * (need + dp))
                                     < lim + rb for x, y in pts):
            need += 0.25
        if need > st + 1e-9:
            out[k] = need
    return out


def face_of(D, n, v):
    """the face of node n on axis v: the lowest floor z_f the dome, the bores and the inserts allow when sockets may move out by
    up to move_max (DEFAULT: a few mm of collar and a few mm less rod, against a prouder dome everywhere), and the floor at
    today's socket starts for the record"""
    ring = _ring(n)
    Rm, cols = local_cols(D, n, v)
    zf0 = max(math.ceil(max(dome_need(cols, ring), floor_need(cols)) * 4) / 4, 0.0)
    # at today's stops
    zf_now = zf0
    while zf_now < zf0 + 30 and not any(not _need_stop(cols, zf_now, _pairs(a)) for a in range(0, 180, 10)):
        zf_now += 0.25
    zf = zf0
    side = float(np.sign(round(float(D.nodes[n]["p"][1]), 3)))

    def wkey(a):
        """the insert line's world direction, the same for a node and its mirror (ties broken alike on both sides: a node turned
        straight down has a local frame that does not mirror, and B0 / B6 took different angles)"""
        d_ = Rm @ np.array([math.cos(math.radians(a)), math.sin(math.radians(a)), 0.0])
        if d_[0] < -1e-6 or (abs(d_[0]) <= 1e-6 and d_[2] < 0):
            d_ = -d_
        return (round(float(d_[0]), 3), round(abs(float(d_[1])), 3), round(float(d_[2]), 3), -side * float(np.sign(round(float(d_[1]), 3))))
    while True:
        best = None
        for a in range(0, 180, 10):
            mv = _need_stop(cols, zf, _pairs(a))
            mx = max([s - next(c[4] for c in cols if c[6] == k) for k, s in mv.items()], default=0.0)
            k_ = (round(mx, 3), round(sum(mv.values()), 3), wkey(a))
            if best is None or k_ < best[4]:
                best = (mx, a, mv, sum(mv.values()), k_)
        if best[0] <= FACE["move_max"] or zf >= zf_now:
            break
        zf += 0.25
    mx, ang, mv, _, _ = best
    return dict(z_f=round(zf, 2), z_b=round(zf + FACE["rise"], 2), angle=ang, inserts_local=[[round(x, 2), round(y, 2)] for x, y in _pairs(ang)],
                moves={int(k): round(s, 2) for k, s in mv.items()}, move_max=round(mx, 2), z_f_now=round(zf_now, 2),
                Rm=Rm, ring=ring)


def apply_moves(D, n, f):
    if f["moves"]:
        so = D.extra.setdefault("stop_out", {}).setdefault(n, {})
        for k, s in f["moves"].items():
            so[k] = max(so.get(k, 0.0), s)


def dome_profile(ring, zf):
    """(r, z) of the TPU column in the face frame (duet/bumpers' revolved profile): flat bottom on the floor to r 9.2, 45 deg up and
    out to its radius a, straight up, a 3 mm fillet into the flat top (crown `top` over the floor)"""
    return [(r, zf + z) for r, z in ring["prof"]], ring["a"]


def face_tip(D, n, v, p):
    """the tip record for node n (frame model spring, the dome's sphere for the hull checks) and its face"""
    f = face_of(D, n, v)
    apply_moves(D, n, f)
    _, cols2 = local_cols(D, n, v)                 # the moved collars: the dome's clearance again
    zf = f["z_f"]
    need2 = max(math.ceil(dome_need(cols2, f["ring"]) * 4) / 4, 0.0)
    if need2 > zf:
        f["z_f"] = zf = need2; f["z_b"] = zf + FACE["rise"]; f["raised_after_moves"] = True
    ring = f["ring"]
    re = ring["a"]
    crown = zf + ring["top"]
    cv = [list(x) for x in ring["law"]]                    # duet/bumpers' OS1 law on the stadium plate (E)
    q = dict(R=ring["R"], theta=round(math.degrees(math.asin(min(re / ring["R"], 1.0))), 1), sink=round(ring["R"] - crown, 3),
             infill=ring["rho"], rs=0.0, wall=0.0, curve=cv, stroke=float(ring["stroke"]),
             mass=round(ring["part_g"] + 2 * RET16["insert_g"], 2),
             face=dict(z_f=zf, z_b=round(zf + FACE["rise"], 2), angle=f["angle"], inserts_local=f["inserts_local"], moves=f["moves"],
                       move_max=f["move_max"], z_f_now=f["z_f_now"], crown=round(crown, 2), foot_r=round(re, 2)),
             proud=round(crown, 2),
             law_note=f"TPU 95A hex-core column a {re:g} x {ring['top']:g} over the floor, infill {ring['rho'] * 100:.0f} % (E, duet/bumpers' "
                      f"OS1 pick c65ee625 and its law on the stadium plate), ")
    return q


def dome_pts(D, n, q, n_a=16):
    """points on the dome's outside (its revolved profile) in world"""
    f = q["face"]; prof, _ = dome_profile(_ring(n), f["z_f"])
    Rm = G._rot_z_to(np.asarray(q["v"], float)); c = np.asarray(D.nodes[n]["p"], float)
    t = np.linspace(0.0, 2 * np.pi, n_a, endpoint=False)
    return [c + Rm @ np.array([r * math.cos(a), r * math.sin(a), z]) for r, z in prof for a in t]


def place_face(D, n, v, c, p):
    """the face and dome of node n: on axis v, or turned toward straight up (roof) or straight down (rim) in 10 % steps until the
    dome is out of the L2's field and every camera's frame; None when no step clears (a bare node)"""
    d = _d()
    target = np.array([0.0, 0.0, 1.0 if n.startswith("T") else -1.0])
    so = D.extra.setdefault("stop_out", {})
    for t in np.linspace(0.0, 1.0, 11):
        w = (1 - t) * np.asarray(v, float) + t * target; w = w / np.linalg.norm(w)
        keep = dict(so.get(n, {}))
        q = face_tip(D, n, w, c)
        q["v"] = w.round(4).tolist()
        if not any(d.in_fields(x, p, True) for x in dome_pts(D, n, q)):
            q["turned_deg"] = round(math.degrees(math.acos(float(np.clip(w @ v / np.linalg.norm(v), -1, 1)))), 1)
            return q
        if keep:
            so[n] = keep
        else:
            so.pop(n, None)
    return None


def face_solids(D, n, q, eps=0.0):
    """(add, cut) in world: the pedestal (r 13.2 at z_b, the face's rim r 11.2 on it, straight down 2.0, a 45 deg cone in to the
    node), the dish and the dome's room over it (flat floor to r 9.2, 45 deg up and out to the footprint + 0.5), the two inserts'
    Ø4.0 x 7 pilots. eps > 0 sinks the room and widens the pilots by eps: a second cut of the same solids on a part already cut
    once lies on its faces and leaves zero-volume sheets (bodies 3 to 8 at z_f, the solid check); eps puts it through solid"""
    d = _d(); f = q["face"]; zf, zb = f["z_f"], f["z_b"]; rf, rP = FACE["r_floor"], FACE["ped_r"]
    v = np.asarray(q["v"], float); Rm = G._rot_z_to(v); A = G._affine(Rm, np.asarray(D.nodes[n]["p"], float))
    rmin = 3.0; zlow = zb - FACE["ped_drop"] - (rP - rmin)
    ped = d._revolve([(0.0, zlow), (rmin, zlow), (rP, zb - FACE["ped_drop"]), (rP, zb), (0.0, zb)], 72)
    # each insert's boss: 3.0 of PCTG round its Ø4.0 x 7 pilot down to 1.5 under the pilot's floor, tapered into the hub (a gusset
    # into the body: the 45 deg pedestal alone leaves the pilot's lower half bare)
    rb_ = FACE["pilot_d"] / 2 + FACE["boss_wall"]
    bosses = [G.hull([G.cyl([x, y, zf - FACE["pilot_l"] - 1.5], [x, y, zf + 0.5], rb_, seg=40), G.sphere([0.0, 0.0, 0.0], 3.0)])
              for x, y in f["inserts_local"]]
    ped = G.union([ped] + bosses)
    a_ = _ring(n)["a"] + FACE["clear"]
    ze = zf - eps
    room = d._revolve([(0.0, ze), (rf, ze), (a_, ze + a_ - rf), (a_, ze + 80.0), (0.0, ze + 80.0)], 72)
    pil = [G.cyl([x, y, ze - FACE["pilot_l"]], [x, y, zf + 0.5], FACE["pilot_d"] / 2 + eps, seg=24) for x, y in f["inserts_local"]]
    return [ped.transform(A)], [room.transform(A)] + [c.transform(A) for c in pil]


def dome_part(D, n, q, p):
    """the TPU dome on its face (a stand-in for duet/bumpers' dome: its envelope and mass), the two M3 screws"""
    d = _d(); f = q["face"]; ring = _ring(n)
    m = d._revolve(dome_profile(ring, f["z_f"])[0], 64)
    v = np.asarray(q["v"], float); Rm = G._rot_z_to(v); c = np.asarray(D.nodes[n]["p"], float)
    world = m.transform(G._affine(Rm, c))
    mat_ = p.get("DOME_MAT", "tpu")
    kind = "foot" if n.startswith("B") else "top"
    D.part(f"dome {n}", world, role="cage", material=mat_, printed=True, group="crushers", color="#3a7bd5", mass_g=q["mass"],
           tag="E", note=f"TPU 95A hex-core column ({kind}, duet/bumpers OS1 pick c65ee625: radius {ring['a']:g}, crown {ring['top']:g} "
                         f"over the dish floor z_f {f['z_f']:g}, {ring['rho'] * 100:.0f} %" + (", 5 mm cap at 15 %" if kind == "foot" else "")
                         + "); its envelope here, duet/bumpers draws the part with its captured PCTG stadium plate (21 x 11 x 2.4, "
                           "bosses to the floor); mass with the plate, two M3 x 12 and two Ruthex M3 (E)")
    zh = RET16["head_over_floor"] - 1.65                     # the heads' underside on the plate (floor + 3.8 + 2.4)
    for i, (x, y) in enumerate(f["inserts_local"]):
        seat = c + Rm @ np.array([x, y, f["z_f"] + zh])
        d.add_screw(D, f"face {n} M3 {i + 1}", "bumper", 0, seat, v, RET16["screw"], "Ruthex M3 insert in the node's face",
                    clamps=[f"dome {n}"], node=n, washer=False,
                    note="button head through the dome's captured plate and its boss (the boss lands on the floor), into the face's insert")


def face_walls(D):
    """PCTG round each face's insert pilot (Ø4.0 x 7, which holds the M3 x 12's tip 5.8 under the floor and the 5.7 insert) to every
    socket bore of its node, as built: {node: min wall} (C). The spec asks 3.0 (boss wall); the coordinator's floor is 2.0"""
    out = {}
    for n, q in D.extra.get("tips", {}).items():
        f = q.get("face")
        if not f:
            continue
        Rm, cols = local_cols(D, n, np.asarray(q["v"], float))
        zf = f["z_f"]; w = np.inf
        for dv, c, s1, rb, st, dp, k in cols:
            if rb == 0:
                continue
            for x, y in f["inserts_local"]:
                w = min(w, _seg_seg(np.array([x, y, zf - FACE["pilot_l"]]), np.array([x, y, zf]), dv * st, dv * (st + dp))
                        - FACE["pilot_d"] / 2 - rb)
        out[n] = round(float(w), 2)
    return out


# ------------------------------------------------------------------------------------------------ the core on Spark's mounts
def core_v2(D, p):
    """the core round Spark's mounts (elec_layout): floor tray (Pi posts, buck bay, the flow clip's insert bosses on a front tab),
    the shelf (the stack's four Ø10 insert bosses, Ø7 driver holes over the Pi's screws, UBEC bay, zip-tie slots), a top ring with the arm and roof
    hubs; a front wall and a +y wall join them; the -y side is open between floor and shelf for the Pi's side slide. Every stock
    piece keeps 2 outside the props' discs (the wash). V2 B (PACK_FRONT_CORE, 4 Dec): the Pi turned, its plugs out a window in the
    front wall; the pack's front tucks under the floor, which carries its front claws and returns and the XT60W-M's sleeve; the
    rear posts at y +-16 carry the top rear hubs (CKT). Returns nothing (adds the part)."""
    d = _d(); C = d.core_v5(p); x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    A_, R_ = p["A"], p["R"]
    wash = [G.cyl([sx * A_, sy * A_, z0 - 30.0], [sx * A_, sy * A_, z1 + 30.0], R_ + 2.0, seg=180) for sx, sy in d.QUADS]
    t = EL.FLOOR_T; zt0 = EL.SHELF_Z0; zt1 = EL.SHELF_TOP
    fcore = bool(p.get("PACK_FRONT_CORE")) and p.get("XP") is not None
    wy = WALL_Y if fcore else 6.0
    sol, cuts, bcut = [], [], []
    # floor tray: ring, the y = 0 bar, the buck bay plate, the flow tab, Ø12 pads under the Pi posts
    sol.append(G.diff(G.rbox([x0, -w, z0], [x1, w, z0 + t], 1.0), [G.rbox([x0 + 7, -w + 7, z0 - 1], [x1 - 7, w - 7, z0 + t + 1], 3.0)]))
    sol.append(G.rbox([x0, -3.0, z0], [x1, 3.0, z0 + t], 1.0))
    sol.append(G.rbox([28.0, -14.0, z0], [53.0, 14.0, z0 + t], 1.0))                         # buck bay floor
    fx = EL.FLOW_SCREWS[0][0]
    sol.append(G.rbox([x1 - 8.0, -23.0, z0], [fx + 6.0, 23.0, z0 + t], 1.0))                 # flow tab
    for (x, y) in EL.PI_HOLES:
        sol.append(G.cyl([x, y, z0], [x, y, z0 + t], 6.0, seg=40))
        sol.append(G.cyl([x, y, z0 + t - 0.5], [x, y, EL.Z_PI], 3.5, seg=32))                # his Ø7 post
        cuts.append(G.cyl([x, y, EL.Z_PI - 4.0], [x, y, EL.Z_PI + 1.0], 1.1, seg=16))          # Ø2.2 x 4 pilot
    # buck rails (2.0, 4 tall) and its tie slots
    for ya, yb in ((-12.3, -10.3), (10.3, 12.3)):
        sol.append(G.box([32.0, ya, z0 + t - 0.5], [50.0, yb, z0 + t + 4.0]))
    for xa in (36.0, 44.0):
        cuts.append(G.box([xa, -11.5, z0 - 1], [xa + 1.6, -8.3, z0 + t + 1])); cuts.append(G.box([xa, 8.3, z0 - 1], [xa + 1.6, 11.5, z0 + t + 1]))
    # flow clip bosses: his Ø12 x 6.5 feet with Ruthex M3 x 5.7 from below (Ø4.0 x 7)
    for (x, y) in EL.FLOW_SCREWS:
        sol.append(G.cyl([x, y, z0], [x, y, z0 + EL.BOSS[1]], EL.BOSS[0] / 2, seg=40))
        cuts.append(G.cyl([x, y, z0 - 1.0], [x, y, z0 + 7.0], 2.0, seg=24))
    # walls: the front (x1 - 6 .. x1) and the +y side (w - wy .. w), floor to top
    sol.append(G.rbox([x1 - 6.0, -w, z0], [x1, w, z1], 1.0))
    sol.append(G.rbox([x0, w - wy, z0], [x1, w, z1], 1.0))
    # the shelf (3.0) and the top ring; the -y and rear posts above the shelf only
    sol.append(G.rbox([x0, -w, zt0], [x1, w, zt1], 1.0))
    sol.append(G.diff(G.rbox([x0, -w, z1 - 4.0], [x1, w, z1], 1.0), [G.rbox([x0 + 7, -w + 7, z1 - 5], [x1 - 7, w - 7, z1 + 1], 3.0)]))
    for (xa, ya) in ((x0, -w), (x1 - 6.0, -w), (x0, w - 6.0)):
        sol.append(G.rbox([xa, ya, zt0], [xa + 6.0, ya + 6.0, z1], 1.0))
    sol.append(G.rbox([x0, -3.0, zt0], [x0 + 6.0, 3.0, z1], 1.0))                             # rear centre post (CTR)
    if fcore:                                       # rear posts under the top rear hubs CKT, floor to top (CKB at their feet)
        for sy in (1, -1):
            sol.append(G.rbox([x0, sy * 16.0 - 3.0, z0], [x0 + 6.0, sy * 16.0 + 3.0, z1], 1.0))
    # the stack's mount (6 Dec, Spark: "no way to screw on"): a Ø10 x 3.0 boss on the shelf top at each of the 30.5 holes, a Ruthex
    # M3 x 5.7 set from above in a Ø4.0 hole through boss and shelf; the stack screws down into them from above (was: Ø3.4 for his
    # M3 x 30 studs up from under the shelf). Shelf holes: those, Ø7 driver holes over the Pi's screws, zip-tie slot pairs
    for (x, y) in EL.STUDS:
        sol.append(G.cyl([x, y, zt1 - 0.5], [x, y, zt1 + EL.STANDOFF], EL.STACK_BOSS / 2, seg=40))
        cuts.append(G.cyl([x, y, zt0 - 1], [x, y, zt1 + EL.STANDOFF + 1], EL.STACK_INSERT[0] / 2, seg=24))
    for (x, y) in EL.PI_HOLES:
        cuts.append(G.cyl([x, y, zt0 - 1], [x, y, zt1 + 1], 3.5, seg=28))
        bcut.append(G.cyl([x, y, z1 - 6.0], [x, y, z1 + 1.0], 3.0, seg=28))                  # the driver's notch in the top ring
    (ulx, uly), (uhx, uhy) = EL.SHELF_ITEMS["UBEC 5 V"][:2]
    for (xc, yc) in (((ulx + uhx) / 2, -12.0), ((ulx + uhx) / 2, 12.0)):                       # the UBEC's tie
        cuts.append(G.box([xc - 0.8, yc - 6.0, zt0 - 1], [xc + 0.8, yc - 2.8, zt1 + 1]))
        cuts.append(G.box([xc - 0.8, yc + 2.8, zt0 - 1], [xc + 0.8, yc + 6.0, zt1 + 1]))
    for nm in ("RX XR2", "ESC cap", "light switch"):
        for lo, hi in EL.tie_slots(nm):
            cuts.append(G.box([lo[0], lo[1], zt0 - 1], [hi[0], hi[1], zt1 + 1]))
    # UBEC rails (2.0, 3 tall) across its bay
    for xa in (ulx - 2.3, uhx + 0.3):
        sol.append(G.box([xa, uly, zt1 - 0.5], [xa + 2.0, uhy, zt1 + 3.0]))
    # the buck's pocket: 1.5 into the floor (2.5 left under it), so it stands 2.0 under the Pi's board
    cuts.append(G.box([32.8, -10.2, z0 + t - EL.BUCK_SINK], [49.2, 10.2, z0 + t + 1.0]))
    # the +y wall over the shelf thinned to 2.0 along the power board's keep-out (60 wide, E: its +y edge stood 1.5 into the 3.5 wall)
    pb_ = EL.PB
    bcut.append(G.box([-pb_[0] / 2 - 1.5, w - wy - 1.0, zt1], [pb_[0] / 2 + 1.5, w - 2.0, z1 - 4.0]))
    # the Pi's USB-C and two micro HDMI (V1's model, drawn 2.0 past the board's edge, E) stood 1.5 into the +y wall: the wall thinned
    # to 2.0 over each, 1.0 past its sides and 0.5 over and under (5 Dec; a cut, nothing added; 0 clearance on V1's model, the
    # Pi is fed through the GPIO so nothing plugs in there). DEFAULT; the alternative, a through window, frees 2.0 more
    from duet.overseer import elec_v1_models as V1M
    for lo, hi in V1M.pi_side_jacks():
        if hi[1] > w - wy:
            bcut.append(G.box([lo[0] - 1.0, w - wy - 1.0, lo[2] - 0.5], [hi[0] + 1.0, w - 2.0, hi[2] + 0.5]))
    if fcore:
        # the plugs' window in the front wall (the Pi's ports face forward), the pack's front claws, returns and the XT60W-M's sleeve
        lo, hi = EL.pi_box("plugs")
        # the window's top opened to the shelf's underside where it would leave a strip under 2.0 (5 Dec, pass6: the plugs' box top
        # -45.4 left 1.9 of front wall under the shelf at -43.5, C; DEFAULT, nothing added; alternative: the window 0.1 lower)
        ztop = zt0 if zt0 - hi[2] < 2.0 else hi[2]
        bcut.append(G.box([x1 - 7.0, lo[1], lo[2]], [x1 + 1.0, hi[1], ztop]))
        PK = p["PACK"]; S = d.STRAP; xp = p["XP"]; L, W, zt = PK["L"], PK["W"], PK["ztop"]
        yi = W / 2 + S["gap"]; yo = yi + S["gt"]; xf = xp + L / 2 + S["gap"]
        for sy in (1, -1):
            ya, yb = sorted((sy * yi, sy * yo))
            sol.append(G.rbox([max(xp + L / 2 - S["claw"], x0), ya, zt - S["gd"]], [xf + S["ret_t"], yb, z0 + 1.0], 0.8))   # claw
            ra, rb = sorted((sy * (W / 2 - S["ret"]), sy * yo))
            sol.append(G.rbox([xf, ra, zt - S["gd"]], [xf + S["ret_t"], rb, zt - S["ret_top"]], 0.8))                       # return
        xw_, xl_, xh_ = d.ELEC["xt60w"]; dp_ = d.ELEC["xt60w_depth"]; ww_, wl_ = d.ELEC["xt60w_win"]
        xc = xt60_x(p)
        sol.append(G.rbox([xc - 9.0, -12.0, z0], [xc + 9.0, 12.0, z0 + t], 1.0))                 # the floor's plate over it
        sol.append(G.rbox([xc - xw_ / 2 - 2.4, -xl_ / 2 - 2.4, z0 - dp_], [xc + xw_ / 2 + 2.4, xl_ / 2 + 2.4, z0 + 0.5], 1.0))
        cuts.append(G.box([xc - xw_ / 2, -xl_ / 2, z0 - dp_ - 1.0], [xc + xw_ / 2, xl_ / 2, z0]))
        cuts.append(G.rbox([xc - ww_ / 2, -wl_ / 2, z0 - 1.0], [xc + ww_ / 2, wl_ / 2, z0 + t + 1.0], 1.0))
    body = G.diff(G.union(sol), wash + bcut)
    hubs = []
    used = {x for m in D.members for x in (m["a"], m["b"])}
    for nn, v in D.nodes.items():
        if v["body"] == "core" and nn in used:
            v["material"] = p.get("CORE_MAT", "pctg")
            hubs.append(d.bn(D, nn, p))
    D.part("core", G.diff(G.union([body] + hubs), d._rebore(D, "core", cuts)), role="structure", material=p.get("CORE_MAT", "pctg"),
           printed=True, group="core", color="#e8e4da",
           note="V2 core round Spark's mounts (elec_layout): floor tray with his Ø7 Pi posts, the buck bay and the flow clip's two Ø12 x "
                "6.5 insert bosses; the 3.0 shelf with the stack's four Ø10 x 3 insert bosses, Ø7 driver holes and the UBEC bay; a top ring with the "
                "arm and roof hubs; front and +y walls (the -y side open for the Pi's side slide); the Pi's plugs out the front wall's "
                "window; the pack's front claws and returns and the XT60W-M's sleeve under the floor; 2 outside the props' wash. "
                "Drawn: the topology run replaces it")
    D.extra["core_v5"] = dict(zsh=zt0, xf=0.0, xpi=EL.PI_X0, zf=EL.Z_PI)


WALL_Y = 3.5        # the +y wall (C): 3.5, its inner face 0.5 off the Pi's edge (6 put it 2 into the board)


def xt60_x(p):
    """the XT60W-M's x: as the carrier's tab placed it, 2.4 + 2.4 ahead of the pack's front (design._strap_pack_v5)"""
    d = _d()
    return p["XP"] + p["PACK"]["L"] / 2 + 2.4 + 2.4 + d.LATCH["xt_w"] / 2


def elec_v2(D, p):
    """the bought parts in the core at elec_layout's places, his flow clip (printed), the cameras on their nodes"""
    d = _d(); C = d.core_v5(p); z0 = C["z0"]
    zp = EL.Z_PI
    # the drawings are V1's own models (Spark 5 Dec 04:11Z: "make sure that the electronics match the v1 overseer"; elec_v1_models.py)
    # on V2's mounts; each row keeps V2's mass and its CG where V2's envelope put it (DEFAULT: the balance and the pack's place do not
    # move for a drawing; alternative: each model's own CG)
    from duet.overseer import elec_v1_models as V1M
    V1C = V1M.V1_COL

    def cg_of(solid):
        return G.to_trimesh(solid).center_mass.tolist()
    pi = [G.box(*EL.pi_box(k)) for k in ("board", "cooler", "ports")]
    pi_body, pi_cool = V1M.pi5(zp)
    D.part("Pi 5 + Active Cooler", pi_body, role="bought", material="bought", mass_g=d.MASS["pi"], protect=True, group="core",
           color=V1C, tag="E", cg=cg_of(G.union(pi)),
           note="85 x 56 board on his four Ø7 posts (4 x M2.5 x 5 self-tapping from above through the shelf's Ø7 holes), Active Cooler, "
                "ports " + ("forward" if EL.PI_DIR > 0 else "aft") + " (spec); drawn as V1's model (bought_meshes.py: ports, GPIO 2 x "
                "20, SoC, RAM, PMIC), turned to V2's ports; mass and CG as V2's envelope (E)")
    D.part("Pi 5 Active Cooler (fins and fan)", pi_cool, role="bought", material="bought", mass_g=0.0, protect=True, group="core",
           color=V1M.V1_COOLER, tag="C", cg=cg_of(pi_cool),
           note="V1's model of the Active Cooler (63.5 x 42.5 x 13.7, fins and fan) on the Pi; its mass is in the Pi's 55 g (as V1)")
    for i, (x, y) in enumerate(EL.PI_HOLES):
        d.add_screw(D, f"Pi M2.5 x 5 {i + 1}", "Pi 5", 1, [x, y, zp + EL.PI_T], [0, 0, 1], "M2.5 x 6", "Ø2.2 x 4 pilot in the core's post",
                    washer=False, note="self-tapping, from above through the shelf's Ø7 hole (elec_layout)")
    pb = EL.PB
    pb_lo, pb_hi = [-pb[0] / 2, -pb[1] / 2, EL.Z_PB], [pb[0] / 2, pb[1] / 2, EL.Z_PB + pb[2]]
    D.part("power board", V1M.power_board(), role="bought", material="bought", mass_g=14.0, protect=True, group="core", color=V1C,
           tag="E", cg=((np.asarray(pb_lo) + np.asarray(pb_hi)) / 2).tolist(),
           note="on the shelf's four Ø10 x 3 insert bosses, 4 x M3 x 20 down from above through the FC into the Ruthex inserts (6 Dec); "
                "drawn as V1's 55A 4-in-1 (44 x 43.5, FETs, caps, "
                "pads) with its posts to the FC, square on V2's 30.5 holes (V1 turns its stack 45 deg); the board is not on hand: V2's 60 x 60 "
                "x 10 keep-out is its own row")["viewer_group"] = "electronics"
    D.part("power board keep-out", G.box(pb_lo, pb_hi), role="keep-out", material="none", mass_g=0.0, protect=False, group="core",
           color="#1b4332", tag="E", cg=((np.asarray(pb_lo) + np.asarray(pb_hi)) / 2).tolist(),
           note="the power board's keep-out, 60 x 60 x 10 (Spark 4 Dec 01:02Z: bigger round the edges; E, the board not on hand): no "
                "mass; the topology room and the checks keep out of it")["opacity"] = 0.12
    D.part("FC MicoAir743-Lite", V1M.fc(), role="bought", material="bought", mass_g=10.0, protect=True, group="core", color=V1C, tag="E",
           cg=[0.0, 0.0, EL.Z_FC + EL.FC[2] / 2],
           note="36 x 36 (spec) over the power board on the same M3 x 20: 10 nylon spacers and its grommets, screws from above; drawn as V1's "
                "model (USB-C, gyro, baro, MCU, plug rows), square (V1 45 deg)")
    for i, (x, y) in enumerate(EL.STUDS):
        d.add_screw(D, f"FC stack {EL.STACK_SCREW} {i + 1}", "FC stack", 4, [x, y, EL.Z_FC + 1.6 + EL.GROM], [0, 0, 1], EL.STACK_SCREW,
                    "Ruthex M3 x 5.7 insert in the shelf's Ø10 boss", washer=False, clamps=["FC MicoAir743-Lite", "power board"],
                    note="2.5 hex key from above through the FC, grommets, 10 spacer and power board (elec_layout, 6 Dec)")
    zb = z0 + EL.FLOOR_T - EL.BUCK_SINK
    # V1's models (each its own way round on V2's mount, DEFAULT where V2's mount leaves it open: the cap's leads and the UBEC's
    # tails toward the side that is clear, the buck turned +90)
    v1m = {"UBEC 5 V": V1M.ubec(-1), "ESC cap": V1M.esc_cap(1), "RX XR2": V1M.rx(), "buck 12 V": V1M.buck(zb, 1)}
    for nm, lo, hi, m in (("UBEC 5 V", *EL.shelf_box("UBEC 5 V"), d.MASS["ubec"]),
                          ("ESC cap", *EL.shelf_box("ESC cap"), d.MASS["esc_cap"]),
                          ("RX XR2", *EL.shelf_box("RX XR2"), d.MASS["rx"]),
                          ("light switch", *EL.shelf_box("light switch"), 3.0),
                          ("buck 12 V", [33.0, -10.0, zb], [49.0, 10.0, zb + 8.0], d.MASS["buck"])):
        if nm in v1m:
            D.part(nm, v1m[nm], role="bought", material="bought", mass_g=m, protect=True, group="core", color=V1C, tag="E",
                   cg=((np.asarray(lo) + np.asarray(hi)) / 2).tolist(),
                   note="elec_layout's place and mount (VHB and zip ties, E); drawn as V1's model")
        else:                     # V1 has no light switch: V2's own box
            D.bought_box(nm, lo, hi, m, color="#6c757d", group="core", note="elec_layout's place and mount (VHB and zip ties, E)")
    fl = EL.FLOW; fc = EL.FLOW_C
    D.part("flow MTF-02P", V1M.flow(z0), role="bought", material="bought", mass_g=d.MASS["flow"], protect=True, group="core", color=V1C,
           tag="E", cg=[fc[0], 0.0, z0 - fl[2] / 2 - 0.3],
           note="MicoAir MTF-02P (spec) in his flow clip v1 under the floor's front, lens down; drawn as V1's model, its plug toward the "
                "clip's nose notch")
    # his clip v1 (pocket + 0.2 a side and 0.3 deep, 3.0 floor and walls, 12 x 10 window, nose notch, flange to the two bosses)
    pk = [fc[0] - fl[0] / 2 - 0.2, -fl[1] / 2 - 0.2, z0 - fl[2] - 0.3 - 0.01], [fc[0] + fl[0] / 2 + 0.2, fl[1] / 2 + 0.2, z0 + 0.1]
    zc = pk[0][2] - 3.0
    body = [G.rbox([pk[0][0] - 3.0, pk[0][1] - 3.0, zc], [pk[1][0] + 3.0, pk[1][1] + 3.0, z0], 1.0)]
    for (x, y) in EL.FLOW_SCREWS:
        body.append(G.hull([G.cyl([x, y, z0 - 3.0], [x, y, z0], 6.0, seg=40), G.box([x - 6.0, -1.0, z0 - 3.0], [x + 6.0, 1.0, z0])]))
    cut = [G.box(*pk), G.box([fc[0] - 6.0, -5.0, zc - 0.1], [fc[0] + 6.0, 5.0, pk[0][2] + 0.01]),
           G.box([pk[1][0] - 0.5, -3.0, z0 - 4.5], [pk[1][0] + 3.5, 3.0, z0 + 1.0])]
    for i, (x, y) in enumerate(EL.FLOW_SCREWS):
        cut.append(G.cyl([x, y, z0 - 4.0], [x, y, z0 + 1.0], 1.7, seg=24))
        d.add_screw(D, f"flow M3 x 10 {i + 1}", "flow", 2, [x, y, z0 - 3.0], [0, 0, -1], "M3 x 10", "Ruthex M3 insert in the floor boss",
                    note="up through the clip's flange (his clip v1)")
    D.part("flow clip", G.diff(G.union(body), cut), role="structure", material="pctg_cf", printed=True, group="core", color="#5a5a5a",
           note="Spark's flow clip v1 (core_v4 flow_clip): pocket for the MTF-02P, 12 x 10 window, nose notch, 3.0 flange on two M3 x 10 "
                "into the floor's insert bosses; PCTG-CF, a bolt-on sensor bracket (Spark's split, 6 Dec)")["print_down"] = [0.0, 0.0, 1.0]
    D.bought_box("wires and plugs", [-40.0, -11.0, z0 + EL.FLOOR_T + 0.5], [28.0, 11.0, zp - 0.5], d.MASS["wires"], color="#6c757d",
                 group="core", protect=False, note="80 g as the baseline (E): the bundle under the Pi; motor leads along the arms")
    for cm in d.cams_v5(p):
        r = D.part(cm["name"], V1M.camera(cm, d.ELEC["cam_front"]), role="bought", material="bought", mass_g=d.MASS["cam"], protect=True,
                   group="camera", color=V1C, tag="E", cg=cg_of(d.cam_env(cm)),
                   note=f"camera at {cm['yaw']:.0f} deg yaw, 10 deg down: DECXIN 2633V2 38 x 38 (P) on his four Ø12 x 8 bosses, 4 x M2.5 "
                        f"x 6 from the front into heat-set inserts; drawn as V1's model, its board's front on V2's")
        r["at_node"] = cm["node"]
    D.extra["slides_v2"] = [
        dict(name="Pi 5 in from the -y side", parts=["Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)"], stage=1,
             lift=[0.0, 0.0, 0.5], dirs=[[0.0, -1.0, 0.0]],
             travel=80.0, note="the Pi slides in over its four Ø7 posts between the floor and the shelf (the -y side open, elec_layout)"),
        dict(name="power board and FC in from the -y side", parts=["power board", "power board keep-out", "FC MicoAir743-Lite"], stage=4,
             lift=[0.0, 0.0, 0.5],
             dirs=[[0.0, -1.0, 0.0], [0.0, 0.0, 1.0]], travel=90.0,
             note="the stack goes in between the shelf and the top ring onto the insert bosses, the 4 x M3 x 20 down from above after it")]
    D.extra["access"] = access_v2(p)


def access_v2(p):
    """the access paths system_check gates (rule 2: every used cable plugs and unplugs with the pack and the carrier in place):
    the Pi's USB-A / RJ45 plugs (boot stick, FC, cameras, the L2), the Pi's GPIO 5 V plug, the FC's USB-C, the pack's XT60W, the
    pack's drop and the swap opening (the receiver + 30 a side under the pack)"""
    d = _d(); C = d.core_v5(p); dr = EL.PI_DIR
    lo, hi = EL.pi_box("ports"); xf = hi[0] if dr > 0 else lo[0]; zm = (lo[2] + hi[2]) / 2
    xs = EL.PI_X0 - dr * EL.PI_L; zb = EL.Z_PI + EL.PI_T
    x5, y5 = xs + dr * (EL.GPIO_5V[0] + 1.27), -dr * (EL.PI_W / 2 - (EL.GPIO_5V[1] - 1.27))
    PK = p["PACK"]; xp = p["XP"] if p["XP"] is not None else -190.0; zbk = PK["ztop"] - PK["H"]
    straps = ["velcro strap aft", "velcro strap fore"]
    out = [
        dict(name="Pi USB-A / RJ45 plugs (boot stick, FC USB, cameras, L2 Ethernet)", part="Pi 5 + Active Cooler",
             **{"from": [round(xf, 2), 0.0, round(zm, 2)]}, dir=[dr, 0.0, 0.0], length_mm=EL.PLUG_ROOM,
             tool=dict(type="box", w=EL.PORTS[1], h=EL.PORTS[2], w_axis=[0.0, 1.0, 0.0]),
             note="the ports' block face swept PLUG_ROOM ahead: the plugs, their boots and the cables' bend (E)"),
        dict(name="Pi GPIO 5 V plug (right-angle 2-pin housing, lifted off the pins)", part="Pi 5 + Active Cooler",
             **{"from": [round(x5, 2), round(y5, 2), round(zb + 2.5, 2)]}, dir=[0.0, 0.0, 1.0], length_mm=14.5,
             tool=dict(type="box", w=6.0, h=5.0, w_axis=[1.0, 0.0, 0.0]),
             note="the housing 8.5 tall on the header's 2.5 base, lifted 6 off the pins (E)"),
        dict(name="FC USB-C (to the Pi), out the open -y side", part="FC MicoAir743-Lite",
             **{"from": [0.0, -EL.FC[1] / 2, round(EL.Z_FC + 3.0, 2)]}, dir=[0.0, -1.0, 0.0], length_mm=35.0,
             tool=dict(type="box", w=12.0, h=7.0, w_axis=[1.0, 0.0, 0.0]), note="USB-C plug and boot (E)"),
    ]
    if p.get("SWAP") == "strap":
        out += [dict(name="pack's XT60W off the drone's (down)", part="XT60W-F plug (pack's own)", dir=[0.0, 0.0, -1.0], length_mm=20.0,
                     tool="part"),
                dict(name="pack swap (straps open, down)", part="battery Zeee 4S 5200", dir=[0.0, 0.0, -1.0], length_mm=130.0,
                     tool="part", ignore=straps + ["XT60W-F plug (pack's own)"]),
                dict(name="swap opening: the receiver + 30 a side under the pack", part="battery Zeee 4S 5200",
                     **{"from": [round(xp, 2), 0.0, round(zbk, 2)]}, dir=[0.0, 0.0, -1.0], length_mm=20.0,
                     tool=dict(type="box", w=PK["W"] + 60.0, h=PK["L"] + 60.0, w_axis=[0.0, 1.0, 0.0]),
                     ignore=straps + ["XT60W-F plug (pack's own)"])]
    return out


def lights_v2(D, p):
    """two plain 12 V LED strips on the front diagonals (Spark 4 Dec 02:51Z), 8 x 100 on the B0-T1 / B6-T6 rods' outer side
    (elec_layout: 80 to 180 from the rim node, out of the L2's field and the cameras' views, 12 or more off the discs), and 4 off
    the rod's printed collars at both ends (the landing path's 1.5 x sockets: at 12 the left strip stood 127 mm3 into B0)"""
    d = _d(); rows = []
    A_, R_, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A_, sy * A_, 0.0]) for sx, sy in d.QUADS]
    cams = d.cams_v5(p)

    def disc(x):
        return min(math.hypot(max(math.hypot(*(x - c)[:2]) - R_, 0.0), max(abs(x[2]) - HT, 0.0)) for c in props)

    for side, (na, nb) in (("left", ("B0", "T1")), ("right", ("B6", "T6"))):
        pa, pb = np.asarray(D.nodes[na]["p"], float), np.asarray(D.nodes[nb]["p"], float)
        L = float(np.linalg.norm(pb - pa)); m = (pb - pa) / L; c = (pa + pb) / 2
        out = np.array([c[0], c[1], 0.0]); out = out - m * float(out @ m); out /= np.linalg.norm(out)
        ends = []                                                    # the rod's printed collar at each end, + 4 (the landing sockets)
        for n_, o_ in ((na, nb), (nb, na)):
            st_ = D.socket_stops(n_, gap=d.KNOB["gap"])
            ends.append(max([st_[k] + sec["depth"] + 4.0 for k, _, sec in D.dirs_at(n_, printed=False)
                             if {D.members[k]["a"], D.members[k]["b"]} == {n_, o_}] + [12.0]))
        best = None
        for s0 in np.arange(ends[0], L - 100.0 - ends[1] + 0.1, 2.0):   # the 100 out of the fields, farthest off the discs
            pts = [pa + m * s + out * 2.25 for s in np.linspace(s0, s0 + 100.0, 21)]
            ok = not any(d.in_fields(x, p, True) for x in pts)
            dd = min(disc(x) for x in pts)
            key = (ok, dd >= 12.0, dd)
            if best is None or key > best[0]:
                best = (key, s0, dd)
        (ok, _, _), s0, dd = best
        e = np.cross(m, out)
        strip = d_obox(pa + m * (s0 + 50.0) + out * (1.5 + 0.75), [m, e, out], (50.0, 4.0, 0.75))
        r = D.part(f"LED strip {side}", strip, role="bought", material="bought", mass_g=1.2, protect=False,
                   group="lights", color="#f1faee", tag="E", note=f"12 V LED strip 8 x 100 (E, to buy: 12 g/m) on the {na}-{nb} rod's outer "
                                                                  f"side, {s0:.0f} to {s0 + 100:.0f} from {na}, clear tape every 25")
        r["at_nodes"] = [na, nb]
        rows.append(dict(side=side, member=f"{na}-{nb}", from_mm=round(float(s0), 1), to_mm=round(float(s0) + 100.0, 1),
                         rod_mm=round(L, 1), disc_clear_mm=round(dd, 1), out_of_fields=bool(ok)))
    D.part("LED leads (E)", None, role="bought", material="bought", mass_g=4.0, cg=[0.0, 0.0, -45.0], group="core", tag="E",
           note="two 2-core 26 AWG leads along the front rods to the switch on the shelf (E)")
    D.extra["lights"] = dict(rows=rows, n=2, note="two plain 12 V LED strips (to buy), 12 V from the buck through the switch")


def d_obox(c, ax, half):
    R = np.asarray(ax, float).T
    M = np.zeros((3, 4)); M[:, :3] = R; M[:, 3] = c
    return G.mf.Manifold.cube([2 * h for h in half], True).transform(M)


# ------------------------------------------------------------------------------------------------ the row
LAND_ROLES = ("tie", "arm")


def landing_member(D, m):
    """the research's landing path: a member at a bottom node, a cage-to-core or cage-to-carrier tie, an arm or chord into the core"""
    na, nb = D.nodes[m["a"]], D.nodes[m["b"]]
    if "NA" in (m["a"], m["b"]):           # the nose apex never meets the ground and stands in the L2's field: plain sockets (DEFAULT)
        return False
    if any(x.startswith("B") and D.nodes[x]["kind"] == "cage" for x in (m["a"], m["b"])):
        return True
    bodies = {na["body"], nb["body"]}
    kinds = {na["kind"], nb["kind"]}
    if bodies & {"core", "carrier"} and kinds & {"cage", "pod"}:
        return True
    if "brace" in kinds and (kinds & {"cage", "pod"} or "carrier" in bodies):   # KR (V2: its own node between the rear cage and
        return True                                                           # the carrier) is on the cage-to-carrier path
    return False


# the head on 3 mm rods: HU to RC over the props' gap (HU to T0 / T7 stood 9.3 off the front props' band, 12 needed), HL down to
# B0 / B6 and B7 and back to the pod; the core ties (HU-CF, HL-CH) and HL-T0 / T7 out; B7 loses its old wall rods (they cross
# the L2's field now) and its tie to CF (the flow clip's bosses sit there)
HEAD_DROP = ("HU+-T0", "HU--T7", "HU+-CF", "HU--CF", "HL+-T0", "HL--T7", "B7-CF", "T7-B7", "B7-T0")
# the head's stiffness (DEFAULT): its upper nodes (z 23, over the props) can only reach back to RC (any HU tie down to the core
# crosses the front props' band, 8 to 10 into it, scratch head_ties.py), so the lower nodes take a triangle each into the core's
# front face, HL to its top corner (CA0 / CA3) and to its floor (CH, row 27's tie), both 6 x 4, 18 off the L2 screws' driver paths,
# 14 off the band (the 3 mm ties to the cage alone: 34 Hz)
HEAD_ADD = (("HL+", "CA0", "tube64t", "boom"), ("HL-", "CA3", "tube64t", "boom"))
# the pack balances about 95 forward of row 27 (XP about -80: the L2 60 back): with KR where row 27 had it on the carrier (KR_DX
# -41) its tie up to RB rises through the rear props' band (0.3 off it, 12 needed); without the tie the whole drone pitches on the
# pack (the L2's mode 56 Hz, T3 CMB-T4 pull-out 1.8). KR goes 35 behind the pack's rear end (KR_DX 35, DEFAULT: 12.2 off the band
# with KR at x -180 or further back, scratch kr_scan.py), the carrier's lug longer. Alternative: the tie dropped, the L2 under 100 Hz
KR_DX_V2 = 35.0
# KR on the carrier made the carrier 234 long (over the A1 mini's 180): KR is its own printed node (KR_SEP, DEFAULT), held by a 6 x 4
# from the carrier's rear lug KL, 28 behind the pack's centre between the two strap bars (row 27's KR lug place: KL_DX -41, the
# carrier about 160 long), with KR's ties to RB and CMB as before; KB (the tie down to B3) moves onto KL's lug. Alternative: KR back on
# the carrier and the carrier split in two prints
KL_DX_V2 = -41.0
# the L2's mode (V2 held 46.7 Hz at first): the core pitches on the carrier about the KF pair, held by the far ties KM (up to the rear
# arm hubs) and KC (down to the core's floor); with the pack 14 further back for the heavier head, KM and KC (placed from the pack) slid
# back onto KF (arms 1 and 6 mm). Now (DEFAULT, scratch l2_exp.py on the v2n frame): KM 9 and KC 4 behind the core's rear face (v2j's
# place, 93.5 Hz), KF 11 ahead of the pack's centre, just ahead of the front strap's bar (arm 23), and a 6 x 4 from each KL up to its
# rear arm hub CA1 / CA2 (arm 61 behind KF): the L2 46.7 -> 117 Hz for two 82 mm tubes. Alternatives: KF 37 behind the core (111 Hz,
# but KF over the front strap's bar), the KL ties alone with KM / KC where they were (77 Hz)
# KC off (DEFAULT, 4 Dec, B): with the core raised, KC's tie up to RC ran through the shelf's rear centre and the rear post (its
# socket on RC, pushed 74 out along the near-parallel RC-CTR, a 92 mm sleeve through the core's top) and its V to CKD met KF's
# sockets at CKB; on the v2q frame the L2 holds 105.8 Hz without KC (108.6 with) and the landing worst stays 40.9 cm (scratch
# l2_exp, var_land q1, q2). Alternative: KC with its tie to CTR in place of RC (a 34 mm tube, the carrier's lug longer).
# KM 11 behind the core (B: 9 before): at 9 its socket to CA1 grazed the core's rear face by 1 (fit 2.3 mm3)
CARRIER_V2 = dict(KF_PX=11.0, KF_AT=None, KM_AT=11.0, KC_TO="none", EXTRA_TIES=())
CARRIER_ADD = (("KL+", "CA1", "tube64t", "tie"), ("KL-", "CA2", "tube64t", "tie"))
NOSE_ADD = (("NA", "T0", "rod3d", "cage"), ("NA", "T7", "rod3d", "cage"), ("NA", "B0", "rod3d", "cage"), ("NA", "B6", "rod3d", "cage"),
            ("NA", "B7", "rod3L", "cage"),
            ("P0", "B7", "tube64t", "arm"), ("P3", "B7", "tube64t", "arm"),
            ("HL+", "P0", "tube64t", "boom"), ("HL-", "P3", "tube64t", "boom"))
# NA-B7 (DEFAULT, 4 Dec): the nose's bottom quad NA-B0-B7-B6 was the shell's one gap (2.45 % of the directions); NA-B7 lies on
# y = 0, its own mirror, so one rod closes it. A 3 mm rod with 22.5 sockets (the landing path's, 1.5 x 15): with the plain 9 the XB7
# corner hit read 22.3 cm (NA-B7's socket at B7), with 6 x 4 24.9, with this 39.6 (scratch var_land k6, k8, k7 on the vC frame)
# KR off (DEFAULT, 4 Dec, the vC frame): the rear camera's mount ties straight to the carrier's rear lugs KL (6 x 4) in place of KR and
# its ties up to RB; KR's own print and four rods gone. Alternative: KR as built (v2p), the T3 and landing numbers within 1 cm
KR_DROP = ("KR+-RB", "KR--RB", "KL+-KR+", "KL--KR-", "CMB-KR+", "CMB-KR-")
KR_ADD = (("CMB", "KL+", "tube64", "tie"), ("CMB", "KL-", "tube64", "tie"))
# the carrier's system pass (DEFAULT, 5 Dec; pass5, pass6 and pass8 failed, the last 50 to 126 x its limit): the carrier was a frame
# member, B3's and CMB's ties ran into it and its core ties out (frame model, F: 767 N into it from the cage and 7.6 N m at its sockets,
# against 361 N of its own load). KB comes off the carrier as its own printed lug node (KB_SEP), each on B3-KB, CMB-KB (moved from KL)
# and two 6 x 4 into the core's outer rear corners (KB-CA1 / CA2 up, KB-CKD down), 27 deep at the lug, 22 at the core (KB_SOCK,
# tube64c: 27 there stood the core out to 208.9, over the A1 mini's 180; 22 holds the lug's 9.1 N m at 47 % of its 19.4, x2
# landings, F). The carrier's ties regrouped so no two cross and no two sockets at a core hub stand within 25 deg (KL-CA beside
# KB-CA: 9 deg, both sockets 59 out; KL-CKT beside KF-CKT: 18 deg, the core's boss into the carrier, 111 mm3): KL up to CKT
# (inboard of KB-CA), KF's top ties to the core's top centre CTR (CARRIER_KB). The carrier keeps 8 core ties and only holds the pack
# (F: 280 N, 0.18 N m). Frame (F): landing worst 41.6 cm, the hits as before; L2 97.7 Hz with the pack held (413 with the core held,
# 103.9 before: the carrier no longer stiffens the rear cage). Alternatives (duet/overseer/NOTES.md, round 9, carrier): the rear
# cage tied to the core on its own (C1c, C1f: its nodes to 53 N m), tubes from B3 and CMB straight to the core past the carrier (C9:
# 2.7 mm off the pack's rear top edge, through the rear stop), compliant ties (C2: 865 N), KL to CTR (7.7 mm off KF-CKT, axes)
CARRIER_KB = (("KL+", "CKT+", "tube64t", "tie"), ("KL-", "CKT-", "tube64t", "tie"),
              ("KF+", "CTR", "tube64t", "tie"), ("KF-", "CTR", "tube64t", "tie"))
CARRIER_KB_DROP = ("KF+-CKT+", "KF--CKT-")
KB_SOCK = {"CA1:KB+": "tube64c", "CA2:KB-": "tube64c", "CKD+:KB+": "tube64c", "CKD-:KB-": "tube64c"}
KB_ADD = (("CMB", "KB+", "tube64", "tie"), ("CMB", "KB-", "tube64", "tie"),
          ("KB+", "CA1", "tube64k", "tie"), ("KB-", "CA2", "tube64k", "tie"),
          ("KB+", "CKD+", "tube64k", "tie"), ("KB-", "CKD-", "tube64k", "tie"))
# the corner hit on XB7 and the one-foot cases (DEFAULT, 4 Dec, scratch var_land k1 .. k7 on the vC frame, landing.py's model): the
# side cameras' middle rods to 3 mm with the landing path's 22.5 sockets (with 6 x 4 and 18: 38.0 cm, 4.2 g more), the front top
# ring's T0-T1 / T6-T7 sockets 9 to 13.5 (their moment at T7 limited the corner at 21.1), the front arms' chords to the core's floor
# (P0-CQF+, P3-CQF-) 13.5 to 22.5 (their pull-out next). Worst 18.6 -> 39.6 cm with NA-B7
# the front pods' lower arm (P0-CQF+, P3-CQF-) a 6 x 4 tube (DEFAULT, 5 Dec, the motor pod vibration study, duet/overseer/NOTES.md
# "Front arm tube"; duet/overseer/pod_vib.py): pods 1 and 4's first mode with the rotor (F) leaves the hover blade-pass band (205 to
# 250 Hz, E), 224 to about 259; 6.2 sockets at P0 / P3 and the core's CQF+- (tube64t: on the landing path 18 deep, wall 3.0).
# Alternative: the 3 x 1.5 rod in 22.5 sockets as before, DUET_FRONT_CHORD=rod3 (the build and every tool that imports this)
FRONT_CHORD = os.environ.get("DUET_FRONT_CHORD", "tube64t")
LAND_SEC = {"CML-B1": "rod3", "CMR-B5": "rod3", "T0-T1": "rod3dL", "T6-T7": "rod3dL", "P0-CQF+": FRONT_CHORD, "P3-CQF-": FRONT_CHORD}
# B7's rim sockets 30 deep (DEFAULT, 5 Dec, the requirement's 30 cm landing, duet/tools/landing30.py on the bare build): the
# front foot's worst is the pull-out of B7-B0 / B6-B7 at B7 (tilt 15, az 135): u 1.636 printed as drawn, 1.001 printed x down
# (duet/overseer/topo/rq_full26_b7x/landing30_B7.json). Pull-out capacity goes as the socket's depth (pi d L tau, frame.py), so
# 22.5 -> 30 (rod3x, 20 x the landing path's 1.5) gives about 0.75 (E). +2.6 g on the drone (M, the build). Alternative: B7 braced
# back (row 31's B7-CS / CTF rods, +29 g) or B7's room grown, which the frame model does not see
RIM_SEC = {"B7-B0": "rod3xL", "B6-B7": "rod3xL"}
# the nose split (Spark 5 Dec, on option B as built: "its fine just keep it", "as is"): NA-B0 / NA-B6 broken at their middles by
# S0 / S6, each braced to T0 / T7 and B7 (3 mm rods, 9 mm sockets; S0 / S6 bare like NA). On the bare build (F, 5 Dec): NA's
# handling 1.426 -> 0.947 (the 50 N at NA-B6's middle), its +x wall hit 0.718 -> 1.03, kept at 1.03 by Spark (a waiver on the 1.0
# hit limit, NA only); +18.3 g (M); the L2's field 5.48 -> 6.78 % blocked (F). Screened (5 Dec, duet/tools/nose_layout.py): NA-B0 /
# B6 sockets 22.5 deep (handling 2.43, the print direction turned), NA-B0 / B6 in 6 x 4 (hit 1.15, handling 1.04)
NOSE_S0 = tuple(float(NA[i] + 0.5 * (B0[i] - NA[i])) for i in range(3))
NOSE_SPLIT_ADD = tuple(m for m in NOSE_ADD if tuple(m[:2]) not in (("NA", "B0"), ("NA", "B6"))) + (
    ("NA", "S0", "rod3d", "cage"), ("S0", "B0", "rod3d", "cage"), ("S0", "T0", "rod3d", "cage"), ("S0", "B7", "rod3d", "cage"),
    ("NA", "S6", "rod3d", "cage"), ("S6", "B6", "rod3d", "cage"), ("S6", "T7", "rod3d", "cage"), ("S6", "B7", "rod3d", "cage"))
# the side cameras (DEFAULT): out of the front props' wash and the L2's field, the only room inside the hull is on the side wall
# between the props (scratch cam_fit3: at the front diagonal the hull stands 137 to 143 from the prop's axis and the camera needs
# 150); the view apex c here, 60 deg yaw and 10 down as before, the side wall's T1-B1 rod out of its frame. Alternative: the front
# diagonal bulged about 15 out at T0 / B0 for a camera there (longer rods, a wider nose, the L2's share up)
CAM_C = (30.0, 262.5, -44.5)
# the top ring bare (Spark 5 Dec: "we don't need bumpers on the none bottom nodes I mainly worry about landing"; "a bit sticking out
# is okay"): no dome, face or seat on T0 .. T7; the 8 bottom domes B0 .. B7 stay as the landing gear (duet/overseer/TPU_V2.md)
TOP_RING = tuple(f"T{i}" for i in range(8))


def params():
    return _d().final_params()


ROW29 = dict(
    V2=True, FACES=True, LAND=dict(depth_x=1.5, wall=3.0), ELEC2=True, LIGHTS="strip",
    L2=dict(base=L2_BASE, tilt=15.0, side=75.0, h=65.0, m=230.0, half=75.0),
    NODE_AT={"T0": T0, "T7": (T0[0], -T0[1], T0[2]), "B0": B0, "B6": (B0[0], -B0[1], B0[2]), "B7": B7},
    NOSE={"NA": NA, "S0": NOSE_S0, "S6": (NOSE_S0[0], -NOSE_S0[1], NOSE_S0[2])},
    FACE_EXTRA={"B7": (0.05, 0.0, -1.0)},
    NO_DOME=("NA", "S0", "S6") + TOP_RING, DOMES_IN_L2=False, BUMPER=None,   # the top ring bare (Spark 5 Dec: "I mainly worry about landing")
    FRONT_EDGE=True,
    CAM_AT={"CML": CAM_C, "CMR": (CAM_C[0], -CAM_C[1], CAM_C[2])},
    CAM_RODS_L=("B0", "B1", "B2"), CAM_RODS_R=("B6", "B5", "B4"),
    CORE_MAT="pctg", POD_MAT="pctg",
    RC_TIE="V", HU_U=40.0,
    CORE5=dict(x=2.5, L=115.0, W=64.0, z0=EL.FLOOR_Z0, z1=EL.FLOOR_Z0 + 64.0, zt_n=-22.5, zb_rear=3.5, zch=5.5),
    PACK_FRONT_CORE=True,
    # pack centre x, balanced (build_v2 from -111.0: CG x -0.01 C); None re-solves it (6 builds). 5 Dec (DEFAULT, round 7): 1.5 aft
    # of -110.95: the frame's pack-in CG read 2.98 mm (e81562b55) and the vm:1.54 picks (pods 1 to 4, plates, CMB) put it at 3.20;
    # the build reads CG x +2.59 (C; the carrier and band move with the pack), 2.83 mm with the picks (E). Alternative: the
    # electronics 10 aft in the core (0.43 mm)
    XP=-112.45,
    ADD=NOSE_SPLIT_ADD + HEAD_ADD + CARRIER_KB + KB_ADD, **CARRIER_V2,
    DROP=HEAD_DROP + KR_DROP + CARRIER_KB_DROP, KR_DX=KR_DX_V2, KR_SEP=True, KL_DX=KL_DX_V2, KB_SEP=True,
    MSEC={"HL+-B7": "tube64t", "HL--B7": "tube64t", "HL+-B0": "tube64t", "HL--B6": "tube64t",
          "CML-B0": "rod3d", "CMR-B6": "rod3d", "CML-B2": "rod3d", "CMR-B4": "rod3d", **LAND_SEC, **RIM_SEC,
          # T7-T0 (the 428 mm front top rod) 22.5 deep at both ends, wall 3 (5 Dec, GitHub run 47519624293, Bx.cf.L_T7_T0): T0's
          # handling 1.011 -> 0.710 grown (x 1.3 picked, 6.86 g); the drone +7.9 g (M) over the PCTG-CF frame, landing v1 39.5 cm,
          # NA's hit 1.034, the L2's field 6.93 %
          "T7-T0": "rod3L", "T0-T7": "rod3L"},
    CARBON=dict(rod3x=dict(od=3.0, id_=1.5, strength_MPa=1000.0, depth_mm=20.0, wall=2.0),   # RIM_SEC's rod (20 x 1.5 = 30 deep)
                tube64k=dict(od=6.0, id_=4.0, strength_MPa=600.0, depth_mm=27.0, wall=3.0),    # KB_ADD's lug ties (27 deep at the lug)
                tube64c=dict(od=6.0, id_=4.0, strength_MPa=600.0, depth_mm=22.0, wall=3.0)),   # their core ends (KB_SOCK, 22 deep)
    # S0 / S6's own sockets to NA and B0 / B6 22.5 deep, wall 3 (5 Dec, GitHub run 47509601071, nose_layout Bx.s0e): S0's handling
    # 1.18 -> 0.85 (NA-S0's middle), the only S0 fix that passed (15 deep 1.70, full collars 1.16); NA and B0 keep their sockets;
    # +3.5 g (M), the L2's field 6.78 -> 6.93 % blocked
    SOCK_AT={"S0:NA": "rod3L", "S0:B0": "rod3L", "S6:NA": "rod3L", "S6:B6": "rod3L", **KB_SOCK},
    # every node in PCTG (Spark's split, 6 Dec, relayed: "anything that would need flex we should go pctg and anything thats a mount
    # we go cf so the core since it has nodes it should be pctg"): the 5 Dec NODE_MAT that moved T0, T7, T2, T5, T3, T4, B1, B5, RB
    # and RC to PCTG-CF (GitHub run 47514961577: PCTG Z 21 against the PETG-CF proxy's 38) is dropped; on Spark's spools the two
    # read the same strength (duet/research/print_materials.md). PCTG-CF is only for the small bolt-on mounts: the motor plates and
    # the flow clip. Nodes that fail in PCTG are regrown by their owners.
    ELEC_CAM=dict(cam_post_d=12.0, cam_post_h=8.0, pilot_d=3.2, pilot_l=6.0, cam_plate=4.0,   # 4.0 as the coupon (3.0: necks, CML)
                  into="M2.5 heat-set insert in a Ø3.2 x 6 blind hole (his camera mount)"),
)


# ---- row 30, the L2 guard on the least blocked share (Spark 4 Dec: "make sure the guard for the lidar blocks as little of its viewing
# range as possible"; his 3 Dec rule stands: the L2 inside the cage, cage members may cross its field, props may not). The study
# (duet/overseer/NOTES.md "The L2 field", every layout on this frame, duet/tests/l2_guard_field.py): NA-B7 takes the largest share of
# every five-rod nose (1.2 to 2.8 %), so it goes; B7 moves 3.0 forward onto the straight line B0-B6, so the rim's two rods are one
# straight edge and the nose's bottom face NA-B0-B6 is a triangle (the shell lists that edge, RIM_LINE in design.main); NA 14 up;
# B7-CF back (6 x 4) holds the L2's mount at 100 Hz without NA-B7. Built: 3.60 % of the field against 5.52 (E, meshes), but landing
# worst 35.2 cm against 40.5 and flat 68.9 against 93.0 (F): NA-B7 also stiffens B7, the front foot. Not kept (design.STEPS row 30).
NA_L2 = (360.0, 0.0, -20.0)
B7_LINE = (B0[0], 0.0, B0[2])
NOSE4_ADD = tuple(m for m in NOSE_ADD if tuple(m[:2]) != ("NA", "B7"))
ROW30 = dict(NOSE={"NA": NA_L2}, NODE_AT={"B7": B7_LINE}, RIM_LINE=("B0", "B7", "B6"),
             ADD=NOSE4_ADD + HEAD_ADD + CARRIER_ADD + KR_ADD + (("B7", "CF", "tube64t", "boom"),),
             DROP=tuple(d for d in HEAD_DROP + KR_DROP if d != "B7-CF"))

# ---- row 31, B7 braced behind the L2's field (the brace study, 4 Dec: duet/overseer/NOTES.md "The L2 field", B7 brace; every layout in
# duet/results/overseer_l2_brace.json). Row 30's four-rod nose with NA 8 higher (360, 0, -12: 3.45 % blocked, E), B7 tied to the
# core's side hubs CS+- and up to its top front CTF by 3 mm rods (all 107 deg or more off the L2's axis, outside its 93 deg field), and
# the joints that then govern a landing one socket size deeper: the roof's RC-T0 / RC-T7 9 -> 15 mm (rod3), T0-T1 / T6-T7 13.5 -> 22.5
# (rod3L), CMB-RB 15 -> 22.5 (rod3L) and B1 / B5-CS 18 -> 27 (tube64, landing path). Built: worst landing 44.2 cm against today's 40.5,
# L2 mount 100.2 Hz (F), +29.0 g on row 29 (M).
NA_L2B = (360.0, 0.0, -12.0)
B7_BRACE_ADD = (("B7", "CS+", "rod3", "brace"), ("B7", "CS-", "rod3", "brace"), ("B7", "CTF", "rod3", "brace"))
B7_BRACE_MSEC = {"RC-T0": "rod3", "RC-T7": "rod3", "T0-T1": "rod3L", "T6-T7": "rod3L", "CMB-RB": "rod3L", "B1-CS+": "tube64",
                 "B5-CS-": "tube64"}
ROW31 = dict(ROW30, NOSE={"NA": NA_L2B}, ADD=ROW30["ADD"] + B7_BRACE_ADD, MSEC=B7_BRACE_MSEC)   # MSEC merges onto row 29's
