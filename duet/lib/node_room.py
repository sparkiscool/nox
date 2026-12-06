"""Rod room (Spark 4 Dec: "So right now we have a base shape and topology only builds on top of it that can't be optimal right it
should grow around the rods instead"): a node's topology setup where only the true interfaces are fixed and the material may grow
round and between the rod sockets.

Why the old setup only grew the base (duet/scout/topo_prep.py, which the Overseer's imports): Setup.collar drew each socket's whole
collar fixed (bore / 2 + wall all round, plus its floor), star_room gave each socket only the hull of that collar grown 3 to 5 mm
with a hub ball, and the mouth cut stopped everything at the mouth plane. The design room was a thin shell over locked collars
plus the ball at the centre: no room between neighbouring sockets for a web and none along a rod. On the Overseer the fixed
parts were 84 to 95 % of each node (C), so 12 nodes were not run.

The rod room (DEFAULT, 4 Dec):
  fixed  each socket's bore lining only: bore_cut / 2 out to bore_cut / 2 + LINING (2.0, the wall rule) over the socket depth,
         with a LINING floor behind the bore and every finished cut kept (bore, teardrop roof, lead-in, vent). A teardropped bore
         gets its roof's rise on top (Scout 0.1, Overseer tear_top 0.5), so the lining is 2.0 over the roof too. The face or seat
         and the screw / insert bosses exactly as each drone's setup holds them (the Scout with --seat-exact: the washer ring out of
         the dome's room cut, the land held flat). Nothing else is drawn: the rest of each collar and the hub are room.
  room   a hub ball (HUB_FRAC x the longest socket reach, HUB_MIN at least) hulled with each socket's envelope (a cylinder from 2
         behind the bore floor to the mouth, at the old collar's radius + GROW), plus the hull of each pair of neighbouring
         sockets' envelopes (neighbours: the edges of the convex hull of the socket axes on the unit sphere, under NEIGH_DEG apart),
         plus each other fixed body hulled with the hub. Optional sleeve (SLEEVE mm past the mouth, the bore cut through): off by
         default, because no load region of either drone's setup loads it (the rod's end force acts on the lining over the socket
         depth and its end moment as a couple across the mouth and floor thirds, all inside the socket), so it could only add
         grid. Every keep-out of the drone's own setup is kept (other parts, rods, prop discs + wash, sensor fields, swap, access
         and slide paths, the bumper and its slide-on path, each rod's own path and the mouth cut round it).
  loads  each drone's own cases, unchanged.

Used by duet/scout/topo_prep.py and duet/overseer/topo_prep.py behind --rod-room: one call, install(module), before the parts are
set up. It swaps four of that module's functions for the run (the collar, the Overseer's socket interfaces, the room, the write),
each a wrapper round the module's own, so the rest of each setup (cuts, keep-outs, loads, mirror) is the module's.
"""
import math
import numpy as np

LINING = 2.0          # DEFAULT: the fixed wall round each bore (the 2.0 wall rule); its floor behind the bore the same
TEAR_SCOUT = 0.1      # the Scout's teardrop roof sits 0.1 over the bore (topo_prep.add_socket_cuts)
TEAR_OS = 0.5         # the Overseer's (design.SOCKET_FX tear_top)
GROW = 6.0            # DEFAULT: each socket's envelope at the old collar's radius + 6
HUB_FRAC, HUB_MIN = 0.65, 9.0   # the hub ball (the Scout's pass 5 numbers)
NEIGH_DEG = 120.0     # DEFAULT: neighbouring sockets for a web, at most this far apart
SLEEVE = 0.0          # DEFAULT off: room along the rod past the mouth (see above)
WEBS = True           # the pair webs (hull of each pair of neighbouring envelopes)
FULL_HULL = False     # the room as one convex hull of the hub and every envelope (Arup / Galjaard's node domain)
SOCK_K = {}           # the Overseer: {other node: k}, that socket k of its depth (its floor and the rod's end stay, the mouth moves in:
                      # no cut list change); only where the frame model's bond and bearing still pass (node_landing.py's scan).
                      # k > 1 deepens it the same way, the mouth moving out along the rod: the bore runs on at the drawn bore's
                      # radius, the skin covers the whole new depth (the bond the dynamic landing needs, landing_model v2), the
                      # mouth cut and the envelope follow; the rod still ends at the same floor (no cut list change)
BOND_K = {}           # the Overseer: {other node: k}, the lining fixed only over k of that socket's depth from its floor (the bonded
                      # length); the bore stays full depth and its wall past the bonded length is room; the rod's loads act there
SEAT_ROOM = ""        # the Overseer: a domed build's folder; a node built bare here (NO_DOME) gets its domed twin's seat as room
                      # (the domed node's mesh there less this node, Spark 5 Dec: the freed seat area is design room)
PRINT_DOWN = {}       # the Overseer: {node: [x, y, z]}, that node printed with this drone-frame direction down (the setup's own print
                      # frame: the engine's in-layer and across-layer checks, the print file); else the design's print_down
SKIN = 0.0            # the skin room (Spark 5 Dec), off at 0: the fixed skin's thickness round each bore and under the seat
SKIN_TAU = 6.0        # MPa, the glue's average shear: the landing model's pick (duet/tests/landing_model.py CAP_V2, J-B Weld in a
                      # printed socket, E); research rule 26 designs at 4 (duet/research/materials_and_joints.md, E)
SKIN_SF = 1.1         # the topology's safety factor on its crash class, which every landing and crash case here is
                      # (duet/topo/material.py SAFETY["crash"]); set from there in install()
SKIN_FLOOR_D = 3.0    # the bond floor, 3 d (duet/overseer/design.py: "3 d (18 mm), the research's bond floor"; E)
SKIN_BEND = 0.0       # off at 0; else the mouth pressure (MPa) the skin's length must keep the end moment under, p = 6 M / (d L^2)
                      # (research rule 24: 20 MPa at the system's crash moment, E)
L2_SHADOW = -1.0      # off below 0; else the L2 field's shadow is room (the coordinator, 5 Dec, DEFAULT: NA / S0 sit wholly in the
                      # L2's field): the field cells behind a solid that stays (the node's socket skins with their rods, the carbon
                      # members) as seen from the L2's optical centre; each caster shrunk this much (mm) for the grid's cells
CLIP_MM = {}          # node -> mm: its room clipped to the drawn node's box + mm a side (topo_prep CLIP; nodes12, 5 Dec: B0 and B7
                      # read 456,192 / 360,448 cells at h 1.0 over the engine's 300,000; the far corners of their rod room are envelope waste)
SKIN_FACE = True      # the skin room skins the seat's face; False keeps the face as each drone's setup draws it (the coordinator, 5 Dec:
                      # bumper nodes keep their faces drawn until the TPU bumper pick lands)
VARIANT = "base"
_LIN = []             # this process's bore linings (kept out of the "each other fixed body with the hub" hulls)
_FULL = {}            # id(a skin-room face) -> the face as drawn: its hull with the hub stays in the room
_FIELDS = []          # this process's sensor fields as the setup keeps them out: (name, manifold), for the field check
_NAMES = []           # the Scout's field names, in the order its main() makes the cones

# the field of room setups compared on both B1s (Spark 4 Dec: research and test each design choice, not one or two structures)
VARIANTS = dict(
    base=dict(),                                        # lining 2.0, envelope + 6, pair webs, hub 0.65 x reach
    e3=dict(grow_mm=3.0),                               # envelope + 3 (close to the old star room's 3 to 5)
    e10=dict(grow_mm=10.0),                             # envelope + 10
    nowebs=dict(webs=False),                            # hub + each socket only, no pair webs
    hull=dict(full_hull=True),                          # one convex hull of the hub and every envelope (+ 6)
    hull10=dict(full_hull=True, grow_mm=10.0),          # the same at + 10
    lin25=dict(lining_mm=2.5),                          # lining 2.5
    lin26=dict(lining_mm=2.6),                          # lining 2.6: the Scout's WALL_MIN (the 2.0 rule as solid_check reads it at
                                                        # erode 1.0; a lining of 2.0 left islands at the mouths, rr_base_rk wall2)
    lin30=dict(lining_mm=3.0),                          # lining 3.0: the Overseer's drawn socket wall
    hub45=dict(hub_frac=0.45),                          # a smaller hub ball
    # the room shapes again at lining 2.6 (the lining that can pass the wall check), lin26 their reference
    s_e3=dict(lining_mm=2.6, grow_mm=3.0),
    s_e10=dict(lining_mm=2.6, grow_mm=10.0),
    s_nowebs=dict(lining_mm=2.6, webs=False),
    s_hub45=dict(lining_mm=2.6, hub_frac=0.45),
    s_hull=dict(lining_mm=2.6, full_hull=True),
    # the Overseer's B1 (the coordinator, 4 Dec: its linings and seat are ~87 % of the node, so the grams go to the collars and no
    # web forms): sockets shortened where the frame model's bond and bearing still pass, or the lining over the bonded length only
    # (the ratios come from duet/tools/node_landing.py's socket scan; the gen x 1.3 / x 1.6 runs use lin26 with --gen-scale)
    # B1's sockets toward T1 (half depth), B2 and CS+ (two thirds) keep the drone's landing on today's model (40.5 cm) and the
    # pick's screen (36.4); shorter, or toward B0 and T2 (today's model) or CML (both), B1's own socket governs lower
    # (duet/overseer/topo/rodroom/landing_sockets_B1.json, F)
    o_short=dict(lining_mm=2.6, sock_k={"T1": 0.5, "B2": 0.667, "CS+": 0.667}),
    o_bond=dict(lining_mm=2.6, bond_k={"T1": 0.5, "B2": 0.667, "CS+": 0.667}),
    # the skin room (Spark 5 Dec, via the coordinator: "It looks like the full tube for the rid is till there I thought we are not
    # using base geometrical shapes to grow from"; supersedes the full linings above). Fixed only: (a) each bore's contact surface
    # with a SKIN skin over the bonded length the rod needs from its floor, L = max(SF x the socket's worst axial pull over every
    # landing and crash case / (tau pi d), the bond floor 3 d), at most the socket's depth; (b) the seat's contact face with a SKIN
    # skin (the dish's floor and its 45 deg wall, the land, the washer ring); (c) the inserts' bosses at the hard rule's minimum
    # (3.0 round each pilot). The bore stays cut full depth (the rod seats as before); the rest of each tube, the pedestal and the
    # hub are room; the rod's force and end moment act on the skin (the couple across its own thirds, so the moment is kept)
    skin=dict(skin_mm=2.0),
    skin26=dict(skin_mm=2.6),                           # the same at 2.6 (the Scout's WALL_MIN, lin26's wall-check fix)
    skin_b=dict(skin_mm=2.0, skin_bend_MPa=20.0),       # the same, the skin also long enough for the end moment (rule 24's 20 MPa)
    # the roll-out (5 Dec): B1's skin26 sockets as grown (each 3 mm rod held over 9 mm, CML and T1 cut from 22.5) took the Overseer's
    # landing from 40.5 to 5.8 cm (landing v1, the twin's CMR socket); at rule 24's bending length it reads 40.5 again
    # (duet/overseer/topo/rr_skin_b/landing_B1.json, F). So the skin's length is max(pull, 3 d, rule 24), at 2.6, the face drawn
    skin26_b=dict(skin_mm=2.6, skin_bend_MPa=20.0),
    skin26_bf=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False),
    # B7 (5 Dec): the drawn Overseer's dynamic landing (landing_model v2) fails at 17.6 cm by B6-B7's pull-out at B7 (the 3 mm rod's
    # 22.5 bond); B7's two 3 mm sockets deepened, the mouths out along the rods (node_landing.py's @B6:k scan, F)
    skin26_bfd=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, sock_k={"B6": 1.35, "B0": 1.35}),
    # the requirement (5 Dec): every socket's bond at its full drawn depth (skin_floor_d 100 makes L the depth), so the drone keeps
    # the drawn sockets' landing (the shortened skins took B0's landing v1 to 28.2 cm, B0-T1's moment); the 2.6 skin, faces drawn
    full26=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0),
    # RC (nodes4, 5 Dec): full26's room had no cell joined to RC's support (sock RC-CTF), so the run had no design: the same skins
    # with one convex hull of the hub and every envelope (+ 6, + 10), less the same keep-outs
    full26_hull=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, full_hull=True),
    full26_hull10=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, full_hull=True, grow_mm=10.0),
    # B7 printed on its side, +x down (5 Dec): the dynamic landing (v2) failed at 17.6 cm by B6-B7's pull-out at B7, the tie's two
    # 3 mm sockets across B7's layers (the design's print_down, -y); with x down the tie and the head tubes run in the layers and
    # the drone's v2 landing reads 30.7 cm without deeper sockets (node_landing #down=1,0,0; x 1.6 deep sockets on the old face 29.6)
    full26_b7x=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, print_down={"B7": [1.0, 0.0, 0.0]}),
    # the top ring bare (Spark 5 Dec: "we don't need bumpers on the none bottom nodes"): built with NO_DOME, the seat area as room
    full26_nd=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, seat_room="/tmp/rr_overseer_domed"),  # the domed build's T meshes, copied aside
    # NA and S0 / S1 (the coordinator, 5 Dec, DEFAULT): wholly inside the L2's 93 deg field, so full26 leaves them no room. Their
    # room is the field's shadow only: the cells a ray from the L2's optical centre reaches only through a solid that stays
    # (l2_shadow below), so growth there blocks nothing more; room outside the field as full26. Not taken: NA moved out of the
    # field (a layout change through the nose), growth anywhere in the field (Spark's field rule)
    full26_l2s=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, l2_shadow_mm=0.5),
    # B0 and B7 (nodes12, 5 Dec): over the engine's 300,000 cells at h 1.0 (456,192 / 360,448), so the room is clipped to the drawn
    # node's box + 10 / + 4 mm a side (E, scratch clipest: 76 / 86 % of the room kept; M: B0 286,720 cells, B7 at + 6 still read
    # 315,392); h stays 1.0 so the rating stays at h 1.0
    full26_c10=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, clip_mm={"B0": 10.0, "B6": 10.0}),
    full26_b7x_c4=dict(skin_mm=2.6, skin_bend_MPa=20.0, skin_face=False, skin_floor_d=100.0, print_down={"B7": [1.0, 0.0, 0.0]},
                       clip_mm={"B7": 4.0}),
)


def params():
    return dict(variant=VARIANT, lining_mm=LINING, tear_scout_mm=TEAR_SCOUT, tear_overseer_mm=TEAR_OS, grow_mm=GROW, hub_frac=HUB_FRAC,
                hub_min_mm=HUB_MIN, neigh_deg=NEIGH_DEG, webs=WEBS, full_hull=FULL_HULL, sleeve_mm=SLEEVE, sock_k=SOCK_K, print_down=PRINT_DOWN, seat_room=SEAT_ROOM,
                bond_k=BOND_K, skin_mm=SKIN, skin_tau_MPa=SKIN_TAU, skin_sf=SKIN_SF, skin_floor_d=SKIN_FLOOR_D, skin_bend_MPa=SKIN_BEND,
                skin_face=SKIN_FACE, l2_shadow_mm=L2_SHADOW, clip_mm=CLIP_MM)


def set_variant(name, **over):
    """set this process's room numbers to one entry of VARIANTS (over the DEFAULTs), with any overrides"""
    global LINING, GROW, HUB_FRAC, HUB_MIN, NEIGH_DEG, WEBS, FULL_HULL, SLEEVE, VARIANT, SOCK_K, BOND_K, SKIN, SKIN_TAU, SKIN_FLOOR_D, SKIN_BEND, SKIN_FACE
    global PRINT_DOWN, SEAT_ROOM, L2_SHADOW, CLIP_MM
    kw = dict(VARIANTS.get(name, {}), **over)
    L2_SHADOW = float(kw.get("l2_shadow_mm", -1.0))
    CLIP_MM = {k: float(v) for k, v in (kw.get("clip_mm") or {}).items()}
    SEAT_ROOM = str(kw.get("seat_room") or "")
    PRINT_DOWN = {k: [float(x) for x in v] for k, v in (kw.get("print_down") or {}).items()}
    SOCK_K = dict(kw.get("sock_k") or {}); BOND_K = dict(kw.get("bond_k") or {})
    SKIN = float(kw.get("skin_mm", 0.0)); SKIN_TAU = float(kw.get("skin_tau_MPa", 6.0)); SKIN_FLOOR_D = float(kw.get("skin_floor_d", 3.0))
    SKIN_BEND = float(kw.get("skin_bend_MPa", 0.0)); SKIN_FACE = bool(kw.get("skin_face", True))
    LINING = float(kw.get("lining_mm", SKIN or 2.0)); GROW = float(kw.get("grow_mm", 6.0)); HUB_FRAC = float(kw.get("hub_frac", 0.65))
    HUB_MIN = float(kw.get("hub_min_mm", 9.0)); NEIGH_DEG = float(kw.get("neigh_deg", 120.0)); WEBS = bool(kw.get("webs", True))
    FULL_HULL = bool(kw.get("full_hull", False)); SLEEVE = float(kw.get("sleeve_mm", 0.0)); VARIANT = name
    return params()


PARAMS = params()


L2_OPT_H = 40.0       # E: the L2's optical centre above its base face (duet/tests/l2_field.py OPT_H)
L2_NEG_DEG = 3.0      # the L2's negative-angle mode: 3 deg below its base plane all round (dimensions.md M; l2_field.py NEG_DEG)


def l2_field(A, lo, hi):
    """the L2's real field as a solid inside the box lo..hi (drone frame; the L2 study, 4 Dec, duet/tests/l2_field.py and
    l2_members.rays): every direction from the optical centre (the L2 base + 40 along its up axis, tilted by design_params L2 tilt)
    within 90 + 3 = 93 deg of that axis, i.e. the half-space ahead of the base plane tilted 3 deg back. Built as the box less the
    87 deg cone behind the optical centre (the cone's facets sit inside the true cone, so the field read here is a hair larger,
    the safe side). Returns (field, optical centre, axis); field None when the box lies wholly behind the field"""
    from duet.lib import geom as G
    L2 = A["design_params"]["L2"]; t = math.radians(L2["tilt"])
    ax = np.array([math.cos(t), 0.0, -math.sin(t)])
    O = np.asarray(L2["base"], float) + L2_OPT_H * ax
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    C = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    B = G.box(lo, hi)
    depth = float(((O - C) @ ax).max())                 # how far the box reaches behind the optical centre
    if depth <= 0:
        return B, O, ax
    L = depth + 5.0
    back = G.cyl(O, O - ax * L, 0.001, L * math.tan(math.radians(90.0 - L2_NEG_DEG)), seg=192)
    f = B - back
    return (None if f.is_empty() else f), O, ax


def l2_angle(A, p):
    """a point's angle off the L2's axis seen from its optical centre (deg): inside the field at 93 or less"""
    L2 = A["design_params"]["L2"]; t = math.radians(L2["tilt"])
    ax = np.array([math.cos(t), 0.0, -math.sin(t)])
    d = np.asarray(p, float) - (np.asarray(L2["base"], float) + L2_OPT_H * ax)
    return float(np.degrees(np.arccos(np.clip(d @ ax / np.linalg.norm(d), -1, 1))))


def _shadow_of(G, mf, c, O, reach):
    """the shadow of a convex solid c seen from O, out to reach from O: every point O + t (p - O), p in c, t >= 1 (for a convex c
    that set is the hull of c and c scaled about O; c itself is in it). None when O is within 1 mm of c"""
    P = np.asarray(c.to_mesh().vert_properties, float)[:, :3]
    dmin = float(np.linalg.norm(P - O, axis=1).min())
    if dmin < 1.0:
        return None
    k = (reach + 5.0) / dmin
    return mf.Manifold.hull_points(np.vstack([P, O + k * (P - O)]).tolist())


def l2_shadow(A, S, orig, O, lo, hi, margin, log=print):
    """the L2 field's shadow inside the box lo..hi (drone frame): the space a ray from the L2's optical centre O reaches only through
    a solid that stays when the node is grown, so solid grown there adds no blocked view (the coordinator, 5 Dec, DEFAULT). The
    casters, each a convex solid shrunk by margin (mm; the grid's cells straddle the shadow's edge):
      each socket's skin with its rod in the bore: a cylinder of the bore radius + the skin - margin, from the skin's floor to the
        least bonded length the skin keeps (min(depth, SKIN_FLOOR_D x d)), cut back from the mouth until the drawn node fills it
        (the skin is the drawn node within that radius; the rod fills the bore, its 0.1 clearance taken as shut);
      every carbon member of the assembly, each straight piece a cylinder of its outer radius - margin (a 6 x 4 tube counted solid:
        both its ends sit in socket floors, so no ray runs down its bore).
    The node's drawn body is no caster: the run replaces it. Nor are the faces, bosses or other parts (the safe side).
    Returns (shadow or None, rows)"""
    import os
    import manifold3d as mf
    import trimesh
    from duet.lib import geom as G
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    C = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    reach = float(np.linalg.norm(C - O, axis=1).max())
    B = G.box(lo, hi)
    casters, rows = [], []
    t = SKIN or LINING
    socks = list(S.socks.values()) if isinstance(S.socks, dict) else list(S.socks)
    for q in socks:
        if "a0" not in q:
            continue
        u = np.asarray(q["u"], float); u = u / np.linalg.norm(u); a0 = np.asarray(q["a0"], float); R = float(q["R"])
        r = R + t - margin
        d = 6.0 if 2 * float(q.get("R0", R)) > 4.5 else 3.0
        top = float(q["depth"]) if SKIN <= 0 else min(float(q["depth"]), SKIN_FLOOR_D * d)
        solid = orig + G.cyl(a0 - u * 0.05, a0 + u * (float(q["depth"]) + 0.05), R + 0.02, seg=48)   # the rod in its bore

        def res(s0, s1):
            # the caster's outer 0.8 mm must be the drawn node's (the skin): a ray in through its side then meets solid first; the
            # inside (the rod, its glue, the floor and its 2 mm vent) is taken as shut. Its ends: the floor's skin and the rod
            c = G.cyl(a0 + u * s0, a0 + u * s1, r, seg=40)
            ring = c - G.cyl(a0 + u * (s0 - 1.0), a0 + u * (s1 + 1.0), r - 0.8, seg=40)
            return c, float((ring - solid).volume()) / max(float(ring.volume()), 1e-9)
        got = None
        for s0 in (-(t - margin), 0.0):
            s1 = top
            while s1 - s0 >= 2.0:
                c, e = res(s0, s1)
                if e < 0.01:
                    got = (c, s0, s1, e); break
                s1 -= 0.5
            if got:
                break
        if got is None:
            rows.append(dict(caster=f"skin {q['nm']}", used=False, why="the drawn node does not fill 2 mm of it"))
            continue
        casters.append(got[0])
        rows.append(dict(caster=f"skin {q['nm']}", used=True, r_mm=round(r, 2), from_mm=round(got[1], 2), to_mm=round(got[2], 2),
                         depth_mm=round(float(q["depth"]), 2), unfilled_share=round(got[3], 4)))
    for p in A["parts"]:
        if p.get("material") != "carbon" or not p.get("mesh"):
            continue
        f = p["mesh"]
        if not os.path.exists(f):
            continue
        m = trimesh.load(f, force="mesh")
        if p.get("pose"):
            m.apply_transform(np.asarray(p["pose"], float))
        for k, piece in enumerate(m.split(only_watertight=False) if len(m.faces) else []):
            V = np.asarray(piece.vertices, float); c0 = V.mean(0)
            w, vec = np.linalg.eigh(np.cov((V - c0).T)); ax = vec[:, -1]
            s = (V - c0) @ ax; rad = np.linalg.norm((V - c0) - np.outer(s, ax), axis=1)
            ro = float(rad.max())
            outer = rad > ro - 0.15                                  # a tube's outer ring (its bore's ring lies inside)
            if outer.mean() < 0.3 or ro - margin < 0.5 or (s.max() - s.min()) < 2 * ro:   # not a plain round member, or too thin
                rows.append(dict(caster=f"{p['name']} [{k}]", used=False, why=f"not a plain cylinder (r {rad.min():.2f} to {ro:.2f})"))
                continue
            e0, e1 = c0 + ax * s.min(), c0 + ax * s.max()
            # a member clear of the box's shadow cone is skipped by the box intersection below
            casters.append(G.cyl(e0, e1, ro - margin, seg=24))
            rows.append(dict(caster=f"{p['name']} [{k}]", used=True, r_mm=round(ro - margin, 2), length_mm=round(float(s.max() - s.min()), 1)))
    sh = []
    for c, rw in zip(casters, [x for x in rows if x["used"]]):
        z = _shadow_of(G, mf, c, O, reach)
        if z is None:
            rw["used"] = False; rw["why"] = "the optical centre is at it"; continue
        z = z ^ B
        v = float(z.volume()) if not z.is_empty() else 0.0
        rw["shadow_in_box_mm3"] = round(v, 1)
        if v > 1e-3:
            sh.append(z)
    if not sh:
        return None, rows
    return _U(sh), rows


def _dish_skin(G, rf, zf, zt):
    """the space within SKIN of a dish (local frame: its floor at zf out to r rf, then 45 deg up and out) up to zt: the floor's
    plane and the wall's cone each moved SKIN out (their corner left sharp, so a hair over SKIN there)"""
    s = SKIN * math.sqrt(2.0)
    return G.cyl([0, 0, zf - SKIN], [0, 0, zt], rf + s - SKIN, rf + s + (zt - zf), seg=72)


def skin_sockets(S, G):
    """the skin room's sockets (write time, once every candidate case has been seen): each bore lining cut back to the bonded length
    the rod needs from the socket's floor, L = min(depth, max(SKIN_SF x worst pull / (SKIN_TAU pi d), SKIN_FLOOR_D x d, and with
    SKIN_BEND the length that keeps the worst end moment's mouth pressure 6 M / (d L^2) under it)), its load
    regions moved onto that length and the end moment's couple scaled by depth / L (the same moment over the shorter arm). The
    lining's freed wall inside a sensor field is kept out. Returns one row a socket"""
    socks = list(S.socks.values()) if isinstance(S.socks, dict) else list(S.socks)
    pulls = S.__dict__.get("_rr_pull", {})
    rows, scale = [], {}
    for q in socks:
        u = np.asarray(q["u"], float); u = u / np.linalg.norm(u)
        if "a0" in q:                                               # the Overseer
            a0 = np.asarray(q["a0"], float); br = float(q["R"]); tear = TEAR_OS if q.get("horiz") else 0.0; db = 2 * float(q["R0"])
            floor_back = SKIN
        else:                                                       # the Scout
            a0 = np.asarray(q["c"], float) + u * q["stop"]; br = q["bore_cut"] / 2.0; tear = TEAR_SCOUT; db = q["bore_cut"]
            floor_back = min(SKIN, float(q["stop"]))
        d = 6.0 if db > 4.5 else 3.0                                # the rod: 3 mm rod or 6 x 4 tube (the only two carbon sizes)
        depth = float(q["depth"])
        pull, push, mom = pulls.get(q["nm"], (0.0, 0.0, 0.0))
        Lp = SKIN_SF * max(pull, 0.0) / (SKIN_TAU * math.pi * d)
        Lf = SKIN_FLOOR_D * d
        Lb = math.sqrt(6.0 * mom / (d * (SKIN_BEND or 20.0))) if mom > 0 else 0.0
        L = min(depth, max(Lp, Lf, Lb if SKIN_BEND > 0 else 0.0))
        if q.get("_rr_a1_0") is not None:                           # a deep socket (SOCK_K > 1): bonded over its whole new depth
            L = depth
        old = q.get("_rr_lin_obj")
        new = G.cyl(a0 - u * floor_back, a0 + u * L, br + SKIN + tear, seg=40)
        if getattr(S, "_rr_orig", None) is not None:
            new = S._rr_orig ^ new
        if q.get("_rr_a1_0") is not None:                           # and its skin runs on past the drawn mouth
            new = new + G.cyl(np.asarray(q["_rr_a1_0"], float) - u * 0.5, a0 + u * L, br + SKIN + tear, seg=40)
        if old is not None:
            for lst in (S.drawn, S.__dict__.setdefault("_rr_lin", [])):
                for i, x in enumerate(lst):
                    if x is old:
                        lst[i] = new
            freed = old - new
            for fn, f in _FIELDS:
                g = freed ^ f
                if not g.is_empty() and g.volume() > 1e-3:
                    S.keep.append(g)
        _LIN.append(new); q["_rr_lin_obj"] = new
        rr = br + 1.0; L3 = L / 3.0; top = a0 + u * L
        S.region(q["nm"], G.cyl(a0 - u * 0.6, top, rr, seg=40))
        S.region(q["nm"] + ":mouth", G.cyl(top - u * L3, top, rr, seg=40))
        S.region(q["nm"] + ":floor", G.cyl(a0 - u * 0.6, a0 + u * L3, rr, seg=40))
        scale[q["nm"]] = depth / L
        q["skin_mm"] = round(L, 2)
        rows.append(dict(socket=q["nm"], rod_d_mm=d, depth_mm=round(depth, 2), pull_N=round(pull, 1), push_N=round(push, 1),
                         moment_Nmm=round(mom, 1), L_pull_mm=round(Lp, 2), L_floor_mm=round(Lf, 2), L_skin_mm=round(L, 2),
                         L_bend20_mm=round(Lb, 2), freed_mm3=round(float((old - new).volume()), 1) if old is not None else None))
    for cs in S.cases:
        ps = []
        for nm, Fv in cs["pieces"]:
            base, _, tag = str(nm).partition(":")
            if tag in ("mouth", "floor") and base in scale:
                Fv = (np.asarray(Fv, float) * scale[base]).tolist()
            ps.append((nm, Fv))
        cs["pieces"] = ps
    S.notes.append("skin room: each bore's lining only over L = max(SF x worst pull / (tau pi d), 3 d) from its floor (SF "
                   f"{SKIN_SF:g}, tau {SKIN_TAU:g} MPa, E), {SKIN:g} thick; the rest of each tube is room; the rod's force and end "
                   "moment act on that length: " + ", ".join(f"{r['socket'].split()[-1]} {r['L_skin_mm']:g} of {r['depth_mm']:g}"
                                                             for r in rows))
    return rows


def _U(ms):
    import manifold3d as mf
    ms = [m for m in ms if m is not None and not m.is_empty()]
    return mf.Manifold.batch_boolean(ms, mf.OpType.Add) if ms else mf.Manifold()


def neighbours(axes, max_deg=None):
    """pairs of sockets whose axes are neighbours: the edges of the convex hull of the unit axes (a triangulation of the sphere
    round the node), at most max_deg apart; all pairs within max_deg where the hull cannot be taken (under 4 axes, coplanar)"""
    max_deg = NEIGH_DEG if max_deg is None else max_deg
    k = len(axes)
    U_ = np.asarray([np.asarray(a, float) / np.linalg.norm(a) for a in axes])
    cosmax = np.cos(np.radians(max_deg))
    pairs = set()
    try:
        from scipy.spatial import ConvexHull
        if k < 4:
            raise ValueError
        for s in ConvexHull(U_).simplices:
            for i in range(3):
                a, b = sorted((int(s[i]), int(s[(i + 1) % 3])))
                pairs.add((a, b))
    except Exception:                                              # noqa: BLE001
        pairs = {(i, j) for i in range(k) for j in range(i + 1, k)}
    return sorted((i, j) for i, j in pairs if float(U_[i] @ U_[j]) >= cosmax - 1e-9)


def room(G, c, socks, drawn, linings=()):
    """the rod room of a node: the hub hulled with each socket's envelope, the hull of each pair of neighbouring envelopes, each
    other fixed body hulled with the hub, and the sleeves (if any). socks: {name: dict(c, u, stop, depth, ro)}"""
    c = np.asarray(c, float)
    qs = list(socks.values())
    reach = max(q["stop"] + q.get("_rr_depth0", q["depth"]) for q in qs)   # (shortened sockets keep the drawn hub)
    hub = G.sphere(c, max(HUB_MIN, HUB_FRAC * reach))
    env = []
    for q in qs:
        u = np.asarray(q["u"], float) / np.linalg.norm(q["u"]); qc = np.asarray(q["c"], float)
        env.append(G.cyl(qc + u * max(q["stop"] - 2.0, 0.0), qc + u * (q["stop"] + q["depth"]), q["ro"] + GROW, seg=32))
    if FULL_HULL:
        parts = [G.hull([hub] + env)]
    else:
        parts = [hub] + [G.hull([hub, e]) for e in env]
        if WEBS:
            for i, j in neighbours([q["u"] for q in qs]):
                parts.append(G.hull([env[i], env[j]]))
    if SLEEVE > 0:
        for q in qs:
            u = np.asarray(q["u"], float) / np.linalg.norm(q["u"]); m_ = np.asarray(q["c"], float) + u * (q["stop"] + q["depth"])
            parts.append(G.cyl(m_ - u * 0.5, m_ + u * SLEEVE, q.get("rl_lin", q["ro"]) + 3.0, seg=32))
    lin_ids = {id(x) for x in list(linings) + _LIN}
    parts += [G.hull([_FULL.get(id(d), d), hub]) for d in drawn if id(d) not in lin_ids and not d.is_empty()]
    return _U(parts)


def install(mod, drone):
    """put the rod room into a topo_prep module (duet.scout.topo_prep or duet.overseer.topo_prep), for this process"""
    import json, os as _os
    from duet.lib import geom as G
    if _os.environ.get("NODE_ROOM"):                       # a variant for this run: NODE_ROOM=<name> or a JSON of numbers
        v = _os.environ["NODE_ROOM"]
        if v.strip().startswith("{"):
            kw = json.loads(v); set_variant(kw.pop("variant", "custom"), **kw)
        else:
            set_variant(v)
    del _LIN[:]; del _FIELDS[:]; _FULL.clear()
    _NAMES[:] = ["camera field (30 deg)", "flow field (20 deg)"] if drone == "scout" else []
    Setup = mod.Setup
    TP = __import__("duet.scout.topo_prep", fromlist=["Setup"])
    global SKIN_SF
    try:
        from duet.topo.material import SAFETY
        SKIN_SF = float(SAFETY["crash"])
    except Exception:                                              # noqa: BLE001
        pass

    if not getattr(Setup.socket_load, "_rr", False):
        orig_sl = Setup.socket_load

        def socket_load(self, s, Fv, Mv):
            """the module's socket load, and for the skin room each socket's worst axial pull (the rod's end force on the node
            along the socket's outward axis: tension in the member) and end moment over every candidate case"""
            u = np.asarray(s["u"], float); u = u / np.linalg.norm(u)
            Fv_ = np.asarray(Fv, float); Mv_ = np.asarray(Mv, float)
            p = float(Fv_ @ u); m = float(np.linalg.norm(Mv_ - u * (Mv_ @ u)))
            d = self.__dict__.setdefault("_rr_pull", {})
            cur = d.get(s["nm"], (0.0, 0.0, 0.0))
            d[s["nm"]] = (max(cur[0], p), min(cur[1], p), max(cur[2], m))
            return orig_sl(self, s, Fv, Mv)
        socket_load._rr = True
        Setup.socket_load = socket_load

    def face_skin_scout(orig_face):
        def face_interface(S, G_, DS, D, n):
            """the Scout's raised face; in the skin room only its contact face is fixed: the face less everything over SKIN from the
            dish (its floor and 45 deg wall: the land and the washer ring stay), and the insert's boss (pilot + 3.0, 3.0 under)"""
            n0 = len(S.drawn)
            r = orig_face(S, G_, DS, D, n)
            if SKIN > 0 and SKIN_FACE and len(S.drawn) == n0 + 1:
                FC, sp = DS.FC, DS.FACE_SPEC
                c = np.asarray(D.nodes[n]["p"], float); u = DS.cap_dir(n, c)
                zf = float(D.extra["faces"][n]["z_f"]); dd = FC.dims(sp)
                T4 = np.eye(4); T4[:3, :3] = G._rot_z_to(u); T4[:3, 3] = c
                full = S.drawn[-1]
                skin = full ^ _U([_dish_skin(G, dd["R_FLOOR"], zf, zf + dd["RISE"] + 3.0).transform(T4[:3, :]),
                                  G.cyl([0, 0, zf - dd["PILOT_L"] - dd["BOSS"]], [0, 0, zf + 0.01], dd["PILOT_D"] / 2 + dd["BOSS"],
                                        seg=48).transform(T4[:3, :])])
                S.drawn[-1] = skin; _FULL[id(skin)] = full
                S.notes.append(f"skin room: the face fixed only within {SKIN:g} of the dish (floor, 45 deg wall, land, washer ring) and "
                               f"the insert's boss (pilot + 3.0); {float(full.volume()) - float(skin.volume()):.0f} mm3 of the pedestal "
                               f"is room")
            return r
        face_interface._rr = True
        return face_interface

    def face_skin_os(orig_face):
        def face_interface(S, D, n, q, orig):
            """the Overseer's face; in the skin room only its contact face is fixed: the face less everything over SKIN from the
            dish, and each insert's boss at the minimum (pilot + boss_wall 3.0 round, SKIN under the pilot, the node's material)"""
            n0 = len(S.drawn)
            r = orig_face(S, D, n, q, orig)
            if SKIN > 0 and SKIN_FACE and len(S.drawn) == n0 + 1:
                from duet.overseer import v2 as V2
                f = q["face"]; zf, zb = float(f["z_f"]), float(f["z_b"])
                v = np.asarray(q["v"], float); c = np.asarray(D.nodes[n]["p"], float); A = G._affine(G._rot_z_to(v), c)
                rb = V2.FACE["pilot_d"] / 2 + V2.FACE["boss_wall"]
                full = S.drawn[-1]
                boss = [G.cyl([x, y, zf - V2.FACE["pilot_l"] - SKIN], [x, y, zf + 0.5], rb, seg=40) for x, y in f["inserts_local"]]
                skin = _U([full ^ _dish_skin(G, V2.FACE["r_floor"], zf, max(zb, zf) + 3.0).transform(A),
                           orig ^ _U(boss).transform(A)])
                S.drawn[-1] = skin; _FULL[id(skin)] = full
                S.notes.append(f"skin room: the face fixed only within {SKIN:g} of the dish (floor, 45 deg wall, land) and the inserts' "
                               f"bosses (pilot + {V2.FACE['boss_wall']:g}); {float(full.volume()) - float(skin.volume()):.0f} mm3 of the "
                               f"pedestal is room")
            return r
        face_interface._rr = True
        return face_interface

    if hasattr(mod, "face_interface") and not getattr(mod.face_interface, "_rr", False):
        if drone == "scout":
            mod.face_interface = face_skin_scout(mod.face_interface)
            if mod is not TP and not getattr(TP.face_interface, "_rr", False):
                TP.face_interface = face_skin_scout(TP.face_interface)
        else:
            mod.face_interface = face_skin_os(mod.face_interface)

    if not getattr(Setup, "_rr_installed", False):
        orig_collar = Setup.collar

        def collar(self, nm, c, u, stop, depth, bore_draw, wall, bore_cut, floor=2.0):
            """the Scout's socket: the module's own collar (cuts, regions, mouth), its drawn collar swapped for the bore lining"""
            s = orig_collar(self, nm, c, u, stop, depth, bore_draw, wall, bore_cut, floor)
            uu = np.asarray(s["u"], float)
            rl = bore_cut / 2.0 + LINING + TEAR_SCOUT
            a = s["c"] + uu * max(stop - LINING, 0.0); m_ = s["c"] + uu * (stop + depth)
            lin = G.cyl(a, m_, rl, seg=40)
            self.drawn[-1] = lin                                      # (the module's collar appends its collar last)
            self.__dict__.setdefault("_rr_lin", []).append(lin); _LIN.append(lin)
            s["rl_lin"] = rl; s["_rr_lin_obj"] = lin
            if SLEEVE > 0:
                s["mouth"] = G.cyl(m_ + uu * SLEEVE, m_ + uu * 40.0, s["ro"] + 2.0, seg=40)
            return s
        Setup.collar = collar
        Setup._rr_installed = True

    if hasattr(mod, "socket_interfaces") and not getattr(mod.socket_interfaces, "_rr", False):
        orig_si = mod.socket_interfaces

        def socket_interfaces(S, socks, orig, lining=0.0):
            """the Overseer's sockets: the module's own interfaces (holes as built, bore past the mouth, vent, regions, mouth
            cut), each drawn collar (the part's material within the collar) swapped for the part's material within the lining.
            SOCK_K {other node: k}: that socket k deep (its floor and the rod's end stay, its mouth moves in; the envelope and
            the mouth cut follow). BOND_K {other node: k}: the lining and the rod's load regions over k of the depth from the
            floor only; the bore stays full depth and its wall past the bonded length is room"""
            for q in socks:
                k = float(SOCK_K.get(q["other"], 1.0))
                if k < 1.0 and not q.get("_rr_k"):
                    u = np.asarray(q["u"], float)
                    q["_rr_depth0"] = q["depth"]; q["depth"] = q["depth"] * k
                    q["a1"] = np.asarray(q["a0"], float) + u * q["depth"]; q["mid"] = np.asarray(q["a0"], float) + u * q["depth"] / 2
                    q["_rr_k"] = k
            n0 = len(S.drawn); nb0 = len(S.bores)
            orig_si(S, socks, orig)                             # its own collar only: the per-part lining (topo_prep --lining)
            lin_k = float(lining or 0.0)                        # is added to this lining below, so one lining body a socket
            if len(S.drawn) - n0 != len(socks):
                raise RuntimeError(f"rod room: {len(S.drawn) - n0} drawn bodies for {len(socks)} sockets")
            deep = [q for q in socks if float(SOCK_K.get(q["other"], 1.0)) > 1.0 and not q.get("_rr_k")]
            if deep:                                                # k > 1: the mouth moves out along the rod
                ib = nb0
                for q in socks:                                     # the module's cuts, in order: hole as built, past the mouth, vent
                    q["_rr_ib"] = ib; ib += 2 + (1 if q.get("vent") is not None else 0)
                for q in deep:
                    k = float(SOCK_K[q["other"]]); u = np.asarray(q["u"], float); a0 = np.asarray(q["a0"], float)
                    a1o = np.asarray(q["a1"], float)
                    q["_rr_depth0"] = q["depth"]; q["_rr_a1_0"] = a1o; q["depth"] = q["depth"] * k; q["_rr_k"] = k
                    q["a1"] = a0 + u * q["depth"]; q["mid"] = a0 + u * q["depth"] / 2
                    S.bores[q["_rr_ib"]] = G.cyl(a0 - u * 0.3, a1o - u * 0.05, q["R0"] + q["w"] - 0.6, seg=40) - orig
                    S.bores[q["_rr_ib"] + 1] =(G.cyl(a1o - u * 0.2, q["a1"] + u * 0.1, q["R"], seg=40)
                                                + G.cyl(q["a1"] - u * 0.2, q["a1"] + u * 60.0, q["R"] + 0.9, seg=32))
                    q["mouth"] = G.cyl(q["a1"] - u * 0.01, q["a1"] + u * 40.0, q["ro"] + 2.0, seg=40)
                nk = len(socks)                                     # the module's mouth keep-outs, last, one a socket, in order
                S.keep[-nk:] = [q["mouth"] - mod.U([G.cyl(np.asarray(o["a0"]) - np.asarray(o["u"]) * 2.0, o["a1"], o["ro"] + 0.3)
                                                    for o in socks if o is not q]) for q in socks]
                S.notes.append("deep sockets: " + ", ".join(f"{q['nm']} {q['_rr_depth0']:g} -> {q['depth']:g} mm (mouth out along "
                                                            "the rod)" for q in deep))
            for k, q in enumerate(socks):
                u = np.asarray(q["u"], float)
                rl = q["R"] + LINING + lin_k + (TEAR_OS if q.get("horiz") else 0.0)
                top = q["a1"]
                kb = float(BOND_K.get(q["other"], 1.0))
                if kb < 1.0:                                        # the bonded length from the floor: lining and loads there only
                    Lb = q["depth"] * kb; a0 = np.asarray(q["a0"], float); top = a0 + u * Lb
                    L3 = Lb / 3.0; rr = q["R"] + 1.0
                    S.region(q["nm"], G.cyl(a0 - u * 0.6, top, rr, seg=40))
                    S.region(q["nm"] + ":mouth", G.cyl(top - u * L3, top, rr, seg=40))
                    S.region(q["nm"] + ":floor", G.cyl(a0 - u * 0.6, a0 + u * L3, rr, seg=40))
                    q["bond_mm"] = round(Lb, 2)
                cyl = G.cyl(q["a0"] - u * (LINING + lin_k), top, rl, seg=40)
                S.drawn[n0 + k] = orig ^ cyl
                if q.get("_rr_a1_0") is not None:                    # a deep socket: its lining runs on past the drawn mouth
                    S.drawn[n0 + k] = S.drawn[n0 + k] + G.cyl(np.asarray(q["_rr_a1_0"]) - u * 0.5, top, rl, seg=40)
                S.__dict__.setdefault("_rr_lin", []).append(S.drawn[n0 + k]); _LIN.append(S.drawn[n0 + k])
                q["rl_lin"] = rl; q["_rr_lin_obj"] = S.drawn[n0 + k]
                if SLEEVE > 0:
                    a1 = np.asarray(q["a1"], float)
                    q["mouth"] = G.cyl(a1 + u * SLEEVE, a1 + u * 40.0, q["ro"] + 2.0, seg=40)
            S._rr_orig = orig
        socket_interfaces._rr = True
        mod.socket_interfaces = socket_interfaces

    orig_cone = getattr(mod.cone, "_rr_orig", mod.cone)  # every field cone the setup's main() keeps out, named in that order

    def cone(*a_, **k_):
        m = orig_cone(*a_, **k_)
        k = len(_FIELDS)
        _FIELDS.append((_NAMES[k] if k < len(_NAMES) else f"field {k}", m))
        return m
    cone._rr_orig = orig_cone
    mod.cone = cone

    if hasattr(mod, "part_setup") and drone == "overseer" and not getattr(mod.part_setup, "_rr", False):
        orig_ps = mod.part_setup

        def part_setup(D, A, name, key, cases, keep_all, swap, rods_all, solids, hold):
            """the Overseer's part setup; on a node, every sensor field kept out of its room (Spark 4 Dec, via the coordinator:
            the L2's above all): the setup keeps the L2's and the cameras' cones; the flow sensor's (straight down, 40 deg), which
            main() leaves out with the pack's, is added here for the nodes"""
            pdn = PRINT_DOWN.get(name.split(" ", 1)[1]) if name.startswith("node ") else None
            cm = CLIP_MM.get(name.split(" ", 1)[1]) if name.startswith("node ") else None
            if cm is not None and hasattr(mod, "CLIP"):          # topo_prep clips the room to the drawn node's box + cm a side
                mod.CLIP[key] = cm
            row = next((r for r in D.parts if r["name"] == name), None)
            old = row.get("print_down") if row is not None else None
            if pdn is not None and row is not None:                 # this node printed with another face down (the setup's frame)
                row["print_down"] = list(pdn)
            pre = None
            try:
                S, orig = orig_ps(D, A, name, key, cases, keep_all, swap, rods_all, solids, hold)
                L2p = (A.get("design_params") or {}).get("L2")
                if L2_SHADOW >= 0 and name.startswith("node ") and L2p:
                    # full26_l2s: main()'s 75 deg L2 cone (in keep_all) loses the same shadow, and the setup is made again with it.
                    # keep_all is the props' wash bands and the openings' cones (topo_prep.main), so the shadow comes off the L2
                    # cone only where no other of them holds it
                    bb0 = np.asarray(S.env.bounding_box(), float)
                    f0, O0, _ = l2_field(A, bb0[:3] - 2, bb0[3:] + 2)
                    if f0 is not None:
                        pre = l2_shadow(A, S, orig, O0, bb0[:3] - 2, bb0[3:] + 2, L2_SHADOW)
                    if pre is not None and pre[0] is not None:
                        others_, l2c = [], None
                        for pr in A.get("props", []):
                            c_ = np.asarray(pr["centre"], float); ht = pr.get("half_t_mm", 7.0); w_ = float(getattr(mod, "WASH", 2.0))
                            others_.append(G.cyl(c_ + [0, 0, -ht - w_], c_ + [0, 0, ht + w_], pr["r_mm"] + w_, seg=96))
                        for o in A["openings"]:
                            if o["part"] not in solids or o["part"].startswith(("battery", "flow")):
                                continue
                            ax_ = np.asarray(o["axis"], float); ax_ /= np.linalg.norm(ax_)
                            b2 = np.asarray(solids[o["part"]].bounding_box(), float)
                            cn = orig_cone((b2[:3] + b2[3:]) / 2 + ax_ * 10.0, ax_, min(o["half_angle_deg"], 80.0), 300.0)
                            if o["part"].startswith("Unitree L2"):
                                l2c = cn
                            else:
                                others_.append(cn)
                        if l2c is not None:
                            X = (l2c ^ pre[0]) - _U(others_)
                            if not X.is_empty() and X.volume() > 1e-3:
                                S, orig = orig_ps(D, A, name, key, cases, keep_all - X, swap, rods_all, solids, hold)
                                S.notes.append(f"rod room: main()'s 75 deg L2 cone less the field's shadow ({float(X.volume()):.0f} mm3)")
            finally:
                if pdn is not None and row is not None:
                    row["print_down"] = old
            if pdn is not None:
                S.notes.append(f"rod room: printed with {pdn} down (drone frame; the design's {old})")
            if SEAT_ROOM and name.startswith("node ") and S.support != "face":   # a bare node (NO_DOME): its domed seat is room
                import trimesh as _tm
                fm = _os.path.join(SEAT_ROOM, "meshes", name.replace(" ", "_").lower() + ".stl")
                if _os.path.exists(fm):
                    seat = mod.to_man(_tm.load(fm, force="mesh")) - orig
                    if not seat.is_empty() and seat.volume() > 1.0:
                        S.env = S.env + seat
                        S.notes.append(f"rod room: the domed build's seat ({seat.volume():.0f} mm3, {fm}) added to the room "
                                       "(Spark 5 Dec: no dome on this node, its seat area is design room)")
            if not _FIELDS or not str(_FIELDS[0][0]).startswith("L2"):     # name the cones main() made (its openings, in order)
                ops = [o for o in A["openings"] if o["part"] in solids and not o["part"].startswith(("battery", "flow"))]
                for k, o in enumerate(ops[:len(_FIELDS)]):
                    _FIELDS[k] = (f"{o['part'].replace('Unitree ', '')} field ({min(o['half_angle_deg'], 80.0):g} deg)", _FIELDS[k][1])
            if name.startswith("node "):
                bb = np.asarray(S.env.bounding_box(), float)
                from duet.scout.topo_prep import box
                clip = box(bb[:3] - 2, bb[3:] + 2)
                for o in A["openings"]:
                    if not o["part"].startswith("flow") or o["part"] not in solids:
                        continue
                    ax = np.asarray(o["axis"], float); ax /= np.linalg.norm(ax)
                    b2 = np.asarray(solids[o["part"]].bounding_box(), float)
                    f = orig_cone((b2[:3] + b2[3:]) / 2 + ax * 10.0, ax, min(o["half_angle_deg"], 80.0), 300.0)
                    if not any(nm.startswith(o["part"]) for nm, _ in _FIELDS):
                        _FIELDS.append((f"{o['part']} field ({min(o['half_angle_deg'], 80.0):g} deg)", f))
                    S.keep = [_U(S.keep + [f ^ clip]) - _U(S.drawn)]
                    S.notes.append(f"rod room: the {o['part']} field ({o['half_angle_deg']:g} deg) kept out of the node's room too")
                # the L2's real field (the L2 study, 4 Dec, via the coordinator): the half-space ahead of its base plane tilted 3 deg
                # back (93 deg), not main()'s 75 deg cone; the rods from T0 / T7, B0 / B6 and B7 to NA cross the 80 to 93 deg band
                # the cone leaves open. Kept out of every node's room (an empty piece where the node sits wholly behind it)
                if "L2" in (A.get("design_params") or {}):
                    f, O, ax = l2_field(A, bb[:3] - 2, bb[3:] + 2)
                    nm = f"L2 field ({90 + L2_NEG_DEG:g} deg half-space)"
                    _FIELDS[:] = [x for x in _FIELDS if not x[0].startswith(nm[:-1])]
                    if f is not None and L2_SHADOW >= 0:          # the field's shadow is room (full26_l2s: NA, S0)
                        sh, srows = pre if pre is not None else l2_shadow(A, S, orig, O, bb[:3] - 2, bb[3:] + 2, L2_SHADOW)
                        S._rr_l2_whole = f; S._rr_l2_shadow = sh; S._rr_l2_rows = srows
                        if sh is not None:
                            f = f - sh
                            nm = f"L2 field ({90 + L2_NEG_DEG:g} deg half-space, less its shadow)"
                        S.notes.append(f"rod room: the L2 field's shadow is room ({float(sh.volume()) if sh is not None else 0.0:.0f} "
                                       f"mm3 in the node's box; {sum(r['used'] for r in srows)} casters, each shrunk {L2_SHADOW:g} mm)")
                    if f is not None:
                        _FIELDS.append((nm, f))
                        S.keep = [_U(S.keep + [f]) - _U(S.drawn)]
                        S.notes.append(f"rod room: the L2's whole field (93 deg from its axis, a half-space; the node's centre "
                                       f"{l2_angle(A, (bb[:3] + bb[3:]) / 2):.1f} deg off it) kept out of the node's room")
                    else:
                        _FIELDS.append((nm, G.box([0, 0, 0], [1e-3, 1e-3, 1e-3]).translate([1e6, 1e6, 1e6])))
            return S, orig
        part_setup._rr = True
        mod.part_setup = part_setup

    def star_room(G_, c, socks, drawn):
        return room(G_, c, socks, drawn)
    mod.star_room = star_room
    if mod is not TP and drone == "scout":
        TP.star_room = star_room

    orig_write = getattr(mod.write, "_rr_orig", mod.write)

    def write(S, outdir, *a, **k):
        """the module's write, with the rod room's own numbers in setup.json: the fixed bodies (linings and the rest), the room,
        and the face / seat / boss material inside the cuts (must read 0)"""
        skin = skin_sockets(S, G) if SKIN > 0 and getattr(S, "socks", None) else None
        D = _U(S.drawn); B = _U(S.bores); C = _U(S.bores + S.keep)
        lin = _U(getattr(S, "_rr_lin", []))
        lin_net = lin - C
        rest = D - lin                                    # the face or seat, the bosses, held skins, any bridge
        rest_in_cuts = float((rest ^ C).volume()) if not rest.is_empty() else 0.0
        rest_in_bores = float((rest ^ B).volume()) if not rest.is_empty() else 0.0
        room_v = float(((S.env + D) - D - C).volume())
        fixed = float((D - C).volume())
        S.notes.append(f"rod room (duet/lib/node_room.py): fixed {fixed:.0f} mm3 (bore linings {float(lin_net.volume()):.0f}, the rest "
                       f"{float((rest - C).volume()):.0f}), room {room_v:.0f} mm3; face / seat / bosses inside the cuts {rest_in_cuts:.1f} mm3")
        js = orig_write(S, outdir, *a, **k)
        js["rod_room"] = dict(params(), drone=drone, fixed_mm3=round(fixed, 1), lining_mm3=round(float(lin_net.volume()), 1),
                              rest_fixed_mm3=round(float((rest - C).volume()), 1), rest_in_cuts_mm3=round(rest_in_cuts, 2),
                              rest_in_bores_mm3=round(rest_in_bores, 2), room_mm3=round(room_v, 1),
                              room_share=round(room_v / max(room_v + fixed, 1e-9), 3), sockets=len(getattr(S, "socks", {}) or {}),
                              skin=skin)
        import os
        json.dump(js, open(os.path.join(outdir, "setup.json"), "w"), indent=1)
        # the field check (Spark 4 Dec): no room, and so no grown material, in any sensor field; the fixed bodies in a field are
        # reported (they are the drawn part's own and were there before). Written beside the part's folder (not in it: the setup's
        # hash, and so the drawn part's cached strength, stay the setup's own)
        R = _U([S.env, D]) - D - C
        rows = []
        for nm, f in _FIELDS:
            rows.append(dict(field=nm, room_in_field_mm3=round(float((R ^ f).volume()), 3),
                             fixed_in_field_mm3=round(float(((D - C) ^ f).volume()), 2),
                             env_in_field_mm3=round(float((S.env ^ f).volume()), 1)))
        sh = getattr(S, "_rr_l2_shadow", None)
        if getattr(S, "_rr_l2_whole", None) is not None:         # full26_l2s: the room in the whole field (the shadow), the casters
            wf = S._rr_l2_whole
            rows.append(dict(field="L2 whole field (report only: its shadow is room)", room_in_field_mm3=round(float((R ^ wf).volume()), 3),
                             fixed_in_field_mm3=round(float(((D - C) ^ wf).volume()), 2), env_in_field_mm3=round(float((S.env ^ wf).volume()), 1),
                             shadow_mm3=round(float(sh.volume()), 1) if sh is not None else 0.0, casters=S._rr_l2_rows))
            if sh is not None:                                     # beside the part's folder (drone frame), for node_room_fields
                G.save(sh, os.path.join(os.path.dirname(outdir), f"l2_shadow_{S.key}.stl"))
        chk = dict(part=S.name, key=S.key, variant=VARIANT, fields=rows, rest_in_cuts_mm3=round(rest_in_cuts, 2), rest_in_bores_mm3=round(rest_in_bores, 2),
                   fixed_mm3=round(fixed, 1), lining_mm3=round(float(lin_net.volume()), 1), room_mm3=round(room_v, 1))
        json.dump(chk, open(os.path.join(os.path.dirname(outdir), f"rod_room_{S.key}.json"), "w"), indent=1)
        print(f"rod room {S.key}: " + json.dumps(chk), flush=True)
        return js
    write._rr_orig = orig_write
    mod.write = write
    if mod is not TP and drone == "scout":
        TP.write = write
    return params()
