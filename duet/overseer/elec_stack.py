"""The Overseer V2 electronics stack (Spark 6 Dec, relayed: "for the core i would have parts stack ontop of eachother with adapters
from one layer to another than to have holes in the core structure to reach screws that comprimise the structure, the electroni9cs
mounting should not get in the way of the structure of the core"; material, Spark 6 Dec relayed: "the electronioc adaopters in it
should be cf"). Every number C unless tagged.

The electronics are a tower built bottom-up from above, every screw driven from above at its step, on two printed PCTG-CF decks:

  deck 0 (base deck)  a 3.0 ladder plate at the core's old floor (z -76..-73) carrying the Pi's four Ø8 posts (Ruthex M2.5 inserts,
                      his post height: board underside -63.5), the buck's pocket, rails and tie slots, and the flow clip's two Ø12 x 6.5
                      insert bosses (his flow clip v1 hangs under it, screwed on at the bench). Two raised ear plates (z -69..-66)
                      sit on the core's four pads and take 4 x M3 x 8 ISO 4762 straight down into Ruthex M3 inserts in the pads.
                      It keeps HUB_CLEAR off the core's ten floor-level hubs (6 Dec, the core owner): the flow clip moved 33 back
                      (sensor at x 23, unchanged clip: its ±17 screws sat on CH±), the plate ends at x 51.2, the side rails notch
                      round CS± with an inboard bridge, the rear ear and the rails' rear ends are trimmed round CKB± and CKD±.
  Pi 5 + cooler       on the posts, held by 4 brass M2.5 x 20 + 6 M-F hex standoffs (5 AF, E) turned down through its holes into the
                      posts' inserts (fingers or a 5 mm socket).
  deck 1 (mid deck)   a 3.0 plate on the standoffs' tops (z -41.9..-38.9: 1.6 over the old shelf), 4 x M2.5 x 6 from above. It
                      carries the FC stack's four Ø10 x 3 insert bosses (Ruthex M3 x 5.7 from above), the UBEC bay and rails, the RX,
                      ESC cap and light switch with their zip-tie slots: the old shelf's features, now a part of the stack.
  FC stack            the 55A 4-in-1 on the bosses, nylon spacers, soft rubber grommets, the MicoAir743-Lite; 4 x M3 x 20 from above
                      into the inserts. The FC's -y slide-out is gone: in a stack the FC is the top layer and lifts straight up after
                      its 4 screws (or the mid deck lifts off with everything on it after its 4).

The stack meets the core only at the four pads (core-owned, PCTG, drawn attachments): Ø12, top face z -69 facing +z, a Ruthex M3 x 5.7
in a Ø4.0 x 6.5 hole from the top (boss wall 4.0). The core leaves the stack's envelope, its ways in (down from above, DEFAULT; or in
from the -y side) and the bolts' tool paths clear. `interface()` writes all of it, with the stack's mass, CG and pad loads, to
duet/overseer/elec_stack_interface.json.

    python3 duet/overseer/elec_stack.py                 # writes the interface JSON (and prints the pad loads)
"""
import os
import sys
import json
import math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.lib import geom as G                     # noqa: E402
from duet.lib import materials as MATS             # noqa: E402
from duet.overseer import elec_layout as EL        # noqa: E402

OUT_JSON = os.path.join(HERE, "elec_stack_interface.json")
MAT = "pctg_cf"                                    # Spark 6 Dec: the stack's adapters PCTG-CF (RANKI CF PCTG); the core and its pads PCTG

# ---------------------------------------------------------------------------------------------------- levels
B0, B1 = -76.0, -73.0                              # deck 0's plate (the core's old floor bottom; 3.0)
E0, E1 = -69.0, -66.0                              # its ear plates: the pads' top faces at E0
POST_D = 8.0                                       # the Pi's posts Ø8 (his Ø7 + 1: wall 2.2 round the Ø3.6 insert hole)
INS25 = (3.6, 5.7, 7.0)                            # Ruthex M2.5 x 5.7: hole Ø3.6 (maker table, E), through the post (pressed flush)
INS3 = (4.0, 5.7, 6.5)                             # Ruthex M3 x 5.7: hole Ø4.0 (spec, as the flow bosses), 6.5 deep in the pads
STANDOFF_L = 20.0                                  # brass M2.5 x 20 + 6 M-F hex, 5 AF (E; the common HAT length)
M0 = EL.Z_PI + EL.PI_T + STANDOFF_L                # -41.9 deck 1's underside on the standoffs
M1 = M0 + 3.0                                      # -38.9
DZ_UP = M1 - EL.SHELF_TOP                          # +1.6: every part on deck 1 sits 1.6 over its old place on the shelf
Z_PB = M1 + EL.STANDOFF                            # -35.9 the 4-in-1's underside on its 3.0 bosses
Z_FC = Z_PB + 1.6 + EL.SPACER + EL.GROM            # -23.3 the FC's underside
FC_SEAT = Z_FC + 1.6 + EL.GROM                     # the FC stack screws' heads (on the top grommet)

# ---------------------------------------------------------------------------------------------------- the pads (core side)
PADS = [dict(name="pad rear +y", xy=(-48.5, 7.0)), dict(name="pad rear -y", xy=(-48.5, -7.0)),
        dict(name="pad front +y", xy=(45.0, 22.0)), dict(name="pad front -y", xy=(45.0, -22.0))]
PAD_D = 12.0
PAD_CLEAR = 1.0                                    # deck 0 keeps 1.0 off every pad (r 7)
PAD_BOLT = dict(size="M3 x 8", standard="ISO 4762 (2.5 hex)", head_d=5.5, head_h=3.0, through_mm=3.0, in_insert_mm=5.0,
                insert="Ruthex M3 x 5.7 in the pad, hole Ø4.0 x 6.5 from the top (set by the core, from above)", washer=False)
WAY_DEFAULT = "down from above"

# ---------------------------------------------------------------------------------------------------- the flow sensor
# 6 Dec (the core owner): his clip's two screws at (58, ±17) stood on the floor hubs CH± (57, ±16, -70.5) where the head booms land.
# The clip and the sensor move back as one, unchanged (his clip v1, his ±17 screws 2 ahead of the sensor's centre) to x 23: the
# bosses at (25, ±17) stand on the front cross bar and the buck plate, 1.4 off the Pi's front posts (closer, boss and post merge
# into a neck); the clip (x 9 to 37) ends 2.0 behind the buck's first tie, which passes under deck 0 (BUCK_TIES; at x 29 the clip
# sat under both: no order could build it).
FLOW_C = (23.0, 0.0)                               # C (was elec_layout's (56, 0))
FLOW_DX = FLOW_C[0] - EL.FLOW_C[0]                 # -33: his clip and the sensor, translated
BUCK_TIES = (39.0, 46.0)                           # the buck's two tie slot pairs' x (was 36, 44: the clip is under x 37)
FLOW_SCREWS = [(x + FLOW_DX, y) for x, y in EL.FLOW_SCREWS]

# ---------------------------------------------------------------------------------------------------- the core's floor hubs
# The merged frame's floor-level hubs as built (DS.bn on the merged frame, M, 6 Dec): ball radius and the socket collars along their
# members (+y side; -y mirrored). Deck 0 keeps HUB_CLEAR off each; core_bench measures it on the built hubs and tubes.
HUB_CLEAR = 1.0
TUBE_R = 3.0                                       # the 6 mm tubes beyond the collars (spec)
CORE_HUBS = [  # (name, centre, ball r, [(unit dir, collar length)])
    ("CH", (57.0, 16.0, -70.5), 5.14, [((0.9871, 0.0921, 0.1307), 15.0)]),            # head boom HL-CH lands
    ("CS", (2.5, 29.0, -74.0), 6.13, [((-0.0098, 0.9828, -0.1844), 21.0)]),           # side tie B1-CS
    ("CQF", (57.0, 29.0, -74.0), 6.13, [((0.5821, 0.7956, 0.1677), 21.0)]),           # front pod chord P0-CQF
    ("CKB", (-52.0, 16.0, -72.5), 5.14, [((-0.9366, 0.1136, 0.3315), 15.0)]),         # KF-CKB
    ("CKD", (-52.0, 29.0, -72.5), 6.10, [((-0.6076, 0.7794, 0.1531), 33.65), ((-0.9145, 0.3619, 0.1809), 35.37)])]   # P1-CKD, KB-CKD


def hub_keepout(extra=HUB_CLEAR + 0.2):
    """the hubs, their collars and 80 of each tube, grown by extra (0.2 over HUB_CLEAR for the facets): deck 0's cutters"""
    out = []
    for nm, c, r, arms in CORE_HUBS:
        for s in (1, -1):
            cc = np.array([c[0], s * c[1], c[2]])
            out.append(G.sphere(cc.tolist(), r + extra, seg=40))
            for u, L in arms:
                uu = np.array([u[0], s * u[1], u[2]])
                out.append(G.cyl(cc.tolist(), (cc + uu * L).tolist(), r + extra, seg=40))
                out.append(G.cyl(cc.tolist(), (cc + uu * (L + 80.0)).tolist(), TUBE_R + extra, seg=24))
    return out


def yr(a, b, s):
    return sorted((s * a, s * b))


# ---------------------------------------------------------------------------------------------------- deck 0
def deck0():
    sol, cut = [], []
    for s in (1, -1):
        ya, yb = yr(20.5, 28.5, s); sol.append(G.rbox([-45.5, ya, B0], [20.5, yb, B1], 1.0))          # side rails under the posts
        ya, yb = yr(8.0, 14.0, s); sol.append(G.rbox([12.5, ya, B0], [30.0, yb, B1], 1.0))            # to the buck plate
        ya, yb = yr(15.5, 23.0, s); sol.append(G.rbox([-8.5, ya, B0], [13.5, yb, B1], 1.0))           # bridge inboard of CS's notch
    sol.append(G.rbox([-38.0, -28.5, B0], [-32.0, 28.5, B1], 1.0))                                   # rear cross bar
    sol.append(G.rbox([12.5, -28.5, B0], [20.5, 28.5, B1], 1.0))                                     # front cross bar
    sol.append(G.rbox([-38.0, -3.0, B0], [30.0, 3.0, B1], 1.0))                                      # centre bar
    sol.append(G.rbox([28.0, -14.0, B0], [51.2, 14.0, B1], 1.0))                                     # buck plate (2.0 ahead of the pocket)
    for (x, y) in EL.PI_HOLES:                                                                        # the Pi's posts
        sol.append(G.cyl([x, y, B1 - 0.5], [x, y, EL.Z_PI], POST_D / 2, seg=40))
        cut.append(G.cyl([x, y, B0 - 1.0], [x, y, EL.Z_PI + 1.0], INS25[0] / 2, seg=24))           # through: no solid lump at the base
    for s in (1, -1):                                                                                 # buck rails (2.0 x 4)
        ya, yb = yr(10.3, 12.3, s); sol.append(G.box([32.0, ya, B1 - 0.5], [50.0, yb, B1 + 4.0]))
    for xa in BUCK_TIES:                                                                              # buck tie slots
        for s in (1, -1):
            ya, yb = yr(8.3, 11.5, s); cut.append(G.box([xa, ya, B0 - 1], [xa + 1.6, yb, B1 + 1]))
    cut.append(G.box([32.8, -10.2, B1 - 0.5], [49.2, 10.2, B1 + 1.0]))                              # buck pocket 0.5 (2.0 under the Pi)
    for (x, y) in FLOW_SCREWS:                                                                        # his flow feet, inserts from below
        sol.append(G.cyl([x, y, B0], [x, y, B0 + EL.BOSS[1]], EL.BOSS[0] / 2, seg=40))
        cut.append(G.cyl([x, y, B0 - 1.0], [x, y, B0 + 7.0], INS3[0] / 2, seg=24))
    # ears: the rear one over both rear pads on a riser off the rear cross bar; the front two on risers beside the buck rails
    sol.append(G.rbox([-54.5, -13.0, E0], [-34.0, 13.0, E1], 1.0))
    sol.append(G.rbox([-38.0, -13.0, B0], [-34.0, 13.0, E1], 1.0))
    for s in (1, -1):
        x, y = PADS[2]["xy"]; y *= s
        sol.append(G.cyl([x, y, E0], [x, y, E1], PAD_D / 2, seg=40))
        ya, yb = yr(12.3, abs(y), s); sol.append(G.rbox([x - 6.0, ya, E0], [x + 5.5, yb, E1], 1.0))
        ya, yb = yr(12.3, 14.6, s); sol.append(G.rbox([x - 6.5, ya, B0], [x + 3.0, yb, E1], 1.0))      # riser 2.3 (4.3 with the rail)
        ya, yb = yr(10.0, 16.5, s); sol.append(G.rbox([x - 9.0, ya, B0], [x + 6.2, yb, B1], 1.0))      # the plate widened under the riser
    for P in PADS:
        x, y = P["xy"]; cut.append(G.cyl([x, y, E0 - 1.0], [x, y, E1 + 1.0], 1.7, seg=24))           # Ø3.4 bolt holes
        cut.append(G.cyl([x, y, B0 - 1.0], [x, y, E0], PAD_D / 2 + PAD_CLEAR, seg=48))             # the pad's room
    return G.diff(G.union(sol), cut + hub_keepout())


# ---------------------------------------------------------------------------------------------------- deck 1
def deck1():
    sol, cut = [], []
    sol.append(G.rbox([-46.5, -29.5, M0], [-28.0, 29.5, M1], 1.0))                                  # rear block: cap, switch
    for s in (1, -1):
        ya, yb = yr(19.5, 29.5, s); sol.append(G.rbox([-46.5, ya, M0], [31.0, yb, M1], 1.0))          # side rails, standoff seats
    sol.append(G.diff(G.rbox([-20.5, -20.5, M0], [20.5, 20.5, M1], 1.0), [G.rbox([-11.0, -11.0, M0 - 1], [11.0, 11.0, M1 + 1], 2.0)]))
    sol.append(G.rbox([-30.0, -3.0, M0], [31.0, 3.0, M1], 1.0))                                      # centre bar
    sol.append(G.rbox([30.0, -25.0, M0], [56.0, 25.0, M1], 1.0))                                     # UBEC bay
    sol.append(G.rbox([31.0, -33.5, M0], [53.0, -24.0, M1], 1.0))                                    # RX bay
    for (x, y) in EL.PI_HOLES:
        cut.append(G.cyl([x, y, M0 - 1], [x, y, M1 + 1], 1.45, seg=20))                              # Ø2.9 for M2.5 x 6
    for (x, y) in EL.STUDS:                                                                           # the FC stack's insert bosses
        sol.append(G.cyl([x, y, M1 - 0.5], [x, y, M1 + EL.STANDOFF], EL.STACK_BOSS / 2, seg=40))
        cut.append(G.cyl([x, y, M0 - 1], [x, y, M1 + EL.STANDOFF + 1], EL.STACK_INSERT[0] / 2, seg=24))
    (ulx, uly), (uhx, uhy) = EL.SHELF_ITEMS["UBEC 5 V"][:2]
    for xa in (ulx - 2.3, uhx + 0.3):                                                                # UBEC rails (2.0 x 3)
        sol.append(G.box([xa, uly, M1 - 0.5], [xa + 2.0, uhy, M1 + 3.0]))
    for (xc, yc) in (((ulx + uhx) / 2, -12.0), ((ulx + uhx) / 2, 12.0)):                              # the UBEC's ties
        cut.append(G.box([xc - 0.8, yc - 6.0, M0 - 1], [xc + 0.8, yc - 2.8, M1 + 1]))
        cut.append(G.box([xc - 0.8, yc + 2.8, M0 - 1], [xc + 0.8, yc + 6.0, M1 + 1]))
    for nm in ("RX XR2", "ESC cap", "light switch"):
        for lo, hi in EL.tie_slots(nm):
            cut.append(G.box([lo[0], lo[1], M0 - 1], [hi[0], hi[1], M1 + 1]))
    return G.diff(G.union(sol), cut)


# ---------------------------------------------------------------------------------------------------- what the stack carries
UP = {"power board keep-out", "FC MicoAir743-Lite", "UBEC 5 V", "ESC cap", "RX XR2", "light switch"}
HW = [  # (name, qty, g each, where (x, y, z) or 'pads' / 'pi' / 'studs' / 'flow', tag)
    ("pad bolt M3 x 8", 4, 0.75, "pads", "E"), ("standoff M2.5 x 20 + 6 brass", 4, 1.2, "pi", "E"),
    ("deck 1 screw M2.5 x 6", 4, 0.40, "pi_top", "E"), ("FC stack screw M3 x 20", 4, 1.35, "studs_top", "E"),
    ("Ruthex M2.5 x 5.7", 4, 0.25, "pi_post", "E"), ("Ruthex M3 x 5.7 (deck 1)", 4, 0.30, "studs", "E"),
    ("Ruthex M3 x 5.7 (flow bosses)", 2, 0.30, "flow", "E"), ("flow screw M3 x 10", 2, 0.85, "flow", "E"),
    ("nylon spacer M3 x 10", 4, 0.30, "studs_mid", "E"), ("rubber grommet", 8, 0.10, "studs_fc", "E"),
    ("zip tie 100 mm", 7, 0.30, "ties", "E")]


def hw_points(where):
    z_pi = EL.Z_PI + EL.PI_T
    if where == "pads":
        return [(P["xy"][0], P["xy"][1], E1 + 1.5) for P in PADS]
    if where == "pi":
        return [(x, y, z_pi + STANDOFF_L / 2) for x, y in EL.PI_HOLES]
    if where == "pi_top":
        return [(x, y, M1 + 1.0) for x, y in EL.PI_HOLES]
    if where == "pi_post":
        return [(x, y, EL.Z_PI - 3.0) for x, y in EL.PI_HOLES]
    if where == "studs":
        return [(x, y, M1) for x, y in EL.STUDS]
    if where == "studs_top":
        return [(x, y, Z_FC - 7.0) for x, y in EL.STUDS]
    if where == "studs_mid":
        return [(x, y, Z_PB + 1.6 + EL.SPACER / 2) for x, y in EL.STUDS]
    if where == "studs_fc":
        return [(x, y, Z_FC) for x, y in EL.STUDS]
    if where == "flow":
        return [(x, y, B0 - 2.0) for x, y in FLOW_SCREWS]
    if where == "ties":
        return [(BUCK_TIES[0] + 0.8, 0.0, B1), (BUCK_TIES[1] + 0.8, 0.0, B1), (43.0, 0.0, M1), (43.0, 0.0, M1), (41.0, -29.0, M1), (-37.0, 11.0, M1),
                (-37.0, -11.0, M1)]
    raise KeyError(where)


def carried(P=None):
    """[(name, g, cg, tag, layer)]: the bought parts (elec_layout's masses and places; deck 1's raised DZ_UP), the decks (mesh x
    PCTG-CF, M), hardware (E) and the wiring bundle (the design's 80 g, E)"""
    if P is None:
        P = EL.layout()[2]
    out = []
    for d in P:
        if d["group"] != "core" or not d["mass_g"]:
            continue
        c = np.asarray(d["geo"]["c"], float).copy()
        lay = "deck 1" if d["name"] in UP else ("under deck 0" if d["name"].startswith("flow") else "deck 0")
        if d["name"] in UP:
            c[2] += DZ_UP
        if d["name"].startswith("flow"):
            c[0] += FLOW_DX
        out.append((d["name"], float(d["mass_g"]), c, d.get("size_tag", "E").split()[0] if d.get("size_tag") else "E", lay))
    for nm, (lo, hi) in (("flow clip (his v1)", ([49.1 + FLOW_DX, -11.2, -85.8], [62.9 + FLOW_DX, 11.2, -76.0])),):
        out.append((nm, 5.0, (np.asarray(lo) + np.asarray(hi)) / 2, "E", "under deck 0"))
    rho = MATS.rho(MAT)
    for nm, fn, lay in (("deck 0", deck0, "deck 0"), ("deck 1", deck1, "deck 1")):
        t = G.to_trimesh(fn())
        out.append((nm, float(abs(t.volume)) * rho, np.asarray(t.center_mass, float), "M", lay))
    for nm, q, g, wh, tag in HW:
        pts = hw_points(wh)
        for k in range(q):
            out.append((f"{nm} {k + 1}", g, np.asarray(pts[k % len(pts)], float), tag, "hardware"))
    out.append(("wires and plugs (the design's bundle under the Pi)", 80.0, np.array([-6.0, 0.0, (B1 + 0.5 + EL.Z_PI - 0.5) / 2]), "E",
                "deck 0"))
    return out


def mass_cg(rows):
    m = sum(r[1] for r in rows)
    return m, sum(r[1] * r[2] for r in rows) / m


# ---------------------------------------------------------------------------------------------------- pad loads
G_HELD = 35.0          # E: the held parts' deceleration for the landing and the wall hit (the frame model's 35 g corner-hit level,
                       # NOTES.md); req_loads' own decelerations replace it when it is run on the stack
LANDING_X = 2.0        # req_loads LIMIT landing 0.5: landing loads in x 2
HAND_N = 50.0          # N, handling (dimensions.md L), here a hand or a plug on the stack
PLUG_N = 50.0          # N, a USB-A / RJ45 plug pushed home in the Pi's ports (along -x), E


def pad_forces(F, M, pts):
    """the least-norm forces at the pads (equal, isotropic stiffness) that carry force F and moment M (about the origin)"""
    n = len(pts); A = np.zeros((6, 3 * n))
    for i, r in enumerate(pts):
        A[0:3, 3 * i:3 * i + 3] = np.eye(3)
        A[3:6, 3 * i:3 * i + 3] = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    f = np.linalg.lstsq(A, np.concatenate([F, M]), rcond=None)[0]
    return f.reshape(n, 3)


def cases(m_g, cg):
    """[(name, kind, F on the stack N, at point, factor)]: the stack's inertia in each case is a force m a at its CG in the direction
    the drone was moving (the stack pushes on the pads that way)"""
    W = m_g * 1e-3 * 9.81; out = []
    for t in (0.0, 15.0, 30.0):
        for az in ([0.0] if t == 0 else range(0, 360, 45)):
            a, b = math.radians(t), math.radians(az)
            d = np.array([math.sin(a) * math.cos(b), math.sin(a) * math.sin(b), -math.cos(a)])
            out.append((f"landing {t:g} deg" + (f" az {az}" if t else ""), "landing", G_HELD * W * d, cg, LANDING_X))
    for nm, d in (("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)), ("+z", (0, 0, 1)), ("-z", (0, 0, -1))):
        out.append((f"wall hit {nm}", "hit", G_HELD * W * np.asarray(d, float), cg, 1.0))
    top = np.array([0.0, 0.0, Z_FC + 1.6 + EL.GROM + 3.0])
    for nm, d in (("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)), ("down", (0, 0, -1)), ("up", (0, 0, 1))):
        out.append((f"handling {HAND_N:g} N on the FC stack's top {nm}", "handling", HAND_N * np.asarray(d, float), top, 1.0))
    ports = np.array([EL.PI_X0 + 2.0, 0.0, EL.Z_PI + EL.PI_T + EL.PORTS[2] / 2])
    out.append((f"handling {PLUG_N:g} N plug pushed into the Pi's ports (-x)", "handling", np.array([-PLUG_N, 0, 0]), ports, 1.0))
    return out, W


def pad_loads(m_g, cg):
    pts = [np.array([P["xy"][0], P["xy"][1], E0]) for P in PADS]
    n = np.array([0.0, 0.0, 1.0]); cs, W = cases(m_g, cg); res = []; worst = {P["name"]: dict(tension=0.0, compression=0.0, shear=0.0)
                                                                                  for P in PADS}
    for nm, kind, F, at, k in cs:
        F = np.asarray(F, float) * k
        if kind == "handling":                                     # the stack's own weight with a hand load
            Ft = F + np.array([0, 0, -W]); Mt = np.cross(at, F) + np.cross(cg, [0, 0, -W])
        else:
            Ft = F; Mt = np.cross(cg, F)
        f = pad_forces(Ft, Mt, pts); row = dict(case=nm, kind=kind, factor=k, F_N=np.round(Ft, 2).tolist(), pads={})
        for P, fi in zip(PADS, f):
            ax = float(fi @ n); sh = float(np.linalg.norm(fi - ax * n))
            # fi is the stack's push on the pad: +n (up) pulls the ear off the pad: bolt tension; -n presses it on
            row["pads"][P["name"]] = dict(force_N=np.round(fi, 2).tolist(), tension_N=round(max(ax, 0.0), 2),
                                          compression_N=round(max(-ax, 0.0), 2), shear_N=round(sh, 2))
            w = worst[P["name"]]
            w["tension"] = max(w["tension"], max(ax, 0.0)); w["compression"] = max(w["compression"], max(-ax, 0.0))
            w["shear"] = max(w["shear"], sh)
        res.append(row)
    return res, {k: {q: round(v, 2) for q, v in w.items()} for k, w in worst.items()}


# ---------------------------------------------------------------------------------------------------- envelope, ways, tools
def envelope():
    """the stack's keep-out boxes (drone frame): the core keeps its structure 1.0 outside them"""
    lo_pi, hi_pi = EL.pi_box("board"); lo_c, hi_c = EL.pi_box("cooler"); lo_p, hi_p = EL.pi_box("ports"); lo_g, hi_g = EL.pi_box("plugs")
    return [
        dict(name="deck 0 with its buck and the Pi's posts (less the hubs' keep-outs)", lo=[-54.5, -28.5, B0], hi=[51.2, 28.5, EL.Z_PI],
             tag="C"),
        dict(name="flow sensor in his clip, under deck 0", lo=[FLOW_C[0] - 14.0, -11.2, -85.8], hi=[FLOW_C[0] + 14.0, 11.2, B0], tag="C"),
        dict(name="his clip's flange and screw heads, under deck 0", lo=[FLOW_SCREWS[0][0] - 6.0, -23.0, B0 - 6.5],
             hi=[FLOW_SCREWS[0][0] + 6.0, 23.0, B0], tag="C"),
        dict(name="flow sensor's field (down, 30 deg half-angle cone from the lens, E)", apex=[FLOW_C[0], 0.0, -82.4], axis=[0, 0, -1],
             half_deg=30.0, tag="E"),
        dict(name="flow lead: out the clip's nose (+x), up ahead of the buck (x 51 to 56, y +-8) to deck 1's front edge, E",
             lo=[FLOW_C[0] + 14.0, -8.0, -80.0], hi=[56.0, 8.0, M0], tag="E"),
        dict(name="Pi 5 with cooler, ports and standoffs", lo=[min(lo_pi[0], lo_c[0]), -28.0, EL.Z_PI], hi=[hi_p[0], 28.0, M0], tag="spec/E"),
        dict(name="Pi's plugs' room (USB-A / RJ45 cables, ahead of the ports: the core's front stays open here)", lo=lo_g, hi=hi_g, tag="C"),
        dict(name="Pi's USB-C / micro HDMI side (+y edge, unused: the Pi is fed through the GPIO)", lo=[-45.0, 28.0, EL.Z_PI - 1.0],
             hi=[-1.0, 30.0, EL.Z_PI + 5.0], tag="E"),
        dict(name="deck 1 with UBEC, RX, cap, switch", lo=[-46.5, -33.5, M0], hi=[56.0, 29.5, M1 + 10.0], tag="C"),
        dict(name="power board keep-out (60 x 60 x 10, E) and the FC on its grommets", lo=[-30.0, -30.0, Z_PB], hi=[30.0, 30.0, Z_FC + 8.0],
             tag="E"),
        dict(name="RX antennas out the -y side", lo=[33.0, -45.0, M1], hi=[49.0, -33.5, M1 + 12.0], tag="E")]


def tool_paths():
    out = []
    for P in PADS:
        x, y = P["xy"]
        out.append(dict(name=f"{P['name']} bolt: hex key 2.5, straight down from above", seat=[x, y, E1], axis=[0, 0, 1], d_mm=5.0,
                        length_mm=60.0, when="before the Pi goes on (step 2)"))
    for i, (x, y) in enumerate(EL.STUDS):
        out.append(dict(name=f"FC stack screw {i + 1}: hex key 2.5 from above", seat=[x, y, FC_SEAT], axis=[0, 0, 1], d_mm=5.0,
                        length_mm=60.0, when="last; also for taking the FC off in the drone"))
    for i, (x, y) in enumerate(EL.PI_HOLES):
        out.append(dict(name=f"deck 1 screw {i + 1}: hex key 2.0 from above", seat=[x, y, M1], axis=[0, 0, 1], d_mm=5.0, length_mm=60.0,
                        when="before the power board goes on"))
    return out


def interface():
    rows = carried(); m, cg = mass_cg(rows)
    loads, worst = pad_loads(m, cg)
    by_layer = {}
    for r in rows:
        by_layer.setdefault(r[4], 0.0); by_layer[r[4]] += r[1]
    J = dict(
        about="Overseer V2 electronics stack: the core's interface (elec_stack.py). Drone frame, mm, N, g. Tags: C CAD, M mesh, E estimate, spec.",
        source="duet/overseer/elec_stack.py", material=dict(stack=MAT + " (RANKI CF PCTG, Spark 6 Dec)", pads="pctg (the core: 3D-Fuel Tough Pro)"),
        pads=[dict(name=P["name"], centre=[P["xy"][0], P["xy"][1], E0], normal=[0.0, 0.0, 1.0], top_face_z=E0, d_min_mm=PAD_D,
                   height_mm=7.0, web_min_mm=2.0, boss_wall_mm=round((PAD_D - INS3[0]) / 2, 1), contact="deck 0's ear plate, Ø12 face",
                   clear_round_mm=PAD_CLEAR, tag="C") for P in PADS],
        pad_rule="drawn attachments on the core (CLAUDE.md: pads >= Ø12 with >= 2.0 web, a gusset into the body, boss wall >= 3); the "
                 "core grows each from its own structure under or beside it, nothing above its top face (z -69) inside the stack's envelope",
        bolt=PAD_BOLT,
        stack=dict(mass_g=round(m, 1), cg=np.round(cg, 1).tolist(), by_layer={k: round(v, 1) for k, v in by_layer.items()},
                   items=[dict(name=r[0], g=round(r[1], 2), cg=np.round(r[2], 1).tolist(), tag=r[3], layer=r[4]) for r in rows]),
        levels=dict(deck0_plate=[B0, B1], deck0_ears=[E0, E1], pi_board_underside=EL.Z_PI, deck1_plate=[round(M0, 2), round(M1, 2)],
                    power_board_underside=round(Z_PB, 2), fc_underside=round(Z_FC, 2), fc_screw_heads=round(FC_SEAT, 2),
                    note=f"deck 1 and its parts sit {DZ_UP:+.1f} over the old shelf (M2.5 x 20 standoffs)"),
        envelope=envelope(),
        install=dict(default_way=WAY_DEFAULT, alternative_way="in from the -y side, then down (the core keeps its -y side open from z -76 to the top)",
                     order=["bench: flow sensor in his clip, the clip under deck 0 (2 x M3 x 10 into the bosses' inserts); the buck in its "
                            "pocket with 2 ties; deck 1's inserts; UBEC, RX, cap, switch on deck 1 with their ties",
                            "deck 0 down onto the pads, 4 x M3 x 8 straight down into the pads' inserts",
                            "Pi 5 with its cooler down onto the posts; 4 standoffs turned down through its holes into the posts",
                            "the Pi's GPIO 5 V plug and the cables under deck 1",
                            "deck 1 down onto the standoffs, 4 x M2.5 x 6 from above",
                            "4-in-1 onto deck 1's bosses, spacers, grommets, FC; 4 x M3 x 20 from above"],
                     fc_slide_out="replaced: the FC is the top layer and lifts straight up after its 4 screws; deck 1 lifts off with all on it after its 4"),
        flow=dict(sensor_centre=[FLOW_C[0], FLOW_C[1]], screws=[list(p) for p in FLOW_SCREWS], clip_pose_from_elec_layout=[FLOW_DX, 0.0, 0.0],
                  note="his flow clip v1 and the MTF-02P, unchanged, moved 33 back from elec_layout's FLOW_C (56, 0): its screws at (58, "
                       "+-17) stood on the floor hubs CH+- (6 Dec, the core owner). elec_layout's FLOW_C and the V2 flow parts follow this", tag="C"),
        core_hubs=dict(clearance_mm=HUB_CLEAR, hubs=[dict(name=f"{nm}{'+' if s > 0 else '-'}", centre=[c[0], s * c[1], c[2]], ball_r=r,
                                                          collars=[dict(u=[u[0], s * u[1], u[2]], length=L) for u, L in arms])
                                                     for nm, c, r, arms in CORE_HUBS for s in (1, -1)],
                       note="the merged frame's floor-level hubs as built (DS.bn, M): deck 0 is cut HUB_CLEAR + 0.2 round each hub, collar "
                            "and its tube; core_bench.json 'core_hubs' gives the gaps measured on the built hubs and tubes"),
        tool_paths=tool_paths(),
        loads=dict(rule=f"rigid stack on four equal pads (least-norm pad forces carrying the case's force and moment); landing and wall hit "
                        f"at {G_HELD:g} g (E, the frame model's 35 g corner-hit level as the held parts' deceleration; req_loads' own "
                        f"decelerations replace it), landing x {LANDING_X:g} (req_loads limit 0.5); handling {HAND_N:g} N on the FC "
                        f"stack's top in 6 directions and a {PLUG_N:g} N plug push, each with the stack's weight. Tension: the ear "
                        f"pulling off the pad (the bolt carries it); compression: the ear pressing on the pad face",
                   worst_per_pad=worst, cases=loads))
    return J


def main():
    J = interface()
    with open(OUT_JSON, "w") as f:
        json.dump(J, f, indent=1)
    S = J["stack"]
    print(f"stack {S['mass_g']} g, CG {S['cg']}, by layer {S['by_layer']}")
    for k, v in J["loads"]["worst_per_pad"].items():
        print(f"  {k}: tension {v['tension']} N, compression {v['compression']} N, shear {v['shear']} N")
    print("wrote", os.path.relpath(OUT_JSON, ROOT))


if __name__ == "__main__":
    main()
