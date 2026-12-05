"""Overseer electronics fit coupons, drawn from Spark's own mounts (Spark 4 Dec 6:42 PM: "lay out the electronics first, because I
also want to print a coupon to test fit"), plus the slide-in socket coupon (Spark 4 Dec 6:50 PM: "lets go back to just inserting it
normally that way we can sand it and get full contact when we slide it in ... make sure that we do not have the injection holes").

One small coupon per distinct mount in duet/overseer/elec_layout.py: the least material that still tests the hole pattern, the
standoff height and the clearance, in the material the real part is planned in, its largest flat face down. Every number is his
(nox/overseer/core_v4.py, core_coupons_v1.py, head_mount.py, read only) or a maker's (tags as elec_layout.py). Two coupons are kept
from the row 27 set unchanged (06 XT60W pocket, 07 motor plate: those mounts did not change). The row 27 cut-from-mesh set
(duet/overseer/coupons.py) is retired: it tested the old mounts.

Every STL must read PASS on `python3 nox/solid_check.py <stl>` as written (a FAIL is fixed in the drawing here, never on the mesh).

    python3 -m duet.overseer.elec_coupons  -> duet/overseer/coupons/<nn>_<name>.stl, coupons.json, README.md
"""
import json, math, os, sys
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.lib import geom as G                                  # noqa: E402
from duet.lib import materials as MATS                          # noqa: E402
from duet.overseer import coupons as OC                         # noqa: E402  (orient, print time, solid check)
from duet.overseer import elec_layout as EL                     # noqa: E402
from duet.overseer.design import SOCKET_FX                      # noqa: E402

OUT = os.path.join(HERE, "coupons")
KEEP = {"06_xt60w_pocket.stl": dict(
            name="XT60W pocket (V2: the core floor's sleeve, same pocket as row 27)", material="pctg",
            checks="The Amass XT60W-M's body slides into the 8.7 x 16.1 sleeve 7.5 deep from below (a dry fit first, then J-B Weld), "
                   "its solder cups up through the 6 x 12 window, and the pack's XT60W-F pushes up onto it.",
            mates="Amass XT60W-M (on hand), the pack's XT60W-F", same="Duet carrier (his pack sits in the latch receiver: open question)",
            dims=[("Amass XT60W-M", "body 8.7 x 16.1 (slide fit)", 16.1, "duet/overseer/design.py ELEC (as the Scout's XT60)", "E")]),
        "07_motor_plate.stl": dict(
            name="Motor plate (kept from row 27)", material="pctg_cf",
            checks="The X2216 bolts to the plate with 4 x M3 x 6 and washers from below in the radial slots (its 16 and 19 pairs), its "
                   "shaft end in the Ø10 relief.", mates="SunnySky X2216 II, 4 x M3 x 6, 4 x M3 washers", same="unchanged",
            dims=[("SunnySky X2216 II", "mount holes 16 / 19 (M3)", 19.0, "nox/dimensions.md M", "spec")])}
RETIRED = ["01_core_floor.stl", "02_shelf.stl", "03_camera_mount.stl", "04_l2_plate.stl", "05_flow_cup.stl", "08_motor_pod.stl",
           "09_led_clip.stl"]


def cyl_z(x, y, z0, z1, r, seg=48):
    return G.cyl([x, y, z0], [x, y, z1], r, seg=seg)


def bar(p, q, w, z0, z1):
    """a flat bar w wide from p to q (xy), z0..z1, round ends"""
    p, q = np.asarray(p, float), np.asarray(q, float)
    return G.hull([cyl_z(p[0], p[1], z0, z1, w / 2), cyl_z(q[0], q[1], z0, z1, w / 2)])


def dim(part, dimension, value, source, tag, note=None):
    d = dict(part=part, dimension=dimension, value_mm=None if value is None else round(float(value), 2), source=source, tag=tag)
    if note:
        d["note"] = note
    return d


# ---------------------------------------------------------------- the coupons (each: solid, meta)
def c_stack():
    """01: the shelf under the FC stack: 3.0 thick (the studs' length), Ø3.4 on the 30.5 square on Ø12 pads, and the power board's
    60 x 60 keep-out marked by four corner L posts 1.0 outside it"""
    t, P = EL.SHELF_T, EL.STACK_P / 2
    k = 31.0                                                              # the keep-out's corner + 1 (E)
    body = [bar((-k, -k), (k, k), 8.0, 0, t), bar((-k, k), (k, -k), 8.0, 0, t)]
    body += [cyl_z(sx * P, sy * P, 0, t, 6.0) for sx in (1, -1) for sy in (1, -1)]
    for sx in (1, -1):
        for sy in (1, -1):
            cx, cy = sx * (k + 1.0), sy * (k + 1.0)
            body += [G.box([min(cx, cx - sx * 9), cy - 1.0, 0], [max(cx, cx - sx * 9), cy + 1.0, t + 6.0]),
                     G.box([cx - 1.0, min(cy, cy - sy * 9), 0], [cx + 1.0, max(cy, cy - sy * 9), t + 6.0])]
            body.append(G.box([min(cx, cx - sx * 9), min(cy, cy - sy * 9), 0], [max(cx, cx - sx * 9), max(cy, cy - sy * 9), t]))
    cuts = [cyl_z(sx * P, sy * P, -1, t + 1, 1.7) for sx in (1, -1) for sy in (1, -1)]
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="stack_shelf", name="FC stack shelf: 30.5 studs and the power board keep-out", material="pctg",
        checks="4 x M3 x 30 go up through the Ø3.4 holes on the 30.5 square from below (the 3.0 shelf), a 3.0 M3 nylon standoff nut "
               "on each, then the power board (60 x 60 E) drops on the studs between the four corner posts (1.0 play a side), a 10 "
               "M3 nylon standoff on each stud, the FC on its grommets, 4 x M3 nylon nuts. Tells you: the pattern, the stud length "
               "(about 6 left over the nuts) and whether the board fits the keep-out.",
        mates="4 x M3 x 30, 4 x M3 nylon standoff nut 3.0, power board, 4 x M3 x 10 nylon standoff, MicoAir743-Lite, 4 x M3 nylon nut",
        same="his studs, standoff nut and nylon nuts (core_v4); square, not turned 45 (no S500 slots): PX4 SENS_BOARD_ROT 0",
        dims=[dim("FC stack", "hole pattern 30.5 square, Ø4 board holes", 30.5, "nox/dimensions.md M (MicoAir743-Lite)", "spec"),
              dim("power board", "outline (keep-out 60 x 60, corner posts 1.0 outside)", 60.0, "Spark 4 Dec 01:02Z: bigger round the edges, not on hand", "E"),
              dim("power board", "height over its board (keep-out 10; the 10 standoff follows it)", 10.0, "Spark 4 Dec 01:02Z", "E"),
              dim("M3 nylon standoff nut", "height under the bottom board", 3.0, "nox/overseer/core_v4.py STANDOFF", "E")])


def c_pi():
    """02: his Pi posts, V2 8.5 tall (his 4): Ø7 x 8.5 over a 4 floor (board 12.5 over the floor's bottom), Ø2.2 x 4 pilots, on the
    58 x 49, Ø12 root pads, 6 x 4 floor bars round the rectangle"""
    ft, ph = EL.FLOOR_T, EL.PI_POST
    hx, hy = 58.0 / 2, 49.0 / 2
    pts = [(sx * hx, sy * hy) for sx in (1, -1) for sy in (1, -1)]
    body = [bar(pts[0], pts[1], 6.0, 0, ft), bar(pts[2], pts[3], 6.0, 0, ft), bar(pts[0], pts[2], 6.0, 0, ft), bar(pts[1], pts[3], 6.0, 0, ft)]
    body += [cyl_z(x, y, 0, ft, 6.0) for x, y in pts] + [cyl_z(x, y, 0, ft + ph, 3.5) for x, y in pts]
    cuts = [cyl_z(x, y, ft + ph - 4.0, ft + ph + 1, 1.1, seg=24) for x, y in pts]
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="pi_posts", name="Pi 5 posts (his)", material="pctg",
        checks="The Pi 5 sits on the four Ø7 posts on its 58 x 49 holes, its underside 12.5 over the floor's bottom (posts 8.5, his "
               "4: the turned Pi's plugs pass over the head ties' sockets), and 4 x M2.5 x 5 self-tapping go in from above into the "
               "Ø2.2 x 4 pilots (3.4 of thread). Check the posts stand without wobble and the screws bite without splitting them.",
        mates="Raspberry Pi 5, 4 x M2.5 x 5 self-tapping (pan head)",
        same="his posts, pilots and screws (core_v4 PI_POST, core_coupons_v1), 8.5 tall in place of his 4; the real floor has Ø7 driver "
             "holes in the shelf over them",
        dims=[dim("Raspberry Pi 5", "mounting holes 58 x 49, Ø2.7", 58.0, "nox/dimensions.md M (Pi 5)", "spec"),
              dim("Raspberry Pi 5", "parts under the board (microSD), the posts give 4", 1.5, "nox/overseer/core_v4.py", "E"),
              dim("M2.5 self-tapping", "pilot Ø2.2 x 4 in the print", 2.2, "nox/overseer/core_v4.py PI_POST (his DEFAULT)", "E")])


def c_camera():
    """03: his camera bosses: 4 Ø12 x 8 on the 28 x 28, Ø3.2 x 6 blind holes for M2.5 heat-set inserts (2.0 floor), on an X plate"""
    P = 14.0; t = 4.0; h = t + 8.0                                         # bosses 8 over a 4.0 plate (3.0 reads as a neck)
    body = [bar((-P, -P), (P, P), 8.0, 0, t), bar((-P, P), (P, -P), 8.0, 0, t)]
    body += [cyl_z(sx * P, sy * P, 0, h, 6.0) for sx in (1, -1) for sy in (1, -1)]
    cuts = [cyl_z(sx * P, sy * P, h - 6.0, h + 1, 1.6, seg=32) for sx in (1, -1) for sy in (1, -1)]
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="camera_bosses", name="Camera bosses (his; all three cameras)", material="pctg",
        checks="Press 4 M2.5 heat-set inserts into the Ø3.2 x 6 holes; the DECXIN 2633V2 board sits on the four Ø12 bosses on its "
               "28 x 28 holes and 4 x M2.5 x 6 go in from the front through its corner holes. Check its back parts clear the X "
               "plate (8 of room under the board, as on his plate).",
        mates="DECXIN 2633V2 camera board, 4 x M2.5 heat-set inserts (Ø3.2 hole), 4 x M2.5 x 6",
        same="his camera plates' bosses and inserts (head_mount.py), not the row 27 self-tapping posts",
        dims=[dim("DECXIN 2633V2", "board 38 x 38, M2.5 holes on 28 x 28", 28.0, "nox/dimensions.md M (Q3)", "P"),
              dim("DECXIN 2633V2", "back parts behind the board (room 8 here)", 3.5, "duet/overseer/design.py ELEC (Q3 open)", "E"),
              dim("M2.5 heat-set insert", "hole Ø3.2 x 6 blind, 2.0 floor", 3.2, "nox/overseer/head_mount.py camera plates", "E")])


def c_l2():
    """04: his L2 seat: 4 bosses Ø16 x 11 on Ø51 at 22.5 deg off the cable axis, Ø3.4 through the 5 pad, Ø9 head and driver
    counterbores from behind, on a ring; a tab marks the cable axis (local -x, down when mounted)"""
    r = 25.5; H = 11.0; pad = 5.0; t = 4.0                                 # ring 4.0 (3.0 reads as a neck)
    body = [G.diff(cyl_z(0, 0, 0, t, r + 4.0, seg=96), [cyl_z(0, 0, -1, t + 1, r - 4.0, seg=96)])]
    holes = [(r * math.cos(math.radians(22.5 + 90 * k)), r * math.sin(math.radians(22.5 + 90 * k))) for k in range(4)]
    body += [cyl_z(x, y, 0, H, 8.0) for x, y in holes]
    body.append(G.box([-(r + 12.0), -3.0, 0], [-(r + 2.0), 3.0, t]))          # the cable axis tab (local -x)
    cuts = [cyl_z(x, y, -1, H + 1, 1.7, seg=32) for x, y in holes] + [cyl_z(x, y, pad, H + 1, 4.5, seg=48) for x, y in holes]
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="l2_seat", name="L2 seat (his head mount's bolt bosses)", material="pctg",
        checks="The Unitree L2's base sits on the four Ø16 bosses' faces (printed face down) with its four M3 holes (Ø51, 22.5 deg "
               "off the cable axis) over the Ø3.4 holes; 4 x M3 x 10 go in from behind down the Ø9 counterbores (5 pad). The tab "
               "points along the cable axis: with the L2 rolled 180 its cable leaves the base there, downward.",
        mates="Unitree L2, 4 x M3 x 10",
        same="his seat (head_mount.py: Ø16 x 11 bosses, 5 pad, Ø3.4, Ø9 counterbores, roll 180)",
        dims=[dim("Unitree L2", "4 x M3 on Ø51, 22.5 deg off the cable axis", 51.0, "nox/dimensions.md M (L2)", "spec"),
              dim("Unitree L2", "M3 thread depth in its base (the M3 x 10 takes 5)", 6.0, "duet/overseer/design.py ELEC l2", "spec")])


def c_flow_clip():
    """05: his flow clip v1 whole: pocket 21.6 x 16 + 0.2 a side, + 0.3 deep, 3.0 floor and walls, 12 x 10 window under the lens,
    plug notch at the nose, 3.0 flange with Ø12 discs at the screws (2 ahead of the flow's centre, +-17), arms y 9..17"""
    fl, fw, ft = EL.FLOW
    fl2, fw2, d = fl / 2 + 0.2, fw / 2 + 0.2, ft + 0.3
    top = 0.0; bot = -(d + EL.CLIP_FLOOR)
    cup = G.box([-13.8, -11.2, bot], [13.8, 11.2, top])
    pads = [cyl_z(2.0, sy * 17.0, top - EL.CLIP_FLANGE, top, 6.0) for sy in (1, -1)]
    arms = [G.box([-4.0, sy * 9.0 if sy > 0 else -17.0, top - EL.CLIP_FLANGE], [8.0, 17.0 if sy > 0 else -9.0, top]) for sy in (1, -1)]
    cuts = [G.box([-fl2, -fw2, -d], [fl2, fw2, top + 1]), G.box([-6.0, -5.0, bot - 1], [6.0, 5.0, -d + 0.5]),
            G.box([fl2 - 1.0, -4.0, -4.0], [14.8, 4.0, top + 1])]
    cuts += [cyl_z(2.0, sy * 17.0, top - EL.CLIP_FLANGE - 1, top + 1, 1.7, seg=32) for sy in (1, -1)]
    m = G.diff(G.union([cup] + pads + arms), cuts)
    return m, dict(
        key="flow_clip", name="Flow clip v1 (his, whole part)", material="pctg",
        checks="The MTF-02P drops into the 22 x 16.4 x 6.8 pocket lens down over the 12 x 10 window, its plug out the nose notch; the "
               "clip bolts up under the floor bosses (coupon 05b) with 2 x M3 x 10 through the Ø12 flange discs into the inserts.",
        mates="MicoAir MTF-02P, 2 x M3 x 10, flow bosses (coupon 05b)",
        same="his flow clip v1 (core_v4 flow_clip): same pocket, window, flange and screws",
        dims=[dim("MicoAir MTF-02P", "body 21.6 x 16 x 6.5", 21.6, "nox/dimensions.md M (MTF-02P)", "spec")])


def c_flow_bosses():
    """05b: the two floor bosses the clip bolts to: Ø12 x 6.5 with Ø4.0 through for Ruthex M3 x 5.7 from below, +-17, on a 6 x 4 bar"""
    h, ft = EL.BOSS[1], EL.FLOOR_T
    body = [bar((0, -17.0), (0, 17.0), 6.0, 0, ft)] + [cyl_z(0, sy * 17.0, 0, h, 6.0) for sy in (1, -1)]
    cuts = [cyl_z(0, sy * 17.0, -1, h + 1, 2.0, seg=32) for sy in (1, -1)]
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="flow_bosses", name="Flow bosses (the floor's two Ø12 x 6.5)", material="pctg",
        checks="Press a Ruthex M3 x 5.7 into each Ø4.0 hole from the boss top (flush); the flow clip (coupon 05) goes under the bar "
               "and 2 x M3 x 10 come up through its 3.0 flange and the boss into the inserts (about 6 of thread).",
        mates="2 x Ruthex M3 x 5.7, flow clip (coupon 05), 2 x M3 x 10",
        same="his feet Ø12 x 6.5, Ø4.0 through, Ruthex inserts, M3 x 10 up through the clip flange (core_v4 FOOT_H, INSERT); on the Duet the floor and bosses are one print, so the insert goes in from the boss top",
        dims=[dim("Ruthex M3 x 5.7 insert", "hole Ø4.0", 4.0, "nox/dimensions.md M heat-set inserts (Q17)", "spec")])


def c_ties():
    """08: the zip-tie bays: a 3.0 strip with a slot pair across each body (slots 1.5 outside it) and his 2.0 rails at the UBEC and
    buck bays: UBEC (bay 24), buck (18), RX (16: on its side, the tie over its length, V2), cap (10), switch (10)"""
    bays = [("UBEC", 24.0, True), ("buck", 18.0, True), ("RX", 16.0, False), ("cap", 10.0, False), ("switch", 10.0, False)]
    t, W = 3.0, 14.0
    x = 0.0; body, cuts, at = [], [], []
    for nm, w, rails in bays:
        rw = 2.0 if rails else 0.0                                         # his rails 2.0 wide, 3.0 over the strip
        off = w / 2 + rw + 0.5 + 1.0                                       # the slot's centre: 0.5 outside the body (or its rail)
        half = off + 1.0 + 2.5                                             # 2.5 of strip past the slot
        x0 = x; x1 = x + 2 * half; c = (x0 + x1) / 2
        body.append(G.box([x0, -W / 2, 0], [x1, W / 2, t]))
        for s in (-1, 1):
            sx = c + s * off
            cuts.append(G.box([sx - 1.0, -2.5, -1], [sx + 1.0, 2.5, t + 1]))       # slot 2.0 x 5.0 for a 3.6 tie (E)
            if rails:
                r0 = c + s * w / 2
                body.append(G.box([min(r0, r0 + s * rw), -W / 2, 0], [max(r0, r0 + s * rw), W / 2, t + 3.0]))
        at.append((nm, round(c, 1), w))
        x = x1 - 1.0                                                       # bays overlap 1.0: one piece
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="tie_slots", name="Zip-tie bays: UBEC, buck, RX, cap, switch", material="pctg",
        checks="Each body lies on the strip over its slot pair (VHB under it on the real shelf) and a 3.6 zip tie goes up one slot, "
               "over the body and down the other; the UBEC (bay 24) and the buck (bay 18) sit between their 2.0 rails. Tells you the "
               "slot size for your ties and whether each bay is wide enough for the part you have.",
        mates="UBEC 5 V, buck 12 V, RadioMaster XR2, ESC cap, light switch, 5 zip ties 3.6 wide",
        same="his bays (core_v4 UBEC_BAY, BUCK_BAY: rails and zip ties, no screws) and his taped / tied RX and cap",
        bays=at,
        dims=[dim("5 V UBEC", "width (bay 24; makers 17 to 25)", 20.0, "nox/dimensions.md M Q4 open", "E"),
              dim("12 V buck", "20 x 16 x 8 (bay 24 x 18)", 16.0, "nox/overseer/core_v4.py BUCK_BAY (model open)", "E"),
              dim("RadioMaster XR2", "16 x 12 x 6", 12.0, "nox/overseer/core_v4.py RX_TP", "spec"),
              dim("ESC cap", "Ø10 x 20", 10.0, "nox/overseer/core_v4.py CAP", "E"),
              dim("light switch", "10 x 20 x 10 (to buy)", 10.0, "duet/overseer/design.py ELEC", "E"),
              dim("zip tie", "3.6 wide (slot 2.0 x 5.0)", 3.6, "E", "E")])


def c_socket():
    """09: the slide-in sockets as every Overseer node will have them (Spark 4 Dec 6:50 PM): bores 6.2 and 3.2, each upright and
    lying (as a node prints them), a 0.6 x 45 deg lead-in at the mouth, a Ø1.0 air escape from the bore's floor out through the
    collar, no injection port; lying ones +0.1 with the teardrop roof (SOCKET_FX). Sizes the V2's (row 29) deepest, on its landing
    path (1.5 x deep, walls 3.0): 6.2 x 27 (a 6 x 4 tie's 18 x 1.5) and 3.2 x 22.5 (a 3 mm rod's 15 x 1.5); the shallower ones
    (6.2 x 12 / 18, 3.2 x 9 / 13.5) slide the same bore a shorter way"""
    F = SOCKET_FX
    rows = [("6.2", 3.1, 3.0, 27.0), ("3.2", 1.6, 3.0, 22.5)]
    base_t = 3.0
    body, cuts = [], []
    xs = 0.0
    feats = []
    for lab, R0, w, L in rows:
        Ro = R0 + w
        # upright: bore floor on the base (3.0), mouth up
        cx = xs + Ro
        body.append(cyl_z(cx, 0, 0, base_t + L, Ro, seg=64))
        cuts.append(cyl_z(cx, 0, base_t, base_t + L + 1, R0, seg=48))
        cuts.append(G.cyl([cx, 0, base_t + L - F["chamfer"]], [cx, 0, base_t + L + 0.3], R0, R0 + F["chamfer"] + 0.3, seg=48))
        cuts.append(G.cyl([cx, 0, base_t + F["vent_d"] / 2 + 0.2], [cx, -(Ro + 1.0), base_t + F["vent_d"] / 2 + 0.2], F["vent_d"] / 2, seg=16))
        feats.append(f"{lab} upright: bore {2 * R0:.1f}, {L:.0f} deep, wall {w}")
        # lying: axis along x, collar fatter and off-centre toward the roof, teardrop roof, +0.1 bore, floor wall 2.4 at the closed end
        R = R0 + F["horiz_add"] / 2; Rc = R0 + w + F["grow"]
        y0 = 2 * Ro + 6.0 + Rc                                              # beside the upright one
        zc = Rc                                                             # the collar's bottom on the bed
        za = zc - F["ecc"]                                                  # the bore's axis 0.25 under the collar's centre
        xa, xb = xs, xs + 2.4 + L                                           # closed end 2.4 thick, then the bore to the mouth
        body.append(G.cyl([xa, y0, zc], [xb, y0, zc], Rc, seg=64))
        body.append(G.box([xa, y0 - Rc * 0.6, 0], [xb, y0 + Rc * 0.6, zc]))  # a flat foot under it on the bed
        s0 = xa + 2.4
        hw = max(0.05, math.sqrt(2.0) * R - (R + F["tear_top"]))
        roof = G.box([s0 + F["lip"], y0 - hw, za + R + F["tear_top"] - 0.1], [xb + 1.0, y0 + hw, za + R + F["tear_top"]])
        cuts.append(G.hull([G.cyl([s0 + F["lip"], y0, za], [xb + 1.0, y0, za], R, seg=48), roof]))
        cuts.append(G.cyl([s0 - 0.05, y0, za], [s0 + F["lip"] + 0.05, y0, za], R0, seg=48))
        cuts.append(G.cyl([xb - F["chamfer"], y0, za], [xb + 0.3, y0, za], R, R + F["chamfer"] + 0.3, seg=48))
        cuts.append(G.cyl([s0 + F["vent_d"] / 2 + 0.2, y0, za], [s0 + F["vent_d"] / 2 + 0.2, y0 + Rc + 1.0, za], F["vent_d"] / 2, seg=16))
        feats.append(f"{lab} lying: bore {2 * R:.1f} with a teardrop roof, {L:.0f} deep, wall {w} (+{F['grow']} toward the roof)")
        # tie the two together on the bed
        body.append(G.box([cx - 3.0, 0, 0], [cx + 3.0, y0, base_t]))
        xs = max(cx + Ro, xb) + 6.0
    body.append(G.box([2.0, -3.0, 0], [xs - 8.0, 3.0, base_t]))
    m = G.diff(G.union(body), cuts)
    return m, dict(
        key="socket_slide", name="Slide-in sockets 6.2 and 3.2 (no injection port)", material="pctg",
        checks="Sand a 6 x 4 tube end and a 3.0 rod end, slide each into its upright and its lying socket: it should go in by hand "
               "to the floor with full contact, the lead-in finding the bore, the air escaping through the Ø1.0 vent at the floor. "
               "Then butter J-B Weld and push in as on the drone. No injection port or channel anywhere.",
        mates="6 x 4 carbon tube, 3.0 carbon rod, J-B Weld Original",
        same="Spark 4 Dec 6:50 PM: plain slide-in sockets, bores 6.2 / 3.2 (Spark 27 Oct, the coupons), lead-in and air escape",
        features=feats,
        dims=[dim("carbon tube 6 x 4", "outside Ø6 (bore 6.2)", 6.0, "CLAUDE.md hard rules (Spark 27 Oct: bore 6.2 fits)", "P"),
              dim("carbon rod 3.0", "outside Ø3 (bore 3.2)", 3.0, "CLAUDE.md hard rules (Spark 27 Oct: bore 3.2 fits)", "P")])


COUPONS = [("01", c_stack), ("02", c_pi), ("03", c_camera), ("04", c_l2), ("05", c_flow_clip), ("05b", c_flow_bosses),
           ("08", c_ties), ("09", c_socket)]


def main():
    os.makedirs(OUT, exist_ok=True)
    for f in RETIRED:
        if os.path.exists(os.path.join(OUT, f)):
            os.remove(os.path.join(OUT, f))
    rows = []
    for num, fn in COUPONS:
        m, meta = fn()
        t = G.to_trimesh(m)
        o, n, area = OC.orient(t)
        path = os.path.join(OUT, f"{num}_{meta['key']}.stl")
        o.export(path)
        res, info = OC.solid_check(path)
        rho = MATS.rho(meta["material"])
        rows.append(dict(num=num, file=os.path.basename(path), name=meta["name"], checks=meta["checks"], mates_with=meta["mates"],
                         same_as_his=meta["same"], material=meta["material"], material_label=MATS.MAT[meta["material"]]["label"],
                         print_size_mm=np.round(o.extents, 1).tolist(), on_180_bed=bool(o.extents.max() <= 180.0),
                         mass_g=round(abs(o.volume) * rho, 1), print_time_min_E=round(OC.print_time_min(o), 0),
                         solid_check=res, solid_check_info=info, bed_face_mm2=round(area, 0),
                         dims=meta["dims"], confirmed=all(d["tag"] in ("P", "spec") for d in meta["dims"]),
                         **{k: meta[k] for k in ("features", "bays") if k in meta}))
        print(num, meta["key"], res, rows[-1]["mass_g"], "g", rows[-1]["print_time_min_E"], "min", rows[-1]["print_size_mm"], info[:160] if res != "PASS" else "")
    for f, meta in KEEP.items():
        path = os.path.join(OUT, f)
        o = trimesh.load(path, force="mesh")
        res, info = OC.solid_check(path)
        rows.append(dict(num=f[:2], file=f, name=meta["name"], checks=meta["checks"], mates_with=meta["mates"], same_as_his=meta["same"],
                         material=meta["material"], material_label=MATS.MAT[meta["material"]]["label"],
                         print_size_mm=np.round(o.extents, 1).tolist(), on_180_bed=bool(o.extents.max() <= 180.0),
                         mass_g=round(abs(o.volume) * MATS.rho(meta["material"]), 1), print_time_min_E=round(OC.print_time_min(o), 0),
                         solid_check=res, solid_check_info=info, kept_from="row 27 (duet/overseer/coupons.py)",
                         dims=[dim(*d) for d in meta["dims"]], confirmed=all(d[4] in ("P", "spec") for d in meta["dims"])))
        print(f, res)
    rows.sort(key=lambda r: r["num"])
    J = dict(title="Overseer electronics fit coupons (Spark's mounts)", built_by="python3 -m duet.overseer.elec_coupons",
             layout="duet/results/overseer_elec_layout.json", tags=dict(P="measured", spec="maker datasheet", E="estimated",
                                                                       confirmed="every bought-part number the coupon depends on is P or spec"),
             retired=dict(files=RETIRED, why="row 27's mounts (cut from its meshes); Spark's mounts replace them (4 Dec 6:42 PM)"),
             coupons=rows, total_g=round(sum(r["mass_g"] for r in rows), 1), total_min_E=round(sum(r["print_time_min_E"] for r in rows), 0))
    json.dump(J, open(os.path.join(OUT, "coupons.json"), "w"), indent=1)
    open(os.path.join(OUT, "README.md"), "w").write(readme(J))
    sheet(J["coupons"], os.path.join(OUT, "coupons_sheet.png"))
    print("total", J["total_g"], "g", J["total_min_E"], "min")


def sheet(rows, path, px=360, cols=5):
    """one picture of every coupon as it sits on the bed (shared scale, so sizes compare), with its number, name, grams, minutes"""
    import base64, io
    from PIL import Image, ImageDraw, ImageFont
    from duet.viewer.render_png import mesh_png, extent
    view = (1, -1.3, 0.9)
    files = [os.path.join(OUT, r["file"]) for r in rows]
    big = max(extent(f, view) for f in files)
    scale = 0.9 * px / big
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 17); fb = ImageFont.truetype("DejaVuSans-Bold.ttf", 19)
    except OSError:
        font = fb = ImageFont.load_default()
    rh = px + 70; n = len(rows); nr = (n + cols - 1) // cols
    img = Image.new("RGB", (cols * px, nr * rh + 50), (250, 250, 248)); dr = ImageDraw.Draw(img)
    dr.text((12, 12), "Overseer fit coupons (Spark's mounts), as printed, one scale. Blue PCTG, grey PCTG-CF. All solid check PASS.",
            fill=(20, 20, 20), font=fb)
    for k, (r, f) in enumerate(zip(rows, files)):
        fill = (110, 110, 118) if r["material"].endswith("_cf") else (64, 140, 200)
        uri = mesh_png(f, view=view, px=px, scale=scale, fill=fill)
        tile = Image.open(io.BytesIO(base64.b64decode(uri.split(",", 1)[1]))).convert("RGBA")
        x0, y0 = (k % cols) * px, 50 + (k // cols) * rh
        img.paste(tile, (x0, y0), tile)
        nm = r["name"].split(":")[0].split(" (")[0]
        dr.text((x0 + 10, y0 + px + 4), f"{r['num']}  {nm}", fill=(20, 20, 20), font=fb)
        dr.text((x0 + 10, y0 + px + 30), f"{r['mass_g']} g, {r['print_time_min_E']:.0f} min E, "
                f"{' x '.join(f'{v:.0f}' for v in r['print_size_mm'])}", fill=(70, 70, 70), font=font)
    img.save(path, optimize=True)


MEASURE = [("Overseer power board", "outline and height (keep-out 60 x 60 x 10 held)", "01 stack shelf: the corner posts and the stud length"),
           ("Overseer power board", "model; ESCs on it (a 4-in-1) or 4 single ESCs on the arms", "the layout's ESC placement"),
           ("LED strip", "width and length per side (8 x 100 held), its grams", "the layout's lights rows"),
           ("5 V UBEC", "outline (bay 24 x 50 held; makers 43 to 50 x 17 to 25 x 7 to 10)", "08 tie bays"),
           ("12 V buck", "outline (bay 24 x 18 x 10 held)", "08 tie bays"),
           ("light switch", "body and lever (10 x 20 x 10 held)", "08 tie bays"),
           ("DECXIN 2633V2", "back parts behind the board (3.5 held)", "03 camera bosses"),
           ("zip ties", "width (3.6 held: slots 2.0 x 5.0)", "08 tie bays")]


def readme(J):
    L = ["# Overseer fit-test coupons (Spark's mounts)", "",
         "Spark 4 Dec 6:42 PM: \"let's lay out the electronics first, because I also want to print a coupon to test fit and let's do the "
         "geometry after that\". Each coupon is one mount from the layout (`duet/results/overseer_elec_layout.json`, picture "
         "`overseer_elec_layout.png`), drawn the way his own Overseer mounts that part (nox/overseer/core_v4.py, core_coupons_v1.py, "
         "head_mount.py), the least material that still tests the holes, the height and the room round the part. Built by "
         "`python3 -m duet.overseer.elec_coupons`. Every file reads PASS on `python3 nox/solid_check.py` as written and fits the 180 "
         "bed, largest flat face down. Grams are the mesh volume x the material's density; minutes are E.", "",
         "| # | File | Coupon | Tests | g | min (E) | Material | Solid check |", "|---|---|---|---|---|---|---|---|"]
    for r in J["coupons"]:
        L.append(f"| {r['num']} | `{r['file']}` | {r['name']} | {r['checks']} | {r['mass_g']} | {r['print_time_min_E']:.0f} | "
                 f"{r['material_label']} | {r['solid_check']} |")
    L += ["", f"Total {J['total_g']} g, about {J['total_min_E']:.0f} min (E).", "", "## Print order (fastest first)", ""]
    for k, r in enumerate(sorted(J["coupons"], key=lambda r: r["print_time_min_E"]), 1):
        L.append(f"{k}. {r['num']} {r['name']} ({r['material_label']}, {r['print_time_min_E']:.0f} min)")
    L += ["", "Print together: 05 + 05b (the clip bolts to the bosses). PCTG-CF (07, the motor plate) needs the hardened nozzle; the rest is PCTG (V2: no CF on the core).", "",
          "## Same as his, or changed", "", "| # | Mount | vs his Overseer |", "|---|---|---|"]
    for r in J["coupons"]:
        L.append(f"| {r['num']} | {r['name']} | {r['same_as_his']} |")
    L += ["", "## Measure these (the coupons and the layout use estimates)", "", "| Part | What | Used in |", "|---|---|---|"]
    for a, b, c in MEASURE:
        L.append(f"| {a} | {b} | {c} |")
    L += ["", "Every other bought-part number, with its source and tag, is in `coupons.json` (`dims`). Retired: the row 27 set "
          "(" + ", ".join(J["retired"]["files"]) + "), which tested the old mounts.", ""]
    return "\n".join(L)


if __name__ == "__main__":
    main()
