"""Overseer electronics layout, before the geometry (Spark 4 Dec 6:42 PM: "let's lay out the electronics first, because I also want
to print a coupon to test fit and let's do the geometry after that").

Every electronic part is mounted the way Spark's own Overseer has it (same hole patterns, screws, standoffs and spacing, read from
nox/overseer/core_v4.py, core_coupons_v1.py and head_mount.py, read only) and arranged the Duet way: the core on the thrust centre in
the square the four slipstreams leave free, the Pi on the floor, the FC stack on the shelf over it, the L2 on his mount at the nose,
fully inside the cage with the least cage in its 360 x 90 (96) field (Spark 4 Dec 03:09Z: some cage in its view is fine, as few and
as thin members as can be), three cameras on their cage nodes out of its field, the pack behind on its carrier. The power board
is a keep-out (Spark: "i dont have it on hand but the mounting is the same its just bigger around the edges the fc sits on top of it
with standoffs"): 60 x 60 x 10 (E) on the old 30.5 stack pattern. The lights are two plain 12 V LED strips on the front diagonals
(Spark 4 Dec 02:51Z), the LED heads and their clips are gone.

The core box and the rods are not drawn here: the geometry follows this layout (the rods wait for Spark's go and the cage baseline).
Checks: every pair of parts >= 2 apart, every core part outside the prop discs (their wash) by >= 2, nothing in the L2's field
(negative mode, 3 deg below its base plane), the LED strips out of the camera views and >= 12 from the prop discs, and every screw's
driver path (stage by stage) clear of the parts already in; the row 27 rods are checked too, as requirements for the rod step.

Tags: spec maker datasheet or drawing, P measured, E estimated, C this layout (drawn), M mesh (row 27 build).

    python3 -m duet.overseer.elec_layout  -> duet/results/overseer_elec_layout.json, overseer_elec_layout.png
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
OUT_JSON = os.path.join(ROOT, "duet", "results", "overseer_elec_layout.json")
OUT_PNG = os.path.join(ROOT, "duet", "results", "overseer_elec_layout.png")
ASM = os.path.join(HERE, "overseer_duet.assembly.json")
FRAME = os.path.join(HERE, "overseer_duet.frame.json")

GAP_MIN, WASH_MIN, BAND_MIN = 2.0, 2.0, 12.0            # DEFAULT clearances, mm
NEG_DEG, OPT_H = 3.0, 40.0                               # the L2's negative mode; optical centre over the base (E, as duet/tests/l2_field.py)
CAM_HALF = 55.0                                          # camera view cone half angle (assembly openings, E)

# ---------------------------------------------------------------- Spark's mounts (read only), every number with its source
SPK = dict(
    core="nox/overseer/core_v4.py", coup="nox/overseer/core_coupons_v1.py", head="nox/overseer/head_mount.py",
    dimM="nox/dimensions.md M", parts="nox/parts-list.md")

# ---------------------------------------------------------------- the levels (C unless tagged)
CORE_DZ = 10.0            # DEFAULT (4 Dec, the balanced V2 pack's front 27 in the core's Pi bay): the core's floor 10 up so the pack's front
                          # tucks under it (floor 4 clear, its rear hubs 2 clear); alternative: the L2 and the nose about 75 forward to
                          # balance the pack behind the core (75 longer). 9 (the first figure) left the rear floor hubs 0.5 into the pack
FLOOR_Z0 = -86.0 + CORE_DZ  # core bottom (row 27 -86, M, raised CORE_DZ)
FLOOR_T = 4.0             # floor bars 4 thick (his FLOOR_T, core_v4)
PI_POST = 8.5             # Pi posts 8.5 over the floor (his 4: Z_PI = FLOOR_T + PI_POST). DEFAULT (4 Dec): the turned Pi's plugs pass over
                          # the head ties' sockets at the core's front floor (CH, collars 9.4 over their node), 2 clear; alternative: his
                          # 4 with CH under the floor (its hub then meets the flow clip's flange)
Z_PI = FLOOR_Z0 + FLOOR_T + PI_POST                     # -63.5
PI_DIR = 1.0              # the way the ports face (+1 forward). DEFAULT (4 Dec): his ports face aft, but the pack's carrier now ends 3 behind
                          # the core, in the plugs' room; turned 180 on its posts the plugs have their 40 inside the core's front (through a
                          # window in its front wall). Alternative: ports aft with the carrier's hubs and ties 40 behind the core (the L2's
                          # far ties lose their arm)
PI_X0 = 40.0              # the Pi's ports edge (C): the cooler's rear end 8 inside the core's rear face, clear of the carrier's KC / KM
                          # sockets that reach into it; the rear holes' drivers 4 ahead of the top ring's rear rail
PI_L, PI_W, PI_T = 85.0, 56.0, 1.6                      # spec
PI_HOLES = [(PI_X0 - PI_DIR * (23.5 + dx), sy * 24.5) for dx in (0.0, 58.0) for sy in (1, -1)]   # spec: 58 x 49, 23.5 from the ports edge
COOL = (63.5, 42.5, 13.7)                               # Active Cooler (spec)
PORTS = (22.0, 53.0, 16.0)                              # USB-A / RJ45 block over the board (spec 16 tall; footprint E), 2 past the edge (E)
PLUG_ROOM = 40.0                                        # the plugs' room ahead of the ports (C; USB-A and RJ45 plugs with their boots and bend, E)


def pi_box(name):
    """the Pi's envelopes (lo, hi): board, cooler (over the SoC end, 2 past it), ports (2 past the ports edge), plugs (PLUG_ROOM ahead
    of the ports, 1 wider and 0.5 over and under the jacks: the access path every used cable needs)"""
    d = PI_DIR; xe = PI_X0; xs = PI_X0 - d * PI_L; zb = Z_PI + PI_T

    def bx(a, b, w, z0, z1):
        return [min(a, b), -w / 2, z0], [max(a, b), w / 2, z1]
    if name == "board":
        return bx(xs, xe, PI_W, Z_PI, zb)
    if name == "cooler":
        return bx(xs - d * 2.0, xs - d * 2.0 + d * COOL[0], COOL[1], zb, zb + COOL[2])
    if name == "ports":
        return bx(xe + d * 2.0, xe + d * 2.0 - d * PORTS[0], PORTS[1], zb, zb + PORTS[2])
    if name == "plugs":
        return bx(xe + d * 2.0, xe + d * (2.0 + PLUG_ROOM), PORTS[1] + 2.0, zb - 0.5, zb + PORTS[2] + 0.5)
    raise KeyError(name)
SHELF_Z0, SHELF_T = Z_PI + PI_T + PORTS[2] + 2.4, 3.0   # shelf: 2.4 over the Pi's ports, 4.7 over the cooler (C); 3.0 printed (his plate is 1.6 carbon)
SHELF_TOP = SHELF_Z0 + SHELF_T                          # -40.5
STACK_P = 30.5                                          # FC stack pattern (spec), Ø4 board holes
STANDOFF = 3.0                                          # the stack's insert bosses on the shelf top, 3.0 (C, 6 Dec; was his nylon standoff nut, core_v4 STANDOFF): Z_PB unchanged
PB = (60.0, 60.0, 10.0)                                 # power board keep-out (Spark 4 Dec 01:02Z: bigger round the edges; E)
SPACER, GROM = 10.0, 1.0                                # M3 nylon standoff between the power board and the FC (E, set by the board's 10 keep-out + 2) + the FC's grommet (his GROM)
FC = (36.0, 36.0, 8.0)                                  # MicoAir743-Lite (spec)
NUT_H = 4.0                                             # M3 nylon nut (E; the stack no longer uses one, 6 Dec)
STACK_BOSS = 10.0                                       # Ø of the stack's 4 insert bosses on the shelf top: wall 3.0 round the insert (C, 6 Dec)
STACK_INSERT = (4.0, 5.7)                               # Ruthex M3 x 5.7 heat-set insert, from above; hole Ø4.0 through boss + shelf (6.0), as the flow bosses (spec)
STACK_SCREW = "M3 x 20"                                 # ISO 4762 (2.5 hex) down through FC, grommets, spacers and power board into the insert (C: 4.8 in it)
# the shelf's items (C; 4 Dec, the turned Pi and the raised core), each 2.0 or more off the others and the power board's keep-out:
# the UBEC in its front bay (1 behind the front wall's inner face), the RX on its side in the front bay's -y strip (16 x 6 x 12, 2.0
# off the UBEC, antennas out the open -y side); behind the power board, between the board's keep-out (x -30) and the core's rear
# posts, the cap (+y) and the switch (-y) along y, both inside the Pi's rear screws' driver holes (y +-21 to +-28: the Pi's screws
# stay reachable with them in place). Each: (x, y) low, high, height, the zip tie's slots at the "x" or "y" ends
GPIO_5V = (8.4, 3.5)                                    # the GPIO's 5 V pins (2, 4) from the board's SoC end and its edge (spec, E)
SHELF_ITEMS = {"UBEC 5 V": ((33.0, -24.0), (53.0, 24.0), 9.0, "x"), "RX XR2": ((33.0, -32.0), (49.0, -26.0), 12.0, "x"),
               "ESC cap": ((-42.0, 1.0), (-32.0, 21.0), 10.0, "x"), "light switch": ((-42.0, -21.0), (-32.0, -1.0), 10.0, "x")}
BUCK_SINK = 1.5                                         # the buck sits 1.5 into the floor (a pocket, 2.5 floor left under it): 2.0 under the Pi


def shelf_box(name):
    lo, hi, h, _ = SHELF_ITEMS[name]
    return [lo[0], lo[1], SHELF_TOP], [hi[0], hi[1], SHELF_TOP + h]


def tie_slots(name):
    """the zip tie's two slots through the shelf for a shelf item (lo, hi pairs): at its two x (or y) ends, 1.3 off its edges"""
    lo, hi, _, ax = SHELF_ITEMS[name]; xc, yc = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    if ax == "x":
        return [((x - 0.8, yc - 1.6), (x + 0.8, yc + 1.6)) for x in (lo[0] - 1.3, hi[0] + 1.3)]
    return [((xc - 1.6, y - 0.8), (xc + 1.6, y + 0.8)) for y in (lo[1] - 1.3, hi[1] + 1.3)]
Z_PB = SHELF_TOP + STANDOFF                              # -37.5
Z_FC = Z_PB + 1.6 + SPACER + GROM                        # -24.9 (FC board underside)
STUDS = [(sx * STACK_P / 2, sy * STACK_P / 2) for sx in (1, -1) for sy in (1, -1)]
FLOW = (21.6, 16.0, 6.5)                                # MicoAir MTF-02P (spec)
FLOW_C = (56.0, 0.0)                                    # C: under the floor's front, behind the wash edge
FLOW_SCREWS = [(FLOW_C[0] + 2.0, sy * 17.0) for sy in (1, -1)]   # his: (96, +-17) for the flow at (94, 0) (core_v4 FEET_XY, FLOW_X)
BOSS = (12.0, 6.5)                                      # his feet Ø12 x 6.5 with Ruthex M3 x 5.7 (Ø4.0) from below (core_v4 FOOT_H, INSERT)
CLIP_FLANGE, CLIP_FLOOR = 3.0, 3.0                      # his flow clip v1


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return dict(c=((lo + hi) / 2).tolist(), R=np.eye(3).tolist(), h=((hi - lo) / 2).tolist())


def obox(c, axes, size):
    """centre c, columns = unit axes, full sizes"""
    return dict(c=list(map(float, c)), R=np.column_stack(axes).tolist(), h=[float(s) / 2 for s in size])


def corners(b):
    c, R, h = np.asarray(b["c"]), np.asarray(b["R"]), np.asarray(b["h"])
    s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return c + (s * h) @ R.T


def samples(b, n=5):
    c, R, h = np.asarray(b["c"]), np.asarray(b["R"]), np.asarray(b["h"])
    g = np.linspace(-1, 1, n)
    s = np.array([[i, j, k] for i in g for j in g for k in g])
    return c + (s * h) @ R.T


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def frame_out(out):
    """camera frame: out, a level across axis, and up"""
    out = unit(out); e1 = unit(np.cross([0, 0, 1.0], out)); e2 = np.cross(out, e1)
    return out, e1, e2


# ---------------------------------------------------------------- the parts
def layout():
    A = json.load(open(ASM))
    rows = {p["name"]: p for p in A["parts"]}
    dp = A["design_params"]
    L2 = dp["L2"]; t = math.radians(L2["tilt"])
    l2a = np.array([math.cos(t), 0.0, -math.sin(t)]); back = l2_back(A, L2); l2b = np.asarray(L2["base"], float) - np.array([back, 0.0, 0.0])
    P = []

    def add(name, geo, mass, size_tag, mount, his, row27, status, why, wires, group="core", screws=None, **kw):
        d = dict(name=name, group=group, geo=geo, mass_g=mass, size_tag=size_tag, pos_tag="C", mount=mount, his=his, row27=row27,
                 same=status, why=why, wires=wires, screws=screws or [])
        d.update(kw); P.append(d)

    # --- floor level: the Pi (his posts), the buck bay ahead of it, the flow clip under the floor's front
    add("Pi 5 board", box(*pi_box("board")), 46.0, "spec 85 x 56 x 1.6",
        "4 posts Ø7 x 8.5 on the floor bars (board underside 12.5 over the floor's bottom), Ø2.2 x 4 pilots, 4 x M2.5 x 5 self-tapping from "
        "above through Ø7 driver holes in the shelf; the Pi slides in from the side over the posts (3.2 over the posts' tops to the "
        "shelf, cooler on) before the power board goes on",
        "Ø7 posts, board 8 over the plate, M2.5 self-tapping into Ø2.2 x 4 from above (core_v4 PI_POST, Z_PI; core_coupons_v1)",
        "4 x M2.5 x 8 F-F standoffs screwed up from below through Ø12 pads, board 12 over the floor",
        "changed", "his posts (8.5 tall: the turned Pi's plugs clear the head ties' sockets), pilots and screws; turned 180 (ports "
        "forward); his top plate was off for the screws, here the shelf has Ø7 driver holes",
        "5 V in on the GPIO 5 V pins (-y edge, turned: the open side) from the UBEC; USB-A / RJ45 forward through the core's front "
        "window (USB stick boot, the FC USB, the cameras, the L2's Ethernet); microSD at the aft end, not reached (boots from the "
        "stick, his DEFAULT)",
        screws=[dict(name=f"Pi M2.5 x 5 self-tap {k}", seat=[x, y, Z_PI + PI_T], axis=[0, 0, 1], d_tool=5.0, length=150.0,
                     stage=3, tool="screwdriver through the shelf's Ø7 hole") for k, (x, y) in enumerate(PI_HOLES)],
        holes=[list(h) for h in PI_HOLES])
    add("Pi Active Cooler", box(*pi_box("cooler")),
        9.0, "spec 63.5 x 42.5 x 13.7", "on the Pi (its own clips)", "over the SoC end of the board (core_v4 COOL_X)",
        "the same", "same", "", "fan lead to the Pi's fan header", parent="Pi 5 board")
    add("Pi ports (USB-A / RJ45)", box(*pi_box("ports")),
        0.0, "spec 16 tall; footprint E", "on the Pi", "aft, in the open (core_v4 access: plugs aft)", "forward",
        "turned", "his ports aft; turned forward (DEFAULT) since the pack's carrier ends 3 behind the core", "plugs forward, 40 of plug room "
        "ahead through the core's front window (the access path, checked with the pack and carrier in)",
        parent="Pi 5 board")
    zf = FLOOR_Z0 + FLOOR_T - BUCK_SINK
    add("buck 12 V", box([33.0, -10.0, zf], [49.0, 10.0, zf + 8.0]), 6.0, "E 20 x 16 x 8 (bay 24 x 18 x 10; model open)",
        "in a bay on the floor under the Pi's front (x 32 to 50 between 2.0 rails), sunk 1.5 into the floor (2.0 under the board), VHB "
        "tape under it and one zip tie over it through the floor",
        "UBEC + buck bays ahead of the Pi on the hub deck, zip ties, no screws (core_v4 BUCK_BAY 24 x 18 x 10)",
        "on the shelf between 2.0 rims, a zip tie", "same", "his bay and ties, on the floor ahead of the Pi as his",
        "in: the power board's battery pads (up the shelf's front edge); out 12 V: forward to the L2 (with the L2 cable up the head) "
        "and to the light switch", screws=[])
    add("flow MTF-02P", box([FLOW_C[0] - FLOW[0] / 2, -FLOW[1] / 2, FLOOR_Z0 - FLOW[2]], [FLOW_C[0] + FLOW[0] / 2, FLOW[1] / 2, FLOOR_Z0]),
        1.5, "spec 21.6 x 16 x 6.5",
        "his flow clip v1 under the floor's front: the sensor in the pocket (21.6 x 16 + 0.2 a side, + 0.3 deep), lens down over the "
        "12 x 10 window, 3.0 floor and walls, plug out the nose notch; the 3.0 flange clamped up by 2 x M3 x 10 into Ruthex M3 x 5.7 "
        "inserts in two Ø12 x 6.5 bosses on the floor, 2 ahead of the flow's centre at +-17",
        "flow clip v1 clamped by the deck's 2 front M3 x 10 into M3 x 5.7 inserts in Ø12 x 6.5 feet at (96, +-17), flow at (94, 0) "
        "(core_v4 flow_clip, FEET_XY, INSERT, FOOT_H)",
        "flow cup under the Pi, 2 x M3 x 8 up into Ruthex inserts at +-18", "same",
        "his clip, his pair of screws, inserts and boss size; the bosses stand on the Duet floor's front", "UART lead up the floor's "
        "front to the FC's front side, 150 mm (E)",
        screws=[dict(name=f"flow M3 x 10 {k}", seat=[x, y, FLOOR_Z0 - CLIP_FLANGE], axis=[0, 0, -1], d_tool=8.0, length=150.0, stage=2,
                     tool="screwdriver from below through the open bottom") for k, (x, y) in enumerate(FLOW_SCREWS)])
    for k, (x, y) in enumerate(FLOW_SCREWS):
        add(f"flow boss {'+' if y > 0 else '-'}", box([x - BOSS[0] / 2, y - BOSS[0] / 2, FLOOR_Z0], [x + BOSS[0] / 2, y + BOSS[0] / 2, FLOOR_Z0 + BOSS[1]]),
            0.0, "his Ø12 x 6.5", "printed with the floor; Ruthex M3 x 5.7 from below", "his feet", "Ø12 bosses", "same", "", "",
            group="core structure")
    add("flow clip", box([FLOW_C[0] - 13.8, -11.2, FLOOR_Z0 - FLOW[2] - 0.3 - CLIP_FLOOR], [FLOW_C[0] + 13.8, 11.2, FLOOR_Z0]), 5.0,
        "his clip v1 (mass E)", "his clip v1", "flow clip v1", "flow cup", "same", "", "", group="core structure", parent="flow MTF-02P")

    # --- shelf: the stack (on insert bosses, screws from above, 6 Dec) on the thrust axis, the UBEC bay ahead of it, the cap, RX and switch behind it
    add("shelf (core, 3.0)", box([-52.0, -32.0, SHELF_Z0], [57.0, 32.0, SHELF_TOP]), 0.0, "C", "the core's shelf (geometry later)",
        "the S500 top plate (carbon 1.6)", "the core's shelf", "changed", "the Duet's printed core in place of his carbon plates", "",
        group="core structure", outline_only=True)
    add("power board keep-out", box([-PB[0] / 2, -PB[1] / 2, Z_PB], [PB[0] / 2, PB[1] / 2, Z_PB + PB[2]]), 14.0,
        "E keep-out 60 x 60 x 10 (board not on hand; mass held at the 4-in-1's 14 g, E)",
        "on 4 Ø10 x 3.0 bosses on the shelf top (30.5 square), a Ruthex M3 x 5.7 insert set from above in each; 4 x M3 x 20 down from "
        "above through the FC, its grommets, 10 spacers and the board into them (6 Dec)",
        "the 4-in-1 ESC on M3 x 30 up through the top plate's 30.5 holes, a 3.0 nylon standoff nut under it (core_v4 STACK_*, STANDOFF)",
        "a 44 x 43.5 4-in-1 on 4 Ø10 posts with Ruthex inserts, M3 x 18 down from above", "changed",
        "row 27's way (Ruthex in bosses, screws from above) in place of his studs from below (6 Dec, Spark: no way to screw it on): a stud "
        "went in only before the Pi, up through the floor's open middle with the pack out, and could not be reached again with the Pi "
        "in; now the stack goes on and off from above with the Pi in; square to the core (his turned 45 deg on the S500 slots)",
        "battery 12 AWG pair in at its rear edge (the cap across the pads); the 4 motor lead sets out at its corners to the arms; "
        "UBEC and buck leads off its front edge", screws=[
            dict(name=f"stack insert M3 {k}", seat=[x, y, SHELF_TOP + STANDOFF], axis=[0, 0, 1], d_tool=10.0, length=60.0, stage=1,
                 tool="heat-set iron from above (Ø5 tip on a Ø10 barrel, E), on the bench before anything goes in")
            for k, (x, y) in enumerate(STUDS)])
    add("FC MicoAir743-Lite", box([-FC[0] / 2, -FC[1] / 2, Z_FC], [FC[0] / 2, FC[1] / 2, Z_FC + FC[2]]), 10.0, "spec 36 x 36 x 8",
        "over the power board on the same 4 x M3 x 20 from above: a 10 M3 nylon spacer (E) and its own grommets on each (6 Dec)",
        "on the ESC on its own grommets, 4.3 over it; nylon nuts from above; turned 45 deg (PX4 SENS_BOARD_ROT yaw 45)",
        "on the 4-in-1 (the MicoAir stack), M3 x 18 down into the posts", "changed",
        "10 standoffs (his 4.3 gap) so the FC clears the power board's 10 keep-out by 2.6; square: SENS_BOARD_ROT 0 (his yaw 45)",
        "USB-C to the Pi (down the stack's -y side to the Pi's aft USB); UART to the flow (down the front), to the RX (aft); "
        "ESC signal to the power board", screws=[
            dict(name=f"FC stack M3 x 20 {k}", seat=[x, y, Z_FC + 1.6 + GROM], axis=[0, 0, 1], d_tool=5.0, length=150.0, stage=5,
                 tool="2.5 hex key from above") for k, (x, y) in enumerate(STUDS)])
    add("UBEC 5 V", box(*shelf_box("UBEC 5 V")), 15.0, "E 48 x 20 x 9 (any 5 V 5 A, 43-50 x 17-25 x 7-10)",
        "in a bay on the shelf's front (x 31 to 55, y +-24, 2.0 rails), VHB tape under it and one zip tie over it through the shelf",
        "bay ahead of the Pi on the hub deck, zip ties, no screws (core_v4 UBEC_BAY)", "on edge between 2.0 rims, a zip tie",
        "same", "his bay mount; crosswise (his along x): the Duet's wash-free square is short along x",
        "in: the power board's front edge; out 5 V: down the shelf's -y edge to the Pi's GPIO 5 V (-y edge, turned), 120 mm (E)")
    add("ESC cap", box(*shelf_box("ESC cap")), 5.0, "E Ø10 x 20 (470 µF 35 V)",
        "lying on the shelf behind the power board along y (+y side, inside the Pi's rear screw hole), soldered on its battery pads (a "
        "zip tie over it through the shelf)",
        "lying on the top plate behind the ESC, on the battery leads (core_v4 CAP)", "two saddles with a zip tie each",
        "moved", "his place; to the +y side, along y, clear of the Pi's rear screw hole",
        "its legs on the power board's battery pads")
    add("RX XR2", box(*shelf_box("RX XR2")), 2.0, "spec 16 x 12 x 6",
        "on its side (16 x 6 x 12) in the shelf's front -y strip beside the UBEC, taped and zip-tied through the shelf",
        "taped / zip-tied through the top plate beside the stack (core_v4 RX_TP)",
        "between 2.0 rims, a zip tie", "moved", "his mount; on its side in the front bay's -y strip (the rear bay holds the cap and the "
        "switch between the Pi's screw holes)", "UART + 5 V to the FC; antennas out the open -y side, away from the props")
    add("light switch", box(*shelf_box("light switch")), 3.0, "E 10 x 20 x 10 (to buy)",
        "VHB and a zip tie through the shelf (-y side, inside the Pi's rear screw hole), lever toward the open -y side (11 in from the "
        "shelf's edge)", "none (his Overseer has no light switch)",
        "between 2.0 rims, a zip tie", "same", "as row 27 (the Duet's own part)",
        "12 V in from the buck; out to the two LED strips (a lead up each front diagonal)")

    # --- the head: the L2 on his mount (his bolt circle, bosses and counterbores, rolled 180 so its cable leaves downward)
    a, e1, e2 = l2a, None, None
    up = unit(np.cross(l2a, [0, 1.0, 0])); up = -up if up[2] < 0 else up      # the base plane's own 'up' (toward +z)
    across = np.array([0.0, 1.0, 0.0])
    side = L2["side"]
    l2 = obox(l2b + a * L2["h"] / 2, [a, across, up], [L2["h"], side, side])
    # bolt circle: his T_l2 = Ry(105) then roll 180; the cable leaves along local -x, which after the roll points down
    cx = unit(np.array([-math.sin(t), 0.0, -math.cos(t)]))                    # the cable axis (local -x after the roll): down and aft
    cy = np.cross(a, cx)
    ly = np.array([0.0, -1.0, 0.0])                                           # his local y after the 180 roll
    bolts = [l2b + 25.5 * (math.cos(math.radians(22.5 + 90 * k)) * (-cx) + math.sin(math.radians(22.5 + 90 * k)) * ly) for k in range(4)]
    add("Unitree L2", l2, 230.0, "spec 75 x 75 x 65, 230 g",
        "his head mount seat: 4 x M3 on Ø51 at 22.5 deg off the cable axis into the L2's base, through Ø16 x 11 bosses (5 pad) with "
        "Ø3.4 holes and Ø9 head and driver counterbores behind; rolled 180 so the cable leaves the base downward",
        "head_mount.py: 4 x M3 on Ø51, 22.5 deg off the cable axis, Ø16 x 11 bosses, Ø3.4, Ø9 counterbores behind, L2_ROLL 180, tilt 15 down",
        "a 4 mm plate, Ø3.4 holes, M3 x 10 with washers", "same",
        f"his seat and his 15 deg tilt; base {back:.0f} behind row 27's (Spark 03:09Z: fully inside the cage, the least cage in its "
        "field: a short nose, every prop >= 5 deg under its base plane)",
        "the L2 cable leaves the base downward (local -x after the roll) into the 18 x 16 exit, then back along the head rods to the "
        "Pi's RJ45 (Ethernet) and the buck's 12 V, 450 mm (E)", group="head",
        screws=[dict(name=f"L2 M3 x 10 {k}", seat=b.tolist(), axis=(-a).tolist(), d_tool=9.0, length=60.0, stage=6,
                     tool="screwdriver from behind through the Ø9 counterbore") for k, b in enumerate(bolts)],
        bolts=[b.round(2).tolist() for b in bolts], base=l2b.tolist(), axis=a.round(4).tolist(), cable_dir=cx.round(4).tolist())
    add("L2 cable exit", obox(l2b + cx * 41.0 - a * 19.0, [cx, cy, a], [18.0, 16.0, 42.0]), 0.0, "his exit box (-50..-32, +-8, -40..2)",
        "kept clear in the head mount", "head_mount.py cable box", "", "same", "", "", group="head", parent="Unitree L2")

    # --- cameras: his bosses and inserts, at the Duet's three camera nodes, moved behind the L2's field if they reach into it
    cams = []
    for nm in ("camera left", "camera right", "camera rear"):
        o = [q for q in A["openings"] if q["part"] == nm][0]
        out = unit(o["axis"]); cg = np.asarray(rows[nm]["cg"], float)
        seats = np.array([s["seat"] for s in A["screws"] if s["name"].startswith(nm)])
        face = seats.mean(0)                                       # the board's face (the screws' seats lie on it)
        cams.append((nm, out, face))
    for nm, out, face in cams:
        o_, e1_, e2_ = frame_out(out)
        body = obox(face + o_ * 3.45, [o_, e1_, e2_], [17.1, 38.0, 38.0])   # back parts 3.5 + board 1.6 behind the face, lens 12 ahead (E)
        moved = 0.0
        for _ in range(60):
            if not in_field(samples(body, 4), l2b, l2a, NEG_DEG + 2.0).any():          # 2 deg past the field's edge (DEFAULT)
                break
            face = face - l2a * 1.0; moved += 1.0
            body = obox(face + o_ * 3.45, [o_, e1_, e2_], [17.1, 38.0, 38.0])
        ins = [face + 14.0 * (sx * e1_ + sy * e2_) for sx in (1, -1) for sy in (1, -1)]
        add(nm, body, 15.0, "P board 38 x 38, M2.5 holes on 28 x 28; lens block and back parts E",
            "his camera mount: 4 M2.5 heat-set inserts in Ø12 x 8 bosses (Ø3.2 x 6 blind holes, 2.0 floor), 9.5 to 1.5 behind the board's "
            "face, on the 28 x 28; 4 x M2.5 x 6 from the front through the board's corner holes",
            "head_mount.py camera plates: 4 x M2.5 heat-set inserts, Ø12 x 8 bosses, holes Ø3.2 x 6 blind, 2.0 floor",
            "4 Ø8.5 posts with Ø2.2 pilots, M2.5 x 6 self-tapping", "same" if moved == 0 else "changed",
            ("his bosses and inserts; the Duet's node and aim kept" if moved == 0 else f"his bosses and inserts; moved {moved:.0f} back along the "
             "L2's axis, out of its field"),
            "USB lead from the board's back, along the camera node's rods to the core, into the Pi's USB (450 to 600 mm, E)",
            group="camera", moved_mm=moved, out=o_.round(4).tolist(),
            screws=[dict(name=f"{nm} M2.5 x 6 {k}", seat=p.round(2).tolist(), axis=o_.tolist(), d_tool=5.0, length=60.0, stage=7,
                         tool="screwdriver from the front") for k, p in enumerate(ins)])

    # --- LED strips on the two front diagonals (Spark 4 Dec 02:51Z)
    F = json.load(open(FRAME)); nn = F["node_names"]; X = np.array(F["nodes"], float)
    strips = []
    for side_, (na, nb) in (("left", ("B0", "T1")), ("right", ("B6", "T6"))):
        pa, pb = X[nn.index(na)], X[nn.index(nb)]
        strips.append(led_strip(side_, na, nb, pa, pb, A, l2b, l2a, cams))
    for s in strips:
        add(f"LED strip {s['side']}", s["geo"], s["mass_g"], "E 8 wide x 100 per side, 12 V 2835, 60 LED/m (cut every 50)",
            f"taped along the {s['member']} rod (clear tape wraps every 25 mm, E), LEDs facing out of the cage",
            "none (his lights not drawn)", "2 usmile 12 V LED heads in a printed clip on the rod", "changed",
            "Spark 4 Dec 02:51Z: plain 12 V LED strips on the two front diagonals",
            f"lead down the rod to the core (about {s['lead_mm']:.0f} mm, 26 AWG pair, E) to the light switch", group="lights",
            strip=s)
    return A, rows, P, l2b, l2a, cams, strips


def prop_points(props, n=72):
    pts = []
    for pr in props:
        c = np.asarray(pr["centre"], float)
        for th in np.linspace(0, 2 * np.pi, n, endpoint=False):
            for rr in (0.35, 0.7, 1.0):
                for dz in (-pr["half_t_mm"], pr["half_t_mm"]):
                    pts.append(c + [rr * pr["r_mm"] * np.cos(th), rr * pr["r_mm"] * np.sin(th), dz])
    return np.array(pts)


def elevations(pts, base, axis):
    O = np.asarray(base) + OPT_H * np.asarray(axis); V = np.atleast_2d(pts) - O
    return np.degrees(np.arcsin(np.clip((V @ axis) / np.linalg.norm(V, axis=1), -1, 1)))


def l2_back(A, L2):
    """Spark 4 Dec 03:09Z: the L2 fully inside the cage, the fewest and thinnest members in its field. The nose that encloses it
    (l2_nose) gives the same share wherever it sits along x, so the L2 goes as far back toward the core as it can while every prop
    point stays >= 3 + 2 deg below its base plane and its body stays >= 2 outside the props' wash: a shorter, stiffer nose (DEFAULT;
    the alternative is row 27's base, the drone that much longer)"""
    t = math.radians(L2["tilt"]); a = np.array([math.cos(t), 0.0, -math.sin(t)])
    up = np.array([math.sin(t), 0.0, math.cos(t)]); pp = prop_points(A["props"])
    best = 0.0
    for back in np.arange(0.0, 100.1, 10.0):
        b = np.asarray(L2["base"], float) - np.array([back, 0.0, 0.0])
        body = samples(obox(b + a * L2["h"] / 2, [a, [0, 1.0, 0], up], [L2["h"], L2["side"], L2["side"]]), 5)
        if elevations(pp, b, a).max() <= -(NEG_DEG + 2.0) and wash_dist(body, A["props"]).min() >= WASH_MIN:
            best = float(back)
        else:
            break
    return best


NOSE_LAT = [(180.0, 65.0), (-180.0, 65.0), (-30.0, -90.0), (30.0, -90.0)]   # ring in the L2's base plane: top pair under the roof, bottom pair inside the wash gap (C)
NOSE_D = (130.0, 150.0)                                                      # apex ahead of the optical centre on the L2's axis (C)


def l2_nose(l2b, l2a, props, rod_r=1.5, node_r=8.0, d_ray=1.0):
    """the least cage that closes round the L2 (Spark 4 Dec 03:09Z). A closed shell round it has a node in its field (a triangle
    of nodes all behind its base plane cannot cover straight ahead), so: a 4-node ring just behind its base plane (3 deg band + the
    node's size + 2 deg out of the field), one apex node on its axis ahead, 4 x 3 mm rods apex to ring: the only cage in its field.
    Blocked share by ray casting over the whole field (negative mode), each rod a Ø3 cylinder, the apex a Ø16 node (E)"""
    a = np.asarray(l2a); up = np.array([-a[2], 0.0, a[0]]); yv = np.array([0.0, 1.0, 0.0]); O = l2b + OPT_H * a
    n_az = int(round(360.0 / d_ray)); s0 = math.sin(math.radians(-NEG_DEG)); n_el = int(round((1 - s0) / math.radians(d_ray)))
    s = s0 + (np.arange(n_el) + 0.5) * (1 - s0) / n_el; el = np.arcsin(s); az = np.radians((np.arange(n_az) + 0.5) * d_ray)
    E, Z = np.meshgrid(el, az, indexing="ij")
    Dr = (np.cos(E)[..., None] * (np.cos(Z)[..., None] * yv + np.sin(Z)[..., None] * up) + np.sin(E)[..., None] * a).reshape(-1, 3)
    out = []
    for D in NOSE_D:
        ring = []
        for yy, uu in NOSE_LAT:
            rho = math.hypot(yy, uu); e_ = -(NEG_DEG + math.degrees(math.asin(node_r / rho)) + 2.0)
            ring.append(O + yy * yv + uu * up + a * rho * math.tan(math.radians(e_)))
        apex = O + a * D
        hit = np.zeros(len(Dr), bool)
        for r_ in ring:
            best = np.full(len(Dr), 1e9)
            for tt in np.linspace(0, 1, 160):
                P = apex + tt * (r_ - apex) - O; sp = Dr @ P
                best = np.minimum(best, np.where(sp > 0, np.linalg.norm(Dr * sp[:, None] - P, axis=1), 1e9))
            hit |= best < rod_r
        P = apex - O; sp = Dr @ P; hit |= (sp > 0) & (np.linalg.norm(Dr * sp[:, None] - P, axis=1) < node_r)
        ring_out = elevations(np.array(ring), l2b, a).max()
        out.append(dict(apex=np.round(apex, 1).tolist(), apex_ahead_of_optical_centre_mm=D, ring=[np.round(r_, 1).tolist() for r_ in ring],
                        ring_highest_elev_deg=round(float(ring_out), 1), rods="4 x 3 mm, apex to ring", blocked_pct=round(100.0 * hit.mean(), 2),
                        ring_outside_wash_mm=round(float(wash_dist(np.array(ring), props).min()), 1),
                        ring_to_discs_mm=round(float(disc_dist(np.array(ring), props).min()), 1)))
    return dict(note=l2_nose.__doc__.split("(Spark")[0].strip() + ": the cage research sets the final rods; this is the estimate",
                cases=out, tags="C layout, E node size and ray model", row27_blocked_pct=7.24,
                bound_note="a 3-rod pyramid on a ring 200 wide round the axis with the apex 180 ahead reads 1.6 % (no room for it under the roof and clear of the wash: the bound)")


def in_field(pts, base, axis, neg=NEG_DEG):
    O = np.asarray(base) + OPT_H * np.asarray(axis)
    V = np.atleast_2d(pts) - O; n = np.linalg.norm(V, axis=1)
    return (V @ axis) > -math.sin(math.radians(neg)) * n


def in_cone(pts, apex, axis, half):
    V = np.atleast_2d(pts) - apex; n = np.linalg.norm(V, axis=1) + 1e-9
    return (V @ axis) / n > math.cos(math.radians(half))


def disc_dist(pts, props):
    """distance from each point to the nearest prop disc volume (r, +-half_t)"""
    best = np.full(len(pts), 1e9)
    for pr in props:
        c = np.asarray(pr["centre"], float); d = np.asarray(pts) - c
        rr = np.hypot(d[:, 0], d[:, 1]); dz = np.abs(d[:, 2])
        dr = np.maximum(rr - pr["r_mm"], 0.0); dzz = np.maximum(dz - pr["half_t_mm"], 0.0)
        best = np.minimum(best, np.hypot(dr, dzz))
    return best


def wash_dist(pts, props):
    """xy distance outside the nearest disc's footprint (negative: inside the slipstream column)"""
    best = np.full(len(pts), 1e9)
    for pr in props:
        c = np.asarray(pr["centre"], float); d = np.asarray(pts)[:, :2] - c[:2]
        best = np.minimum(best, np.hypot(d[:, 0], d[:, 1]) - pr["r_mm"])
    return best


def led_strip(side, na, nb, pa, pb, A, l2b, l2a, cams, L=100.0, W=8.0):
    """the 100 mm on the rod with the most room: out of the L2's field and every camera cone, >= 12 from the prop discs, highest first"""
    ax = unit(pb - pa); Lr = float(np.linalg.norm(pb - pa))
    ctr = np.array([0.0, 0.0, -50.0]); mid = (pa + pb) / 2
    outn = unit((mid - ctr) - ((mid - ctr) @ ax) * ax)                     # facing out of the cage, square to the rod
    best = None
    for s0 in np.arange(15.0, Lr - L - 15.0 + 0.1, 2.5):
        pts = pa + np.outer(np.linspace(s0, s0 + L, 21), ax)
        f = in_field(pts, l2b, l2a).any()
        cam = any(in_cone(pts, face, out, CAM_HALF).any() for _, out, face in cams)
        dd = float(disc_dist(pts, A["props"]).min())
        ok = (not f) and (not cam) and dd >= BAND_MIN
        score = (ok, dd >= BAND_MIN, float(pts[:, 2].mean()))
        if best is None or score > best[0]:
            best = (score, s0, pts, dd, f, cam)
    (_, s0, pts, dd, f, cam) = best
    c = pts.mean(0)
    geo = obox(c + outn * 2.5, [ax, np.cross(outn, ax), outn], [L, W, 2.0])
    lead = float(np.linalg.norm(c - np.array([-45.0, -17.0, -50.0])) * 1.25 + 60.0)
    mass = 1.2 + lead * 0.004 + 0.5                                         # strip 12 g/m, 26 AWG pair 4 g/m, tape (E)
    return dict(side=side, member=f"{na}-{nb}", from_node=na, s_from_mm=round(float(s0), 1), s_to_mm=round(float(s0 + L), 1),
                rod_len_mm=round(Lr, 1), ends=[pts[0].round(1).tolist(), pts[-1].round(1).tolist()], facing=outn.round(3).tolist(),
                disc_clear_mm=round(dd, 1), in_l2_field=bool(f), in_camera_view=bool(cam), geo=geo, lead_mm=round(lead), mass_g=round(mass, 1),
                length_mm=L, width_mm=W)


# ---------------------------------------------------------------- checks
def sep_gap(a, b):
    """separating-axis gap between two oriented boxes (>0 apart, <=0 overlapping)"""
    ca, Ra, ha = np.asarray(a["c"]), np.asarray(a["R"]), np.asarray(a["h"])
    cb, Rb, hb = np.asarray(b["c"]), np.asarray(b["R"]), np.asarray(b["h"])
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            v = np.cross(Ra[:, i], Rb[:, j])
            if np.linalg.norm(v) > 1e-6:
                axes.append(v / np.linalg.norm(v))
    g = -1e9
    for u in axes:
        ra = float(np.sum(ha * np.abs(Ra.T @ u))); rb = float(np.sum(hb * np.abs(Rb.T @ u)))
        g = max(g, abs(float((cb - ca) @ u)) - ra - rb)
    return g


def seg_box_dist(p, q, b, r):
    """does a cylinder p->q of radius r touch box b: min distance from sampled points on the segment to the box, minus r"""
    c, R, h = np.asarray(b["c"]), np.asarray(b["R"]), np.asarray(b["h"])
    pts = np.asarray(p) + np.outer(np.linspace(0, 1, 60), np.asarray(q) - np.asarray(p))
    loc = (pts - c) @ R
    d = np.maximum(np.abs(loc) - h, 0.0)
    return float(np.linalg.norm(d, axis=1).min()) - r


def seg_seg(p1, q1, p2, q2):
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
    t = np.clip((b * s + f) / e, 0, 1)
    s = np.clip((b * t - c) / a, 0, 1)
    return float(np.linalg.norm(p1 + d1 * s - (p2 + d2 * t)))


def checks(A, P, l2b, l2a):
    props = A["props"]
    F = json.load(open(FRAME)); nn = F["node_names"]; X = np.array(F["nodes"], float)
    rods = [(m["name"], X[m["i"]], X[m["j"]], 3.0 if m["section"].startswith("tube") else 1.5) for m in F["members"]]
    solid = [p for p in P if not p.get("outline_only")]
    pairs = []
    for i in range(len(solid)):
        for j in range(i + 1, len(solid)):
            a, b = solid[i], solid[j]
            if a.get("parent") == b["name"] or b.get("parent") == a["name"] or a.get("parent") and a.get("parent") == b.get("parent"):
                continue
            if {a["name"], b["name"]} & {"flow clip"} and {a["name"], b["name"]} & {"flow boss +", "flow boss -", "flow MTF-02P"}:
                continue
            if {a["name"], b["name"]} <= {"Unitree L2", "L2 cable exit"}:
                continue
            g = sep_gap(a["geo"], b["geo"])
            if g < 15.0:
                pairs.append(dict(a=a["name"], b=b["name"], gap_mm=round(g, 1), ok=bool(g >= GAP_MIN - 1e-6)))
    pairs.sort(key=lambda d: d["gap_mm"])
    wash, field = [], []
    for p in P:
        pts = samples(p["geo"], 5)
        if p["group"] in ("core", "core structure", "head") and not p.get("outline_only"):
            wash.append(dict(part=p["name"], outside_disc_mm=round(float(wash_dist(pts, props).min()), 1),
                             ok=bool(wash_dist(pts, props).min() >= WASH_MIN)))
        if p["name"] in ("Unitree L2", "L2 cable exit"):
            continue
        n = int(in_field(pts, l2b, l2a).sum())
        if n or p["group"] in ("camera", "lights", "head"):
            O = l2b + OPT_H * l2a; V = pts - O
            el = np.degrees(np.arcsin(np.clip((V @ l2a) / np.linalg.norm(V, axis=1), -1, 1)))
            field.append(dict(part=p["name"], points_in_field=n, highest_elev_deg=round(float(el.max()), 1), field_edge_deg=-NEG_DEG,
                              margin_deg=round(float(-NEG_DEG - el.max()), 1), ok=n == 0))
    # driver paths, stage by stage: clear of every part already in at that stage (and of the row 27 rods: the rod step's requirement)
    stage_of = {"Pi 5 board": 3, "Pi Active Cooler": 3, "Pi ports (USB-A / RJ45)": 3, "buck 12 V": 4, "UBEC 5 V": 4, "ESC cap": 4,
                "RX XR2": 4, "light switch": 4, "flow MTF-02P": 2, "flow clip": 2, "power board keep-out": 5, "FC MicoAir743-Lite": 5,
                "Unitree L2": 6, "L2 cable exit": 6, "camera left": 7, "camera right": 7, "camera rear": 7}
    tools = []
    for p in P:
        for s in p["screws"]:
            st = s["stage"]
            if s.get("length", 0) <= 0:                   # the studs: an L-key from the side under the shelf
                seat = np.asarray(s["seat"]) - np.array([0, 0, 1.5])
                q = seat + np.asarray(s["side"]) * 40.0
                hits = [o["name"] for o in P if o is not p and stage_of.get(o["name"], 0) and stage_of[o["name"]] < st
                        and seg_box_dist(seat, q, o["geo"], 2.0) < 0]
                tools.append(dict(screw=s["name"], part=p["name"], stage=st, tool=s["tool"], blocked_by=hits, rods=[], ok=not hits))
                continue
            seat = np.asarray(s["seat"], float); ax = unit(s["axis"]); q = seat + ax * s["length"]
            hits = []
            for o in P:
                if o is p or o.get("parent") == p["name"] or p.get("parent") == o["name"] or o.get("outline_only"):
                    continue
                if stage_of.get(o["name"], 0) and stage_of[o["name"]] < st and seg_box_dist(seat + ax * 0.5, q, o["geo"], s["d_tool"] / 2) < 0:
                    hits.append(o["name"])
            rh = [nm for nm, a_, b_, r in rods if seg_seg(seat + ax * 0.5, q, a_, b_) < s["d_tool"] / 2 + r]
            tools.append(dict(screw=s["name"], part=p["name"], stage=st, tool=s["tool"], blocked_by=hits, row27_rods_in_path=rh,
                              ok=not hits))
    pe = elevations(prop_points(props), l2b, l2a)
    props_field = dict(highest_prop_elev_deg=round(float(pe.max()), 1), ok=bool(pe.max() <= -NEG_DEG))
    return dict(pairs=pairs, wash=wash, field=field, tools=tools, props_vs_l2_field=props_field)


# ---------------------------------------------------------------- mass and CG against row 27
ROW27_GONE = {"LED clip left": 2.69, "LED clip right": 2.69, "LED left 1": 4.0, "LED left 2": 4.0, "LED right 1": 4.0, "LED right 2": 4.0,
              "LED leads (E)": 6.0, "Pi 5 standoffs": 3.6}
MOVED = {"Pi 5 + Active Cooler": ["Pi 5 board", "Pi Active Cooler"], "FC stack (MicoAir743-Lite on 55A 4-in-1)": ["power board keep-out", "FC MicoAir743-Lite"],
         "ESC cap": ["ESC cap"], "UBEC 5 V": ["UBEC 5 V"], "buck 12 V": ["buck 12 V"], "RX XR2": ["RX XR2"], "light switch": ["light switch"],
         "flow MTF-02P": ["flow MTF-02P"], "flow cup": ["flow clip"]}


def mass_cg(A, rows, P, l2a):
    M0 = float(A["mass_total_g"]); cg0 = np.asarray(A["cg"], float); mom = cg0 * M0; M = M0
    lines = []
    for nm, g in ROW27_GONE.items():
        if nm in rows:
            m = float(rows[nm]["mass_g"]); c = np.asarray(rows[nm]["cg"], float)
            note = None
            if "right" in nm and c[1] > 0:                    # row 27's record of the right clip carries the left one's cg (its mesh is right)
                c = c * [1, -1, 1]; note = "row 27's cg record for this part was the left one's; mirrored here"
            mom -= m * c; M -= m; lines.append(dict(item=nm, change_g=-m, tag="M" if "clip" in nm else "E", **({"note": note} if note else {})))
    for old, news in MOVED.items():
        r = rows.get(old)
        if not r:
            continue
        m = float(r["mass_g"]); c = np.asarray(r["cg"], float)
        mn = [q for q in P if q["name"] in news]
        mt = sum(q["mass_g"] for q in mn) or m
        cn = sum(np.asarray(q["geo"]["c"]) * q["mass_g"] for q in mn) / (sum(q["mass_g"] for q in mn) or 1.0)
        if sum(q["mass_g"] for q in mn) == 0:
            cn = np.asarray(mn[0]["geo"]["c"])
        mom += mt * cn - m * c; M += mt - m
        lines.append(dict(item=old, change_g=round(mt - m, 1), moved_from=np.round(c, 1).tolist(), to=np.round(cn, 1).tolist(), tag="C"))
    for q in P:
        if q["group"] == "lights":
            mom += q["mass_g"] * np.asarray(q["geo"]["c"]); M += q["mass_g"]
            lines.append(dict(item=q["name"], change_g=q["mass_g"], tag="E"))
    back = float(np.asarray(A["design_params"]["L2"]["base"])[0] - P[[q["name"] for q in P].index("Unitree L2")]["base"][0])
    for nm in ("Unitree L2", "head mount", "fasteners head (E)"):  # the head moves back with the L2
        if nm in rows and back:
            mom += float(rows[nm]["mass_g"]) * np.array([-back, 0.0, 0.0])
            lines.append(dict(item=nm, change_g=0.0, moved_back_mm=back, tag="C"))
    for q in P:                                                    # cameras moved back along the L2's axis (if any)
        if q["group"] == "camera" and q.get("moved_mm"):
            mom += q["mass_g"] * (-q["moved_mm"]) * np.asarray(l2a)
            lines.append(dict(item=q["name"], change_g=0.0, moved_back_mm=q["moved_mm"], tag="C"))
    cg = mom / M
    return dict(row27_total_g=M0, total_g=round(M, 1), change_g=round(M - M0, 1), row27_cg=cg0.round(2).tolist(), cg=cg.round(2).tolist(),
                cg_shift_xy_mm=round(float(np.hypot(*(cg - cg0)[:2])), 2), items=lines,
                note="the pack carrier's XP re-balances the CG in the geometry step (row 27's rule: CG on the thrust axis within 3)")


# ---------------------------------------------------------------- picture
COL = {"core": "#3a86ff", "core structure": "#adb5bd", "head": "#111111", "camera": "#2a9d8f", "lights": "#f4a261"}


def draw(A, P, l2b, l2a, strips, res, nose=None):
    """top, side and front: the whole Overseer (row 1) and the core close up (row 2); PIL (no matplotlib on the boxes)"""
    from PIL import Image, ImageDraw, ImageFont
    from scipy.spatial import ConvexHull
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 15)
        fsmall = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
        fbig = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 19)
    except Exception:
        font = fsmall = fbig = ImageFont.load_default()
    F = json.load(open(FRAME)); X = np.array(F["nodes"], float)
    W, H = 2700, 1560
    img = Image.new("RGBA", (W, H), (255, 255, 255, 255))
    gx, gy, gz = np.arange(-330, 400, 4.0), np.arange(-310, 311, 4.0), np.arange(-150, 70, 4.0)
    G = np.stack(np.meshgrid(gx, gy, gz, indexing="ij"), -1).reshape(-1, 3)
    inf = in_field(G, l2b, l2a).reshape(len(gx), len(gy), len(gz))
    proj = {(0, 1): (inf.any(2), gx, gy), (0, 2): (inf.any(1), gx, gz), (1, 2): (inf.any(0), gy, gz)}
    views = [("top (x forward to the right, +y up the page)", 0, 1), ("side (x forward to the right, z up)", 0, 2),
             ("front (looking aft from ahead: the drone's left, +y, on the right)", 1, 2)]
    whole = {0: (-330, 470), 1: (-310, 310), 2: (-150, 70)}
    core = {0: (-72, 82), 1: (-40, 40), 2: (-100, -20)}
    rows = [(60, 760, whole, False), (840, 1500, core, True)]
    cols = [(10, 900), (900, 1800), (1800, 2690)]
    label_w = 210
    for (y0, y1, lim, zoom) in rows:
        for (x0, x1), (title, i, j) in zip(cols, views):
            (u0, u1), (v0, v1) = lim[i], lim[j]
            if i == 1:                                    # front view: y left = image left means -y to the right... keep y increasing left
                pass
            pw, ph = (x1 - x0 - label_w - 20), (y1 - y0 - 40)
            sc = min(pw / (u1 - u0), ph / (v1 - v0))
            ox, oy = int(x0 + 10), int(y0 + 30 + (ph - sc * (v1 - v0)) / 2)
            ov = Image.new("RGBA", (int(sc * (u1 - u0)) + 1, int(sc * (v1 - v0)) + 1), (255, 255, 255, 0)); d = ImageDraw.Draw(ov)
            flip = False                                # y left: in the front view (looking aft) +y is on the viewer's right... show y left as in the top view's frame: +y to the left
            def T(u, v):
                uu = (u1 - u) if flip else (u - u0)
                return (sc * uu, sc * (v1 - v))
            # field
            occ, gu, gv = proj[(i, j)]
            xs = np.arange(int(sc * (u1 - u0))); ys = np.arange(int(sc * (v1 - v0)))
            uu = (u1 - xs / sc) if flip else (u0 + xs / sc); vv = v1 - ys / sc
            iu = np.clip(np.searchsorted(gu, uu) - 1, 0, len(gu) - 1); iv = np.clip(np.searchsorted(gv, vv) - 1, 0, len(gv) - 1)
            m = occ[iu[None, :], iv[:, None]]
            fld = np.zeros((len(ys), len(xs), 4), np.uint8); fld[m] = (255, 183, 77, 110)
            if not zoom and (i, j) != (1, 2):               # the front view looks along the field: it would fill the panel
                ov.alpha_composite(Image.fromarray(fld, "RGBA"), (0, 0))
            # rods
            for mbr in ([] if zoom else F["members"]):
                a_, b_ = X[mbr["i"]], X[mbr["j"]]
                d.line([T(a_[i], a_[j]), T(b_[i], b_[j])], fill=(170, 170, 170, 200), width=2 if mbr["section"].startswith("tube") else 1)
            # props
            for pr in A["props"]:
                c = pr["centre"]; r = pr["r_mm"]
                if (i, j) == (0, 1):
                    pts = [T(c[0] + r * math.cos(t_), c[1] + r * math.sin(t_)) for t_ in np.linspace(0, 2 * np.pi, 90)]
                    d.line(pts, fill=(72, 149, 239, 220), width=2)
                else:
                    d.line([T(c[i] - r, c[j]), T(c[i] + r, c[j])], fill=(72, 149, 239, 200), width=4)
            # nose (whole views)
            if nose and not zoom:
                nc = nose["cases"][0]; ap = np.asarray(nc["apex"]); rg = [np.asarray(q) for q in nc["ring"]]
                def dash(p, q, col, w=2):
                    for t0 in np.arange(0, 1, 0.08):
                        a2, b2 = p + (q - p) * t0, p + (q - p) * min(t0 + 0.05, 1)
                        d.line([T(a2[i], a2[j]), T(b2[i], b2[j])], fill=col, width=w)
                for q in rg:
                    dash(ap, q, (208, 0, 0, 255), 3)
                for k_ in range(len(rg)):
                    dash(rg[k_], rg[(k_ + 1) % len(rg)], (208, 0, 0, 150), 1)
                cx_, cy_ = T(ap[i], ap[j]); d.ellipse([cx_ - 5, cy_ - 5, cx_ + 5, cy_ + 5], fill=(208, 0, 0, 255))
            labels = []
            order = sorted(P, key=lambda p: float(p["geo"]["c"][3 - i - j] if False else 0))
            for p in order:
                if zoom and p["group"] not in ("core", "core structure"):
                    continue
                if not zoom and p["group"] in ("core structure",):
                    continue
                C = corners(p["geo"])[:, [i, j]]
                try:
                    hull = C[ConvexHull(C).vertices]
                except Exception:
                    continue
                poly = [T(u, v) for u, v in hull]
                cen = tuple(np.mean(poly, 0) + [ox, oy])
                col = {"core": (58, 134, 255), "head": (30, 30, 30), "camera": (42, 157, 143), "lights": (244, 162, 97),
                       "core structure": (150, 150, 150)}.get(p["group"], (90, 90, 90))
                if p.get("outline_only"):
                    d.line(poly + [poly[0]], fill=(110, 110, 110, 255), width=1)
                    continue
                alpha = 70 if p["name"] == "power board keep-out" else 150
                d.polygon(poly, fill=col + (alpha,), outline=(0, 0, 0, 255))
                if p["name"] == "power board keep-out":
                    xs_ = [q[0] for q in poly]; ys_ = [q[1] for q in poly]
                    for k_ in range(int(min(xs_)), int(max(xs_)), 9):
                        d.line([(k_, max(ys_)), (min(k_ + (max(ys_) - min(ys_)), max(xs_)), max(ys_) - min(min(k_ + (max(ys_) - min(ys_)), max(xs_)) - k_, max(ys_) - min(ys_)))],
                               fill=(58, 134, 255, 160), width=1)
                if not zoom and p["group"] == "core":
                    continue
                labels.append((p["name"], cen))
            if not zoom:
                cc = [corners(p["geo"])[:, [i, j]] for p in P if p["group"] == "core"]
                cc = np.vstack(cc); labels.append(("core electronics (row 2)", tuple(np.mean([T(u, v) for u, v in cc], 0) + [ox, oy])))
            if zoom:
                for p in P:
                    for s_ in p["screws"]:
                        if p["group"] == "core":
                            q = T(s_["seat"][i], s_["seat"][j]); d.ellipse([q[0] - 3, q[1] - 3, q[0] + 3, q[1] + 3], fill=(208, 0, 0, 255))
            img.alpha_composite(ov, (ox, oy)); dd = ImageDraw.Draw(img)
            dd.rectangle([ox, oy, ox + sc * (u1 - u0), oy + sc * (v1 - v0)], outline=(120, 120, 120, 255))
            if (i, j) == (1, 2) and not zoom:
                dd.text((ox + 6, oy + 4), "(the L2's field looks forward: it fills this view)", fill=(150, 90, 0, 255), font=fsmall)
            # labels: a column right of the panel, sorted by height, leaders to each part
            lx = ox + sc * (u1 - u0) + 14
            labels.sort(key=lambda t_: t_[1][1])
            n = len(labels); top_, bot_ = oy, oy + sc * (v1 - v0)
            gap = max(17, (bot_ - top_) / max(n, 1))
            if n * 17 > (bot_ - top_):
                top_ = y0 + 30; gap = (y1 - y0 - 40) / max(n, 1)
            for k_, (nm, (px, py)) in enumerate(labels):
                ty = top_ + gap * (k_ + 0.5) if n * gap > (bot_ - top_) * 0.9 else max(top_, min(bot_ - 10, py))
                ty = top_ + gap * (k_ + 0.5)
                short = (nm.replace("power board keep-out", "power board 60x60x10 (E)").replace(" (USB-A / RJ45)", "")
                         .replace("FC MicoAir743-Lite", "FC (on the power board)").replace("Pi Active Cooler", "Pi cooler"))
                dd.line([(px, py), (lx - 4, ty)], fill=(60, 60, 60, 255), width=1)
                dd.text((lx, ty - 8), short, fill=(0, 0, 0, 255), font=fsmall)
            dd.text((x0 + 10, y0 + 4), ("core close-up, " if zoom else "whole Overseer, ") + title, fill=(0, 0, 0, 255), font=font)
            # scale bar
            sb = 20 if zoom else 100
            bx, by = ox + 8, oy + sc * (v1 - v0) - 12
            dd.line([(bx, by), (bx + sc * sb, by)], fill=(0, 0, 0, 255), width=3); dd.text((bx + sc * sb + 6, by - 9), f"{sb} mm", fill=(0, 0, 0, 255), font=fsmall)
    dd = ImageDraw.Draw(img)
    nc = nose["cases"][0] if nose else None
    dd.text((14, 12), "Overseer electronics layout: Spark's mounts arranged the Duet way (positions C, sizes spec / P / E)", fill=(0, 0, 0, 255), font=fbig)
    dd.text((14, 36), "orange: the L2's whole field (360 x 96, negative mode)   red dashes: the least nose round the L2 (4 x 3 mm rods to one apex"
            + (f", about {nc['blocked_pct']} % of its field" if nc else "") + ")   blue: prop discs   grey: row 27 rods   hatched: power board keep-out   red dots: screws",
            fill=(60, 60, 60, 255), font=fsmall)
    dd.text((14, 812), "core close-up: floor (Pi on his Ø7 posts, buck bay ahead, flow clip under the front), shelf (FC stack on 4 insert bosses, M3 x 20 from above, UBEC bay "
            "ahead, cap, RX and switch behind)", fill=(60, 60, 60, 255), font=fsmall)
    img.convert("RGB").save(OUT_PNG)

def main():
    A, rows, P, l2b, l2a, cams, strips = layout()
    res = checks(A, P, l2b, l2a)
    mc = mass_cg(A, rows, P, l2a)
    nose = l2_nose(l2b, l2a, A["props"])
    draw(A, P, l2b, l2a, strips, res, nose)
    parts = []
    for p in P:
        q = {k: v for k, v in p.items() if k not in ("geo",)}
        C = corners(p["geo"])
        q["envelope_lo"] = C.min(0).round(1).tolist(); q["envelope_hi"] = C.max(0).round(1).tolist()
        q["centre"] = np.round(p["geo"]["c"], 1).tolist()
        parts.append(q)
    bad = [d for d in res["pairs"] if not d["ok"]] + [d for d in res["wash"] if not d["ok"]] + [d for d in res["field"] if not d["ok"]] \
        + [d for d in res["tools"] if not d["ok"]]
    out = dict(
        title="Overseer electronics layout (before the geometry)", built_by="python3 -m duet.overseer.elec_layout",
        spark=["4 Dec 6:42 PM: lay out the electronics first, fit coupons, the geometry after",
               "4 Dec 01:02Z: power board not on hand, the same mounting, bigger round the edges, the FC on it with standoffs",
               "4 Dec 01:05Z: all the electronics like his current version, the lidar too", "4 Dec 02:51Z: LED strips for the lights"],
        tags=dict(spec="maker datasheet", P="measured", E="estimated", C="this layout", M="row 27 mesh"),
        sources=SPK, levels=dict(floor_bottom=FLOOR_Z0, floor_t=FLOOR_T, pi_board_underside=Z_PI, shelf=[SHELF_Z0, SHELF_TOP],
                                 power_board=[Z_PB, Z_PB + PB[2]], fc=[Z_FC, Z_FC + FC[2]], tag="C (floor bottom M, row 27)"),
        stack=dict(pattern_mm=STACK_P, bosses=f"4 x Ø{STACK_BOSS:g} x {STANDOFF:g} on the shelf top, Ruthex M3 x {STACK_INSERT[1]:g} from above "
                   f"(Ø{STACK_INSERT[0]:g} through)", screws=f"4 x {STACK_SCREW} ISO 4762 down from above", spacer_mm=SPACER, grommet_mm=GROM,
                   screw_clamp_mm=round(1.6 + SPACER + GROM + 1.6 + GROM, 1),
                   screw_in_insert_mm=round(float(STACK_SCREW.split(' x ')[1]) - (1.6 + SPACER + GROM + 1.6 + GROM), 1), sens_board_rot_yaw_deg=0,
                   tag="E (the spacer is set by the power board's height: measure)"),
        power_switching="12 V buck -> light switch (manual, on the shelf, lever aft) -> both strips (DEFAULT; alternative: an FC switched "
                        "output (PINIO / relay pad), if the MicoAir743-Lite has one, so the radio switches them)",
        l2=dict(base=np.round(l2b, 2).tolist(), axis=np.round(l2a, 4).tolist(), back_from_row27_mm=float(np.asarray(json.load(open(ASM))["design_params"]["L2"]["base"])[0] - l2b[0]),
                optical_centre=np.round(l2b + OPT_H * l2a, 2).tolist(), tilt_deg=15.0, roll_deg=180.0,
                spark="4 Dec 03:09Z: fully inside the cage, the cage in its view as minimal as it can be (some accepted)", nose=nose, tag="C"),
        parts=parts, checks=res, mass=mc, all_ok=not bad, failures=bad,
        open_questions=[
            "ESC placement: the power board in the old 4-in-1's place (a 4-in-1 ESC on it, or a PDB with 4 single ESCs on the arms)?",
            "power board: model, outline and height (60 x 60 x 10 held, E); the FC spacer (10, E) follows its height",
            "rear camera: the Duet has 3 (left, right, rear), his has 2 beside the L2",
            "pack: the Duet's two straps (Spark 3 Dec) with the 5200 (475 g) vs his latch slot and his 4S 6000 (148 x 48 x 45, 590 to 650 g)",
            "side cameras' aim: the Duet's 60 deg yaw out vs his 45",
            "FC to Pi: USB (5 USB users with the 3 cameras and the boot stick on 4 ports) or a UART on the GPIO"])
    os.makedirs(os.path.dirname(OUT_JSON), exist_ok=True)
    json.dump(out, open(OUT_JSON, "w"), indent=1)
    print("all ok", out["all_ok"], "failures", len(bad))
    for d in bad:
        print("  FAIL", d)
    print("closest pairs", [(d["a"], d["b"], d["gap_mm"]) for d in res["pairs"][:8]])
    print("wash", [(d["part"], d["outside_disc_mm"]) for d in sorted(res["wash"], key=lambda d: d["outside_disc_mm"])[:5]])
    print("field", [(d["part"], d["points_in_field"], d["margin_deg"]) for d in res["field"]])
    print("strips", [(s["side"], s["s_from_mm"], s["s_to_mm"], s["disc_clear_mm"], s["in_l2_field"], s["in_camera_view"], s["mass_g"]) for s in strips])
    print("rods in tool paths", [(t["screw"], t.get("row27_rods_in_path")) for t in res["tools"] if t.get("row27_rods_in_path")])
    print("L2 base", np.round(l2b, 2).tolist(), "nose", [(c["apex_ahead_of_optical_centre_mm"], c["blocked_pct"], c["apex"], c["ring_highest_elev_deg"], c["ring_to_discs_mm"]) for c in nose["cases"]])
    print("props vs field", res["props_vs_l2_field"])
    print("mass", mc["total_g"], mc["change_g"], "cg", mc["cg"], "shift", mc["cg_shift_xy_mm"])


if __name__ == "__main__":
    main()
