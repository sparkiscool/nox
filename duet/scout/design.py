"""Scout Duet: the Scout rebuilt as ONE carbon space frame with a floating battery (Duet = two bodies in concert).

Parts on hand only (dimensions.md A, H; parts-list): EMAX ECO II 2004 x4, Gemfan 5125 x4, 4S 1500 (70 x 33 x 32, 165 g + lead),
MicoAir743 AIO, Radxa Zero 3W, 5 V UBEC, XR2, MTF-02P, Arducam 12MP USB (45 g) on an SG90, Clearhill COB strips, 3.0 carbon
rod, 6 x 4 carbon tube, PCTG and TPU 95A on the A1 mini.

The idea, three parts:
  1. Truss arms. Each motor pod is a printed node held by three 3 mm rods in three directions (two up to the core, one down to
     the keel), so the pod is a node of a truss, not the end of a cantilever: no bending at a root, nothing for a motor to snap
     off with (Overseer arm, 9 Nov), and the arm's first mode is far over blade-pass.
  2. One frame. The cage is triangulated straight into the core and the keel: the roof hangs on four ties to the core through
     the free cross between the props, the floor's four keel nodes are the feet and the basket round the pack. Split nodes (M on
     three long ring edges, Q0 on the nose line, F under the front pods) keep every cage cell under v5's largest opening. Every node has
     concurrent socket axes (moment-free) and is sized to the most its members can push (capacity design, borrowed from
     earthquake engineering: strong node, weak member; a 3 mm rod's force in compression is capped by its own Euler load).
  3. Floating pack. The heaviest single mass (the pack, ~30 % of the drone) sits in a cone seat under the core, pulled up into
     it by two TPU 95A bands with a preload of PRELOAD_G x its weight: rigid in flight (flight and landing loads are under the
     preload), in a crash it leaves the seat and strokes up to STROKE mm on the bands, so the core and the cage never feel the
     pack's full crash load; the cone puts it back.
Prop plane z 0 (the swept band +-4), x nose, y left. Every cage rod's surface stays CLR mm from every swept band.
Run: python3 -m duet.scout.design  (from /home/user/nox) -> duet/scout/scout_duet.assembly.json, .frame.json, meshes/
"""
import os, sys, json
import numpy as np
from scipy.spatial import Delaunay, ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.lib import geom as G                                   # noqa: E402
import manifold3d as mf                                           # noqa: E402
from duet.lib.design import Design, SECTIONS, PCTG_RHO, TPU_RHO   # noqa: E402
from duet.lib import domes as DD                                   # noqa: E402
from duet.lib import dome_model as DM                               # noqa: E402
from duet.scout import domes_geo as DG2                             # noqa: E402  (the dome solids, Scout-local)
SECTIONS.setdefault("rod3x", dict(SECTIONS["rod3"], depth=12.0))   # Scout-local: a 3 mm rod in a 12 mm (4 d) socket, for lightly loaded cage rods
# socket depths for this build (Scout process only), from the system model (2 Dec): at the 35 g design crash the worst socket
# mouth pressure is 9.6 MPa (rule 24 in research/materials_and_joints.md: <= 20 MPa) and the worst pull-out 25 % of capacity,
# so every socket drops to 3 d, the bond's shear-lag floor (the 6 x 4 tube to 18 mm, the K-to-core rods keep 10 mm and the short
# roof ties 10 mm, the most loaded of each). 864 to 826 g, every crash number up. DUET_DEPTHS="rod3x=9,tube64=18" for a variant
DEPTHS = dict(rod3x=9.0, rod3=10.0, rod3s=10.0, tube64=18.0)
for _kv in filter(None, os.environ.get("DUET_DEPTHS", "").split(",")):
    _k, _v = _kv.split("="); DEPTHS[_k.strip()] = float(_v)
for _k, _v in DEPTHS.items():
    SECTIONS[_k]["depth"] = _v

P = dict(
    A=72.0,             # motor offset on x and y (wheelbase 203.6; prop tips 14.6 apart)
    R=64.7, HALF_T=4.0, # Gemfan 5125 swept radius, band half-thickness (dimensions.md A)
    CLR=12.0,           # rod surface to swept band (the repo's 12 mm rule)
    MOTOR_H=19.2, MOTOR_R=12.3, PAD_T=6.0, PAD_R=13.5,
    PROP_Z=22.0,        # prop plane: above the core (the core's top and every board >= 12 from the swept bands, the repo's rule)
    FLAT=150.5, DIAG=180.0, ZT=43.0, ZB=-18.0,   # cage octagon flats, corner line, top and bottom ring heights (top: 12 + rod over
                                                  # the swept bands)
    ARM_SECTION="rod3", TIE_SECTION="rod3s",   # arm rods (pods) and roof ties: 3 mm rod unless the modes need tube
    STRUCT_SECTION=None,   # v2: every structure rod (ties, arms, head rods) in this section (None: the old per-member names)
    CARBON=dict(cage=dict(od=3.0, id=0.0), struct=dict(od=3.0, id=0.0)),   # carbon per class (carbon_sections): one line per swap
    SOCKET_WALL=2.4,       # printed wall round every carbon socket bore
    POD_OUT=False, V2_ARMS=(),
    SPOKES=False,       # floor spokes: the rear and side bottom-centre nodes straight in to the core (a hit there goes in as push)      # a fourth arm rod from each pod out to its bottom-ring corner (ties the pod into the cage)
    R_RISE=0.0,         # roof diamond nodes raised above the top ring (a shallow pyramid roof: out-of-plane stiffness)
    R_RISE_REAR=6.0,    # the rear diamond node raised on its own: a longer, steeper rear tie (bends less in a nose hit) whose
                        # socket collar stays clear of the rear props' bands; still under the T domes' crowns
    ROOF_Q=((90.0, 0.0),),         # roof split node on the nose line (Q0, between R0 and the front edge; no rod in the camera's view)
    RING_M=(1, 3, 5),   # the left, rear and right long ring edges (T_k to T_k+1) split by a node M_k, tied down to B_k: no roof
                        # cell over 73.5 (v5's largest opening) and no ball from above to the props
    FLOOR_F=((72.0, 72.0, -45.0),),   # floor split node under each front pod (left, mirrored): splits the long front floor cells;
                                      # on the motor's axis, in the bell's own shadow (no slipstream on the node)
    CAGE_SECTION="rod3x",  # cage rods in 12 mm (4 d) sockets: pull-out and socket moment keep wide margins, 19 g off the nodes
    RD=42.0, RD_REAR=50.0,  # roof diamond nodes on the axes: each tie crosses the prop plane inside the free cross (>= 12 + rod)
    TIE_Z=8.0, TIE_X_REAR=-23.0,   # roof ties land on bosses on the core's deck (the rear one just behind the FC)
    TIE_Z_REAR=7.0,     # the rear tie's boss on the deck's cross bar, 0.3 over the Radxa (a longer tie)
    TIE_Z_AX=2.0,       # the front tie lands in the deck's front frame bar (a longer tie: a corner hit's racking bends it less);
                        # the rear R2 sits further aft for the same (its boss stays on the deck, over the Radxa)
    CS_Z=-9.0,          # side arm sockets: on the rails, under the Radxa
    CORE=dict(x1=30.0, y=18.0, z0=-16.0, z1=5.0), # printed core (36 wide: the Radxa's 30 + its ports); x0 follows the pack
    KEEL=dict(y=27.0, z=-64.0, gap=9.0),          # keel / feet nodes round the pack (front and rear gap to the pack's ends)
    B7_Z=-34.0,         # the nose's bottom node: under the camera head, so its two floor rods pass below the head (fit)
    CB_REAR=dict(dx=4.0, y=28.0, z=-6.0),                # the rear keel ties land on lugs outboard of the core, above the pack's slings

    PACK=dict(x=-36.0, L=70.0, W=33.0, H=32.0, m=175.0, ztop=-23.0),   # x is solved for balance in main()
    PRELOAD_G=12.0, STROKE=7.0, K_AFTER=6.0,      # floating seat (E): rigid below 12 g, then 6 N/mm for 7 mm, then the stop
    CAM=dict(x1=145.0, L=19.5, W=36.0, H=36.0, zc=-8.0),   # Arducam case (v5's numbers): its nose 5.5 mm behind the cage's front face (the nose node's sockets)
    HEAD=dict(xr=98.0, zb=-16.0, zl=-28.0, yl=12.0, tilt_x=117.5),  # head frame rear face, boom and truss-rod sockets, tilt axis
    BOOM_Z0=-12.0,                                # the boom's core end (inside the core, under the deck)
    # crush domes on every hull node (the domes study, 2 Dec, noxen/duet/domes): TPU 95A spheres centred on the node (a hit's
    # force passes through the node centre: no moment), filled with gyroid, printed crown up on a 2 mm foot ring over a 45 deg
    # cone boss. R, infill and walls per ring; the half-angle is the node's own (collars, 0.5 mm air) up to th_max; laws and
    # masses from its crush model (E: the drop test sets the infill). A dome in the camera's field drops in R until clear (B7).
    DOMES=dict(T=dict(R=20.0, rho=0.20, walls=1, th_max=60.0), B=dict(R=20.0, rho=0.25, walls=1, th_max=60.0),
               K=dict(R=17.5, rho=0.25, walls=1, th_max=53.0)),
    R_S=7.7,                                      # the seat sphere under every dome (the pocket's cone sits on it)
    BAR=os.environ.get("DUET_BAR", "bar66"),   # the merged groups' printed bars: 6 x 6 (6 x 8 tried: 11 g more, no test better)
    MERGE=(("roof hub", ("R0", "R1", "R3", "Q0"), (("Q0", "R1"), ("Q0", "R3"))),),
                        # close nodes printed as one part (Spark 2 Dec: "for nodes that close together, combine them"):
                        # the links inside a group are printed bars (BAR), the rods out of it keep their sockets; the third item
                        # keeps a link carbon. Merge test, 2 Dec (frame model, every case): the front roof four (links 48 and
                        # 59 mm) hold or improve every result; the two 99 mm roof ties stay carbon (as bars they cross the front
                        # props' inflow, +0.4 % hover thrust to downwash); R2 (66 and 92 mm away) and the keel ring (54 and 88 mm)
                        # stay separate: a 6 x 6 PCTG bar is 12 x softer in tension (2.3 x in bending) than the 3 mm rod it replaces; merging the
                        # keel put the worst rod stress to 0.235 (v5 0.194), cut the first frame mode 158 to 148 Hz and put two
                        # more modes in the 1P band; adding R2 cut the mean survivable speed 2.94 to 2.87 m/s
    FLOOR_TUBES=(("K1", "CB1"), ("K2", "CB2")),   # 6 x 4 tube where the frame model needs it: the two rear keel ties (rear-foot hit);
                                                  # the floor nodes F carry the nose-down corner crash the old front floor tubes took
)
# weight ladder (Spark 2 Dec: "massive weight reductions", hover time first, as little blocking thrust as possible; then "with the
# new bumpers can we reduce the cage weight ... no constant stress just some collisions ... we will set a speed limit"): the domes
# stay and take the crash energy, the cage is sized for occasional collisions. Each step is one switch, on in this order;
# DUET_LADDER=<n> builds with the first n steps only, DUET_NO_DOMES=1 the domes-off reference (duet/scout/WEIGHT.md, weight_ladder.json)
LADDER = ("slim_nodes", "cage_v2", "light_parts", "cage_tune", "carbon_tube", "fast_swap",
          "top_square", "keel_back", "materials", "cf_pods",   # materials, cf_pods: Spark's cage pass (2 Dec, WEIGHT.md "Top"); DUET_DOME_FIRST=1 the dome-first concept
          "box_case",                                        # Spark 3 Dec: the box case, no keel, flat roof (WEIGHT.md "Box pass")
          "dome_feet",                                       # Spark 3 Dec: the bottom domes as feet, 75 down (WEIGHT.md "Feet")
          "domes_sunk",                                      # Spark 3 Dec: domes sunk into the nodes, nodes pulled in (WEIGHT.md "Domes sunk")
          "strap_pack",                                      # Spark 3 Dec: the pack on a velcro strap, slid in from below (WEIGHT.md "Strap")
          "merge_rods")                                      # Spark 3 Dec: short rods merged into printed bodies (WEIGHT.md "Merged rods")
STEPS = set(LADDER[:int(os.environ.get("DUET_LADDER", len(LADDER)))])
if "slim_nodes" in STEPS:                          # the least wall the print rule allows round every socket bore
    P.update(SOCKET_WALL=2.0)
V2 = "cage_v2" in STEPS
if V2:                                             # the cage redrawn for weight and clear air (WEIGHT.md): one roof hub, pods in the floor
    P.update(ROOF_Q=(), RING_M=(), FLOOR_F=(), MERGE=(), HUB_X=0.0, HUB_RISE=20.0, TIE_X_REAR=-32.0,
             KEEL=dict(P["KEEL"], y_rear=23.0, gap_rear=16.0),   # rear keel nodes behind the pack and inboard: out of the rear props' streams
             CB_REAR=dict(dx=0.0, y=17.5, z=2.0), FLOOR_TUBES=(),   # rear ties (3 mm rods) from the core's rear top corners, clear of the pack's sides
             CAGE_SECTION="c_cage", STRUCT_SECTION="c_struct", ARM_SECTION="c_struct")   # the carbon per class (P CARBON)
LIGHT = "light_parts" in STEPS
if LIGHT:                                          # pods: a 4 mm pad inside the bell's own footprint (r 12, no ring in the slipstream),
    P.update(PAD_T=4.0, PAD_R=12.0)                # slim sockets as the cage nodes
if V2 and "cage_tune" in STEPS:                    # the v2 cage tuned on the frame model and the downwash (WEIGHT.md):
    P.update(HUB_RISE=40.0,                        # a taller roof hub: shorter, steeper spokes (corner hit T3 under 1)
             R_S=7.0,                              # seats sized to the domes (half-angles kept 47 to 60 deg; 5.0 tried, too narrow)
             B7_Z=-36.0,                           # the nose's bottom node 2 mm lower: its floor rods clear the camera
             KEEL=dict(P["KEEL"], y_rear=22.0, gap_rear=16.0),   # rear keel nodes inboard, out of the rear streams
             CB_REAR=dict(dx=0.0, y=22.0, z=0.5),  # rear tie lugs outboard of the pack slings, 12 under the rear discs
             EXTRA_TIES=(("K0", "CB1"), ("K3", "CB2")),   # a side diagonal each side, front keel to rear lug: the core's
                                                   # pitch mode 82 to 190 Hz for two 3 mm rods (6 x 4 rear tubes did 145 Hz, +8 g)
             DOMES=dict(P["DOMES"], R=dict(R=17.5, rho=0.25, walls=1, th_max=60.0)))   # a dome on the roof hub: the top
                                                   # hit lands on TPU, not on the hub's two ties (T4 worst 2.0 to 3.2 m/s for 3 g)
if V2 and "carbon_tube" in STEPS:                  # the research pick (duet/research/carbon_tubes.json, picks.scout): DragonPlate
    TUBE = dict(od=3.175, id=1.83, E=125e3, strength_MPa=800.0, g_per_m=8.2)   # pultruded 3.175 x 1.83, 8.2 g/m (computed),
    P.update(CARBON=dict(cage=TUBE, struct=TUBE),  # E 125 GPa, 800 MPa compressive (typical); A 5.29, I 4.44 (3.0 rod: 11.4 g/m)
             SOCKET_WALL=2.0,                      # DEFAULT: 2.0 round every bore (the print rule); 3.0 here costs 49 g (WEIGHT.md)
             TIE_Z_REAR=8.0,                       # the rear tie boss 1 mm up: its wall clears the Radxa at either boss wall
             POD_HUB_EXTRA=1.0)                    # pods: 1 mm of hub over the collars (no sliver void between the 3.38 bores)
FAST_SWAP = "fast_swap" in STEPS
if FAST_SWAP:                                      # Spark 2 Dec: "a way for a new battery to swap in fast", the XT60 kept
    P.update(SWAP=dict(arm_t=3.4, arm_w=10.0, gap=2.5, barb=2.5, catch=2.0, z_catch=-19.5, barb_h=3.0, keep_h=7.0, tab=3.5,
                       plug=(8.1, 15.5, 16.0), xt_flange=(12.1, 27.1, 3.0), xt_screws=20.5, engaged=6.0),
             PRELOAD_G=400.0, STROKE=0.5,          # the latch holds the pack rigidly (a float would work the mated XT60)
             CORE_X0=-53.5,                        # the core's rear plate stays behind the Radxa as the pack moves forward
             KEEL=dict(P["KEEL"], gap=16.0, gap_rear=19.0))   # keel nodes 7 and 3 mm out: the arms' drop paths clear the keel
if V2 and "top_square" in STEPS:                   # Spark 2 Dec: "the top of the scout looks super cluttered": each close top-ring
    P.update(TOP_SQ=148.0,                         # pair one corner node (a square top ring, corner domes outside the tip circle),
             TOP_MID=(1, 3, 5),                    # the side and rear edges split over their flats' bottom nodes (a post each),
             TOP_SPOKES=("T0", "T2", "T4", "T6", "M1", "M3", "M5"),   # 7 spokes (8 before), the mid ones on the axes (no wash)
             HUB_RISE=60.0,                        # a taller hub: steeper spokes, 0.40 to 0.10 % above the discs
             ZB=-22.0)                             # the bottom ring 4 lower: the corner-to-flat diagonals 12 from the prop tips
if V2 and "keel_back" in STEPS:                    # the rear keel nodes behind the rear discs (they and their domes sat under them:
    P.update(KEEL=dict(P["KEEL"], gap_rear=61.0),  # 0.8 % of hover thrust below the props); the pack moves 4 mm forward to
             CORE_X0=-52.0)                        # balance, the core's rear plate 1.5 with it (the plug pocket clears it, the
                                                   # light switch still clears the Radxa's rear end)
if "materials" in STEPS:                           # Spark 2 Dec: PCTG-CF on the arm path, PCTG cage and core, foaming TPU domes
    P.update(POD_MAT="pctg_cf",                    # (duet/lib/materials.py): the pods are the motor mounts and the arms' roots;
             DOME_MAT="tpu_foam")                  # the domes from the foaming spool printed unfoamed (foamed, the same crush
                                                   # force costs more grams: duet/lib/domes.foam_equivalent)
if "cf_pods" in STEPS:                             # Spark 2 Dec: "let's see how light we can get it this way": the PCTG-CF pad
    P.update(PAD_T=2.5)                            # 4.0 to 2.5 (the 2.0 floor kept; M2 x 5 screws). Tried and not kept: lighter dome
                                                   # infill (T 0.15 to 0.20, R 0.20) or a smaller top dome: the corner hit drops
                                                   # 2.61 to 2.30 to 2.33 m/s for 2 to 5 g (WEIGHT.md)
if V2 and os.environ.get("DUET_DOME_FIRST"):       # Spark 2 Dec: "structured in a way where the bumpers are fully taken advantage
    P.update(BOT_AXIS=True, TOP_SQ=140.0, ZB=-18.0,   # (a concept, built beside the final: its shell is open, WEIGHT.md)                        # of": the bottom ring's nodes on the axes only (domes between the discs),
             FLOOR_FAN=(("P0", "B7"), ("P0", "B1"), ("P0", "K0"),   # each pod a node of the bottom ring (B to B through the
                        ("P1", "B1"), ("P1", "B3"), ("P1", "K1"),   # motor, under the hub) plus one rod in to the keel:
                        ("B1", "K0"), ("B7", "K0"), ("B3", "K1")),  # 3 rods under each disc (4 and 5 before)
             SPOKES=True,                          # each side and rear axis dome straight into the core (in the free cross)
             TOP_MID=(1, 3, 5, 7), TOP_NOPOST=(7,), # the front edge split too, its node on a spoke (no post: the camera's view)
             HUB_RISE=60.0, TOP_SPOKES=("T0", "T2", "T4", "T6", "M7"))
# Box pass (Spark 3 Dec: "get rid of that bottom part and have the shape be more rectangular like the overseer ... no need for
# taper unless it saves weight"; "the shape to be justified ... whatever is most friendly towards our goals"; "wtf is that cone
# shaped head"). Step 11 drops the keel (its 4 nodes and domes, the keel ring, its ties and the floor band round it) and closes
# the cage with a square bottom ring under the pack, the Overseer's way: the ring is the swap opening (the pack drops straight
# down through it) and its 8 domes are the feet. DUET_SHAPE picks the body (keel = step 10, box = vertical sides, taper = the
# pick), DUET_ROOF the roof (cone, lowhub, flat); every variant tried is a row of weight_ladder.json with its env (WEIGHT.md
# "Box pass"). The pick, from those rows (Spark's order: weight and hover, thrust blocked, crash, sensor views):
#   BOX     bs the ring's half size, zb its height, down the bottom domes' axis below the horizontal. zb -58: the ring under the
#           pack (soles -57); at -40 the pack hangs 15 under it and the probes reach the battery past the bottom domes (-50 mm)
#   taper   bs 136 (the top square 148): 2.7 g lighter than vertical sides, and the flat-drop worst hit 2.55 to 3.15 m/s (the pod
#           fans to the bottom ring get shorter). 136 is the deepest that builds and keeps every rod 12 from the discs: 131 reads
#           11.99, 132 to 135 leave a sealed sliver in a corner node's dome seat
#   arms    the side arms only (CS, sockets 16 under the deck): the end-face arms (CA) put the pods' plan area under the discs
#   ties    the core straight out to the side and rear bottom mids, 6 x 4 tube (3 mm: side hit 1.96 m/s, first mode 92 Hz with
#           no rear ties): CW from the core's floor edge (z -13, over the cartridge's top plate) to B1 / B5; CQ from the rear
#           holder to B3 (no lug: a lug from the core's box runs through the panel XT60), at y 13 where its node fuses into the
#           rear keeper's 3.5 post (at y 10 it hangs on the 3.0 plate alone and the solid check reads a neck; y 18 on a lug:
#           +0.4 % wash)
#   fans    3 rods a pod out to the bottom ring (2 a pod: the corner hit falls to 1.3 m/s)
#   top     the front edge split too (M7, no post: the camera's window, an opening of the shell), a spoke to every top node;
#           HUB_X 6 so the flat hub's ties clear the FC
#   roof    "flat": the hub in the top square's plane, its dome the one bump on it. On this body the 60 mm cone and a 25 mm hub
#           buckle a spoke in the 35 g corner hit (T3 over 1: the ladder's reject rule), weigh more and crash worse
BOX_BODY = dict(KEEL=None, EXTRA_TIES=(), V2_ARMS=("CS",), CS_Z=-16.0, HUB_X=6.0,
                BOX=dict(bs=148.0, zb=-58.0, down=45.0),
                FLOOR_FAN=(("P0", "B7"), ("P0", "B0"), ("P0", "B1"), ("P1", "B1"), ("P1", "B2"), ("P1", "B3")),
                TOP_MID=(1, 3, 5, 7), TOP_NOPOST=(7,), TOP_SPOKES=("T0", "T2", "T4", "T6", "M1", "M3", "M5", "M7"),
                CORE_TIES=(("CW", (0.0, 18.0, -13.0), "B1"), ("CQ", (-86.0, 13.0, -5.0), "B3", False)),
                FLOOR_TUBES=(("B1", "CW"), ("B5", "CWr"), ("B3", "CQ"), ("B3", "CQr")))
#   nose    x7 156: the nose bottom node stays out past the camera's front (x 145) while the ring tapers in (Spark 3 Dec: "the
#           cameras to be within the cage so during a collision its not the first thing that hits"). On the ring (136) the
#           window under the camera opens: camera 14.8 inside, the ball unbounded (120+); at 156, 25.6 and 89 mm for +0.6 g,
#           T4 within 0.03 m/s; 148: 23.0 and 112 for +0.3 g
TAPER = dict(BOX_BODY, BOX=dict(BOX_BODY["BOX"], bs=136.0, x7=156.0))
# Feet (step 12, Spark 3 Dec: "the bottom bumpers contact the ground in a way that i dont think is optimal ... orienate them in a
# way where they are like the feet on the drone"): the bottom ring's domes point 75 deg down, a 15 deg outward splay. Every dome
# already reached the floor (a sphere's lowest point is R under its node whatever its axis), but at 45 the floor met it 45 deg
# off the crown, 8 to 15 deg inside the cap's edge: 0.2 to 0.7 mm of crush before the contact ran off the cap, under the 1.2 mm
# a 1 m/s landing crushes. Tried 45, 60, 75, 80, 85, 90 (WEIGHT.md "Feet"): at 75 the floor is 15 deg off the crown, 4.0 to 5.9
# mm of crush on the cap (a 3.3 m/s flat drop crushes 3.6), and a side-down hit (10 to 50 deg below the horizontal) still meets
# a bottom dome on its cap in 81 % of directions (straight down: 29 %, the rest on the cap's rim; domefirst.py). Straight down
# is 3.3 g lighter and the frame model gives it 0.11 m/s more T4 worst, but its dome law is the same in every direction, so
# it does not see a rim hit
FEET = dict(TAPER, BOX=dict(TAPER["BOX"], down=75.0))
# Options kept for later passes (each tried, WEIGHT.md "Box pass"): M7_Z drops the front top mid into a brow over the camera
# (camera ball 110.7 to 49.7 mm, but the R0-M7 spoke comes 7.3 from the discs and R0-T6 buckles, T3 1.42); BOX z7 the nose
# bottom node's own height; ROOF_RODS extra roof rods; HUB_TIES False the hub not tied to the core (first mode 67 Hz);
# KEEL_LUGS True keeps the keel's tie lugs on the core with no keel (+0.7 g, as the first box rows built).
SHAPES = dict(
    keel=None,                                                             # step 10, the keel build
    box=BOX_BODY,                                                          # vertical sides (the ring 148)
    taper=TAPER,                                                           # step 11: the ring 12 in a side, nose node at 156
    feet=FEET,                                                             # step 12, the pick: step 11 with its bottom domes 75 down
    box0=dict(KEEL=None, BOX=dict(bs=148.0, zb=-40.0, down=45.0), EXTRA_TIES=(), V2_ARMS=("CA", "CS"),   # the first cut, on
              FLOOR_FAN=(("P0", "B7"), ("P0", "B0"), ("P0", "B1"), ("P1", "B1"), ("P1", "B2"), ("P1", "B3"))),  # step 10's top
)
SHAPE = os.environ.get("DUET_SHAPE", "feet" if "dome_feet" in STEPS else "taper" if "box_case" in STEPS else "keel")
if V2 and SHAPES.get(SHAPE):
    P.update(SHAPES[SHAPE])
ROOF = os.environ.get("DUET_ROOF", "flat" if V2 and SHAPES.get(SHAPE) and "box_case" in STEPS else "cone")
if V2:                                             # cone: step 7's 60 mm hub; lowhub 25; flat 0 (the hub in the top's plane)
    P.update(HUB_RISE=dict(cone=P["HUB_RISE"], lowhub=25.0, flat=0.0)[ROOF])
# Domes sunk (step 13, Spark 3 Dec: "the bumpers stick out too much ... make rods shoprter and the numper sink into the nodes
# more"): every dome and its seat move in along the dome's axis by half the dome's height (crown to the seat's apex); the node's
# collars and rods cut slots up into the dome, open at its foot, so it slides on as before. At 1/2 the node's hub still sits under
# the seat's apex, so no dome loses crush stroke; at 2/3 the hub takes 1 mm of it (corner hit 2.77 to 2.62 m/s). The nodes then
# come in until the 12 mm rule binds (the side diagonals and the roof spokes to the discs: 12.41): top square 148 to 146, top ring
# z 43 to 40, bottom ring 136 to 134. Orientations tried and not kept (duet/results/scout_domes_study.json, WEIGHT.md): the cage's
# surface normal (the same), snapped to the main directions (side-down hits on the cap's rim), straight up (corner hit 1.0 m/s)
if V2 and "domes_sunk" in STEPS and P.get("BOX"):
    P.update(DOME_SINK=0.5, TOP_SQ=146.0, ZT=40.0, BOX=dict(P["BOX"], bs=134.0))
# Strap (step 14, Spark 3 Dec: "for the battgeries lets just make it use a valcro streap and slide in from under"): the snap
# cartridge, its cone, keepers, holder and guide fins go. The pack slides straight up into a tray printed into the core's
# underside: four corner guides (1.0 clear of the pack, a side and an end flange each, 12 deep) locate it in x and y, three cross
# bars are its ceiling (a 1 mm anti-slip strip under them), and one 20 mm hook-and-loop strap runs lengthwise round it: over the
# bars in a channel under the core's floor, down both end faces, under the pack, closed under the pack with its tail on itself
# (no tools: peel, the pack drops into the hand). Lengthwise because a strap across the pack meets the rear arm sockets (CS1,
# CS2 hubs reach 3.7 under the floor at y 14 to 22): the channel runs between two ribs at y +-12 to 15, clear of them. The XT60
# stays: a panel XT60E1-M faces down under the core's front floor (x 16.5: ahead of the UBEC, its pins clear of the front
# frame's bottom bar), the pack's lead plugs in from below. The rear tie nodes CQ stand on 8 x 8 lugs from the core's rear
# face (the holder they sat on is gone); behind the core the ribs run up into those lugs, so the tray's rear end hangs on a
# 17 mm web. Frame model: the tray holds the pack in every direction but down and the strap's preload holds it down to 30 g,
# so the seat stays rigid (as the cartridge's); the strap's own load per case is checked from the frame model's cases
# (duet/scout/packmount.py) against its closure (E).
# The pack (3 Dec, the coordinator's note): Spark's Zeee 4S 1500 120C (Amazon B07Y68JX7H) lists 70 x 35.5 x 36.5 mm (L x W x
# H, +-2) and 176.7 g; Spark measured 70 x 32 x 33 and 165 g (dimensions.md A, P), which stand. The listing puts the taller
# side as the height, so the strap build takes it 32 wide and 33 tall (the cartridge took it 33 wide, 32 tall), and the side
# guides stand for the listing's width: 35.5 + 1 a side (37.5 apart), so a pack up to the listing still slides in; the
# measured one has 2.75 a side, held by the strap's preload on the anti-slip strip (the end guides keep 1.0, the length is
# 70 either way). A taller pack (to 36.5) only takes more strap: the loop is closed on itself.
STRAP = bool(V2 and "strap_pack" in STEPS and P.get("BOX"))
if STRAP:
    P.update(STRAP=dict(c=1.0, t=2.4, strip=1.0, bar_t=3.5, rib_y=(12.0, 15.0), guide=12.0, guide_x=14.0, gap_y=12.0,
                        end_bar=10.0, mid_bar=6.0, xt=16.5, w=20.0, s_t=1.5, preload_N=60.0, k_N_mm=200.0, closure_mm=150.0,
                        hl_N_cm2=7.0, rib_top_rear=-5.0,
                        c_y=round(35.5 / 2 + 1.0 - 32.0 / 2, 2),     # the side guides' clearance: the listing's width + 1 a side
                        env=dict(L=70.0, W=35.5, H=36.5, m=176.7, src="Amazon B07Y68JX7H listing (Zeee 4S 1500 120C), +-2 (listing)")),
             PACK=dict(P["PACK"], W=32.0, H=33.0),           # 32 wide, 33 tall (the listing's taller side is its height)
             CORE_TIES=tuple(tuple(t[:3]) + (True,) if t[0] == "CQ" else t for t in P["CORE_TIES"]))
    FAST_SWAP = False
# short rods merged (step 15, Spark 3 Dec: "a ton of super short carbon rods ... those nodes that are so close together to be one
# body"): duet/scout/rodspan.py measures every carbon member's exposed length on the posed meshes (centre to centre less what
# either end's printed body holds). Under the 33 mm break-even (a 3 mm rod and its two sockets weigh a 6 x 6 PCTG strut there)
# are only the roof hub's two ties to the core, R0-CR0 (13.4 exposed) and R0-CR2 (17.2): the roof hub R0 prints as part of the
# core, its two ties printed bars (CORE_BAR, 8 x 8 below) up from the core's tie bosses, its spokes keep their sockets.
# The next ones (33 to 50 exposed) stay carbon: the head boom and head rods (core to head frame; together over the 180 bed), the
# rear arms P1-CS1 / P2-CS2 (core and a PCTG-CF pod: different materials, over the bed together) and the rear ties B3-CQ (core
# and the rear foot node: over the bed together, and B3 is a foot) (WEIGHT.md "Merged rods", duet/results/scout_merged_rods.json)
if V2 and "merge_rods" in STEPS and P.get("BOX"):
    P.update(CORE_MERGE=(("R0", ("CR0", "CR2")),),   # the two bars land 10 and 4 higher on their posts (TIE_Z_AX 2 to 12, TIE_Z_REAR
             TIE_Z_AX=12.0, TIE_Z_REAR=12.0,        # 8 to 12): a bar on the 3 mm rod's old line clipped the FC's front edge (2 clear now)
             CORE_BAR="bar88")                       # 8 x 8 printed ties (below)
# the roof hub's printed ties: a 6 x 6 PCTG bar has a third of the 3.175 carbon tube's bending stiffness (EI 186 against 555
# N mm2 x 1e3: PCTG 1.72 GPa against carbon 125), so the top hit buckled R0-CR2 first (2.55 m/s; the carbon ties 3.29);
# 8 x 8 (EI 588) gives the ties their stiffness back for about 2.9 g more than 6 x 6 over the two
SECTIONS.setdefault("bar88", dict(SECTIONS["bar66"], d_out=8.0, w=8.0, h=8.0, A=64.0, I=64.0 ** 2 / 12.0, J=0.1406 * 8.0 ** 4,
                                  g_per_mm=64.0 * PCTG_RHO))
if os.environ.get("DUET_P"):                       # a variant: JSON of P keys to override (experiments only)
    P.update(json.loads(os.environ["DUET_P"]))
if os.environ.get("DUET_NO_DOMES"):
    P["DOMES"] = None                              # the 20 TPU crush domes and their seats off: 65 g, the hull nodes take the hits
NODE_KW = dict(neck_r=3.0, gap=2.5)              # cage nodes: sockets' own wall (2.4), hub 0.5 over the collars, 2.5 between bores
if "slim_nodes" in STEPS:                          # the least hub that holds the sockets: SOCKET_WALL round every bore, no hub over the
    NODE_KW = dict(neck_r=3.0, gap=2.0, wall_override=P["SOCKET_WALL"], hub_extra=0.0)   # collars, 2.0 between bores (depths kept)


def carbon_sections(p):
    """the carbon member sections per class (P CARBON): cage rods and structure (ties, arms, head rods). Socket bore OD + 0.2,
    wall SOCKET_WALL round it, depth 3 d (cage) and 3.33 d (structure, the 3 mm rods' 9 and 10 mm). Swapping a rod or tube is one
    line in P CARBON: od, id, E (MPa), strength_MPa, and g_per_m when the supplier gives it (else from the area at 1.6 g/cm3)."""
    for cls, depth_d in (("cage", 3.0), ("struct", 10.0 / 3.0)):
        c = p["CARBON"][cls]
        od, di = float(c["od"]), float(c.get("id", 0.0))
        sec = dict(d_out=od, d_in=di, bore=round(od + 0.2, 2), wall=p["SOCKET_WALL"], depth=round(depth_d * od, 1),
                   E=float(c.get("E", 120e3)), strength_MPa=float(c.get("strength_MPa", 1000.0 if di == 0 else 600.0)),
                   material="carbon tube" if di > 0 else "carbon rod")
        ro, ri = od / 2, di / 2
        sec["A"] = float(np.pi * (ro ** 2 - ri ** 2)); sec["I"] = float(np.pi / 4 * (ro ** 4 - ri ** 4)); sec["J"] = 2 * sec["I"]
        sec["G"] = sec["E"] / 2.6
        sec["g_per_mm"] = float(c["g_per_m"]) / 1000.0 if c.get("g_per_m") else sec["A"] * 1.6e-3
        SECTIONS[f"c_{cls}"] = sec


carbon_sections(P)
QUADS = ((1, 1), (-1, 1), (-1, -1), (1, -1))     # pod k sits at (sx A, sy A): 0 front left, 1 rear left, 2 rear right, 3 front right


def octagon(flat, diag):
    a = diag * np.sqrt(2) - flat
    v = [(flat, a), (a, flat), (-a, flat), (-flat, a), (-flat, -a), (-a, -flat), (a, -flat), (flat, -a)]
    return np.array(v)


KEEL_TILT = 22.0                                  # deg: the keel domes lean out so the pack drops past them with 1.3 mm a side (0: 18 mm3 in its path)


HULL_N = {}                                       # each hull node's outward cage-surface normal (build() fills it)


def hull_normals(D):
    """the cage's outward surface normal at each hull vertex: the convex hull of the cage nodes (pods left out), each node's
    facet normals summed with the facet's angle at the node as the weight. Nodes on a hull face or edge (the mids, the roof
    hub) get none and keep their own axis"""
    names = [n for n, v in D.nodes.items() if v["kind"] == "cage" and not n.startswith("P")]
    X = np.array([D.nodes[n]["p"] for n in names], float)
    H = ConvexHull(X); acc = np.zeros_like(X)
    for simp, eq in zip(H.simplices, H.equations):
        for k in range(3):
            i, j, l = simp[k], simp[(k + 1) % 3], simp[(k + 2) % 3]
            a, b = X[j] - X[i], X[l] - X[i]
            acc[i] += eq[:3] * np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1))
    HULL_N.clear()
    for n, a in zip(names, acc):
        if np.linalg.norm(a) > 1e-9:
            HULL_N[n] = a / np.linalg.norm(a)


_FIB = None


def print_down(dirs, weights=None):
    """the face a printed piece goes down on (drone axes): the direction that keeps its main load lines (rod axes, a dome's crush
    axis, given as unit vectors) as close to the layer plane as one orientation allows: the least, over the bed normals of a
    2000-point sphere and its left-right mirror, of the largest weighted |cos| to any load line (a load along the layers takes the
    in-layer strength; across them the weaker between-layer one, duet/lib/materials.py strength_z). Ties (within 0.02) go to the
    one most nearly down (-z), then the most aft: a mirrored piece gets the mirrored face"""
    global _FIB
    if _FIB is None:
        k = np.arange(2000) + 0.5; ph = np.arccos(1 - 2 * k / 2000); th = np.pi * (1 + 5 ** 0.5) * k
        F = np.stack([np.sin(ph) * np.cos(th), np.sin(ph) * np.sin(th), np.cos(ph)], 1)
        _FIB = np.vstack([F, F * [1.0, -1.0, 1.0]])
    W = np.asarray(dirs, float); W = W / np.linalg.norm(W, axis=1)[:, None]
    w = np.ones(len(W)) if weights is None else np.asarray(weights, float)
    s = np.max(np.abs(_FIB @ W.T) * w[None, :], axis=1)
    best = np.where(s <= s.min() + 0.02)[0]
    d = _FIB[min(best, key=lambda i: (round(_FIB[i, 2], 3), round(_FIB[i, 0], 3), round(abs(_FIB[i, 1]), 3)))]
    return [round(float(v), 3) for v in d]


def cap_dir(n, q):
    """outward axis of a hull node's crush cap: the top ring up and out, the bottom ring down and out, the keel straight down.
    DOME_ORIENT (the domes study, Spark 3 Dec): "current" as above; "normal" the top ring along the cage's outward surface
    normal at the node (HULL_N); "snap" the top ring snapped to the nearest main direction (up, or out level in plan), "snapup"
    the top ring straight up; the bottom ring stays the feet in every one (snap and snapup: straight down), the roof hub up"""
    r = np.hypot(q[0], q[1])
    o = P.get("DOME_ORIENT", "current")
    if n == "R0":
        return np.array([0.0, 0.0, 1.0])
    if o != "current" and n[0] == "B":
        if o in ("snap", "snapup"):
            return np.array([0.0, 0.0, -1.0])
    elif o == "normal" and n in HULL_N:
        return HULL_N[n]
    elif o == "snapup":
        return np.array([0.0, 0.0, 1.0])
    elif o == "snap" and n in HULL_N:
        v = HULL_N[n]
        if abs(v[2]) >= np.hypot(v[0], v[1]):
            return np.array([0.0, 0.0, np.sign(v[2])])
        return np.array([v[0], v[1], 0.0]) / np.hypot(v[0], v[1])
    if n[0] == "T":
        u = np.array([q[0] / r, q[1] / r, 0.7])
    elif n[0] == "B" and P.get("BOX"):            # box: the bottom ring's domes are the feet, down and out
        b = np.radians(P["BOX"]["down"])
        u = np.array([q[0] / r * np.cos(b), q[1] / r * np.cos(b), -np.sin(b)])
    elif n[0] == "B":
        u = np.array([q[0] / r, q[1] / r, -0.5])
    else:                                         # keel: down, tilted out by KEEL_TILT so the dome clears the pack's drop path
        b = np.radians(float(os.environ.get("DUET_KEEL_TILT", KEEL_TILT)))
        u = np.array([0.0, np.sign(q[1]) * np.sin(b), -np.cos(b)])
    return u / np.linalg.norm(u)


def capped(n):
    if n == "R0":                                 # the v2 roof hub: the highest point, so it carries a dome of its own (P DOMES "R")
        return bool(P.get("DOMES")) and "R" in P["DOMES"] and n not in (P.get("DOME_SKIP") or ())
    return bool(P.get("DOMES")) and n[0] in "TBK" and n[1:].isdigit() and n not in (P.get("DOME_SKIP") or ())


def core_x0(p):
    """the core's rear face: far enough aft to carry the floating seat under the pack's centre"""
    if p.get("CORE_X0_REL") is not None:        # the rear plate a fixed step behind the pack's centre (the swap's holder and pocket
        return min(-30.0, p["PACK"]["x"] + p["CORE_X0_REL"])   # follow the pack; the Radxa's rear end is at -45)
    return min(-30.0, p["PACK"]["x"] - 14.0, p.get("CORE_X0", 0.0))


OUT = os.environ.get("DUET_SCOUT_OUT", HERE)     # a variant build writes elsewhere


def build(p=P, outdir=None):
    outdir = outdir or OUT
    D = Design("scout_duet", "scout", outdir)
    D.dedupe = True                              # mirror pairs and copies share one print file (poses in the manifest)
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A, sy * A, p["PROP_Z"]]) for sx, sy in QUADS]
    C, K, PK = p["CORE"], p["KEEL"], p["PACK"]
    x0, x1 = core_x0(p), C["x1"]

    # ---- cage nodes
    oc = octagon(p["FLAT"], p["DIAG"])
    sq = p.get("TOP_SQ")                         # top weight pass: each close ring pair (T0-T1, T2-T3, ...) one corner node at
    for k, (x, y) in enumerate(oc):              # (+-sq, +-sq), named for the pair's even node; the side band and the domes follow
        if sq and k % 2:
            continue
        if sq:
            x, y = np.sign(x) * sq, np.sign(y) * sq
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    tops = [f"T{k}" for k in range(8) if f"T{k}" in D.nodes]
    for b_ in (p.get("TOP_MID") or ()) if sq else ():   # a node mid-way on a square edge, over its flat's bottom node B_b
        q = (D.nodes[f"T{b_ - 1}"]["p"] + D.nodes[f"T{(b_ + 1) % 8}"]["p"]) / 2
        if b_ == 7 and p.get("M7_Z") is not None:      # the front mid dropped (a brow over the camera)
            q[2] = p["M7_Z"]
        D.node(f"M{b_}", q, "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    bx = p.get("BOX")
    for k, (x, y) in enumerate(mids):
        if p.get("BOT_AXIS") and k % 2 == 0:     # dome-first: the bottom ring's nodes on the axes only (between the discs);
            continue                             # the ring runs from axis node to axis node through the pods (FLOOR_FAN)
        if bx:                                   # box: a square ring (corners B0 B2 B4 B6, mids on the axes) at zb
            x, y = (np.sign(v) * bx["bs"] if abs(v) > 1.0 else 0.0 for v in (x, y))
            if k == 7 and bx.get("x7") is not None:        # the nose mid's own reach (x7), out under the camera's window
                x = bx["x7"]
            D.node(f"B{k}", [x, y, bx.get("z7", bx["zb"]) if k == 7 else bx["zb"]], "cage")   # (z7: the front mid's own height)
            continue
        D.node(f"B{k}", [x, y, p["B7_Z"] if k == 7 else p["ZB"]], "cage")
    rd = p["RD"]
    xr2 = -p["RD_REAR"]                          # the rear tie: CR2 to R2 >= 33 mm of carbon, through the free cross
    if V2:                                       # one roof hub on the thrust axis, raised (a shallow pyramid roof)
        D.node("R0", [p["HUB_X"], 0.0, p["ZT"] + p["HUB_RISE"]], "cage")
    for k, (x, y) in enumerate([] if V2 else [(rd, 0), (0, rd), (xr2, 0), (0, -rd)]):
        D.node(f"R{k}", [x, y, p["ZT"] + p["R_RISE"] + (p.get("R_RISE_REAR", 0.0) if k == 2 else 0.0)], "cage")
    for k, (x, y) in enumerate(p.get("ROOF_Q") or []):   # roof split nodes (left half or on the centre line; mirrored)
        D.node(f"Q{2 * k}", [x, y, p["ZT"]], "cage")
        if abs(y) > 1e-6:
            D.node(f"Q{2 * k + 1}", [x, -y, p["ZT"]], "cage")
    for k in p.get("RING_M") or ():                     # a node mid-way along a long ring edge (splits the roof's and the side's cells)
        q = (oc[k] + oc[(k + 1) % 8]) / 2
        D.node(f"M{k}", [q[0], q[1], p["ZT"]], "cage")
    for k, (sx, sy) in enumerate(QUADS if K else ()):   # no keel in the box pass (P KEEL None)
        kf, kr = PK["x"] + PK["L"] / 2 + K["gap"], PK["x"] - PK["L"] / 2 - K.get("gap_rear", K["gap"])
        D.node(f"K{k}", [kf if sx > 0 else kr, sy * (K["y"] if sx > 0 else K.get("y_rear", K["y"])), K["z"]], "cage")
    for k, f in enumerate(p.get("FLOOR_F") or []):
        D.node(f"F{2 * k}", f, "cage")
        if abs(f[1]) > 1e-6:
            D.node(f"F{2 * k + 1}", [f[0], -f[1], f[2]], "cage")

    # ---- core attachment points (slaved to the core body) and pods
    cy, z0, z1 = C["y"], C["z0"], C["z1"]
    zu = z0 + 8.0
    for k, (sx, sy) in enumerate(QUADS):
        xf = x1 if sx > 0 else x0
        if not V2 or "CA" in p["V2_ARMS"]:        # v2: the pods hang in the floor (V2_ARMS: rods back to the core)
            D.node(f"CA{k}", [xf, sy * 6.0, zu], "core", body="core")                          # arm socket, end face
        if not V2 or "CS" in p["V2_ARMS"]:
            D.node(f"CS{k}", [(x1 - 20.0) if sx > 0 else (x0 + 20.0), sy * cy, p["CS_Z"]], "core", body="core")   # arm socket, side face
        if sx > 0:
            D.node(f"CB{k}", [xf, sy * cy, z0 - 2.0], "core", body="core")                  # keel tie, under the bottom corner
        else:
            D.node(f"CB{k}", [xf + p["CB_REAR"]["dx"], sy * p["CB_REAR"]["y"], p["CB_REAR"]["z"]], "core", body="core")   # on a lug
    for k, (x, y, z) in enumerate([(x1 - 2.0, 0.0, p["TIE_Z_AX"]), (0.0, cy + 6.0, p["TIE_Z"]), (p["TIE_X_REAR"], 0.0, p["TIE_Z_REAR"]),
                                   (0.0, -cy - 6.0, p["TIE_Z"])]):
        if V2 and k in (1, 3):
            continue
        D.node(f"CR{k}", [x, y, z], "core", body="core")      # roof tie bosses on the core's top (the side ones on lugs past the FC)
    D.node("CM", [x1, 0.0, z0 - 2.0], "core", body="core")
    if p["SPOKES"]:
        if p["SPOKES"] != "sides":
            D.node("CQ", [x0, 0.0, z0 + 14.0], "core", body="core")      # rear face centre, above the rear arm sockets' line
        for k, sy in ((1, 1), (3, -1)):
            D.node(f"CW{k}", [6.0, sy * cy, z0 - 2.0], "core", body="core")  # under the side edge, ahead of the pack   # front V brace: both front keel nodes to the core's bottom centre
    for nm, q, *_ in p.get("CORE_TIES") or ():      # box: the core's own ties out to the cage (left half and centre; mirrored)
        D.node(nm, q, "core", body="core")
        if abs(q[1]) > 1e-6:
            D.node(nm + "r", [q[0], -q[1], q[2]], "core", body="core")
    zpod = p["PROP_Z"] - p["MOTOR_H"] - p["PAD_T"] - 4.0
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"P{k}", [sx * A, sy * A, zpod], "cage" if V2 else "pod", material=p.get("POD_MAT", "pctg"))   # v2: a floor node
    # camera head: a 6 x 4 tube from the core's nose plus two 3 mm rods from the core's bottom corners, a braced truss (no
    # cantilever): the tube's top chord and the rods' bottom chords turn the head's pitch and yaw into axial loads
    H = p["HEAD"]
    D.node("CH", [x1 - 2.0, 0.0, p["BOOM_Z0"]], "core", body="core")
    D.node("HB", [H["xr"] + 2.0, 0.0, H["zb"]], "head", body="head")
    D.node("HL", [H["xr"] + 2.0, H["yl"], H["zl"]], "head", body="head")
    D.node("HR", [H["xr"] + 2.0, -H["yl"], H["zl"]], "head", body="head")

    # ---- members
    # roof and floor are triangulated on the left half and mirrored (Spark: perfect left-right mirror symmetry)
    def half_mirror(names, keep=lambda q: True):
        half = [n for n in names if D.nodes[n]["p"][1] >= -1e-9]
        xy = np.array([D.nodes[n]["p"][:2] for n in half])
        out = set()
        for s_ in Delaunay(xy).simplices:
            tri = [half[i] for i in s_]
            if not keep(np.mean([D.nodes[n]["p"][:2] for n in tri], axis=0)):
                continue
            for i in range(3):
                out.add(tuple(sorted((tri[i], tri[(i + 1) % 3]))))
        return out
    mirror = {}
    for n, v in D.nodes.items():
        for n2, v2 in D.nodes.items():
            if np.allclose(v["p"] * [1, -1, 1], v2["p"], atol=1e-6):
                mirror[n] = n2
    def add_sym(edges, role="cage"):
        for a_, b_ in sorted(edges):
            if a_[0] == "B" and b_[0] == "B":
                continue
            D.member(a_, b_, p["CAGE_SECTION"], role)
            D.member(mirror[a_], mirror[b_], p["CAGE_SECTION"], role)
    roof = [n for n in D.nodes if n[0] in "TRQM" and n[1:].isdigit()]
    if V2:                                      # v2 roof: spokes from the raised hub to the top ring (all, or TOP_SPOKES)
        for n_ in tops + [n for n in D.nodes if n[0] == "M"]:
            if n_ in (p.get("TOP_SPOKES") or tops):
                D.member("R0", n_, p["CAGE_SECTION"], "cage")
        for a_, b_ in p.get("ROOF_RODS") or ():  # box pass: roof rods between top nodes (a diamond over the mids)
            D.member(a_, b_, p["CAGE_SECTION"], "cage")
    else:
        add_sym(half_mirror(roof))
    if sq:                                      # four corner nodes: the top ring a square, each corner down to its chamfer's
        for j in range(4):                      # bottom node and the two flats' bottom nodes either side
            c_, mb = f"T{2 * j}", f"M{2 * j + 1}"
            if mb in D.nodes:                   # the edge in two, the mid node down to its flat's bottom node
                D.member(c_, mb, p["CAGE_SECTION"], "cage")
                D.member(mb, f"T{(2 * j + 2) % 8}", p["CAGE_SECTION"], "cage")
                if 2 * j + 1 not in (p.get("TOP_NOPOST") or ()):   # (the front one would stand in the camera's view)
                    D.member(mb, f"B{2 * j + 1}", p["CAGE_SECTION"], "cage")
            else:
                D.member(c_, f"T{(2 * j + 2) % 8}", p["CAGE_SECTION"], "cage")
            for b_ in ((2 * j - 1) % 8, 2 * j, 2 * j + 1):
                if f"B{b_}" in D.nodes:
                    D.member(c_, f"B{b_}", p["CAGE_SECTION"], "cage")
            if f"B{2 * j}" in D.nodes:
                D.member(f"B{2 * j}", f"B{2 * j + 1}", p["CAGE_SECTION"], "cage")
                D.member(f"B{2 * j + 1}", f"B{(2 * j + 2) % 8}", p["CAGE_SECTION"], "cage")
    for k in ([] if sq else range(8)):
        if f"M{k}" in D.nodes:                          # the long edge in two, and the split node down to its bottom-ring node
            D.member(f"T{k}", f"M{k}", p["CAGE_SECTION"], "cage")
            D.member(f"M{k}", f"T{(k + 1) % 8}", p["CAGE_SECTION"], "cage")
            D.member(f"M{k}", f"B{k}", p["CAGE_SECTION"], "cage")
        else:
            D.member(f"T{k}", f"T{(k + 1) % 8}", p["CAGE_SECTION"], "cage")
    # side band (antiprism): T_k - B_k - T_k+1, B_k - B_k+1
    for k in ([] if sq else range(8)):
        D.member(f"T{k}", f"B{k}", p["CAGE_SECTION"], "cage")
        D.member(f"B{k}", f"T{(k + 1) % 8}", p["CAGE_SECTION"], "cage")
        D.member(f"B{k}", f"B{(k + 1) % 8}", p["CAGE_SECTION"], "cage")
    # floor: the band between the bottom ring and the keel rectangle (the keel ring stays open for the pack's swap)
    if V2:
        # v2 floor: each pod (on its motor's axis, in the bell's shadow) is the hub of a fan out to the bottom ring and in to the
        # keel, so every floor rod under a disc leaves it radially from the bell (the shortest path through the slipstream) and the
        # fan's rods are the motor's arms too; the rest of the floor runs between the discs (B1-K0, B7-K0, B3-K1 and mirrors)
        fan = p.get("FLOOR_FAN") or (("P0", "B7"), ("P0", "B0"), ("P0", "B1"), ("P0", "K0"),
                                      ("P1", "B1"), ("P1", "B2"), ("P1", "B3"), ("P1", "K1"), ("P1", "K0"),
                                      ("B1", "K0"), ("B7", "K0"), ("B3", "K1"))
        for a_, b_ in (tuple(e) for e in fan):
            D.member(a_, b_, p["CAGE_SECTION"], "cage")
            D.member(mirror[a_], mirror[b_], p["CAGE_SECTION"], "cage")
    else:
        kx = sorted({float(D.nodes[f"K{k}"]["p"][0]) for k in range(4)})
        ky = abs(float(D.nodes["K0"]["p"][1]))
        outside_keel = lambda q: not (kx[0] < q[0] < kx[1] and -ky < q[1] < ky)
        add_sym(half_mirror([n for n in D.nodes if n[0] in "BKF" and n[1:].isdigit()], keep=outside_keel))
    for k in range(4 if K else 0):
        D.member(f"K{k}", f"K{(k + 1) % 4}", p["CAGE_SECTION"], "cage")
    # ties: each roof diamond node straight down to the core in its own axis plane (the free cross: clear of every prop),
    # each keel node up to the core's bottom corner
    for k in range(4):
        if not V2:
            D.member(f"R{k}", f"CR{k}", p["TIE_SECTION"], "tie")
        if K:
            D.member(f"K{k}", f"CB{k}", p["STRUCT_SECTION"] or "rod3s", "tie")
    st = p["STRUCT_SECTION"] or "rod3"
    if V2:                                      # the hub down to the deck's front and rear tie bosses (a V in the centre plane)
        if p.get("HUB_TIES", True):             # (box pass: the roof as a cap only, its hub not tied down to the core)
            D.member("R0", "CR0", st, "tie")
            D.member("R0", "CR2", st, "tie")
        for a_, b_ in p.get("EXTRA_TIES", ()):
            D.member(a_, b_, st, "tie")
    # front V brace (the keel's side racking into axial load; ahead of the pack, so the swap opening stays clear)
    if p["SPOKES"]:
        if "CQ" in D.nodes:
            D.member("B3", "CQ", st, "tie")
        D.member("B1", "CW1", st, "tie")
        D.member("B5", "CW3", st, "tie")
    if K:
        D.member("K0", "CM", st, "tie")
        D.member("K3", "CM", st, "tie")
    for nm, q, to, *_ in p.get("CORE_TIES") or ():
        D.member(to, nm, st, "tie")
        if abs(q[1]) > 1e-6:
            D.member(mirror[to], nm + "r", st, "tie")
    D.member("CH", "HB", "tube64", "boom")
    D.member("CB0", "HL", st, "head")
    D.member("CB3", "HR", st, "head")
    for n in ("HB", "HL", "HR"):
        D.set_stop(n, 0.0)
    for m in D.members:                         # capacity where the nose-down corner crash puts it
        if tuple(sorted((m["a"], m["b"]))) in {tuple(sorted(t)) for t in p["FLOOR_TUBES"]}:
            m["section"] = "tube64"
    # merged groups: every member with both ends in one group is a printed bar of that group's single print
    for g in p.get("MERGE") or ():
        names, keep = g[1], {tuple(sorted(t)) for t in (g[2] if len(g) > 2 else ())}
        for m in D.members:
            if m["a"] in names and m["b"] in names and tuple(sorted((m["a"], m["b"]))) not in keep:
                m["section"] = p.get("BAR", "bar68")
    for n, to in p.get("CORE_MERGE") or ():       # a node printed with the core: its ties to the core's bosses are printed bars
        for m in D.members:
            if {m["a"], m["b"]} in [{n, t} for t in to]:
                m["section"] = p.get("CORE_BAR", p.get("BAR", "bar68"))
    # crush domes: a bumper node at each hull node's centre (a dome's contact force passes through it), joined by the dome's
    # spring, the same in every direction (contact happens on the domes)
    hull_normals(D)
    for n in [n for n, v in D.nodes.items() if v["kind"] == "cage" and capped(n)]:
        q = D.nodes[n]["p"]
        D.node(f"U{n}", q + cap_dir(n, q) * 0.2, "bumper")
    # truss arms: each pod on three rods
    for k in range(4):
        for c_ in [c_ for c_ in p["V2_ARMS"] if V2]:
            D.member(f"P{k}", f"{c_}{k}", p["ARM_SECTION"], "arm")
    for k in ([] if V2 else range(4)):
        D.member(f"P{k}", f"CA{k}", p["ARM_SECTION"], "arm")
        D.member(f"P{k}", f"CS{k}", p["ARM_SECTION"], "arm")
        D.member(f"P{k}", f"K{k}", p["ARM_SECTION"], "arm")
        if p["POD_OUT"]:
            pp = D.nodes[f"P{k}"]["p"]
            bn = min((f"B{j}" for j in range(8)), key=lambda n: np.linalg.norm(D.nodes[n]["p"][:2] - pp[:2]))
            D.member(f"P{k}", bn, "rod3", "arm")

    # ---- clearance of every cage / tie rod to the swept bands
    clear = []
    for m in D.members:
        if m["role"] in ("arm", "boom"):
            if m["role"] == "boom":
                pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
                D.extra["boom_clearance_mm"] = round(min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - 3.0, 2)
            continue
        pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
        sec = SECTIONS[m["section"]]
        rr = np.hypot(sec["w"], sec["h"]) / 2 if sec.get("printed") else sec["d_out"] / 2
        d = min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - rr
        clear.append((d, m["name"]))
    clear.sort()
    D.extra["rod_clearance_min"] = dict(mm=round(clear[0][0], 2), rod=clear[0][1], worst5=[(round(d, 2), n) for d, n in clear[:5]])
    lens = sorted((float(np.linalg.norm(D.nodes[m["a"]]["p"] - D.nodes[m["b"]]["p"])), m["name"]) for m in D.members
                  if not SECTIONS[m["section"]].get("printed"))                   # carbon only (a merged node's bars are printed)
    D.extra["shortest_members"] = [(round(L, 1), n) for L, n in lens[:4]]
    return D, props, p


def swap_plug_x(p):
    """the pack's XT60 stands on the cartridge's top plate over the pack's rear end, 2 mm in from the end wall"""
    PK = p["PACK"]
    return PK["x"] - PK["L"] / 2 + 2.0 + p["SWAP"]["plug"][0] / 2


def swap_geom(p):
    PK, S = p["PACK"], p["SWAP"]
    xs, L, W, zt = PK["x"], PK["L"], PK["W"], PK["ztop"]
    zb = zt - PK["H"]
    walls = {sx: xs + sx * (L / 2 + 2.0) for sx in (1, -1)}          # each end wall's outer face
    return xs, L, W, zt, zb, walls, S


def swap_cartridge(p):
    """the cartridge's half of the fast swap: the plug pocket and two PCTG snap arms (one on each end wall).
    Each arm is a 2.4 x 10 cantilever 3.0 off its end wall, rooted at the soles; a barb at its tip (flat catch face down, a ramp
    on top) snaps over the drone's keeper as the cartridge goes up; a thumb tab low on the arm releases it (push toward the pack)."""
    xs, L, W, zt, zb, walls, S = swap_geom(p)
    t, w, g, b = S["arm_t"], S["arm_w"] / 2, S["gap"], S["barb"]
    zc, bh = S["z_catch"], S["barb_h"]
    out = []
    for sx, xw in walls.items():
        xa, xb = xw + sx * g, xw + sx * (g + t)                         # the arm's inner and outer faces
        lo, hi = min(xa, xb), max(xa, xb)
        out.append(G.box([lo, -w, zb - 2.0], [hi, w, zc + bh]))                                       # the arm
        out.append(G.box([min(xw - sx * 2.0, xb), -w, zb - 2.0], [max(xw - sx * 2.0, xb), w, zb + 1.5]))   # its root on the sole
        xt = xb + sx * b
        out.append(G.hull([G.box([min(xb, xt), -w, zc], [max(xb, xt), w, zc + 1.0]),                  # the barb: catch face at zc,
                           G.box([min(xb, xb - sx * 0.6), -w, zc + bh - 0.6], [max(xb, xb - sx * 0.6), w, zc + bh])]))   # ramp
        xtab = xb + sx * S["tab"]
        out.append(G.box([min(xb - sx * 0.5, xtab), -w, -33.0], [max(xb - sx * 0.5, xtab), w, -30.6]))   # the thumb tab: a 2.4 fin, 3.5 proud
    xp, (px, py, pz) = swap_plug_x(p), S["plug"]
    xe = xs - L / 2
    out.append(G.box([xe - 2.0, -py / 2 - 2.0, zt + 2.0], [xp + px / 2 + 2.0, py / 2 + 2.0, zt + 2.0 + 10.0]))   # the plug's pocket
    return out


def swap_cartridge_cuts(p):
    xs, L, W, zt, zb, walls, S = swap_geom(p)
    xp, (px, py, pz) = swap_plug_x(p), S["plug"]
    return [G.box([xp - px / 2 - 0.1, -py / 2 - 0.1, zt + 2.0], [xp + px / 2 + 0.1, py / 2 + 0.1, zt + 30.0]),   # the plug, 0.1 a side
            G.box([xp - px / 2 + 1.0, -py / 2 + 2.0, zt - 1.0], [xp + px / 2 - 1.0, py / 2 - 2.0, zt + 2.1])]     # its leads down to the pack


def swap_drone_side(p, x0, x1, cy, z0):
    """the core's half: a holder off the rear plate that carries the XT60E1-M (flange down, two screws into bosses) and the rear
    keeper; the front keeper hung from the rails; four short guide fins (lead-ins) on the rails' outer faces"""
    xs, L, W, zt, zb, walls, S = swap_geom(p)
    t, g, b, c = S["arm_t"], S["gap"], S["barb"], S["catch"]
    zc, kh = S["z_catch"], S["keep_h"]
    out = []
    keep = {}
    for sx, xw in walls.items():
        xi = xw + sx * (g + t + 0.5)                                    # the keeper's inner edge: 0.5 clear of the arm
        xo = xi + sx * (b - 0.5 + 3.5)                                  # 2.0 under the barb, 3.5 beyond its tip (a 5.5 x 7 bar)
        keep[sx] = (min(xi, xo), max(xi, xo))
    # front keeper: a bar under the core across the rails, on two posts from the rails
    ka, kb = keep[1]
    out.append(G.box([ka, -cy + 1.0, zc - kh], [kb, cy - 1.0, zc]))
    for sy in (1, -1):
        out.append(G.box([ka, min(sy * (cy - 4.5), sy * (cy - 1.0)), zc - kh], [kb, max(sy * (cy - 4.5), sy * (cy - 1.0)), z0 + 2.0]))
    # rear holder: plate (z_plate) with the XT60E1-M cutout and two screw bosses, side webs to the rear plate, the rear keeper
    xp, (px, py, pz) = swap_plug_x(p), S["plug"]
    fx, fy, fz = S["xt_flange"]
    zface = zt + 2.0 + pz
    zf = zface + S["engaged"] - 4.5
    zp0, zp1 = zf + fz, zf + fz + 3.0
    ra, rb = keep[-1]
    plate = G.rbox([ra, -17.3, zp0], [x0 + 2.0, 17.3, zp1], 1.0)
    bosses = [G.cyl([xp, sy * S["xt_screws"] / 2, zp0], [xp, sy * S["xt_screws"] / 2, zp1 + 1.0], 3.2) for sy in (1, -1)]
    webs = [G.hull([G.box([x0, min(sy * 13.8, sy * 17.3), z0], [x0 + 2.0, max(sy * 13.8, sy * 17.3), zp1]),      # 3 thick, 18 deep at
                    G.box([ra, min(sy * 13.8, sy * 17.3), zp0 - 4.0], [ra + 2.0, max(sy * 13.8, sy * 17.3), zp1])]) for sy in (1, -1)]   # the root
    rkeep = [G.box([ra, -17.3, zc - kh], [rb, 17.3, zc])] + [G.box([ra, min(sy * 13.8, sy * 17.3), zc - kh], [rb, max(sy * 13.8, sy * 17.3), zp1])
                                                            for sy in (1, -1)]   # the bar on two posts under the webs (3.5 thick)
    holder = G.diff(G.union([plate] + bosses + webs + rkeep),
                    [G.box([xp - px / 2 - 0.3, -py / 2 - 0.3, zp0 - 1.0], [xp + px / 2 + 0.3, py / 2 + 0.3, zp1 + 3.0])]
                    + [G.cyl([xp, sy * S["xt_screws"] / 2, zp0 - 1.0], [xp, sy * S["xt_screws"] / 2, zp1 + 3.0], 1.1) for sy in (1, -1)])
    out.append(holder)
    # guide fins: the cartridge's top plate (y +-(W/2 + 2)) slides between them for the last 10 mm; 1 mm lead-in
    yg = W / 2 + 2.0 + 0.2
    for xa_, xb_ in ((xs + 15.0, xs + 25.0), (x0, x0 + 10.0)):
        for sy in (1, -1):
            out.append(G.hull([G.box([xa_, min(sy * yg, sy * (yg + 2.0)), zt - 1.0], [xb_, max(sy * yg, sy * (yg + 2.0)), z0 + 3.0]),
                               G.box([xa_, min(sy * (yg + 1.0), sy * (yg + 2.0)), zt - 3.0], [xb_, max(sy * (yg + 1.0), sy * (yg + 2.0)), zt - 1.0])]))
            out.append(G.box([xa_, min(sy * (cy - 1.0), sy * (yg + 2.0)), z0], [xb_, max(sy * (cy - 1.0), sy * (yg + 2.0)), z0 + 3.0]))
    return out


def strap_tray(p, x0):
    """the pack's tray, printed into the core's underside (step 14): corner guides, the ceiling bars, the two ribs that bound
    the strap's channel; returns its solids and the geometry the page and the checks read"""
    PK, S, C = p["PACK"], p["STRAP"], p["CORE"]
    xs, L, W, zt = PK["x"], PK["L"], PK["W"], PK["ztop"]
    z0 = C["z0"]
    X0, X1, Y = xs - L / 2, xs + L / 2, W / 2
    c, t, gy = S["c"], S["t"], S["gap_y"]
    zc = zt + S["strip"]; zbar = zc + S["bar_t"]; zin = z0 + 0.5; zg = zt - S["guide"]
    cy_ = S.get("c_y", c)                                          # the side guides' clearance (the listing's width)
    yi, yo = Y + cy_, Y + cy_ + t
    xro, xri, xfi, xfo = X0 - c - t, X0 - c, X1 + c, X1 + c + t
    boxes = []                                                     # (name, lo, hi)
    for sy in (1, -1):
        ylo, yhi = sorted([sy * S["rib_y"][0], sy * S["rib_y"][1]])
        boxes.append(("rib", [max(xro, x0), ylo, zc], [xfo, yhi, zin]))                 # under the core: up into its floor
        if xro < x0:
            boxes.append(("rib, rear web", [xro, ylo, zc], [x0 + 0.5, yhi, S["rib_top_rear"]]))   # behind it: up into the CQ lug
    for nm, xa, xb in (("rear bar", X0, X0 + S["end_bar"]), ("front bar", X1 - S["end_bar"], X1)):
        boxes.append((nm, [xa, -yo, zc], [xb, yo, zbar]))
    boxes.append(("middle bar", [xs - S["mid_bar"] / 2, -S["rib_y"][1], zc], [xs + S["mid_bar"] / 2, S["rib_y"][1], zbar]))
    for sy in (1, -1):
        for xe, xa, xb, xin in ((X0, xro, xri, X0 + S["guide_x"]), (X1, xfi, xfo, X1 - S["guide_x"])):
            ylo, yhi = sorted([sy * gy, sy * yo])
            boxes.append(("end guide", [xa, ylo, zg], [xb, yhi, zbar]))                   # the end flange (the strap passes |y| < 12)
            lo_x, hi_x = sorted([xa if xe == X0 else xb, xin])
            ylo, yhi = sorted([sy * yi, sy * yo])
            boxes.append(("side guide", [lo_x, ylo, zg], [hi_x, yhi, zbar]))               # the side flange
            ylo, yhi = sorted([sy * gy, sy * yo])
            boxes.append(("bar to guide", [min(xa, xe), ylo, zc], [max(xb, xe), yhi, zbar]))   # the end bar out to the end flange
    sol = [G.box(lo, hi) for _, lo, hi in boxes]
    # the strap's centreline (a closed loop in the y = 0 plane) and its two edges: over the bars, down the end faces, under the pack
    h = S["s_t"] / 2; zb = zt - PK["H"]
    loop = [[X0 - h, zbar + h], [X1 + h, zbar + h], [X1 + h, zb - h], [X0 - h, zb - h], [X0 - h, zbar + h]]
    paths = [[[round(x, 1), round(sy * S["w"] / 2, 1), round(z, 1)] for x, z in loop] for sy in (1, -1)]
    outl = [[[round(lo[0], 1), round(lo[1], 1)], [round(hi[0], 1), round(lo[1], 1)], [round(hi[0], 1), round(hi[1], 1)],
             [round(lo[0], 1), round(hi[1], 1)]] for _, lo, hi in boxes]
    cap = 2 * S["w"] / 10.0 * S["closure_mm"] / 10.0 * S["hl_N_cm2"]   # two strands, each held by the closure's shear (E)
    info = dict(pack_box=dict(min=[round(X0, 2), -Y, round(zb, 2)], max=[round(X1, 2), Y, zt]), strap_paths=paths, tray_outlines=outl,
                tray_boxes=[dict(name=n, min=[round(v, 2) for v in lo], max=[round(v, 2) for v in hi]) for n, lo, hi in boxes],
                channel=dict(y=[-S["rib_y"][0], S["rib_y"][0]], z=[round(zbar, 2), z0], x=[round(X0, 2), round(X1, 2)]),
                strap=dict(width_mm=S["w"], thickness_mm=S["s_t"], loop_mm=round(2 * (X1 - X0 + 2 * h) + 2 * (zbar - zb + 2 * h), 1),
                           closure_overlap_mm=S["closure_mm"], preload_N=S["preload_N"], k_N_mm=S["k_N_mm"], capacity_N=round(cap, 1),
                           capacity_basis=(f"E: two strands, each held by the hook-and-loop closure in shear, {S['w'] / 10:g} cm x "
                                           f"{S['closure_mm'] / 10:g} cm at {S['hl_N_cm2']:g} N/cm2 (the low end of 7 to 15 for "
                                           "nylon hook-and-loop, worn and loaded fast)"),
                           preload_basis="E: hand-cinched, about 30 N a strand",
                           env=S.get("env"), guide_clear_y_mm=cy_, guide_clear_x_mm=c,
                           guides_apart_mm=round(2 * yi, 2), pack_mm=[PK["L"], PK["W"], PK["H"]]))
    return sol, info


def strap_pack(D, p, xs, z0, mount_g):
    """step 14's pack parts: the strap, the anti-slip strip, the XT60 panel on the core and the pack's plug mated to it"""
    PK, S = p["PACK"], p["STRAP"]
    zt = PK["ztop"]; zb = zt - PK["H"]; xt = S["xt"]
    info = D.extra["pack_mount"]
    D.part("hook-and-loop strap (E)", None, role="bought", material="bought", mass_g=5.0, cg=[xs, 0.0, (zb + zt) / 2 + 2.0], tag="E",
           group="pack", note=(f"20 x 450 mm hook-and-loop strap (parts list: to buy), a {info['strap']['loop_mm']:.0f} mm loop: "
                               "threaded once through the channel over the tray's bars, down both end faces of the pack, closed under "
                               f"it with its tail on itself (at least {S['closure_mm']:.0f} mm of overlap); stays on the drone, opened "
                               "for a swap"))
    D.part("anti-slip strip (E)", None, role="bought", material="bought", mass_g=1.0, cg=[xs, 0.0, zt + S["strip"] / 2], tag="E",
           group="core", note="1 mm EVA or silicone strip under the three ceiling bars: the strap's preload presses the pack on it, "
                              "so it does not rattle in the guides' clearance (2.75 a side for the measured pack)")
    D.bought_box("XT60E1-M (drone side)", [xt - 6.05, -13.55, z0 - 5.5], [xt + 6.05, 13.55, z0 - 2.5], 6.0, color="#f4a261",
                 group="core", note="panel XT60E1-M (dimensions.md M: flange 27.1 x 12.1 x 3.0, screws 20.5 apart), facing down "
                                    "under the core's front floor on its panel plate (two M2.5), ahead of the UBEC; pigtail up into "
                                    "the core")
    D.bought_box("XT60E1-M pins and cups", [xt - 4.05, -7.75, z0 - 2.5], [xt + 4.05, 7.75, z0 + 2.4], 2.0, color="#f4a261",
                 group="core", note="behind the flange: solder cups and the pigtail's ends (E)")
    D.bought_box("XT60 plug", [xt - 4.05, -7.75, z0 - 23.0], [xt + 4.05, 7.75, z0 - 7.0], 4.0, color="#f4a261", group="core",
                 note="the pack's own XT60 (female) on its lead, plugged up into the panel from below (6 mm engaged); the lead runs "
                      "back to the pack's front face beside the strap. Unplugged first, then the strap opened; in flight the panel "
                      "holds it, so it rides on the core")
    D.parts[-1]["swap"] = True; D.parts[-1]["unplug_first"] = True
    info.update(kind="velcro strap", printed_g=round(mount_g, 2), drone_side_g=round(mount_g, 2), cartridge_g=0.0,
                xt60=[round(xt, 2), 0.0, round(z0 - 5.5, 2)],
                xt60_detail=dict(face=[round(xt, 2), 0.0, round(z0 - 5.5, 2)], facing=[0.0, 0.0, -1.0],
                          flange=dict(min=[round(xt - 6.05, 2), -13.55, round(z0 - 5.5, 2)], max=[round(xt + 6.05, 2), 13.55, round(z0 - 2.5, 2)]),
                          plug=dict(min=[round(xt - 4.05, 2), -7.75, round(z0 - 23.0, 2)], max=[round(xt + 4.05, 2), 7.75, round(z0 - 7.0, 2)]),
                          reach="by hand from below, through the bottom ring's opening, ahead of the pack's front end"),
                bought_g=dict(strap=5.0, anti_slip_strip=1.0))


def make_parts(D, props, p):
    """printed solids, bought envelopes, masses, rigid bodies, springs"""
    C, K, PK = p["CORE"], p["KEEL"], p["PACK"]
    A = p["A"]
    x0, x1 = core_x0(p), C["x1"]
    # ---- printed cage nodes; every hull node carries a spherical seat for its TPU crush dome
    caps, rs = [], p["R_S"]
    D.extra["dome_half_angle_deg"] = {}; D.extra["domes"] = {}
    CAMP = p["CAM"]
    cam_apex = np.array([CAMP["x1"] - CAMP["L"] / 2, 0.0, CAMP["zc"]]); cam_cos = np.cos(np.radians(30.0))

    def in_cam(pts):
        w = pts - cam_apex; L = np.linalg.norm(w, axis=1)
        return bool(np.any(w[:, 0] > L * cam_cos))

    def sector(c, u, R, th, n_th=10, n_ph=24):
        e1 = np.cross(u, [0, 0, 1.0])
        e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-6 else np.array([1.0, 0, 0])
        e2 = np.cross(u, e1); out = [c + u * R]
        for t in np.linspace(0, np.radians(th), n_th)[1:]:
            for ph in np.linspace(0, 2 * np.pi, n_ph, endpoint=False):
                out.append(c + R * (np.cos(t) * u + np.sin(t) * (np.cos(ph) * e1 + np.sin(ph) * e2)))
        return np.array(out)
    for n, v in D.nodes.items():
        if v["kind"] == "cage" and not n.startswith("P"):
            extra = []
            if capped(n):
                c = v["p"]; u = cap_dir(n, c); g = dict(p["DOMES"][n[0]]); Rm = G._rot_z_to(u)
                coll = []                                           # socket collars: (axis, radius, length from the centre)
                for k, w, sec in D.dirs_at(n):
                    rc = np.hypot(sec["w"], sec["h"]) / 2 if sec.get("printed") else sec["bore"] / 2 + sec["wall"]
                    L = D.stops.get((k, n), 3.0) + sec.get("depth", 12.0) if not sec.get("printed") else 30.0
                    coll.append((w, rc, L))
                # the half-angle: the dome and its foot ring clear of every socket collar by 0.5 mm, up to the ring's th_max
                th = g["th_max"]
                while True:
                    ok = all(np.arccos(np.clip(np.dot(u, w), -1, 1)) - np.arcsin(min(1.0, (rc + 0.5) / rs)) >= np.radians(th) - 1e-9
                             for w, rc, _ in coll)
                    if ok:
                        Pd = DG2.profile_points(g["R"], th, rs) @ Rm.T
                        for w, rc, L in coll:
                            t = Pd @ w; perp = np.linalg.norm(Pd - np.outer(t, w), axis=1)
                            if np.any((t > -0.5) & (t < L) & (perp < rc + 0.5)):
                                ok = False; break
                    if ok:
                        break
                    th -= 1.0
                    assert th >= 20.0, f"{n}: dome half-angle under 20 deg (collars too close)"
                # DOME_SINK (the domes study, Spark 3 Dec: "the numper sink into the nodes more"): the dome and its seat move in
                # along the axis by that share of the dome's height (crown to the seat's apex), so the crown stands that much
                # less proud of the node. The dome then wraps the node's hub and collars: each collar and rod cuts a slot up into
                # it, open at the dome's foot so it slides on along its axis (the cut below). The seat's apex stays the crush
                # stop until it sinks under the hub (ap - sink < the hub's radius): there the hub takes over and the stroke
                # shortens
                fs = float(p.get("DOME_SINK", 0.0))
                hsink = lambda R_: fs * (R_ - DD.shape(R_, th, rs)["apex"])
                # a dome in the camera's field drops in R until its crown sector is clear of it
                while in_cam(sector(c - u * hsink(g["R"]), u, g["R"], DD.shape(g["R"], th, rs)["cover_deg"])):
                    g["R"] -= 2.5
                    assert g["R"] >= 12.5, f"{n}: no dome clears the camera field"
                sink = hsink(g["R"]); cd = c - u * sink
                hub_r = max(rc for _, rc, _ in coll)
                ap = DD.shape(g["R"], th, rs)["apex"]
                stop = max(0.0, sink + hub_r - ap)                # how far the hub stands over the sunk seat's apex
                law = DD.law(g["R"], th, rs, g["rho"])
                if stop > 0:                                      # the lattice law with its core that much higher (E)
                    r_eff = 0.5 * (rs + ap) + stop
                    law = [list(q) for q in DM.thin(DM.lattice(g["R"], min(th, DD.shape(g["R"], th, rs)["cover_deg"]), r_eff, g["rho"])[0], 12)]
                g.update(th=th, mass=round(DD.mass(g["R"], th, rs, g["rho"], g["walls"]), 2), law=law,
                         axis=[round(float(a), 4) for a in u],           # the crown's direction (swapcheck: the floor off it)
                         sink=round(float(sink), 2), hub_r=round(float(hub_r), 2),
                         stroke=round(float(g["R"] - max(ap, sink + hub_r)), 2),   # crown to the hard stop under it
                         proud_node=round(float(g["R"] - sink - hub_r), 2))      # crown over the node's hub
                D.extra["dome_half_angle_deg"][n] = round(float(th), 1)
                D.extra["domes"][n] = g
                T4 = np.eye(4); T4[:3, :3] = Rm; T4[:3, 3] = cd
                extra.append(DG2.seat(th, rs).transform(T4[:3, :]))               # the PCTG cone boss and foot ring the dome sits on
                seat_T = T4
                key = f"tpu_dome_R{g['R']:.1f}_{th:.0f}deg_{g['rho'] * 100:.0f}pct".replace(".", "_")   # one file per print
                local = DG2.solid(g["R"], th, rs)
                caps.append((n, local.transform(T4[:3, :]), (key, local, T4), g))
                if sink > 0:                                      # the slots: every collar, the hub and every rod swept out
                    Ls = g["R"] + 30.0                            # along -u past the dome's foot (the dome slides on along u)
                    cut = [G.hull([G.sphere(c, hub_r + 0.3), G.sphere(c - u * Ls, hub_r + 0.3)])]
                    for k_, w, sec in D.dirs_at(n):
                        rc_ = np.hypot(sec["w"], sec["h"]) / 2 if sec.get("printed") else sec["bore"] / 2 + sec["wall"]
                        L_ = D.stops.get((k_, n), 3.0) + sec.get("depth", 12.0) if not sec.get("printed") else 30.0
                        a_, b_ = c, c + w * L_
                        cut.append(G.hull([G.cyl(a_, b_, rc_ + 0.3, seg=28), G.cyl(a_ - u * Ls, b_ - u * Ls, rc_ + 0.3, seg=28)]))
                        if not sec.get("printed"):
                            ro = sec.get("d_out", sec["bore"] - 0.2) / 2 + 0.3
                            e_ = c + w * (g["R"] + 10.0)
                            cut.append(G.hull([G.cyl(b_, e_, ro, seg=24), G.cyl(b_ - u * Ls, e_ - u * Ls, ro, seg=24)]))
                    dm = G.diff(caps[-1][1], cut)
                    vol0 = caps[-1][1].volume()
                    g["mass"] = round(g["mass"] * dm.volume() / max(vol0, 1e-9), 2)
                    g["slot_cut_pct"] = round(100.0 * (1 - dm.volume() / max(vol0, 1e-9)), 1)
                    caps[-1] = (n, dm, None, g)
            s = D.build_node(n, extra=extra, **NODE_KW)
            # a sunk seat's ring sits among the socket necks: under two necks it can close a pocket the outside reaches only
            # through a crack (the gate's voxels call it sealed, B1 and B5 at 1/2): checked as the gate checks it
            sealed = (lambda s_: DG2.inner_shells(s_) or DG2.sealed_voids(s_)) if p.get("DOME_SINK") else DG2.inner_shells
            if capped(n) and sealed(s):                           # the cone root grazes a collar: a sphere root meets them all square
                D.extra.setdefault("seat_sphere_root", []).append(n)
                extra[-1] = DG2.seat(th, rs, root="sphere").transform(seat_T[:3, :])
                s = D.build_node(n, extra=extra, **NODE_KW)
                left = sealed(s)
                for root_, t_ in (("sphere", 2.6), ("cone", 2.6), ("sphere", 3.0), ("cone", 3.0)) if left and p.get("DOME_SINK") else ():
                    extra[-1] = DG2.seat(th, rs, t=t_, root=root_).transform(seat_T[:3, :])   # a sunk seat's ring sits among the
                    s = D.build_node(n, extra=extra, **NODE_KW)                               # collars: a thicker ring meets them
                    left = sealed(s)                                                          # elsewhere
                    if not left:
                        D.extra.setdefault("seat_ring_t", {})[n] = [root_, t_]
                        break
                if left and p.get("DOME_SINK"):                   # last: full collars from the hub (no necks to close a pocket)
                    extra[-1] = DG2.seat(th, rs).transform(seat_T[:3, :])
                    s = D.build_node(n, extra=extra, **dict(NODE_KW, neck_r=None))
                    left = sealed(s)
                    if not left:
                        D.extra.setdefault("seat_full_collars", []).append(n)
                        D.extra["seat_sphere_root"].remove(n)     # (its seat is the plain one again)
                assert not left, f"{n}: seat still leaves a sealed sliver {left}"
            if capped(n) and caps and caps[-1][0] == n and caps[-1][2] is None:
                ov = float((caps[-1][1] ^ s).volume())          # a sunk dome: its slots should clear the node
                if ov > 0.5:                                      # a node feature they miss (a tie's wider collar, a neck): the
                    seg_ = G.cyl([0.0, 0.0, 0.0], -cap_dir(n, v["p"]) * (caps[-1][3]["R"] + 30.0), 0.05, seg=6)   # node swept
                    v0_ = caps[-1][1].volume()
                    caps[-1] = (n, caps[-1][1] - s.minkowski_sum(seg_), None, caps[-1][3])                        # out along -u
                    caps[-1][3]["mass"] = round(caps[-1][3]["mass"] * caps[-1][1].volume() / max(v0_, 1e-9), 2)
                    ov = float((caps[-1][1] ^ s).volume())
                caps[-1][3]["node_overlap_mm3"] = round(ov, 2)
            if any(n in g[1] for g in p.get("MERGE") or ()) or any(n == g[0] for g in p.get("CORE_MERGE") or ()):
                continue                                         # printed with its group below (or with the core)
            row = D.part(f"node {n}", s, role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da")
            ld = [w for _, w, _ in D.dirs_at(n)] + ([cap_dir(n, v["p"])] if capped(n) else [])
            row["print_down"] = print_down(ld)                   # the rods' axes and the dome's crush axis along the layers
    for g in p.get("MERGE") or ():
        gname, names = g[0], g[1]
        links = [m for m in D.members if m["a"] in names and m["b"] in names and SECTIONS[m["section"]].get("printed")]
        bars = [D.bar(m["a"], m["b"]) for m in links]
        solid = G.union([D.node_solids[n] for n in names] + bars)
        bores = []                                               # re-cut every socket bore of the group (a bar may cross one)
        for n in names:
            c = D.nodes[n]["p"]
            for k, u, sec in D.dirs_at(n, printed=False):
                rs = D.stops[(k, n)]
                bores.append(G.cyl(c + u * rs, c + u * (rs + sec["depth"] + 1.0), sec["bore"] / 2, seg=28))
        solid = G.diff(solid, bores)
        row = D.part(gname, solid, role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da",
                     note=f"one print for the close nodes {', '.join(names)}: {len(bars)} printed 6 x 6 bars between them in place "
                          f"of rods; every rod out of it keeps its socket")
        row["nodes"] = list(names)
        row["print_down"] = print_down([w for n in names for _, w, _ in D.dirs_at(n)])
        # downwash Cd: the node bodies as every node (1.0), the bars' plan footprints as a sharp square bar face on (plate, 2.0)
        sec = SECTIONS[p.get("BAR", "bar68")]; hw = sec["w"] / 2
        polys = []
        for m in links:
            a, b = np.asarray(D.nodes[m["a"]]["p"], float), np.asarray(D.nodes[m["b"]]["p"], float)
            d = (b - a)[:2]; L = float(np.hypot(*d))
            if L < 1e-6:
                continue
            t = d / L; nrm = np.array([-t[1], t[0]]) * hw
            polys.append([list(a[:2] + nrm), list(b[:2] + nrm), list(b[:2] - nrm), list(a[:2] - nrm)])
        row["cd_kind"] = "node"; row["cd_rest_label"] = "node"
        row["cd_regions"] = [dict(label="node bodies", kind="node", circles=[[float(D.nodes[n]["p"][0]), float(D.nodes[n]["p"][1]), 8.0] for n in names]),
                             dict(label="printed bars", kind="plate", polygons=polys)]
    for n, dome, share, g in caps:
        row = D.part(f"dome {n}", dome, role="cage", material=p.get("DOME_MAT", "tpu"), printed=True, group="crush domes", color="#3a7bd5",
               mass_g=g["mass"], share=share,
               note=("foaming TPU printed unfoamed (about 190 C, wall 1.20 g/cm3: the same crush law as TPU 95A, E): "
                     if p.get("DOME_MAT") == "tpu_foam" else "") + f"TPU 95A crush dome R {g['R']:.1f}, {g['th']:.0f} deg, {g['rho'] * 100:.0f} % gyroid, {g['walls']} wall: a sphere "
                    "centred on the node (a hit's force passes through the node centre, so it bends nothing), printed crown up on its "
                    "foot ring with no supports, snapped over the node's cone boss and bonded (770 primer + 401 CA). Crush law and "
                    "mass from the domes study (E: the drop test sets the infill)")
        row["print_down"] = [round(-float(c), 3) for c in g["axis"]]   # its foot ring on the bed, crown up
    # ---- pods: solid motor pad + three sockets under it
    for k in range(4):
        n = f"P{k}"; c = D.nodes[n]["p"]
        pad_top = p["PROP_Z"] - p["MOTOR_H"]
        pad = G.cyl([c[0], c[1], pad_top - p["PAD_T"]], [c[0], c[1], pad_top], p["PAD_R"])
        web = G.cyl(c, [c[0], c[1], pad_top - p["PAD_T"] + 0.5], 6.0)
        s = D.build_node(n, extra=[pad, web], **(dict(NODE_KW, hub_extra=p.get("POD_HUB_EXTRA", NODE_KW.get("hub_extra", 0.5)))
                                                  if LIGHT else {}))
        cuts = [G.cyl([c[0], c[1], pad_top - 3.0], [c[0], c[1], pad_top + 1], 3.6)]
        for a in range(4):
            ang = np.pi / 4 + a * np.pi / 2
            q = [c[0] + 8.5 * np.cos(ang), c[1] + 8.5 * np.sin(ang)]
            cuts.append(G.cyl([q[0], q[1], pad_top - p["PAD_T"] - 1], [q[0], q[1], pad_top + 1], 1.1))
        s = G.diff(s, cuts)
        D.part(f"motor pod {k + 1}", s, role="structure", material=p.get("POD_MAT", "pctg"), printed=True, group="pods", color="#e8e4da",
               note=f"motor pad {p['PAD_T']:g} mm on its floor rods: M2 x {int(round(p['PAD_T'] + 2.5))} on the 16 mm diagonal, shaft relief")
    # ---- core: corner columns, end plates, rails, FC deck, a floor that runs aft to the floating seat, the arm / tie sockets.
    # Inside, on the floor: the UBEC; above it the Radxa (ports out of the -y side, over the rail); on the deck the FC.
    cy, z0, z1 = C["y"], C["z0"], C["z1"]
    xs = PK["x"]
    # Skeleton (every hub sits on >= 4 mm stock, so no boss hangs on a 2 mm skin): four 4 x 4 corner columns, a 4 mm frame
    # round each end plate (top bar, bottom bar), 4 x 6 bottom rails, a 4 mm bar under the floor through the seat's cone,
    # and a 3.8 mm grid on the deck (two bars under the FC's posts, the rear tie's cross bar, the side lugs) tied to the
    # front frame. The deck, the floor and the end plates are 2 mm skins between them.
    sol = []
    for xa, xb in ((x1 - 4, x1), (x0, x0 + 4)):
        for ya, yb in ((cy - 4, cy), (-cy, -cy + 4)):
            sol.append(G.rbox([xa, ya, z0], [xb, yb, z1], 1.5))
    for xa, xb in ((x1 - 2, x1), (x0, x0 + 2)):                       # end plates: carry the end sockets, a slot for air and leads
        sol.append(G.diff(G.rbox([xa, -cy, z0], [xb, cy, z1], 1.0), [G.rbox([xa - 1, -cy + 6, z0 + 13.0], [xb + 1, cy - 6, z1 - 4.0], 1.0)]))
    for xa, xb in ((x1 - 4, x1), (x0, x0 + 5)):                       # end frames: top bar and bottom bar (the arm and keel hubs)
        sol.append(G.rbox([xa, -cy, z1 - 4.0], [xb, cy, z1], 1.0))
        sol.append(G.rbox([xa, -cy, z0], [xb, cy, z0 + 6.5], 1.0))
    xd0 = -22.0
    deck = G.diff(G.rbox([xd0, -cy, z1 - 2.0], [x1, cy, z1], 1.0),
                  [G.rbox([xd0 + 5, 5.0, z1 - 3], [x1 - 5, cy - 5, z1 + 1], 2), G.rbox([xd0 + 5, -(cy - 5), z1 - 3], [x1 - 5, -5.0, z1 + 1], 2)])
    deck_ties = [G.rbox([x0, sy * cy - (4.0 if sy > 0 else 0), z1 - 2.0], [xd0 + 1, sy * cy + (0 if sy > 0 else 4.0), z1], 1.0)
                 for sy in (1, -1)]
    xr2 = p["TIE_X_REAR"]
    zg = z1 + 1.8                                                      # the deck grid's top: 0.2 under the FC's grommet plane
    grid = [G.rbox([xr2 - 3.5, min(sy * 4.0, sy * 9.0), z1 - 2.0], [x1, max(sy * 4.0, sy * 9.0), zg], 1.0) for sy in (1, -1)]   # inboard of the FC posts' M3 holes; 1 mm into the deck strip, so no sealed sliver at the window edge
    grid.append(G.rbox([xr2 - 3.5, -9.0, z1 - 2.0], [xr2 + 3.5, 9.0, zg], 1.0))                          # the rear tie's cross bar
    floor = G.diff(G.rbox([x0, -cy, z0], [x1, cy, z0 + 2.0], 1.0),
                   [G.rbox([xs + 16, -cy + 6, z0 - 1], [x1 - 7, cy - 6, z0 + 3], 3)])
    seat_bar = G.rbox([xs - 5, -cy, z0 - 2.0], [xs + 5, cy, z0 + 2.0], 1.0)   # under the floor, through the cone's root
    rails = [G.rbox([x0, sy * cy - (4.0 if sy > 0 else 0), z0], [x1, sy * cy + (0 if sy > 0 else 4.0), z0 + 6.0], 1.0) for sy in (1, -1)]
    cs_pads = [G.rbox([D.nodes[f"CS{k}"]["p"][0] - 5, sy * cy - (4.5 if sy > 0 else 0), z0],
                      [D.nodes[f"CS{k}"]["p"][0] + 5, sy * cy + (0 if sy > 0 else 4.5), z0 + 11], 1.0)
               for k, (sx, sy) in enumerate(QUADS) if f"CS{k}" in D.nodes]
    fc_posts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 2], [sx * 12.75, sy * 12.75, z1 + 2], 4.0) for sx in (1, -1) for sy in (1, -1)]
    # roof tie bosses: drawn posts (6 x 6) from the grid up to each boss
    cr = [D.nodes[f"CR{k}"]["p"] if f"CR{k}" in D.nodes else None for k in range(4)]
    tie_posts = [G.rbox([cr[0][0] - 3, -3, min(z1 - 4, cr[0][2] - 3)], [cr[0][0] + 3, 3, max(z1, cr[0][2])], 1.0),
                 G.rbox([cr[2][0] - 3, -3, min(z1 - 2, cr[2][2] - 3)], [cr[2][0] + 3, 3, max(z1, cr[2][2])], 1.0)] \
        if p.get("HUB_TIES", True) else []
    for k in [k for k in (1, 3) if cr[k] is not None]:
        sy = np.sign(cr[k][1])
        lo_y, hi_y = sorted([sy * 4.0, cr[k][1] + sy * 3])
        tie_posts.append(G.rbox([-3, lo_y, z1 - 2], [3, hi_y, zg], 1.0))                         # lug out from the grid past the FC
        lo_y, hi_y = sorted([cr[k][1] - 3, cr[k][1] + 3])
        tie_posts.append(G.rbox([-3, lo_y, z1 - 2], [3, hi_y, cr[k][2]], 1.0))                  # post up to the boss
    # the floating seat's male cone under the floor (the cartridge carries the female cone)
    zh0 = PK["ztop"] + 2.0; slope = 2.8 / 2.6
    rm = lambda z: 5.6 + (z - zh0) * slope - 0.2
    zct = zh0 + (0.8 if FAST_SWAP else 0.3)                        # the cone's tip (0.3 over the fast swap's 2.5 top plate)
    cone = G.cyl([xs, 0, zct], [xs, 0, z0 + 1.0], rm(zct), rm(z0 + 1.0))   # up into the floor
    flow_land = G.union([G.rbox([x1 - 4, -9, z0 - 3.5], [x1 + 29, 9, z0 - 1.5], 1.0),
                         G.rbox([x1 - 4, -9, z0 - 3.5], [x1, 9, z0 + 2], 1.0)])            # the flow sensor's shelf off the floor
    cbz, cby = p["CB_REAR"]["z"], p["CB_REAR"]["y"]
    cbx = x0 + p["CB_REAR"]["dx"]
    lugs = [G.rbox([cbx - 4.0, min(sy * (cy - 4.0), sy * cby), cbz - 4.0], [cbx + 4.0, max(sy * (cy - 4.0), sy * cby), cbz + 4.0], 1.0)
            for sy in (1, -1)] if p.get("KEEL") or p.get("KEEL_LUGS", "box_case" not in STEPS) else []   # 8 x 8 lugs off
                                                                        # the rear corner columns to the keel ties (step 11: none
                                                                        # with no keel, 0.7 g; KEEL_LUGS true keeps them, as the
                                                                        # box pass's first variant rows were built)
    for nm, q, _, *lug in p.get("CORE_TIES") or ():   # box: a node off the core's faces stands on an 8 x 8 lug from the nearest
        if lug and not lug[0]:                       # face of the core's box (a 4th item False: the node sits on a printed part of
            continue                                 # the core outside that box, the rear holder's plate, and fuses into it)
        for qq in ([q, [q[0], -q[1], q[2]]] if abs(q[1]) > 1e-6 else [q]):
            qq = np.asarray(qq, float); c = np.clip(qq, [x0, -cy, z0], [x1, cy, z1])
            if np.linalg.norm(qq - c) > 2.0:
                lugs.append(G.hull([G.box(c - 4.0, c + 4.0), G.box(qq - 4.0, qq + 4.0)]))
    sol += [deck, floor, flow_land] + ([] if STRAP else [seat_bar, cone]) + deck_ties + grid + rails + cs_pads + fc_posts + tie_posts + lugs
    mount = []                                                   # the pack mount's printed solids on the drone (for its grams)
    if FAST_SWAP:
        mount = swap_drone_side(p, x0, x1, cy, z0) + [seat_bar, cone]
        sol += mount[:-2]
    xt_cuts = []
    if STRAP:                                                    # step 14: the tray under the core and the XT60's panel plate
        tray, tinfo = strap_tray(p, x0)
        S = p["STRAP"]; xt = S["xt"]
        xt_plate = G.rbox([xt - 8.5, -cy, z0 - 2.5], [xt + 8.5, cy, z0 + 0.5], 1.0)   # under the floor's window, rail to rail
        xt_cuts = [G.box([xt - 4.3, -8.0, z0 - 3.5], [xt + 4.3, 8.0, z0 + 1.5])] + \
                  [G.cyl([xt, sy * 10.25, z0 - 3.5], [xt, sy * 10.25, z0 + 1.5], 1.1) for sy in (1, -1)]   # its body, two M2.5
        cq_lugs = [l for l in lugs[-2:]] if any(t[0] == "CQ" for t in p.get("CORE_TIES") or ()) else []
        mount = tray + [xt_plate] + cq_lugs
        sol += tray + [xt_plate]
        D.extra["pack_mount"] = dict(tinfo, xt_plate=dict(min=[xt - 8.5, -cy, z0 - 2.5], max=[xt + 8.5, cy, z0 + 0.5]))
    for n, v in D.nodes.items():
        if v["body"] == "core" and D.dirs_at(n, printed=False):   # (the box leaves the keel's lugs bare; a boss whose only member
            sol.append(D.build_node(n))                           # is a printed bar is that bar's end in the core)
    merged, merged_bores, merged_g = [], [], {}
    for n, to in p.get("CORE_MERGE") or ():                      # step 15: a cage node printed with the core, its ties as bars
        bars_ = [D.bar(n, t) for t in to]
        merged += [D.node_solids[n]] + bars_
        merged_g[n] = round((float(D.node_solids[n].volume()) + 0.5 * sum(float(b_.volume()) for b_ in bars_)) * PCTG_RHO, 2)
        D.extra.setdefault("core_merge", []).append(dict(
            node=n, into="core", ties=list(to), bar=p.get("CORE_BAR", p.get("BAR", "bar68")), node_g=round(float(D.node_solids[n].volume()) * PCTG_RHO, 2),
            bars_g=[round(float(b_.volume()) * PCTG_RHO, 2) for b_ in bars_],
            bars_mm=[round(float(np.linalg.norm(D.nodes[n]["p"] - D.nodes[t]["p"])), 1) for t in to]))
        c = D.nodes[n]["p"]
        for k, u, sec in D.dirs_at(n, printed=False):            # its own sockets re-cut (a bar may cross one)
            rs_ = D.stops[(k, n)]
            merged_bores.append(G.cyl(c + u * rs_, c + u * (rs_ + sec["depth"] + 1.0), sec["bore"] / 2, seg=28))
    core = G.union(sol + merged)
    cuts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 3], [sx * 12.75, sy * 12.75, z1 + 4], 1.6) for sx in (1, -1) for sy in (1, -1)]
    core = G.diff(core, cuts + xt_cuts)
    rebore = []
    for k, m in enumerate(D.members):
        if SECTIONS[m["section"]].get("printed"):
            continue                                             # (a merged node's printed bar: no bore)
        for end in ("a", "b"):
            n = m[end]
            if D.nodes[n]["body"] == "core":
                other = m["b" if end == "a" else "a"]
                pa, pb = D.nodes[n]["p"], D.nodes[other]["p"]
                u = (pb - pa) / np.linalg.norm(pb - pa)
                st = D.stops.get((k, n), 4.0)
                rebore.append(G.cyl(pa + u * st, pa + u * (st + SECTIONS[m["section"]]["depth"] + 6), SECTIONS[m["section"]]["bore"] / 2))
    core = G.diff(core, rebore + merged_bores)
    row = D.part("core", core, role="structure", material="pctg", printed=True, group="core", color="#e8e4da",
                 note="FC deck on M3 posts, UBEC floor, Radxa bay, end plates, " + (
                     "the pack's tray underneath (corner guides, ceiling bars, the strap's channel), the XT60's panel plate, "
                     if STRAP else "the floating seat's cone, ") + "16 sockets, boom socket" + "".join(
                     f"; the roof hub {n} printed with it on {len(to)} {SECTIONS[p.get('CORE_BAR', p.get('BAR', 'bar66'))]['w']:g} x "
                     f"{SECTIONS[p.get('CORE_BAR', p.get('BAR', 'bar66'))]['h']:g} bars up from the tie bosses {', '.join(to)} (step 15)"
                     for n, to in p.get("CORE_MERGE") or ()))
    if merged_g:                                                 # the merged nodes: their sockets and bars are this part's
        row["nodes"] = [x for n, to in p["CORE_MERGE"] for x in (n,) + tuple(to)]   # (tests/layers.py), their own grams their
        row["merged_g"] = merged_g                                                    # nodes' (bodies())
    if STRAP:
        row["print_down"] = [0.0, 0.0, -1.0]                     # tray and floor down: the guides, bars and ribs carry their loads in
        # bending along x and y, in the layers; the rear webs carry the CQ lugs' loads along x, in the layers
    mount_g = round(float(G.union(mount).volume()) * PCTG_RHO, 2) if mount else 0.0
    # ---- floating pack: cartridge (top plate with the female cone hub, end walls, soles) + two TPU slings
    L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zb = zt - H
    if STRAP:
        strap_pack(D, p, xs, z0, mount_g)
    else:
        hub = G.diff(G.cyl([xs, 0, zt], [xs, 0, zt + 4.5], 12.0),
                     [G.cyl([xs, 0, zh0], [xs, 0, zt + 4.6], 5.6, 5.6 + (zt + 4.6 - zh0) * slope)])
        cart = G.union([
            G.diff(G.rbox([xs - L / 2 - 2, -W / 2 - 2, zt], [xs + L / 2 + 2, W / 2 + 2, zt + (2.5 if FAST_SWAP else 2.0)], 1.0),
                   [G.rbox([xs + sx * 13, -W / 2 + 6, zt - 1], [xs + sx * (L / 2 - 6), W / 2 - 6, zt + 3], 3) if sx > 0 else
                    G.rbox([xs - L / 2 + 6, -W / 2 + 6, zt - 1], [xs - 13, W / 2 - 6, zt + 3], 3) for sx in (1, -1)]),
            hub,
            G.box([xs - L / 2 - 2, -W / 2 - 2, zb - 2.0], [xs - L / 2 + 8, W / 2 + 2, zb]),
            G.box([xs + L / 2 - 8, -W / 2 - 2, zb - 2.0], [xs + L / 2 + 2, W / 2 + 2, zb]),
        ] + [G.box([xs + sx * L / 2 + (0 if sx > 0 else -2.0), -W / 2 - 2, zb - 2], [xs + sx * L / 2 + (2.0 if sx > 0 else 0), W / 2 + 2, zt + 2])
             for sx in (1, -1)])
        if LIGHT:                                    # a window in each end wall (a 4 mm frame left round it)
            cart = G.diff(cart, [G.rbox([xs + sx * L / 2 - 3.0, -W / 2 + 4.0, zb + 4.0], [xs + sx * L / 2 + 3.0, W / 2 - 4.0, zt - 4.0], 1.5)
                                 for sx in (1, -1)])
        if FAST_SWAP:
            cart = G.diff(G.union([cart] + swap_cartridge(p)), swap_cartridge_cuts(p))
        crow = D.part("pack cartridge", cart, role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
               note=("the pack's sled, on the pack through its charges: female cone hub, the pack's XT60 clamped in a pocket on the rear "
                     "end, a snap arm with a thumb tab on each end wall (squeeze the two tabs, pull down; push up until both click)")
               if FAST_SWAP else "the pack's sled: top plate with the female cone hub, two end walls, soles; one hook-and-loop strap round it")
        slings = []
        for sx in ([] if FAST_SWAP else (1, -1)):
            xc = xs + sx * 9.0                       # both inside the core's length (they hook over its rails)
            slings.append(G.union([G.rbox([xc - 5, sy * (W / 2 + 2) - (0 if sy > 0 else 2.4), zb - 4.4],
                                          [xc + 5, sy * (W / 2 + 2) + (2.4 if sy > 0 else 0), z0 - 0.5], 0.6) for sy in (1, -1)]
                                  + [G.rbox([xc - 5, -W / 2 - 4.4, zb - 4.4], [xc + 5, W / 2 + 4.4, zb - 2.0], 0.6)]))   # 2.4 TPU strips
        for nm, sl in zip(("front", "rear"), slings):
            D.part(f"TPU sling {nm} (floating seat)", sl, role="structure", material="tpu", printed=True, group="pack", color="#3a7bd5",
                   note="TPU 95A sling under the pack, hooked over the core's rail edges and preloaded: the two pull the cartridge's cone "
                        "hub onto the core's cone; in a crash they stretch and the pack strokes")
        D.extra["pack_mount"] = dict(kind="snap cartridge" if FAST_SWAP else "cone seat and slings",
                                     printed_g=round(mount_g + crow["mass_g"] + sum(r["mass_g"] for r in D.parts
                                                                                   if r["name"].startswith("TPU sling")), 2),
                                     drone_side_g=mount_g, cartridge_g=crow["mass_g"])
    D.bought_box("battery 4S 1500", [xs - L / 2, -W / 2, zb], [xs + L / 2, W / 2, zt], PK["m"], color="#2d6a4f", group="pack",
                 note="70 x 33 x 32, 165 g + lead 10 (dimensions.md A)")
    D.parts[-1]["swap"] = True
    if not STRAP:
        D.part("hook-and-loop strap (E)", None, role="bought", material="bought", mass_g=5.0, cg=[xs, 0.0, (zb + zt) / 2], tag="E",
               group="pack", note="one strap round the pack and its sled (as v5: 5 g)" + ("; stays on through charges, never threaded "
                                                                                         "at the drone" if FAST_SWAP else ""))
    # ---- electronics, v5's board sizes (dimensions.md H): FC on the deck, the Radxa and the UBEC stacked in the core
    D.bought_box("FC MicoAir743 AIO", [-18, -18, z1 + 2], [18, 18, z1 + 10], 10.0, color="#1b4332",
                 note="36 x 36 x 8 on four M3 posts (2 mm), USB-C at the tail: reached over the rear deck")
    D.bought_box("Radxa Zero 3W", [-45, -15.5, z1 - 9.9], [20, 15.5, z1 - 2.3], 10.0, color="#264653",
                 note="65 x 30 x 7.6 (dimensions.md H), component side up, ports out of the -y side over the rail")
    D.bought_box("UBEC 5 V", [x0 + 5.5, -8.5, z0 + 2.5], [x0 + 66.5, 8.5, z0 + 10.5], 15.0, color="#6c757d",
                 note="17 x 61 x 8 (v5's envelope), taped to the floor")
    D.bought_box("XR2 receiver", [x0 + 5.5, 9.0, z0 + 2.5], [x0 + 19.5, 13.4, z0 + 5.5], 1.0, color="#6c757d",
                 note="antennas out of the rear plate's window, clear of the carbon")
    if FAST_SWAP:
        xp, (px, py, pz) = swap_plug_x(p), p["SWAP"]["plug"]
        zface = PK["ztop"] + 2.0 + pz                                    # the pack plug's face (it stands on the cartridge's top plate)
        D.bought_box("XT60 plug", [xp - px / 2, -py / 2, PK["ztop"] + 2.0], [xp + px / 2, py / 2, zface], 4.0, color="#f4a261",
                     group="pack", note="the pack's own XT60 (female), clamped upright in the cartridge's pocket, face up")
        D.parts[-1]["swap"] = True
        fx, fy, fz = p["SWAP"]["xt_flange"]
        zf = zface + p["SWAP"]["engaged"] - 4.5                          # flange underside: the plug's face 1.5 under it, 6.0 engaged
        D.bought_box("XT60E1-M (drone side)", [xp - fx / 2, -fy / 2, zf], [xp + fx / 2, fy / 2, zf + fz], 6.0, color="#f4a261",
                     group="core", note="panel XT60E1-M (dimensions.md M: flange 27.1 x 12.1 x 3.0, screws 20.5 apart), facing down "
                                        "on the core's rear holder; pigtail through the rear plate's slot")
        D.bought_box("XT60E1-M pins and cups", [xp - px / 2, -py / 2, zf + fz], [xp + px / 2, py / 2, zf + fz + 5.0], 2.0,
                     color="#f4a261", group="core", note="behind the flange: solder cups and the pigtail's ends (E)")
    elif not STRAP:
        D.bought_box("XT60 plug", [x0 - 10, -4, PK["ztop"] + 2.5], [x0, 4, PK["ztop"] + 9.5], 4.0, color="#f4a261",
                     note="on the pack's lead behind the rear face, under the rear arm sockets")
    # the same allowances v5's manifest carries (its mass_extras), so the two masses compare like for like
    D.part("screws, inserts, tape (E)", None, role="bought", material="bought", mass_g=9.0, cg=[(x0 + x1) / 2, 0.0, (z0 + z1) / 2],
           tag="E", group="core", note="M2 / M3 screws and inserts, tape (as v5: 9 g)")
    D.part("camera USB lead and plug (E)", None, role="bought", material="bought", mass_g=8.5,
           cg=[(10 + p["CAM"]["x1"] - 19.5) / 2, -10.0, z0 - 1.0], tag="E", group="core",
           note="from the Radxa's port along the boom to the camera (as v5: 8.5 g)")
    D.part("SG90 lead (E)", None, role="bought", material="bought", mass_g=1.5, cg=[(x1 + p["HEAD"]["xr"]) / 2, 5.0, z0], tag="E",
           group="core", note="along the boom to the FC's servo output")
    # ---- head (v5's layout: the servo behind the camera, the camera in a cradle that tilts on the servo's shaft): the head
    # frame carries the boom's and the two truss rods' sockets, the servo's saddle and the cradle's right-hand pivot
    H, CAM = p["HEAD"], p["CAM"]
    cx0, cx1, zc = CAM["x1"] - CAM["L"], CAM["x1"], CAM["zc"]
    tx = H["tilt_x"]
    def collar(n, other, sec):
        c = D.nodes[n]["p"]; o = D.nodes[other]["p"]; u = (o - c) / np.linalg.norm(o - c); S = SECTIONS[sec]
        return (G.cyl(c - u * 1.5, c + u * S["depth"], S["bore"] / 2 + S["wall"]), G.cyl(c, c + u * (S["depth"] + 1.0), S["bore"] / 2))
    cols = [collar("HB", "CH", "tube64"), collar("HL", "CB0", p["STRUCT_SECTION"] or "rod3"), collar("HR", "CB3", p["STRUCT_SECTION"] or "rod3")]
    xr = H["xr"]
    head = G.union([c for c, _ in cols] + [
        G.rbox([xr, -12.0, zc - 26.0], [tx + 4.0, 12.0, zc - 22.0], 1.5),             # the servo's saddle (under it)
        G.rbox([xr, -8.0, zc - 26.0], [xr + 5.0, 8.0, H["zb"] + 5.0], 1.5),           # rear wall: boom collar to the saddle
        G.hull([G.cyl([xr + 2, H["yl"], H["zl"]], [xr + 5, H["yl"], H["zl"]], 4.0),
                G.cyl([xr + 2, -H["yl"], H["zl"]], [xr + 5, -H["yl"], H["zl"]], 4.0)]),  # the rod collars' tie
        G.rbox([tx - 4.0, -23.0, zc - 26.0], [tx + 4.0, -20.6, zc + 6.0], 1.0),      # right cheek: the cradle's pivot
        G.rbox([tx - 4.0, -23.0, zc - 26.0], [tx + 4.0, -11.0, zc - 22.0], 1.0),     # cheek foot onto the saddle
    ])
    head = G.diff(head, [b_ for _, b_ in cols] + [G.cyl([tx, -24.0, zc], [tx, -19.0, zc], 1.1)])
    D.part("head frame", head, role="structure", material="pctg", printed=True, group="head", color="#e8e4da",
           note="boom and truss-rod sockets, the SG90's saddle, the cradle's pivot (M2 pin)")
    cradle = G.union([
        G.rbox([cx0 - 3.5, -20.6, zc - 12.0], [cx0 - 0.5, 20.6, zc + 12.0], 1.0),      # back plate behind the camera
        G.rbox([tx - 4.0, 18.6, zc - 6.0], [cx0 + 12.0, 20.6, zc + 6.0], 1.0),         # left arm: on the servo horn
        G.rbox([tx - 4.0, -20.6, zc - 6.0], [cx0 + 12.0, -18.6, zc + 6.0], 1.0),       # right arm: on the pivot pin
    ])
    cradle = G.diff(cradle, [G.cyl([tx, -21.0, zc], [tx, -18.0, zc], 1.1)]
                    + ([G.rbox([cx0 - 4.5, -12.0, zc - 7.0], [cx0 + 0.5, 12.0, zc + 7.0], 1.5)] if LIGHT else []))   # back plate window
    D.part("camera cradle", cradle, role="structure", material="pctg", printed=True, group="head", color="#d9d2c3",
           note="tilts on the servo's horn (left) and an M2 pin in the head frame (right)")
    D.bought_box("camera Arducam 12MP (metal case)", [cx0, -CAM["W"] / 2, zc - CAM["H"] / 2], [cx1, CAM["W"] / 2, zc + CAM["H"] / 2],
                 45.0, color="#111111", group="head")
    D.bought_box("tilt servo SG90", [tx - 14.0, -11.4, zc - 22.0], [tx + 4.0, 11.4, zc + 12.5], 10.0, color="#264653", group="head",
                 note="behind the camera, centred: its shaft on the tilt axis")
    D.bought_box("flow MTF-02P", [x1 + 7, -8, z0 - 10.0], [x1 + 28, 8, z0 - 3.5], 1.5, color="#6c757d",
                 note="under the boom root, ahead of the keel: its 20 deg cone clears every floor rod")
    # ---- motors and props
    for k, c in enumerate(props):
        D.bought_cyl(f"motor {k + 1} (ECO II 2004)", c + [0, 0, -p["MOTOR_H"]], c + [0, 0, -1.0], p["MOTOR_R"], 18.0, color="#444444",
                     group="motors")
        D.bought_cyl(f"prop {k + 1} (Gemfan 5125 swept)", c + [0, 0, -p["HALF_T"]], c + [0, 0, p["HALF_T"]], p["R"], 2.8,
                     color="#9aa5b1", group="props")
        D.props.append(dict(centre=c.tolist(), axis=[0, 0, 1], r_mm=p["R"], half_t_mm=p["HALF_T"], motor=f"motor {k + 1} (ECO II 2004)",
                             hub_r_mm=p["MOTOR_R"]))   # the bell's own footprint, as v5's overlay (12.3, same motor)
        # the prop's hub sits on the motor's bell: the bell's top 3 mm is inside the swept band's envelope by construction
        D.extra.setdefault("contact_pairs", []).append([f"motor {k + 1} (ECO II 2004)", f"prop {k + 1} (Gemfan 5125 swept)", 1500.0])
    # ---- lights (as v5: two COB strips on the front rods, on a 3-5 V switch)
    for side, sgn in (("left", 1), ("right", -1)):
        a = D.nodes["T0" if sgn > 0 else ("T7" if "T7" in D.nodes else "T6")]["p"]; b = D.nodes[("B0" if sgn > 0 else "B6") if "B0" in D.nodes else ("B1" if sgn > 0 else "B5")]["p"]
        mid = (a + b) / 2
        mid = mid + np.array([mid[0], mid[1], 0.0]) / np.hypot(mid[0], mid[1]) * 5.0     # on the rod's outer face
        D.bought_box(f"light strip {side}", mid - [1, 4, 4], mid + [1, 4, 4], 0.9 + 1.5, color="#ffd166", group="lights",
                     protect=False, note="Clearhill COB 75 x 8 on its rod, clipped; lead 1.5 g")
    xsw = x0 + (5.0 if STRAP else 2.5)                           # (the strap's CQ lugs reach 4 in from the rear face at |y| 9 to 17)
    D.bought_box("light switch", [xsw, -13, z0 + 12.2], [xsw + 4.0, -5, z0 + 16.7], 2.0, color="#6c757d")
    # ---- carbon (rods trimmed to their socket bottoms)
    rows = D.carbon()
    st_sec = SECTIONS[p["STRUCT_SECTION"] or "rod3"]
    rsec = lambda role: SECTIONS[p["CAGE_SECTION"]] if role == "cage" else st_sec
    rlabel = lambda role: (f"tubes {rsec(role)['d_out']:.3g} x {rsec(role)['d_in']:.3g}" if rsec(role)["d_in"] > 0
                           else f"rods {rsec(role)['d_out']:.3g}")
    for role in ("cage", "tie", "arm", "boom", "head"):
        segs = [r["ends"] for r in rows if r["role"] == role]
        mass = sum(r["mass_g"] for r in rows if r["role"] == role)
        if role == "boom" and segs:
            D.part("head boom (6 x 4 carbon tube)", G.carbon_mesh(segs, 3.0), role="structure", material="carbon", mass_g=mass,
                   group="head", color="#222222", note=f"6 x 4 tube, {rows[-1]['cut_mm'] if False else sum(r['cut_mm'] for r in rows if r['role'] == 'boom'):.0f} mm")
            continue
        if role == "head" and segs:
            D.part(f"head truss rods ({len(segs)})", G.carbon_mesh(segs, rsec(role)["d_out"] / 2), role="structure", material="carbon",
                   mass_g=mass, group="head", color="#222222", note=f"{len(segs)} {rlabel(role)}, {sum(r['cut_mm'] for r in rows if r['role'] == role):.0f} mm")
            continue
        if segs:
            D.part(f"carbon rods: {role} ({len(segs)})", G.carbon_mesh(segs, rsec(role)["d_out"] / 2),
                   role="cage" if role == "cage" else "structure", material="carbon", mass_g=mass, group="carbon", color="#222222",
                   note=f"{len(segs)} {rlabel(role)}, {sum(r['cut_mm'] for r in rows if r['role'] == role):.0f} mm")
    for r in D.parts:                     # T7: the frame's members already carry every carbon rod and tube (the test drops only the
        if r["material"] == "carbon" and r["role"] != "cage":   # role-cage meshes), so these meshes would count each rod twice
            r["downwash"] = False
    n_joints = 2 * len(rows) + 2                 # epoxied ends: carbon only (a printed bar has none)
    D.part("epoxy (E)", None, role="structure", material="epoxy", mass_g=n_joints * 0.08, cg=[0, 0, -5], tag="E", group="carbon")


def bodies(D, p):
    """rigid bodies and lumped masses for the frame model"""
    def mass_of(pred):
        m = 0.0; mc = np.zeros(3)
        for r in D.parts:
            if pred(r) and "cg" in r:
                m += r["mass_g"]; mc += r["mass_g"] * np.asarray(r["cg"])
        return m, mc / max(m, 1e-9)
    pack_m, pack_cg = mass_of(lambda r: r["group"] == "pack" and "TPU" not in r["name"])
    rods = {r["k"]: r for r in D.carbon()}
    # lumped: cage nodes (own mass + half of each rod), pods (+ motor + prop)
    for n, v in D.nodes.items():
        v["mass_g"] = 0.0
    for r in D.parts:
        if r["name"].startswith("node "):
            D.nodes[r["name"][5:]]["mass_g"] += r["mass_g"]
        elif r.get("merged_g"):                    # the core with a merged node: that node's own grams (its solid, half its bars)
            for n, g_ in r["merged_g"].items():
                D.nodes[n]["mass_g"] += g_
        elif r.get("nodes"):                       # a merged print: its mass shared by its nodes
            for n in r["nodes"]:
                D.nodes[n]["mass_g"] += r["mass_g"] / len(r["nodes"])
        if r["name"].startswith("motor pod"):
            D.nodes[f"P{int(r['name'].split()[-1]) - 1}"]["mass_g"] += r["mass_g"]
    for k in range(4):
        D.nodes[f"P{k}"]["mass_g"] += 18.0 + 2.8
    for k, m in enumerate(D.members):
        for e in ("a", "b"):
            if D.nodes[m[e]]["body"] is None and k in rods:
                D.nodes[m[e]]["mass_g"] += rods[k]["mass_g"] / 2
    for n, v in D.nodes.items():
        if v["kind"] == "bumper":
            g = D.extra["domes"][n[1:]]
            v["mass_g"] = g["mass"]
            D.springs.append(dict(i=n[1:], j=n, role="bumper", isotropic=True, curve=g["law"], k_rigid=g["law"][0][1] / g["law"][0][0],
                                  k_rot=1.0e8,
                                  note=f"gyroid TPU 95A crush dome R {g['R']:.1f} ({g['rho'] * 100:.0f} %), the domes study's impact-rate "
                                       "law (E), the same in every direction; the last point is the dome bottomed on its seat"))
    head_parts = lambda r: r["group"] == "head" and not r["name"].startswith(("head boom", "head truss"))
    head_m, head_cg = mass_of(head_parts)
    head_m += sum(rods[k]["mass_g"] / 2 for k, m in enumerate(D.members) for e in ("a", "b") if D.nodes[m[e]]["body"] == "head" and k in rods)
    D.bodies["head"] = dict(mass_g=head_m, cg=head_cg.tolist(), nodes=["HB", "HL", "HR"])
    core_parts = lambda r: (r["group"] in ("core", "lights") or r["name"] in (
        "FC MicoAir743 AIO", "Radxa Zero 3W", "UBEC 5 V", "XR2 receiver", "XT60 plug", "light switch", "screws, inserts, tape (E)",
        "camera USB lead and plug (E)", "SG90 lead (E)")
        or r["name"].startswith("epoxy"))
    core_m, core_cg = mass_of(core_parts)
    for r in D.parts:                               # less the merged nodes' own grams (lumped at their nodes above)
        for n, g_ in (r.get("merged_g") or {}).items():
            core_cg = (core_m * core_cg - g_ * np.asarray(D.nodes[n]["p"])) / (core_m - g_); core_m -= g_
    core_m += sum(rods[k]["mass_g"] / 2 for k, m in enumerate(D.members) for e in ("a", "b") if D.nodes[m[e]]["body"] == "core" and k in rods)
    D.bodies["core"] = dict(mass_g=core_m, cg=core_cg.tolist(), nodes=[n for n, v in D.nodes.items() if v["body"] == "core"])
    D.node("PACK", pack_cg, "pack", body="pack")
    D.node("SEAT", pack_cg, "core", body="core")
    D.bodies["core"]["nodes"].append("SEAT")
    D.bodies["pack"] = dict(mass_g=pack_m, cg=pack_cg.tolist(), nodes=["PACK"])
    F0 = p["PRELOAD_G"] * pack_m * 9.81e-3
    D.springs.append(dict(i="SEAT", j="PACK", role="seat", isotropic=True, k_axial=1e5, k_lateral=1e5, k_rot=1e9,
                          preload_N=round(F0, 2), k_after=p["K_AFTER"], stroke_mm=p["STROKE"],
                          note="pack held in the strap tray: the corner guides in x and y, the ceiling bars up, the preloaded strap "
                               "down; rigid here, the strap's own load is this seat's force down (duet/scout/packmount.py) (E)" if STRAP else
                          "pack held rigidly by the snap latch on its cone (E)" if FAST_SWAP else
                          "floating pack: cone seat preloaded by two TPU 95A bands (E)"))
    return pack_m, core_m


def balanced(p=P, iters=4):
    """solve the pack's x so the CG sits on the thrust axis (the pack is the one mass free to move; the keel follows it)"""
    import copy
    p = copy.deepcopy(p)
    for _ in range(iters):
        D, props, _ = build(p)
        make_parts(D, props, p)
        m, cg = D.mass_cg()
        mov = sum(r["mass_g"] for r in D.parts if r["group"] == "pack")
        p["PACK"]["x"] = round(p["PACK"]["x"] - cg[0] * m / mov, 2)
    D, props, _ = build(p)
    make_parts(D, props, p)
    return D, props, p


def main():
    D, props, p = balanced()
    pack_m, core_m = bodies(D, p)
    m, cg = D.mass_cg()
    m_out, cg_out = D.mass_cg(exclude_swap=True)
    print(f"pack x {p['PACK']['x']}  core x0 {core_x0(p)}  CG pack out {np.round(cg_out, 2)}")
    tc = [0.0, 0.0, 0.0]
    cnodes = [n for n, v in D.nodes.items() if v["kind"] == "bumper"] + [n for n, v in D.nodes.items() if v["kind"] == "cage" and not capped(n)]
    frame_extra = dict(
        landing_nodes=([f"UK{k}" if capped(f"K{k}") else f"K{k}" for k in range(4)] if p.get("KEEL") else
                       [f"UB{k}" if capped(f"B{k}") else f"B{k}" for k in range(8)]),   # box: the bottom ring's domes are the feet
        contact_nodes=cnodes,
        contact_reach=[(cap_dir(n[1:], D.nodes[n[1:]]["p"]) * (D.extra["domes"][n[1:]]["R"] - D.extra["domes"][n[1:]].get("sink", 0.0) - 0.2)).round(3).tolist() if D.nodes[n]["kind"] == "bumper"
                       else [0.0, 0.0, 0.0] for n in cnodes],      # each dome's crown (the face a crash touches); loads go in at the nodes
        protected=[dict(name=f"prop {k + 1}", node=f"P{k}", clearance_mm=p["CLR"]) for k in range(4)],
        sensors=[dict(name="FC", body="core", min_hz=100), dict(name="camera", body="head", min_hz=100)],
        pods=[dict(name=f"motor {k + 1}", node=f"P{k}", axis=[0, 0, 1]) for k in range(4)],
        base_body="core",
    )
    openings = [dict(part="battery 4S 1500", axis=[0, 0, -1], half_angle_deg=35.0, skip_probes=True),
                dict(part="flow MTF-02P", axis=[0, 0, -1], half_angle_deg=20.0, skip_probes=True),
                dict(part="camera Arducam 12MP (metal case)", axis=[1, 0, 0], half_angle_deg=30.0, field=True)]
    man, fr = D.write(tc, dict(motor="EMAX ECO II 2004", kv=3000, prop="Gemfan Hurricane SL 5125", cells=4, pack_mAh=1500, pack_Wh=22.2),
                      [dict(name="FC", part="core", min_hz=100), dict(name="camera", part="head frame", min_hz=100)],
                      cage_open=[dict(ring=[f"K{k}" for k in range(4)] if p.get("KEEL") else [f"B{k}" for k in range(8)])] + (
                          # the camera's window: the front face's top triangle T0 T6 B7, its top edge split at M7 (no post down
                          # its middle: the camera's view), so the shell check sees a 4-node ring there, not a rod triangle
                          [dict(ring=["T0", "M7", "T6", "B7"])] if "M7" in D.nodes and 7 in (p.get("TOP_NOPOST") or ()) else []),
                      openings=openings, frame_extra=frame_extra)
    printed = sum(r["mass_g"] for r in D.parts if r.get("printed"))
    carbon = sum(r["mass_g"] for r in D.parts if r["material"] == "carbon")
    print(f"all-up {m:.1f} g  CG {np.round(cg, 2)}  printed {printed:.1f} g  carbon {carbon:.1f} g  pack {pack_m:.0f}  core {core_m:.0f}")
    print("rods", len(D.members), "cage nodes", sum(1 for v in D.nodes.values() if v['kind'] == 'cage'),
          "clearance", D.extra["rod_clearance_min"], "boom", D.extra.get("boom_clearance_mm"), "shortest", D.extra["shortest_members"])
    big = sorted(D.parts, key=lambda r: -r["mass_g"])[:12]
    for r in big:
        print(f"  {r['mass_g']:7.1f}  {r['name']}")


if __name__ == "__main__":
    main()
