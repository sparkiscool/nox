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
import os, re, sys, json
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
from duet.scout import mounts as MT                                 # noqa: E402  (step 16: the drawn mounts and the screw list)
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
          "merge_rods",                                      # Spark 3 Dec: short rods merged into printed bodies (WEIGHT.md "Merged rods")
          "elec_mounts",                                     # Spark 3 Dec: every electronic part on a drawn mount (WEIGHT.md "Electronics mounts")
          "rear_printed",                                    # Spark 3 Dec: the rear foot's short tubes printed (WEIGHT.md "Rear short rods printed")
          "no_top_dome",                                     # Spark 3 Dec: the top bumper off (WEIGHT.md "Top bumper")
          "rod_3mm",                                         # Spark 3 Dec: 3.0 x 1.5 tubes, sockets that slide (WEIGHT.md "3 mm tubes")
          "bumper_s2",                                       # Spark 3 Dec: the bumper study's pick, a centre M2 screw (WEIGHT.md "Bumpers")
          "floor_domes",                                     # the structure review (3 Dec): floor domes R 21, 20 % (WEIGHT.md "Structure review")
          "arm_rear",                                        # the review's setup changes drawn (3 Dec): arm sockets 13, rear bars 12 x 12 (WEIGHT.md "Arm sockets and rear bars")
          "rods_back",                                       # Spark 3 Dec: carbon back wherever it is lighter than the printed bar (WEIGHT.md "Rods back where lighter")
          "deep_sockets",                                    # Spark 4 Dec: landing v2, deeper landing sockets, PCTG on the landing path (WEIGHT.md "Landing v2")
          "face_domes",                                      # Spark 4 Dec: landing v2, raised faces and full uncut domes on M3 inserts (WEIGHT.md "Landing v2")
          "wall_band",                                       # Spark 4 Dec: the bumper research's wall band at the CG's height
          "led_strips",                                      # Spark 4 Dec: "we are just going to use lef light strips"
          "band_off",                                        # 4 Dec (weight; Spark: the damage is from hard landings): the wall band off
          "landing_gains")                                   # Spark 4 Dec: "more fundfental structural gains" (WEIGHT.md "Landing v2")
STEPS = set(LADDER[:int(os.environ.get("DUET_LADDER", len(LADDER)))])
STEPS -= set(filter(None, os.environ.get("DUET_SKIP", "").split(",")))   # DUET_SKIP=<step,...>: a reference row with those steps off
if "band_off" in STEPS:                            # step 28 (4 Dec, weight, DEFAULT): the step-26 band off (+41 g, 68 rods against the
    STEPS.discard("wall_band")                     # Scout's 62; with it T4 2.82 to 1.67 m/s, one foot 30 deg 60.1 to 19.5 cm, F); WEIGHT.md "Landing v2"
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
# Electronics mounts (step 16, Spark 3 Dec: "i would like to print cfoupons for the scout camera and body stack so i can check
# fitting first", "make sure all the electronics are actually mountable"; "the motor mount screw orientation needs to be possible
# to install"; "the lights as two strips on the front diagonols"): every board and bought part on a drawn mount (duet/scout/mounts.py,
# WEIGHT.md "Electronics mounts"). The UBEC leaves the core for a tray off its rear plate, so the Radxa drops 4.8 onto four posts
# and the FC's posts reach under the deck for M3 inserts; the side arm sockets move onto the pods' diagonals (x +-18) and the rear
# pods' hubs 0.5 out, so every motor screw has a straight 4 mm driver path down from its pad; the head is redrawn round the
# DORHEA SG90 Spark bought (tilt axis 6 aft, the case's back 14 off it, as his v5 head)
EM = bool(V2 and STRAP and "elec_mounts" in STEPS)
if EM:
    P.update(CORE_TIES=tuple(("CW", (t[1][0], t[1][1], -18.0)) + tuple(t[2:]) if t[0] == "CW" else t for t in P["CORE_TIES"]),
             # the side ties' core node CW 5 lower (z -13 to -18, as CB0 and CM): at -13 its hub stood 1.1 into the Radxa's
             # board edge, and the cartridge it cleared is gone
             CS_X=(18.0, -18.0),                   # the side arm sockets on the pods' diagonals (were x1 - 20 and x0 + 20)
             POD_HUB_OFF=(0.0, 0.5),               # front, rear pods: the hub moved out along the diagonal off the motor's axis
             PAD_WEB_R=5.0, PAD_RELIEF_R=3.0,      # the pad's web and shaft relief (the motor's shaft O3: 2.0 wall)
             HEAD=dict(P["HEAD"], tilt_x=111.5),   # the SG90's front 6.25 off its shaft: the case's back 14 off the axis
             RADXA=dict(x0=-39.5, pcb_z=-9.0,      # its rear end and its board's underside (posts from the floor, 7 tall): its
                                                   # front holes 4.2 ahead of the FC's front posts for the driver (at -44.5
                                                   # the posts stood over them); the boom node CH's hub trimmed 0.5 off its front
                        sink=(55.0, 19.0, 4.66),   # Heatsink 5519A: 55 x 19 copper + pad, its top 1.5 over the 3.16 USB-C (E,
                        sink_air=2.0),             # research scout_parts_maker 4); at least 2.0 of air over it (E)
             FC_POST=dict(r=5.0, z0=-0.5, insert_d=4.0, insert_l=6.0),   # an M3 heat-set insert (5.7) in a 6 deep bore
             UBEC=dict(L=48.0, W=22.0, H=7.0, g=14.0, z0=-1.15, gap=6.0),   # ZTW UBEC 8A G2: 48 x 22 x 7, 14 g (MotionRC
                                                   # listing, E), flat in a tray off the rear plate, 6 behind it (its leads), its
                                                   # bottom 0.1 over the CQ lugs' tops (-1.25), its top 5.85 (the prop keep-out)
             FLOW=dict(L=21.6, W=16.0, H=6.5, plug=(1.0, 8.0, 3.2)),   # MTF-02P (maker); its SH1.0-4P on the rear short edge:
                                                   # 1.0 past it, 8 wide, 3.2 high (repo reading of the maker drawing, E)
             XR2=dict(L=16.0, W=12.0, H=6.0),      # XR2 Nano 16 x 12 x 6, its tower antenna on the board (maker)
             XT60W=dict(L=20.2, W=15.5, T=8.1, pair=33.0),   # Amass XT60W-F housing 20.2 x 15.5 x 8.1, a mated pair 33.0 long
                                                   # (Amass manual); the drone's XT60W-M is drawn on it (its outline: not published)
             LED=dict(d=11.0, L=26.0, g=5.0, s=(0.32, 0.62)),   # usmile 12 V 1.5 W head light: O11 x 26, 5 g with its 80 mm JST
                                                   # lead (reseller copy of the title, E); two on each front diagonal T0-B7, T6-B7
             BUCK=dict(L=17.0, W=11.0, H=4.0, g=2.0))   # a 12 V step-down for the LEDs if the FC has no 12 V pad (to buy, E)
# Rear short rods printed (step 17, Spark 3 Dec: "i also dont see the point of the carbon rod on the back of the scout where it
# really short and we should just use material there instead"): the two 6 x 4 tubes from the rear foot B3 up to the core (B3-CQ,
# B3-CQr, 42.7 exposed) become printed struts, printed with B3 as one piece and screwed to the core's CQ lugs by a lap joint (two
# M3 into heat-set inserts a side): the core and B3 together are 200 mm (over the 180 bed), the two pieces fit
RP = bool(EM and "rear_printed" in STEPS)
if RP:
    P.update(REAR_PRINTED=dict(node="B3", ties=("CQ", "CQr"), bar=os.environ.get("DUET_REAR_BAR", "bar1212" if "arm_rear" in STEPS else "bar1010"), lap=20.0, t_core=7.0,
                               t_strut=6.0, w=13.0, back=4.0))
# Top bumper (step 18, Spark 3 Dec: "what is the point of the top bumper on the scout it will never hit anything"): dome R0 and its
# seat on the roof hub off
if V2 and "no_top_dome" in STEPS and P.get("DOMES") and "R" in P["DOMES"]:
    P["DOMES"] = {k: v for k, v in P["DOMES"].items() if k != "R"}
# 3 mm tubes (step 19, Spark 3 Dec: "let's just resize it for the three millimeter then"; "make sure the nodes are made so it's
# possible to slide in and it's not going to be like impossible for me to put this rod in"): every small rod a 3.0 x 1.5 x 300
# pultruded tube (the listing he is looking at), E 120 GPa kept (the bought tubes' modulus is not published; the frame check is
# also run at 60 GPa, WEIGHT.md). Every socket: one bore per tube size (BORE, his rule from his PETG fit coupons with the
# socket's axis vertical, P), +0.1 and a flat-topped teardrop where the axis prints 45 deg or more off vertical (E), a 0.6 x 45
# lead-in at the mouth (E) and a 1.0 vent from the blind end out through the node, or a 0.8 x 0.8 groove along the bore to the
# mouth where no hole exits clean (E); glue J-B Weld Original on scuffed tube (socket_finish below)
BORE = {3.0: 3.2, 6.0: 6.2}                       # P: the one place his clearance coupon's answer goes (coupon 00)
BORE_FLAT, CHAMFER, VENT_D, GROOVE = 0.1, 0.6, 1.0, 0.8   # E
SOCK = bool(V2 and "rod_3mm" in STEPS)
if SOCK:
    TUBE3 = dict(od=3.0, id=1.5, E=120e3, strength_MPa=800.0, g_per_m=round(np.pi / 4 * (3.0 ** 2 - 1.5 ** 2) * 1.55, 2),
                 src="3.0 x 1.5 x 300 pultruded tube (the listing Spark is looking at, 3 Dec: listing); E 120 GPa and 1.55 g/cm3 (E)")
    P.update(CARBON=dict(cage=TUBE3, struct=TUBE3))
    SECTIONS["tube64"] = dict(SECTIONS["tube64"], bore=BORE[6.0])
if os.environ.get("DUET_CARBON_E"):               # the frame check on a softer tube (research 13: the bought tubes' E is not published)
    _e = float(os.environ["DUET_CARBON_E"])
    P["CARBON"] = {k: dict(v, E=_e) for k, v in P["CARBON"].items()}
    SECTIONS["tube64"] = dict(SECTIONS["tube64"], E=_e)
# Bumpers (step 20, the bumper study's Scout pick S2, duet/bumpers/STUDY.md "Swap-in, Scout"; Spark 3 Dec: "design it so we can
# fit a screw in the middle", "sink it in a lot so the bumper is still able to flex"): every dome R 18, 25 % gyroid, on the
# rs 7 cone boss drawn by duet/lib/bumper.py in the node's own frame at the node centre, sunk half its stroke (DOME_SINK 0.5 of
# bumper.stroke), held by a centre M2 x 4 button head and an 8 x 0.6 washer into a 3.0 brass insert in the boss (E); the
# node's hub kept only under the boss (bumper.under_boss), the insert's pilot and the counterbore cut; crush law, mass and
# stroke from the bumper column model (E); no roof dome (DOME_SKIP R0)
BUMP = bool(SOCK and "bumper_s2" in STEPS and P.get("DOMES"))
if BUMP:
    P.update(DOMES={k: (dict(v, R=18.0, rho=0.25) if k in "TB" else v) for k, v in P["DOMES"].items()}, DOME_SKIP=("R0",),
             BUMPER_SCREW="M2")
if BUMP and "floor_domes" in STEPS:              # the structure review (3 Dec, WEIGHT.md "Structure review"): the eight floor domes R 21
    P["DOMES"] = dict(P["DOMES"], B=dict(P["DOMES"]["B"], R=21.0, rho=0.20, seat_R=18.0))   # at 20 % gyroid on S2's seat (the node,
    if "arm_rear" not in STEPS:                   # (step 22 drops the hold: the core is redrawn there anyway)
        P["PACK_X_HOLD"] = -48.85                 # its boss, insert and hub unchanged); the pack held at step 20's x while the core,
    # nodes, pods, head and cradle are in their topology pass (the balance moves it 0.08 aft, CG 0.02 mm off): the next build drops it
if BUMP and os.environ.get("DUET_FLOOR_DOME"):    # a floor-dome variant (the structure review, 3 Dec): JSON merged into the B ring's
    P["DOMES"] = dict(P["DOMES"], B=dict(P["DOMES"]["B"], **json.loads(os.environ["DUET_FLOOR_DOME"])))   # dome; seat_R: the seat
    # (sink, half-angle) as for a dome of that R, so a larger dome sits on the same node; sink: that ring's own DOME_SINK
# Arm sockets and rear bars (step 22, the structure review's setup changes as drawn attachments, 3 Dec): the four arms' sockets in
# the core 13 deep (were 10: the straight-down hit broke P3-CS3 in end moment, bearing x d x depth^2 / 6), the collar 3 longer
# toward the pod, the rod's cut unchanged (it runs socket bottom to socket bottom); the rear foot's two struts 12 x 12 (were 10 x
# 10) with the core's lap tongues to match (REAR_PRINTED bar above). The core and the rear foot rerun their topology on these
if "arm_rear" in STEPS:
    P["ARM_CORE_DEPTH"] = 13.0
for _w in (10.0, 12.0):                           # printed struts (step 17): 10 x 10 and 12 x 12 PCTG
    SECTIONS.setdefault(f"bar{int(_w)}{int(_w)}", dict(SECTIONS["bar66"], d_out=_w, w=_w, h=_w, A=_w ** 2, I=_w ** 4 / 12.0,
                                                    J=0.1406 * _w ** 4, g_per_mm=_w ** 2 * PCTG_RHO))
# Rods back where lighter (step 23, Spark 3 Dec: "Also I kinda take it back I think we should use rods wherever possible where it
# saves weight"): it loosens step 15 (the roof hub merged into the core on two 8 x 8 bars) and step 17 (the rear foot's struts
# printed). Every printed span that stands in for a rod gets carbon back where the rod and its two sockets weigh less than the
# bar at the strength the frame model's cases need (WEIGHT.md "Rods back where lighter"). DUET_RODS_BACK picks per span:
#   roof  the roof hub's two ties to the core, R0-CR0 and R0-CR2 (8 x 8 bars since step 15): bar (kept printed), c3 (3.0 x 1.5
#         tube, the hub a node of its own again, the core's tie bosses where step 15 put them, z 12), c3lo (the same on step
#         14's bosses, z 2 front and 8 rear: a longer rod)
#   rear  the rear foot's two struts B3-CQ and B3-CQr (12 x 12 bars lapped onto the core since step 22): bar (kept), c3 (3.0 x
#         1.5 tube), t64 (the 6 x 4 tube of step 16, bores 6.2), B3 a node again, the lap, its tongues, inserts and screws gone
#   cq    the depth of the 6 x 4 ties' sockets in the core's CQ bosses: 18 (the section's own, step 16) or deeper. With the
#         print-layer rule the rear face fails there first at 18 (socket moment, 2.72 m/s F, under step 22's 2.74); 20 lifts it
#         to the tube's own stress (2.88 F) for 0.4 g (M), 22 and 24 add nothing (F), so 20 (DEFAULT)
# The pick: roof c3 (-2.5 g M), rear t64 at cq 20 (-14.4 g M): 745.2 to 728.3 g. Not kept: rear c3 (8.7 g lighter, T3 1.21 F
# with the layer rule, B3-CQ's core socket in moment), roof c3lo (0.5 g lighter, the core's front boss meets the 12 V step-down)
RB = dict(roof="c3", rear="t64", cq="20")         # the pick (WEIGHT.md): every other set is a reference row
if "rods_back" in STEPS:
    RB.update(dict(kv.split("=") for kv in filter(None, os.environ.get("DUET_RODS_BACK", "").split(","))))
    if RB["roof"] in ("c3", "c3lo") and P.get("CORE_MERGE"):
        P["CORE_MERGE"] = ()                      # R0 its own node print, its ties the structure's tube in sockets
        if RB["roof"] == "c3lo":
            P.update(TIE_Z_AX=2.0, TIE_Z_REAR=8.0)
    if RB["rear"] in ("c3", "t64") and P.get("REAR_PRINTED"):
        P.pop("REAR_PRINTED")                     # B3 a cage node again, its ties carbon to the CQ nodes on their lugs (step 16)
        if RB["rear"] == "c3":                    # (t64: FLOOR_TUBES keeps them 6 x 4, as step 16)
            P["FLOOR_TUBES"] = tuple(t for t in P["FLOOR_TUBES"] if set(t) not in ({"B3", "CQ"}, {"B3", "CQr"}))
        elif float(RB["cq"]) != 18.0:
            P["CORE_TIE_DEPTH"] = {"B3-CQ": float(RB["cq"]), "B3-CQr": float(RB["cq"])}
# Landing v2 (step 24, Spark 4 Dec: "okay lets use those designs for the new v2 for both drones, keep in mind we need to stay as
# conpact and lightweight as possible still"; "right now i think all of the damage has come from hard landings"): the bumper
# research's pick (project folder duet/bumper-research, README "The pick", 4 Dec). Every socket on the landing path 1.5 x deeper
# with a 3.0 wall (the Hard rule's boss wall): every member with an end on the bottom ring, the cage-to-core ties and the motor
# arms (3 mm 9 to 13.5 and 10 to 15, 6 x 4 18 to 27; the core's arm sockets 13 to 19.5 and its CQ sockets 20 to 30). The socket
# starts stay where they were, so each collar reaches 1.5 x further along its rod: the rod's cut (bottom to bottom) and the
# cage's outer size are unchanged, the bonded length grows. PCTG on every landing-path node: the pods (PCTG-CF since step 9)
# hold the floor rods and the arms, so they go to PCTG (PCTG-CF is weak across layers, the research's rule)
LAND_DEPTH, LAND_WALL = 1.5, 3.0
_LV = dict(kv.split("=") for kv in filter(None, os.environ.get("DUET_LAND", "").split(",")))   # a variant: wall=2.0,depth=1.25
LAND_DEPTH, LAND_WALL = float(_LV.get("depth", LAND_DEPTH)), float(_LV.get("wall", LAND_WALL))
MIN_EXPOSED = 4.0                                 # DEFAULT: bare rod kept between a member's two collars (a short tie's sockets
                                                  # deepen only as far as that leaves: R0-CR0, R0-CR2, B3-CQ, B3-CQr), the core's end
                                                  # first (the landing check: B3-CQ fails at its core end; 6 bare split evenly held
                                                  # the one-node hit on B3 to 81.8 cm, 4 bare core-first 106.0, F)
PATH_WALL, PATH_CLR = 2.0, 0.05                  # the pods' motor screws (found by the whole-Scout recheck, 4 Dec): the 3.0 landing
                                                  # wall stood 0.4 to 3.2 below the heads in all 16 drivers' paths (4 across, 60 down,
                                                  # step 16's rule; V1's 2.0 walls cleared them by 0.15 to 0.36 in plan). The wall gives
                                                  # way to each path (O4.1, the pattern turned as V1 with the 2.0 wall): 2.1 or more
                                                  # stays between the path and the bore (`motor_pads` path_wall_left_mm; nothing under
                                                  # 2.0). The frame model's socket capacities do not depend on the wall (pi d L tau,
                                                  # sigma_b d L, sigma_b d L^2 / 6), so no landing or crash number moves
DEEP = "deep_sockets" in STEPS
if DEEP:
    P["ARM_CORE_DEPTH"] = LAND_DEPTH * float(P.get("ARM_CORE_DEPTH") or 10.0)
    if P.get("CORE_TIE_DEPTH"):
        P["CORE_TIE_DEPTH"] = {k: LAND_DEPTH * float(v) for k, v in P["CORE_TIE_DEPTH"].items()}
    P["POD_MAT"] = "pctg"
# Raised faces (step 25, the same pick, README "The pick" 1 and "Bumpers"): every bumpered node (four top, eight feet) gets a
# raised PCTG face beside its socket collars: a 45 deg dish (a flat floor r 6.5, a 45 deg cone up to the face edge r 8.5, 2.0
# over the floor), a Ruthex M3 insert under the floor (3.0 wall) and a PCTG washer ring on the floor; on it a full uncut dome
# (no slots) that prints crown up on its flat bottom, held by an M3 x 8 button head through a 12 x 1 washer. The dish, insert
# and ring are the bumper worker's spec v2 (duet/bumpers/interface.json, b0be70a8); duet/scout/faces.py draws them.
# FACE_MODE (DUET_FACE): "chosen" (DEFAULT) the floor heights picked for the Scout on the first spec (4 Dec: top 1.5, feet 3.25,
# B1 and B5 3.75 over the node centre, the least proud crowns that spec allowed), each socket start moved out along its rod
# only as far as the insert's 3.0 wall needs (faces.stop_for_insert: the rod's cut shortens by as much, the collar grows by as
# much); "lowest" the v2 spec's own lowest (top 0.0); "today" over today's socket starts (crowns 4 to 10 mm prouder). The
# dome is a stand-in from the spec's numbers until duet/bumpers draws it (faces.py)
FACE = bool(BUMP and "face_domes" in STEPS)
FACE_MODE = os.environ.get("DUET_FACE", "chosen")
if FACE:
    from duet.scout import faces as FC                                  # noqa: E402
    FACE_SPEC = FC.spec()
    P["DOMES"] = {k: dict(v, R=float(FACE_SPEC["rings"][k]["R"]), rho=float(FACE_SPEC["rings"][k]["rho"])) if k in "TB" else v
                  for k, v in P["DOMES"].items()}
# Wall band (step 26, Spark 4 Dec, the bumper research's pick: "Wall hits: a bumper band at CG height", 3 mm stock): a ring of
# 3 mm rods at the CG's height round the sides and the rear, open in front (the camera's 30 deg cone), on seven band nodes W:
# at each side corner a node 30 out in plan from the corner post (T-B) on a fin of two rods (up to T, down to B), at each mid
# post (M-B) a node on the post, the post in two. The layout from duet/tests/walls.py's model on step 25 (corner 0 to 35 out,
# mids 0 to 30): corners 30, mids 0 cover every wall direction (level spin p95 990 to 60 deg/s, arrest 98 to 0.4 deg, E) and the
# plan stays inside the nose dome's 174.8 (DEFAULT; corners 25: 97.5 %, mids 25: nothing more)
BAND = bool(FACE and "wall_band" in STEPS)
if BAND:
    P["BAND"] = dict(z=float(os.environ.get("DUET_BAND_Z", -16.5)),     # the step-25 build's CG (z -16.3, C)
                     s_corner=float(os.environ.get("DUET_BAND_S", 30.0)),
                     section=os.environ.get("DUET_BAND_SEC"))           # the ring rods' section (None: the cage's 3 mm rod)
# LED strips (step 27, Spark 4 Dec: "we are just going to use lef light strips"): the four usmile heads and their C-clips give
# way to one 12 V strip a side, taped along the front diagonal (T0-B7, T6-B7) facing out, as the Overseer's (its elec layout:
# 8 wide x 100, 12 V 2835 at 60 LED/m cut every 50, 12 g/m, E); the 12 V step-down and the switch stay in their core pockets.
# The 100 mm on the rod out of the camera's 30 deg cone and >= 12 from the prop discs, highest first (the Overseer's rule)
LEDSTRIP = "led_strips" in STEPS
if LEDSTRIP:
    P["LED_STRIP"] = dict(L=100.0, W=8.0, T=2.0, g_per_m=12.0, tape_g=0.5, disc_min=12.0)
    # the strips take 23 g off the nose (four heads and clips, 26.8 g, to two strips, 3.4 g): the balance moves the pack 15.5
    # forward (-46.7 to -31.2, C) and the core's rear plate with it to its CORE_X0 bound (-52, step 8), where the UBEC tray's
    # front end (x0 + 13.6) meets the Radxa's rear end (128 mm3). The rear plate now stops at -57 (DEFAULT: the tray's end 1.4
    # behind the Radxa; the core 5 longer than the pack alone needs); the alternative, the pack held at -36 (CG 1.1 aft), does
    # not move the plate past -52 and keeps the clash
    P["CORE_X0"] = -57.0
# Landing gains (step 29, Spark 4 Dec via the coordinator: "more fundfental structural gains", no annealing; the plain 1.5 x
# build with the band off, step 28, is the baseline): (1) print directions, the landing-limiting nodes printed so their sockets' loads cross the
# layers least (duet/tests/orient.py; the pods, and nodes far under their limit or whose support grows, keep the largest flat
# face down); (2) selective depths, every landing-path socket back to its base depth and deepened 0.1 at a time only where a
# landing case reads below the baseline's own height for it (duet/tests/landsel.py, with (1) on). Files: land_sel.json,
# print_down.json; DUET_LAND_SEL / DUET_ORIENT override them
LAND_GAINS = "landing_gains" in STEPS
HERE_ = os.path.dirname(os.path.abspath(__file__))
if LAND_GAINS or os.environ.get("DUET_LAND_SEL"):  # selective landing depths (a JSON file: {"node": {member: scale}, "core": {...},
    P["LAND_SEL"] = json.load(open(os.environ.get("DUET_LAND_SEL") or os.path.join(HERE_, "land_sel.json")))   # "default": scale})
if LAND_GAINS or os.environ.get("DUET_ORIENT"):    # print directions from duet/tests/orient.py's output (its "print_down")
    P["PRINT_DOWN"] = json.load(open(os.environ.get("DUET_ORIENT") or os.path.join(HERE_, "print_down.json")))["print_down"]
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
        sec = dict(d_out=od, d_in=di, bore=BORE.get(od, round(od + 0.2, 2)), wall=p["SOCKET_WALL"], depth=round(depth_d * od, 1),
                   E=float(c.get("E", 120e3)), strength_MPa=float(c.get("strength_MPa", 1000.0 if di == 0 else 600.0)),
                   material="carbon tube" if di > 0 else "carbon rod")
        ro, ri = od / 2, di / 2
        sec["A"] = float(np.pi * (ro ** 2 - ri ** 2)); sec["I"] = float(np.pi / 4 * (ro ** 4 - ri ** 4)); sec["J"] = 2 * sec["I"]
        sec["G"] = sec["E"] / 2.6
        sec["g_per_mm"] = float(c["g_per_m"]) / 1000.0 if c.get("g_per_m") else sec["A"] * 1.6e-3
        SECTIONS[f"c_{cls}"] = sec


carbon_sections(P)


def landing_sections():
    """step 24: each carbon section's landing-path twin (name + "_L"): depth x LAND_DEPTH, wall at least LAND_WALL, the wall
    kept over the slim nodes' SOCKET_WALL (wall_fixed)"""
    for k in ("c_cage", "c_struct", "tube64"):
        s_ = SECTIONS[k]
        SECTIONS[k + "_L"] = dict(s_, depth=round(LAND_DEPTH * s_["depth"], 2), wall=max(LAND_WALL, s_["wall"]), wall_fixed=True)


def on_landing_path(m):
    """step 24: a member with an end on the bottom ring (B0 to B7), a cage-to-core tie or a motor arm; step 26: the band's fins
    up to the top corners (T-W: a corner foot's load climbs its fin, the landing check's one-node hit on B1 failed T0-W0's
    9 deep socket at W0, 90.1 cm; at 13.5 the worst is B6-B7, 104.7, F)"""
    return (m["role"] in ("tie", "arm") or any(re.fullmatch(r"B\d", e) for e in (m["a"], m["b"]))
            or bool(re.fullmatch(r"T\d", m["a"]) and re.fullmatch(r"W\d", m["b"])))


if DEEP:
    landing_sections()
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
            csx = ((x1 - 20.0) if sx > 0 else (x0 + 20.0)) if not p.get("CS_X") else p["CS_X"][0 if sx > 0 else 1]   # (step 16: on the pods' diagonals)
            D.node(f"CS{k}", [csx, sy * cy, p["CS_Z"]], "core", body="core")   # arm socket, side face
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
        ho = (p.get("POD_HUB_OFF") or (0.0, 0.0))[0 if sx > 0 else 1] / np.sqrt(2.0)   # step 16: the hub off the motor's axis, out
        D.node(f"P{k}", [sx * (A + ho), sy * (A + ho), zpod], "cage" if V2 else "pod", material=p.get("POD_MAT", "pctg"))   # v2: a floor node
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
    if p.get("BAND"):                           # step 26: the wall band (see BAND above)
        zb_, s_c = float(p["BAND"]["z"]), float(p["BAND"]["s_corner"])
        ring_, D.shell_chords = [], []
        for top, bot in (("T0", "B0"), ("M1", "B1"), ("T2", "B2"), ("M3", "B3"), ("T4", "B4"), ("M5", "B5"), ("T6", "B6")):
            A_, B_ = D.nodes[top]["p"], D.nodes[bot]["p"]
            V_ = A_ + (A_[2] - zb_) / (A_[2] - B_[2]) * (B_ - A_)
            w_ = "W" + top[1:]
            if top[0] == "T":                   # a corner: 30 out in plan on a fin (the post stays whole)
                o_ = np.array([V_[0], V_[1], 0.0]); o_ /= np.linalg.norm(o_)
                D.node(w_, V_ + s_c * o_, "cage", body=w_)
                D.member(top, w_, p["CAGE_SECTION"], "cage")
                D.member(w_, bot, p["CAGE_SECTION"], "cage")
            else:                               # a mid: on the post, the post in two (the shell keeps the post's line)
                D.node(w_, V_, "cage", body=w_)
                m_ = [m for m in D.members if {m["a"], m["b"]} == {top, bot}][0]
                m_.update(a=top, b=w_, name=f"{top}-{w_}")
                D.member(w_, bot, p["CAGE_SECTION"], "cage")
                D.shell_chords.append((top, bot))
            ring_.append(w_)
        for a_, b_ in zip(ring_[:-1], ring_[1:]):
            D.member(a_, b_, p["BAND"].get("section") or p["CAGE_SECTION"], "cage")
        D.extra["wall_band"] = dict(z=zb_, corner_out_mm=s_c, nodes=ring_, open="the front (the camera's cone)",
                                    nodes_at={n: [round(float(v), 2) for v in D.nodes[n]["p"]] for n in ring_})
    # merged groups: every member with both ends in one group is a printed bar of that group's single print
    for g in p.get("MERGE") or ():
        names, keep = g[1], {tuple(sorted(t)) for t in (g[2] if len(g) > 2 else ())}
        for m in D.members:
            if m["a"] in names and m["b"] in names and tuple(sorted((m["a"], m["b"]))) not in keep:
                m["section"] = p.get("BAR", "bar68")
    rp = p.get("REAR_PRINTED")                    # step 17: the rear foot's ties printed (bars), B3 and its struts one piece
    for m in D.members if rp else ():
        if {m["a"], m["b"]} in [{rp["node"], t} for t in rp["ties"]]:
            m["section"] = rp["bar"]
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
    for m in D.members if DEEP else ():          # step 24: the landing path's sockets deeper, walls 3.0
        if on_landing_path(m) and m["section"] + "_L" in SECTIONS:
            m["section"] += "_L"
    D.min_stop = {}
    gap_ = NODE_KW.get("gap", 3.0)
    if FACE:                                     # step 25: each face's floor height and the socket starts its insert moves out
        D.extra["faces"] = {}
        for n in [n for n, v in D.nodes.items() if v["kind"] == "cage" and capped(n)]:
            zf = FC.z_pick(FACE_SPEC, n, FACE_MODE)
            Rt = G._rot_z_to(cap_dir(n, D.nodes[n]["p"])).T
            st0, moved = D.socket_stops(n, gap=gap_), []
            for k, w, sec in D.dirs_at(n, printed=False):
                s_ = FC.stop_for_insert(FACE_SPEC, zf, Rt @ np.asarray(w, float), sec["bore"] / 2, sec["depth"], st0[k])
                if s_ > st0[k] + 1e-6:
                    D.min_stop[(k, n)] = s_
                    moved.append(dict(member=D.members[k]["name"], stop_was=round(st0[k], 2), stop=round(s_, 2), out_mm=round(s_ - st0[k], 2)))
            D.extra["faces"][n] = dict(z_f=zf, z_f_today=float(FACE_SPEC["nodes"][n]["z_f"]), mode=FACE_MODE, moved=moved)
    if DEEP:                                     # step 24: a short member's sockets deepen only while MIN_EXPOSED of rod stays bare
        D.extra["landing_depth_capped"] = []
        # each build starts from the uncapped core depths (balanced() builds again on the same p: a capped depth read back as
        # the base shrank the core ends build after build)
        p["CORE_TIE_DEPTH"] = dict(p.setdefault("_CORE_TIE_DEPTH0", dict(p.get("CORE_TIE_DEPTH") or {})))
        LS_ = p.get("LAND_SEL")                  # selective depths (the landing gains, WEIGHT.md "Landing v2"): per member, the
        sc_ = {}                                 # scale over the base depth at its node ends ("node") and at its core end ("core");
        for k, m in enumerate(D.members):        # a member not listed takes LAND_SEL["default"] (no LAND_SEL: LAND_DEPTH everywhere)
            if not m["section"].endswith("_L"):
                continue
            for e in (m["a"], m["b"]):
                kind_ = "core" if D.nodes[e]["body"] == "core" else "node"
                sc_[(k, e)] = float((LS_ or {}).get(kind_, {}).get(m["name"], (LS_ or {}).get("default", LAND_DEPTH)))
            if not LS_:
                continue
            sec = SECTIONS[m["section"]]
            s_n = max([sc_[(k, e)] for e in (m["a"], m["b"]) if D.nodes[e]["body"] != "core"] or [LAND_DEPTH])
            for e in (m["a"], m["b"]):
                if D.nodes[e]["body"] == "core":   # the core's end: its base (CORE_TIE_DEPTH, the arms' ARM_CORE_DEPTH, else the
                    p["CORE_TIE_DEPTH"][m["name"]] = round((arm_core_depth(D, p, k, e) or sec["depth"]) / LAND_DEPTH * sc_[(k, e)], 2)
                else:                              # section's) times its scale
                    sc_[(k, e)] = s_n               # one section a member: its node ends share the larger scale
            if s_n != LAND_DEPTH:
                nm_ = f"{m['section']}~{m['name']}"
                SECTIONS[nm_] = dict(sec, depth=round(sec["depth"] / LAND_DEPTH * s_n, 2))
                m["section"] = nm_
        if LS_:
            D.extra["landing_depth_scales"] = {f"{D.members[k]['name']}@{e}": v for (k, e), v in sc_.items()}
        stops_ = {n: D.socket_stops(n, gap=gap_) for n in D.nodes}
        for k, m in enumerate(D.members):
            if "_L" not in m["section"]:
                continue
            sec = SECTIONS[m["section"]]
            ends = [(e, arm_core_depth(D, p, k, e) or sec["depth"]) for e in (m["a"], m["b"])]
            cut = float(np.linalg.norm(D.nodes[m["b"]]["p"] - D.nodes[m["a"]]["p"])) - stops_[m["a"]].get(k, 0.0) - stops_[m["b"]].get(k, 0.0)
            deep = sum(d_ for _, d_ in ends)
            if deep <= cut - MIN_EXPOSED:
                continue
            budget = cut - MIN_EXPOSED
            base_ = {e: d_ / sc_.get((k, e), LAND_DEPTH) for e, d_ in ends}   # each end's own base depth (scale 1)
            core_e = [e for e, _ in ends if D.nodes[e]["body"] == "core"]
            if core_e:                           # the core's end first, the node's end at least its own base depth
                ce = core_e[0]; dc = dict(ends)[ce]; ne_, dn = [(e, d_) for e, d_ in ends if e != ce][0]
                c_ = max(base_[ce], min(dc, budget - base_[ne_]))
                new = {e: round(c_ if e == ce else max(base_[ne_], min(dn, budget - c_)), 2) for e, _ in ends}
            else:
                f = max(1.0, budget / sum(base_.values()))      # the share of the deepening that fits
                new = {e: round(base_[e] * f, 2) for e, _ in ends}
            for e, d_ in new.items():
                if D.nodes[e]["body"] == "core":
                    p["CORE_TIE_DEPTH"] = dict(p.get("CORE_TIE_DEPTH") or {}, **{m["name"]: d_})
                else:
                    nm_ = f"{m['section']}~{m['name']}"
                    SECTIONS[nm_] = dict(sec, depth=d_)
                    m["section"] = nm_
            D.extra["landing_depth_capped"].append(dict(member=m["name"], cut_mm=round(cut, 1), deep_mm=[d_ for _, d_ in ends],
                                                        kept_mm=list(new.values()), bare_mm=round(cut - sum(new.values()), 1)))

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


def print_down_override(D, p):
    """print directions set by the landing orientation search (duet/tests/orient.py), on the node and pod parts. Run in make_parts
    before socket_finish: the parts do not exist yet in build() (where this sat until the step-28 rows: L27O read the plain
    build's 99.4)"""
    if not p.get("PRINT_DOWN"):
        return
    for r_ in D.parts:
        nm_ = r_["name"]
        key = nm_[5:] if nm_.startswith("node ") else (f"P{int(nm_.split()[-1]) - 1}" if nm_.startswith("motor pod ") else None)
        if key in p["PRINT_DOWN"]:
            r_["print_down"] = [round(float(v), 4) for v in p["PRINT_DOWN"][key]]
            r_["print_down_from"] = "the landing orientation search (duet/tests/orient.py, F)"
    D.extra["print_down_set"] = sorted(k for k in p["PRINT_DOWN"] if k in D.nodes or k.startswith("P"))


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


RADXA_HOLES = ((3.55, 3.60), (3.60, 26.45), (61.40, 3.60), (61.40, 26.50))   # dimensions.md H: O2.82 (M2.5) on the 65 x 30 board
                                                                           # (X along it from its rear end, Y from its port edge)


def radxa_box(p):
    """the Radxa Zero 3W as placed (step 16): board 65 x 30, PCB 1.6, ports out of its Y0 edge on -y (1.5 over), the microSD
    2.86 under, the USB-C 3.16 over (dimensions.md H); and its Heatsink 5519A (55 x 19, its top 1.5 over the USB-C, E)"""
    R = p["RADXA"]
    top = R["pcb_z"] + 1.6
    board = ([R["x0"], -16.5, R["pcb_z"] - 2.86], [R["x0"] + 65.0, 15.0, top + 3.16])
    L, W, h = R["sink"]
    sink = ([R["x0"] + (65.0 - L) / 2, -W / 2, top], [R["x0"] + (65.0 + L) / 2, W / 2, top + h])
    return board, sink


def radxa_solid(p):
    """the Radxa Zero 3W as its STEP has it (dimensions.md H, C; board X along drone x from its tail end x0, board Y = drone y +
    15): PCB 1.6; parts on top 1.6; the two USB-C 3.16 tall (X 37.1 to 46.0, 49.6 to 58.5) and the micro HDMI 3.03 (X 9.2 to
    15.7) over the Y 0 edge by 1.5 / 1.25, 7.5 deep (E); parts under it 1.55, but a 6.5 square round each hole (its pad, E,
    CHECK); the microSD slot 2.86 under (X 0 to 4.9, Y 7.8 to 22.3) and the card 2.5 past X 0 (E)"""
    R = p["RADXA"]
    x0, pz = R["x0"], R["pcb_z"]
    top = pz + 1.6
    b = lambda X0, X1, Y0, Y1, z0, z1: G.box([x0 + X0, Y0 - 15.0, z0], [x0 + X1, Y1 - 15.0, z1])
    under = G.diff(b(0.0, 65.0, 0.0, 30.0, pz - 1.55, pz + 0.01),
                   [G.box([x0 + X - 3.25, Y - 15.0 - 3.25, pz - 2.0], [x0 + X + 3.25, Y - 15.0 + 3.25, pz + 0.02]) for X, Y in RADXA_HOLES])
    return G.union([b(0.0, 65.0, 0.0, 30.0, pz, top + 1.6), under,
                    b(37.1, 46.0, -1.5, 7.5, top - 0.01, top + 3.16), b(49.6, 58.5, -1.5, 7.5, top - 0.01, top + 3.16),
                    b(9.2, 15.7, -1.25, 7.5, top - 0.01, top + 3.03),
                    b(0.0, 4.9, 7.8, 22.3, pz - 2.86, pz + 0.01), b(-2.5, 0.01, 9.5, 20.5, pz - 2.0, pz - 1.0)])


def core_mounts(D, p, x0, x1, cy, z0, z1):
    """step 16's drawn mounts printed with the core: the Radxa's four posts, the XR2's pocket, the UBEC's tray off the rear
    plate with the light switch's pocket under it, the 12 V step-down's pocket, the XT60W's pocket under the floor and the flow sensor's drawer under its shelf; returns (solids by
    group, cuts, info). Every screw goes in D.extra["screws"], every interface in D.extra["interfaces"]"""
    S, R = p["STRAP"], p["RADXA"]
    sol = {"radxa": [], "xr2": [], "ubec": [], "buck": [], "xt60": [], "flow": []}
    cut = []
    info = {}
    scr = D.extra.setdefault("screws", [])
    itf = D.extra.setdefault("interfaces", [])
    # Radxa: 6 x 6 posts from the floor up to its board, each tied out into the rail by a web 2 under the board (gusset); M2.5
    # pan heads down through the board's O2.82 holes into O2.2 pilots (the Pi's rule, dimensions.md M), from above
    pz = R["pcb_z"]
    holes = [(R["x0"] + X, Y - 15.0) for X, Y in RADXA_HOLES]
    for i, (hx, hy) in enumerate(holes):
        sy = np.sign(hy)
        sol["radxa"].append(G.rbox([hx - 3.0, hy - 3.0, z0], [hx + 3.0, hy + 3.0, pz], 0.8))
        lo_y, hi_y = sorted([hy, sy * (cy - 0.5)])
        sol["radxa"].append(G.rbox([hx - 3.0, lo_y, z0], [hx + 3.0, hi_y, pz - 2.0], 0.8))
        cut.append(G.cyl([hx, hy, pz - 5.5], [hx, hy, pz + 1.0], 1.1))                       # pilot O2.2, 5.5 deep
        scr.append(MT.screw(f"Radxa {i + 1}", "core", [hx, hy, pz + 1.6], [0, 0, -1], "M2.5 x 6 pan head",
                            excl=["Radxa Zero 3W", "Radxa heatsink 5519A (E)"], length=MT.ACCESS["M2.5"],
                            note="down through the board into its post (pilot 2.2), through the deck's window" + (
                                 " ahead of the FC" if hx > 0 else " behind the FC")))
        itf.append(dict(part="core", kind="post", at=[round(hx, 2), round(hy, 2), round(pz, 2)], axis=[0, 0, 1], d=2.2, depth=5.5,
                        body="6 x 6 post, web to the rail"))
    if "CH" in D.nodes:                          # the head boom node CH's hub reached 3.5 into the board's front end: its back
        xf = R["x0"] + 65.0                      # trimmed 0.5 clear of it over the board's height (the boom's socket is all
        cut.append(G.box([xf - 8.0, -8.0, pz - 1.9], [xf + 0.5, 8.0, pz + 1.6 + 3.5]))   # ahead of CH: its stop at x 31; the
                                                 # box holds only the hub: the Radxa's posts stand at |y| 8.4 and out)
    board, sink = radxa_box(p)
    info["radxa"] = dict(holes=[[round(h[0], 2), round(h[1], 2)] for h in holes], board_underside_z=pz, posts="6 x 6, pilot 2.2 x 5.5",
                         box=[list(map(float, v)) for v in board], heatsink=[list(map(float, v)) for v in sink],
                         air_over_heatsink_mm=round(p["FC_POST"]["z0"] - sink[1][2], 2))
    # XR2 Nano: a sleeve standing on the rear end frame's bottom bar against the rear plate, the receiver upright in it (its
    # 16 along y, 12 up, its 6 with the tower antenna along x, the tower toward the rear plate's slot); open on top, its back
    # wall only 3 high so the tower stands free; two 0.6 lips over its top corners (snapped in, E)
    X = p["XR2"]
    xa, ya, za = x0 + 5.3, -13.65, z0 + 6.6
    xb, yb, zb = xa + X["H"] + 0.3, ya + X["L"] + 0.3, za + X["W"] + 0.3
    sl = G.diff(G.rbox([xa - 2.0, ya - 2.0, za - 2.0], [xb + 2.0, yb + 2.0, zb], 0.8),
                [G.box([xa, ya, za], [xb, yb, zb + 3.0]), G.box([xa - 3.0, ya + 2.0, za + 3.0], [xa + 0.5, yb - 2.0, zb + 3.0])])
    lips = [G.box([xb - 0.6, ya, zb - 2.0], [xb, ya + 3.0, zb]), G.box([xb - 0.6, yb - 3.0, zb - 2.0], [xb, yb, zb])]
    sol["xr2"] = [G.union([sl] + lips)]
    D.extra["xr2_lips"] = [[[xb - 0.6, ya, zb - 2.0], [xb, ya + 3.0, zb]], [[xb - 0.6, yb - 3.0, zb - 2.0], [xb, yb, zb]]]
    D.extra["xr2_box"] = [[xa + 0.15, ya + 0.15, za], [xa + 0.15 + X["H"], ya + 0.15 + X["L"], za + X["W"]]]
    info["xr2"] = dict(cavity=[[round(xa, 2), ya, za], [round(xb, 2), round(yb, 2), round(zb, 2)]],
                       held="an upright sleeve, 0.3 clear, its back wall 3 high so the tower antenna stands free toward the rear "
                            "plate's slot, two 0.6 lips over the receiver's top corners (snapped in, E); 16 x 12 x 6 the maker's")
    itf.append(dict(part="core", kind="pocket", lo=[round(xa, 2), ya, za], hi=[round(xb, 2), round(yb, 2), round(zb, 2)], what="XR2 Nano"))
    # UBEC (ZTW UBEC 8A G2, 48 x 22 x 7): flat on its 48 x 22 face in an open tray off the rear plate's outer face, on top of the
    # CQ lugs (printed with the core; the core has no room beside the Radxa and the FC's posts, and the boom put 19 g 64 ahead of
    # the CG). On its 48 x 7 edge (22 tall, z -10 to 12) its top stood 7.1 off the rear prop discs (rule 12); lowering it on edge
    # ran it into the strap's path over the tray's rear bar and the rear struts' tops (x -97 to -105), so it lies flat with its
    # top at z UBEC z0 + 7 (5.85: 12.15 under the band where the discs pass over it). The tray's floor sits 0.1 over the CQ lugs'
    # tops (-1.25) and fuses into them; a web under it to the rear plate carries its overhang aft of the lugs. 0.15 a side, a
    # strip of foam tape under it (E), two 2.5 mm zip ties round its rear end (x under -106, where a tie's head stays 12 off the
    # discs) through slots in the floor; its leads out of its front end, over the rear plate into the deck's rear window. The
    # light switch in a pocket under the tray's rear end, its lever out the back
    U = p["UBEC"]
    uz, hw = U["z0"], U["W"] / 2 + 0.15                                # the cavity: 22.3 across, from the floor's top up
    ux1 = x0 - U["gap"]; ux0 = ux1 - U["L"]
    cx_ = ux0 - 2.0                                                    # the tray's rear end wall
    ut = uz + U["H"]                                                   # the UBEC's top
    chan = [G.rbox([cx_, -hw - 2.0, uz - 2.0], [x0 + 1.0, hw + 2.0, ut], 0.8),
            G.hull([G.box([x0 - 0.5, -1.25, z0], [x0 + 0.5, 1.25, uz - 1.0]),
                    G.box([ux0 + 12.0, -1.25, uz - 2.5], [ux0 + 13.0, 1.25, uz - 1.0])])]   # a web under the floor to the rear plate
    sw = (4.0, 8.0, 4.5)                                               # the switch body: x, y, z (not named: E)
    sz1 = uz - 2.0; sz0 = sz1 - sw[2] - 1.0
    chan.append(G.rbox([cx_, -sw[1] / 2 - 2.1, sz0 - 2.1], [cx_ + sw[0] + 4.1, sw[1] / 2 + 2.1, sz1 + 0.5], 0.8))
    ccut = [G.box([ux0, -hw, uz], [ux1 + 3.0, hw, ut + 2.0])]          # open top; the front end open for the leads
    for xt in (ux0 + 4.0, ux0 + 9.5):                                  # the two ties' slots through the floor, each side of the web
        for sy in (1, -1):
            ylo, yhi = sorted([sy * 2.5, sy * (hw - 1.0)])
            ccut.append(G.box([xt - 1.6, ylo, uz - 3.0], [xt + 1.6, yhi, uz + 0.1]))
    sx0, sy0 = cx_ + 2.0, -sw[1] / 2                                  # 2.0 of back wall, the lever through it
    D.extra["switch_box"] = [[round(sx0, 3), sy0, round(sz0, 3)], [round(sx0 + sw[0], 3), sy0 + sw[1], round(sz0 + sw[2], 3)]]
    ccut += [G.box([sx0, sy0 - 0.1, sz0 - 3.0], [sx0 + sw[0] + 0.1, sy0 + sw[1] + 0.1, sz0 + sw[2] + 0.1]),   # pushed up from below
             G.box([cx_ - 1.0, -1.5, sz0 - 3.0], [sx0 + 0.5, 1.5, sz0 + 3.5])]       # the lever's slot, out the back, open below
    sol["ubec"] = [G.diff(G.union(chan), ccut)]
    D.extra["ubec_box"] = [[round(ux0, 3), -U["W"] / 2, uz], [round(ux1, 3), U["W"] / 2, ut]]
    info["ubec"] = dict(box=D.extra["ubec_box"], held="flat on its 48 x 22 face in an open tray off the rear plate, on top of the CQ "
                                                      "lugs (0.15 a side, 2.0 walls and floor, a web under the floor to the rear plate), "
                                                      "printed with the core; foam tape under it (E) and two 2.5 mm zip ties round its "
                                                      "rear end through slots in the floor", size=[U["L"], U["W"], U["H"]],
                        top_z=round(ut, 2), ties_x=[round(ux0 + 4.0, 2), round(ux0 + 9.5, 2)],
                        src="ZTW UBEC 8A G2 48 x 22 x 7, 14 g (MotionRC listing, E); leads out of its short ends (to confirm)")
    info["switch"] = dict(box=D.extra["switch_box"], held="a press-fit pocket under the UBEC tray's rear end (0.1 a side), its lever out "
                                                         "the back through a 3 x 2.5 slot (the switch is not named: its size is E)")
    itf.append(dict(part="core", kind="channel", lo=D.extra["ubec_box"][0], hi=D.extra["ubec_box"][1], what="ZTW UBEC 8A G2"))
    itf.append(dict(part="core", kind="pocket", lo=D.extra["switch_box"][0], hi=D.extra["switch_box"][1], what="light switch"))
    # 12 V step-down for the LEDs (4S is 14.8 to 16.8 V; the LEDs are 12 V; no series resistor): a pocket on the front plate's
    # outer face, above the boom's collar, upright (17 across, 11 up, 4 deep), one zip tie over it (E: a Mini-360 class module)
    B = p["BUCK"]
    bx0, bx1, bz0 = x1 + 1.2, x1 + 1.2 + B["H"] + 0.3, -4.5
    D.extra["buck_box"] = [[bx0 + 0.15, -B["L"] / 2, bz0], [bx0 + 0.15 + B["H"], B["L"] / 2, bz0 + B["W"]]]
    sol["buck"] = [G.diff(G.rbox([x1 - 0.5, -B["L"] / 2 - 2.3, bz0 - 2.0], [bx1 + 2.0, B["L"] / 2 + 2.3, bz0 + B["W"] - 3.0], 0.8),
                          [G.box([bx0, -B["L"] / 2 - 0.15, bz0], [bx1, B["L"] / 2 + 0.15, bz0 + B["W"] + 1.0]),
                           G.box([bx1 - 0.5, -3.0, bz0 + 2.0], [bx1 + 3.0, 3.0, bz0 + B["W"]])])]      # the front wall's window
    info["buck"] = dict(box=D.extra["buck_box"], held="an open-top pocket on the front plate, 0.15 a side, one zip tie over it (E); "
                                                     "not needed if the FC has a 12 V pad (CHECK)")
    itf.append(dict(part="core", kind="pocket", lo=D.extra["buck_box"][0], hi=D.extra["buck_box"][1], what="12 V step-down"))
    # XT60W (drone side): a pocket under the floor's front, the housing face down; pressed in and bonded (J-B Weld, the rods'
    # glue: the manual says the plug is not load-bearing, the bond takes the unplugging pull), its leads up through the floor's
    # slot and forward under the Radxa; the pack's plug mates from below (the pair 33.0 long, Amass)
    xt, XW = S["xt"], p["XT60W"]
    hx_, hy_ = XW["T"] / 2 + 0.2, XW["W"] / 2 + 0.2                      # 0.2 a side (E)
    zface = z0 - XW["L"] - 0.3
    gus = [G.hull([G.box([xt - hx_ - 2.0, sy * (hy_ + 1.0) - 1.0, z0 - 8.0], [xt + hx_ + 2.0, sy * (hy_ + 1.0) + 1.0, z0 - 7.9]),
                   G.box([xt - hx_ - 2.0, sy * (hy_ + 7.0) - 1.0, z0 - 0.1], [xt + hx_ + 2.0, sy * (hy_ + 7.0) + 1.0, z0 + 1.0])])
           for sy in (1, -1)]                                                                    # two gussets out under the floor
    sol["xt60"] = [G.diff(G.union([G.rbox([xt - hx_ - 2.0, -hy_ - 2.0, zface], [xt + hx_ + 2.0, hy_ + 2.0, z0 + 1.7], 0.8)] + gus),
                          [G.box([xt - hx_, -hy_, zface - 1.0], [xt + hx_, hy_, z0 - 0.3])])]
    cut.append(G.box([xt - hx_ + 2.0, -hy_ + 2.0, z0 - 0.5], [xt + hx_ - 2.0, hy_ - 2.0, z0 + 3.0]))   # the leads' slot up through the
                                                                         # floor: a 2.0 lip round it over the housing (its stop)
    D.extra["xt60w"] = dict(face_z=round(zface, 2), box=[[xt - XW["T"] / 2, -XW["W"] / 2, zface], [xt + XW["T"] / 2, XW["W"] / 2, zface + XW["L"]]])
    info["xt60"] = dict(face_z=round(zface, 2), held="a pocket 0.2 a side under the floor, pressed in and bonded (J-B Weld), two gussets "
                                                     "into the floor, a 2.0 lip over the housing (its stop up); leads up through a "
                                                     f"{2 * hx_ - 4.0:.1f} x {2 * hy_ - 4.0:.1f} slot", housing=[XW["L"], XW["W"], XW["T"]],
                        pair_mm=XW["pair"], src="Amass XT60W-F manual (housing 20.2 x 15.5 x 8.1, pair 33.0); the XT60W-M: not published (E)")
    itf.append(dict(part="core", kind="pocket", lo=D.extra["xt60w"]["box"][0], hi=D.extra["xt60w"]["box"][1], what="XT60W drone side"))
    # flow MTF-02P: a drawer under its shelf: two side walls, a 1.0 lip under each long edge, a rear stop 1.3 behind the board
    # (its SH1.0-4P plug overhangs 1.0 there) with the plug's lead slot; slid in from the front, one 2.5 mm zip tie at the front
    F = p["FLOW"]
    pl_x, pl_w, pl_h = F["plug"]
    fx0, fx1 = x1 + 8.0, x1 + 8.0 + F["L"]
    fz1 = z0 - 3.5; fz0 = fz1 - F["H"]
    hw = F["W"] / 2
    D.extra["flow_box"] = [[fx0, -hw, fz0], [fx1, hw, fz1]]
    D.extra["flow_plug"] = [[fx0 - pl_x, -pl_w / 2, fz1 - pl_h], [fx0, pl_w / 2, fz1]]
    walls = [G.rbox([fx0 - 3.6, sy * (hw + 0.3) if sy > 0 else -(hw + 2.3), fz0 - 2.0], [fx1 + 0.3, (hw + 2.3) if sy > 0 else -(hw + 0.3), fz1 + 0.5], 0.8)
             for sy in (1, -1)]
    lips = [G.box([fx0 - 3.6, sy * (hw - 1.0) if sy > 0 else -(hw + 0.3), fz0 - 2.0], [fx1 + 0.3, (hw + 0.3) if sy > 0 else -(hw - 1.0), fz0 - 0.2])
            for sy in (1, -1)]
    stop = G.diff(G.rbox([fx0 - 3.6, -(hw + 2.3), fz0 - 2.0], [fx0 - 1.3, hw + 2.3, fz1 + 0.5], 0.8),
                  [G.box([fx0 - 4.0, -pl_w / 2 - 0.5, fz0 - 0.5], [fx0, pl_w / 2 + 0.5, fz1 + 1.0])])    # the plug's lead slot
    sol["flow"] = [G.union(walls + lips + [stop])]
    cut += [G.box([fx1 - 6.0, sy * (hw + 2.3) - 1.6 if sy > 0 else -(hw + 2.3) - 0.01, fz1 - 1.5], [fx1 - 3.0, (hw + 2.31) if sy > 0 else -(hw + 2.3) + 1.6, fz1 + 0.6])
            for sy in (1, -1)]                                                                    # the zip tie's two slots
    info["flow"] = dict(box=D.extra["flow_box"], plug=D.extra["flow_plug"],
                        held="a drawer: two walls, a 1.0 lip under each long edge (2.0 thick), a rear stop 1.3 behind the board with "
                             "the plug's lead slot, one 2.5 mm zip tie at the front end; 21.6 x 16 x 6.5 (maker)")
    itf.append(dict(part="core", kind="pocket", lo=D.extra["flow_box"][0], hi=D.extra["flow_box"][1], what="MTF-02P"))
    return sol, cut, info


def led_clip(D, k_top, k_bot, s, rod_d, led):
    """one usmile LED (O11 x 26) on a front diagonal (k_top - k_bot, a cage rod), s along it from k_top: a round clamp ring (bore
    O11.3, 2.0 wall, 12 long) beside the rod, its lens 1.5 behind the clip, light along +x; a stem to a C-clip snapped onto the
    rod (bore rod + 0.1, 2.0 wall, open 0.8 under the rod's diameter, away from the stem). Returns (clip solid, LED solid, info)"""
    a, b = np.asarray(D.nodes[k_top]["p"], float), np.asarray(D.nodes[k_bot]["p"], float)
    r_ = (b - a) / np.linalg.norm(b - a)
    q = a + (b - a) * s
    e = np.cross([1.0, 0.0, 0.0], r_); e /= np.linalg.norm(e)
    if np.dot(e, [0.0, np.sign(a[1]), 0.0]) < 0:                # outward-down from the rod, toward the corner post (off the window)
        e = -e
    R_led = led["d"] / 2
    rc = rod_d / 2 + 0.05
    off = rc + 2.0 + 0.6 + 2.0 + R_led + 0.15                   # rod, clip wall, a gap, the ring's wall, the LED
    c = q + e * off
    ex = np.array([1.0, 0.0, 0.0])
    lens = c + ex * 1.0
    led_s = G.cyl(lens - ex * led["L"], lens, R_led)
    ring = G.diff(G.cyl(lens - ex * 13.0, lens - ex * 1.0, R_led + 0.15 + 2.0), [G.cyl(lens - ex * 14.0, lens, R_led + 0.15)])
    w_ = np.cross(r_, e); w_ /= np.linalg.norm(w_)
    clip = G.diff(G.cyl(q - r_ * 4.0, q + r_ * 4.0, rc + 2.0),
                  [G.cyl(q - r_ * 5.0, q + r_ * 5.0, rc), MT.obox(q, r_, w_, e, [-5.0, -(rod_d - 0.8) / 2, -6.0], [5.0, (rod_d - 0.8) / 2, 0.0])])
    stem = G.hull([MT.obox(q, r_, w_, e, [-4.0, -4.0, rc + 0.5], [4.0, 4.0, rc + 2.0]),
                   MT.obox(c - ex * 7.0, r_, w_, e, [-4.0, -4.0, -(R_led + 2.15)], [4.0, 4.0, -(R_led + 1.0)])])
    solid = G.diff(G.union([clip, ring, stem]), [G.cyl(lens - ex * 14.0, lens + ex * 1.0, R_led + 0.15), G.cyl(q - r_ * 5.0, q + r_ * 5.0, rc)])
    return solid, led_s, dict(rod=f"{k_top}-{k_bot}", s=s, centre=[round(float(v), 2) for v in c], axis=[1.0, 0.0, 0.0],
                              clip_bore=round(2 * rc, 2))


def led_strips(D, p, rod_d):
    """step 27: one strip a side on the front diagonal (T0-B7, T6-B7): the L on the rod out of the camera's 30 deg cone, >= disc_min
    from every prop disc, highest first (the Overseer's led_strip); the strip's back on the rod, facing out of the cage square to the
    rod. Returns [dict(side, member, from_node, s_from_mm, s_to_mm, s_mid, ends, facing, disc_clear_mm, in_camera_view, solid, mass_g)]"""
    LS, CAMP = p["LED_STRIP"], p["CAM"]
    apex = np.array([CAMP["x1"] - CAMP["L"] / 2, 0.0, CAMP["zc"]]); ccos = np.cos(np.radians(30.0))
    def in_cam(pts):
        w = pts - apex; return bool(np.any(w[:, 0] > np.linalg.norm(w, axis=1) * ccos))
    def disc_d(pts):
        out = 1e9
        for pr in D.props:
            c = np.asarray(pr["centre"], float); q = pts - c
            out = min(out, float(np.min(np.hypot(np.maximum(np.hypot(q[:, 0], q[:, 1]) - pr["r_mm"], 0.0),
                                                 np.maximum(np.abs(q[:, 2]) - pr["half_t_mm"], 0.0)))))
        return out
    res = []
    for k_top, side in (("T0", "left"), ("T6", "right")):
        pa, pb = np.asarray(D.nodes[k_top]["p"], float), np.asarray(D.nodes["B7"]["p"], float)
        Lr = float(np.linalg.norm(pb - pa)); ax = (pb - pa) / Lr
        mid = (pa + pb) / 2; o_ = mid - np.array([0.0, 0.0, -10.0])
        outn = o_ - (o_ @ ax) * ax; outn /= np.linalg.norm(outn); ey = np.cross(outn, ax)
        k_ = next(k for k, m in enumerate(D.members) if {m["a"], m["b"]} == {k_top, "B7"})
        dep_ = SECTIONS[D.members[k_]["section"]]["depth"]       # the strip starts past each collar's mouth, 1 clear (the landing
        stop_ = lambda n_: D.stops.get((k_, n_), D.socket_stops(n_, gap=NODE_KW.get("gap", 3.0)).get(k_, 0.0))   # path's deeper
        lo_, hi_ = max(15.0, stop_(k_top) + dep_ + 1.0), Lr - max(15.0, stop_("B7") + dep_ + 1.0)                 # collars, step 24)
        best = None
        for s0 in np.arange(lo_, hi_ - LS["L"] + 0.1, 2.5):
            t = np.linspace(s0, s0 + LS["L"], 21)
            pts = np.vstack([pa + np.outer(t, ax) + outn * (rod_d / 2 + h) + ey * w for h in (0.0, LS["T"]) for w in (-LS["W"] / 2, LS["W"] / 2)])
            cam, dd = in_cam(pts), disc_d(pts)
            score = (not cam and dd >= LS["disc_min"], dd >= LS["disc_min"], -s0)
            if best is None or score > best[0]:
                best = (score, s0, cam, dd)
        _, s0, cam, dd = best
        solid = MT.obox(pa, ax, ey, outn, [s0, -LS["W"] / 2, rod_d / 2 + 0.1], [s0 + LS["L"], LS["W"] / 2, rod_d / 2 + 0.1 + LS["T"]])
        res.append(dict(side=side, member=f"{k_top}-B7", from_node=k_top, s_from_mm=round(float(s0), 1),
                        s_to_mm=round(float(s0 + LS["L"]), 1), s_mid=round(float((s0 + LS["L"] / 2) / Lr), 3), rod_len_mm=round(Lr, 1),
                        facing=outn.round(3).tolist(), disc_clear_mm=round(dd, 1), in_camera_view=bool(cam), solid=solid,
                        mass_g=round(LS["L"] / 1000 * LS["g_per_m"] + LS["tape_g"], 2), length_mm=LS["L"], width_mm=LS["W"]))
    return res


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
    if p.get("XT60W") and D.extra.get("xt60w"):                 # step 16: the XT60W pair (Spark bought Amass XT60W, no panel part)
        XW, xw = p["XT60W"], D.extra["xt60w"]
        lo, hi = xw["box"]; zf = xw["face_z"]; ex_ = XW["pair"] - XW["L"]
        D.bought_box("XT60W-M (drone side)", lo, hi, 5.0, color="#f4a261", group="core",
                     note="Amass XT60W-M on the drone's leads, face down in its pocket under the core's front floor, bonded "
                          "(J-B Weld); drawn on the XT60W-F housing 20.2 x 15.5 x 8.1 (Amass manual: the male's outline is not "
                          "published, E); its leads up through the floor's slot and forward under the Radxa to the FC")
        D.bought_box("XT60 plug", [lo[0], lo[1], zf - ex_], [hi[0], hi[1], zf], 4.0, color="#f4a261", group="core",
                     note=f"the pack's own XT60 on its lead, plugged up into the drone's from below (the mated pair {XW['pair']:g} long, "
                          "Amass); the lead runs back to the pack's front face beside the strap. Unplugged first, then the strap opened")
        D.parts[-1]["swap"] = True; D.parts[-1]["unplug_first"] = True
        info.update(kind="velcro strap", printed_g=round(mount_g, 2), drone_side_g=round(mount_g, 2), cartridge_g=0.0,
                    xt60=[round(xt, 2), 0.0, round(zf, 2)],
                    xt60_detail=dict(face=[round(xt, 2), 0.0, round(zf, 2)], facing=[0.0, 0.0, -1.0], kind="XT60W pair in a bonded pocket",
                                     body=dict(min=[round(v, 2) for v in lo], max=[round(v, 2) for v in hi]),
                                     plug=dict(min=[round(lo[0], 2), round(lo[1], 2), round(zf - ex_, 2)], max=[round(hi[0], 2), round(hi[1], 2), round(zf, 2)]),
                                     reach="by hand from below, through the bottom ring's opening, ahead of the pack's front end"),
                    bought_g=dict(strap=5.0, anti_slip_strip=1.0))
        return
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


def rear_foot(D, p):
    """step 17: the rear foot B3 and its two struts to CQ / CQr printed as one piece (bars in place of the 6 x 4 tubes), each strut
    ending in a lap joint 9 short of CQ: its outer tongue (t_strut thick) on the core's inner tongue (t_core thick, grown from
    the CQ lug down the strut's axis), both w across; two M3 x 10 SHCS from outside through 3.4 holes into M3 heat-set inserts in
    the core's tongue. Returns (the core's tongues, the core's insert bores, the piece's solid, info)"""
    R = p["REAR_PRINTED"]
    b = np.asarray(D.nodes[R["node"]]["p"], float)
    sec = SECTIONS[R["bar"]]
    hw_, ts, tc, lap = R["w"] / 2, R["t_strut"], R["t_core"], R["lap"]
    core_add, core_cut, piece, holes, joints = [], [], [D.node_solids[R["node"]]], [], []
    scr = D.extra.setdefault("screws", []); itf = D.extra.setdefault("interfaces", [])
    for t in R["ties"]:
        q = np.asarray(D.nodes[t]["p"], float)
        L = float(np.linalg.norm(q - b)); u = (q - b) / L
        ez = np.array([0.0, 0.0, 1.0]) - u * u[2]; ez /= np.linalg.norm(ez)
        n_in = np.cross(u, ez); n_in /= np.linalg.norm(n_in)
        if np.dot(n_in, [0.0, -np.sign(q[1]), 0.0]) < 0:          # toward the middle (y = 0)
            n_in = -n_in
        d1 = L - R["back"] - 5.0; d0 = d1 - lap                    # the lap ends 9 short of the tie node (clear of its lug)
        mid = ts - (ts + tc) / 2                                   # the mating plane's offset along n_in from the strut's axis
        g = 0.1                                                    # (a 0.1 gap between the two prints' faces)
        bar = MT.obox(b, u, n_in, ez, [0.0, -sec["w"] / 2, -sec["h"] / 2], [d0, sec["w"] / 2, sec["h"] / 2])
        tongue_s = MT.obox(b, u, n_in, ez, [d0 - 1.0, -(ts + tc) / 2, -hw_], [d1, mid - g, hw_])   # (1 into the taper's end:
                                                                   # a face-to-face union kept the seam as an inner wall)
        taper = G.hull([MT.obox(b, u, n_in, ez, [d0 - 10.0, -sec["w"] / 2, -sec["h"] / 2], [d0 - 9.0, sec["w"] / 2, sec["h"] / 2]),
                        MT.obox(b, u, n_in, ez, [d0 - 1.0, -(ts + tc) / 2, -hw_], [d0, mid - g, hw_])])   # (ending at d0: a
                                                                   # hull reaching past it leaned 0.2 over the mating plane)
        piece += [bar, tongue_s, taper]
        tongue_c = MT.obox(b, u, n_in, ez, [d0, mid, -hw_], [L, (ts + tc) / 2, hw_])
        core_add.append(G.union([tongue_c, G.hull([MT.obox(b, u, n_in, ez, [d1 + g, mid, -hw_], [d1 + 1.0, (ts + tc) / 2, hw_]),
                                                    G.box(q - 4.0, q + 4.0)])]))   # (from the strut tongue's end: from L - 12
                                                                   # the hull to the lug's cube crossed the plane over it)
        for k_, dd in enumerate((d0 + 5.0, d0 + 15.0)):
            c_ = b + u * dd
            seat = c_ - n_in * (ts + tc) / 2                           # the head bears on the strut tongue's outer face
            holes.append(G.cyl(seat - n_in * 1.0, c_ + n_in * (mid + 0.5), 1.7))                     # 3.4 through the strut tongue
            core_cut.append(G.cyl(c_ + n_in * (mid - 0.5), c_ + n_in * (mid + tc + 1.0), 2.0))      # O4.0 through the tongue: an M3
                                                                                                    # heat-set insert (a blind 6 left 0.5)
            scr.append(MT.screw(f"rear foot {t} {k_ + 1}", "rear foot B3", seat, n_in, "M3 x 10 SHCS",
                                length=MT.ACCESS["M3"],
                                note=f"from outside through the strut's tongue into the core's tongue's heat-set insert (lap {lap:g})"))
            itf.append(dict(part="core", kind="insert", at=[round(float(v), 2) for v in c_ + n_in * mid], axis=[round(float(v), 4) for v in n_in],
                            d=4.0, depth=tc, what=f"M3 heat-set insert, rear foot lap at {t} (through pilot)"))
            itf.append(dict(part="rear foot B3", kind="hole", at=[round(float(v), 2) for v in seat], axis=[round(float(v), 4) for v in n_in],
                            d=3.4, what=f"M3 clearance, lap at {t}"))
        joints.append(dict(tie=t, lap=[round(d0, 2), round(d1, 2)], n_in=[round(float(v), 4) for v in n_in],
                           strut_tongue_mm=ts, core_tongue_mm=tc, width_mm=R["w"], bar=R["bar"], length_mm=round(L, 1)))
    solid = G.union(piece)
    c = D.nodes[R["node"]]["p"]
    bores = [G.cyl(c + w * D.stops[(k, R["node"])], c + w * (D.stops[(k, R["node"])] + s_["depth"] + 1.0), s_["bore"] / 2, seg=28)
             for k, w, s_ in D.dirs_at(R["node"], printed=False)]       # its sockets re-cut (a strut may cross one)
    solid = G.diff(solid, holes + bores)
    return core_add, core_cut, solid, dict(joints=joints, screws="4 x M3 x 10 SHCS (ISO 4762) into 4 M3 heat-set inserts (Ruthex, on hand)",
                                            assembly="the core's inserts set first (soldering iron), the struts' tongues on the core's, "
                                                     "the four screws from outside (a 2.5 key, about 22 straight)")


def cyl_facet(o, u, v, L, R, seg=32):
    """a cylinder from o along u, L long, with a facet (not an edge) centred on v: no polygon crease in the plane of u and v.
    That plane is a part's mirror plane for a socket on it (the pods' diagonals), where the solid gate's voxel rays run
    exactly: a ray along a crease can miss both its faces and the gate reads the column as a loose body"""
    c = mf.Manifold.cylinder(float(L), float(R), float(R), seg).rotate([0.0, 0.0, 180.0 / seg])
    v = np.asarray(v, float) - np.asarray(u, float) * float(np.dot(v, u)); v /= np.linalg.norm(v)
    return c.transform(G._affine(np.column_stack([v, np.cross(u, v), u]), np.asarray(o, float)))


def arm_core_depth(D, p, k, n):
    """step 22: the depth of member k's socket at node n when n is in the core and k is an arm (None: the section's own);
    step 23: CORE_TIE_DEPTH, by member name, the same for a tie's socket in the core (the rear 6 x 4 ties at CQ)"""
    if D.nodes[n]["body"] != "core":
        return None
    m = D.members[k]
    if (p.get("CORE_TIE_DEPTH") or {}).get(m["name"]):
        return float(p["CORE_TIE_DEPTH"][m["name"]])
    if not p.get("ARM_CORE_DEPTH") or m["role"] != "arm":
        return None
    return float(p["ARM_CORE_DEPTH"])


def socket_finish(D, p):
    """step 19 (Spark 3 Dec: "make sure the nodes are made so it's possible to slide in"): every carbon socket of every printed
    part re-cut: the bore from BORE (his fit coupons, axis vertical: P); +BORE_FLAT and a flat-topped teardrop (its flat at r + 0.1,
    the 45 deg sides up in the print) where the axis lies 45 deg or more off the print's vertical (E); a CHAMFER x 45 lead-in at
    the mouth (E); a VENT_D hole from the blind end out through the collar, square to the axis, on the side farthest from the
    other sockets and the dome (E), or a GROOVE x GROOVE groove along the bore to the mouth where no hole exits clean (E).
    Every socket goes in D.extra["interfaces"] and D.extra["sockets"]"""
    from trimesh.ray.ray_triangle import RayMeshIntersector
    itf = D.extra.setdefault("interfaces", [])
    out = []
    core_nodes = [n for n, v in D.nodes.items() if v["body"] == "core"]
    for row in D.parts:
        name = row["name"]
        if not row.get("printed") or name not in D.solids:
            continue
        if name.startswith("node "):
            nodes = [name[5:]]
        elif name.startswith("motor pod "):
            nodes = [f"P{int(name.split()[-1]) - 1}"]
        elif name == "core":
            nodes = core_nodes + [x for x in (row.get("nodes") or []) if x not in core_nodes]
        elif row.get("socket_nodes") or row.get("nodes"):
            nodes = list(row.get("socket_nodes") or row.get("nodes"))
        else:
            continue
        socks = []
        for n in nodes:
            c = np.asarray(D.nodes[n]["p"], float)
            for k, u, sec in D.dirs_at(n, printed=False):
                if sec.get("printed"):
                    continue
                rs = D.stops.get((k, n), 4.0 if n in core_nodes else 3.0)
                dep = arm_core_depth(D, p, k, n) or sec["depth"]
                socks.append(dict(n=n, k=k, c=c, u=np.asarray(u, float), rs=rs, depth=dep, od=sec["d_out"], sec=sec))
        if not socks:
            continue
        mesh = D.solids[name]
        if not mesh.is_watertight:                    # step 23: the trimesh of node B3 (two 6 x 4 necks 21 deg apart) carries one
            bod_ = [q for q in mesh.split(only_watertight=False) if q.is_watertight]    # stray face off its closed body, and the
            if bod_ and sum(len(q.faces) for q in bod_) < len(mesh.faces):           # Manifold re-read below broke the node on
                import trimesh as tm_                                               # it (8 bodies): the closed bodies only
                mesh = tm_.util.concatenate(bod_)
        pd = np.asarray(row.get("print_down") or [0.0, 0.0, -1.0], float); pd /= np.linalg.norm(pd)
        up = -pd
        rmi = RayMeshIntersector(mesh)
        cuts, rec, pads, geo = [], [], [], []
        for i, s_ in enumerate(socks):                                 # pass 1: bore, teardrop, lead-in, the pad over a teardrop
            u, c, rs, L = s_["u"], s_["c"], s_["rs"], s_["depth"]
            b0 = BORE.get(s_["od"], s_["sec"]["bore"])
            flat = abs(float(np.dot(u, pd))) < np.cos(np.radians(45.0))
            r = (b0 + (BORE_FLAT if flat else 0.0)) / 2
            a, e_ = c + u * rs, c + u * (rs + L + 1.0)
            # the mouth: where the collar's wall ends (a ray along the wall, 0.3 outside the bore)
            v_ = up - u * np.dot(up, u)
            if np.linalg.norm(v_) < 1e-6:
                v_ = np.cross(u, [1.0, 0.0, 0.0]) if abs(u[0]) < 0.9 else np.cross(u, [0.0, 1.0, 0.0])
            v_ /= np.linalg.norm(v_)
            w_ = np.cross(u, v_)
            hits, _, _ = rmi.intersects_location([a + u * 0.5 + w_ * (r + 0.4)], [u])
            tt = sorted(float(np.dot(h - a, u)) for h in hits) if len(hits) else []
            t0 = tt[0] + 0.5 if tt else L
            mouth = rs + (L if t0 < 0.6 * L else min(t0, L + 6.0))
            m_ = c + u * mouth
            cut = [G.cyl(a, c + u * (mouth + 1.0), r, seg=32)]
            if flat:                                                   # the teardrop's flat top, up in the print
                hw = max(r * (np.sqrt(2.0) - 1.0) - 0.1, 0.15)
                cut.append(G.hull([G.cyl(a, c + u * (mouth + 1.0), r, seg=32),
                                   MT.obox(a, u, w_, v_, [0.0, -hw, r + 0.09], [mouth - rs + 1.0, hw, r + 0.1])]))
            cut.append(G.cyl(m_ - u * CHAMFER, m_ + u * 1.0, r, r + CHAMFER + 1.0, seg=32))   # the lead-in
            if flat:                                                   # the collar's top 0.25 thicker over the teardrop, 45 deg each
                R_ = r + (s_["sec"].get("wall") or 2.0) - BORE_FLAT / 2 + 0.25  # side of up (its flat's corners at 18): 2.0 of wall over
                e1, e2 = (v_ - w_) / np.sqrt(2.0), (v_ + w_) / np.sqrt(2.0)   # them; radial edges (a flat edge left a wedge the voxel
                pads.append(cyl_facet(a - u * 1.0, u, v_, mouth - rs + 1.0, R_) ^   # gate read as loose bodies)
                            MT.obox(a, u, np.cross(u, e1), e1, [-1.0, -R_ - 1.0, 0.0], [mouth - rs + 0.01, R_ + 1.0, R_ + 1.0]) ^
                            MT.obox(a, u, np.cross(u, e2), e2, [-1.0, -R_ - 1.0, 0.0], [mouth - rs + 0.01, R_ + 1.0, R_ + 1.0]))
            geo.append((u, c, rs, r, a, v_, w_, flat, mouth, cut))
        # pass 2: the vents, their rays on the part with its pads, through the hole's centre and four points round its rim (a vent
        # whose centre ray ran clear grazed a neighbour's pad with its side and left a loose sliver)
        rmi = RayMeshIntersector(G.to_trimesh(G.union([mf.Manifold(mf.Mesh(vert_properties=np.asarray(mesh.vertices, np.float32),
                                                                           tri_verts=np.asarray(mesh.faces, np.uint32)))] + pads))) \
            if pads else rmi
        for i, s_ in enumerate(socks):
            u, c, rs, r, a, v_, w_, flat, mouth, cut = geo[i]
            # the vent: square to the axis 0.6 above the floor, the clear side; else the groove
            others = [o for j, o in enumerate(socks) if j != i]
            cap = cap_dir(s_["n"], c) if capped(s_["n"]) else None
            best = None
            for kk in range(16):
                ang = 2 * np.pi * kk / 16
                d_ = np.cos(ang) * v_ + np.sin(ang) * w_
                p0 = a + u * 0.6
                t_ = np.cross(d_, u)
                exits, okr = [], True
                for e in (np.zeros(3), u * 0.55, -u * 0.55, t_ * 0.55, -t_ * 0.55):
                    h_, _, _ = rmi.intersects_location([p0 + e], [d_])
                    hs = sorted(float(np.dot(h - p0, d_)) for h in h_ if np.dot(h - p0, d_) > 0.0)
                    if len(hs) < 2 or hs[1] > r + 8.0 or (len(hs) > 2 and hs[2] < hs[1] + 1.5):
                        okr = False                                   # the wall's exit within 8, nothing just past it
                        break
                    exits.append(hs[1])
                if not okr:
                    continue
                ex = max(exits)
                q1 = p0 + d_ * (ex + 1.0)
                ok, marg = True, 1e9
                for o in others:                                      # clear of the other bores by 1.1
                    oa, ob = o["c"] + o["u"] * o["rs"], o["c"] + o["u"] * (o["rs"] + o["depth"])
                    for t_ in np.linspace(0.0, 1.0, 9):
                        q = p0 + (q1 - p0) * t_
                        tq = np.clip(np.dot(q - oa, ob - oa) / np.dot(ob - oa, ob - oa), 0.0, 1.0)
                        dd = float(np.linalg.norm(q - (oa + (ob - oa) * tq))) - BORE.get(o["od"], o["sec"]["bore"]) / 2 - VENT_D / 2
                        marg = min(marg, dd)
                if marg < 1.1:
                    ok = False
                if ok and cap is not None:
                    th = np.radians(D.extra.get("dome_half_angle_deg", {}).get(s_["n"], 60.0) + 8.0)
                    if np.dot((q1 - c) / np.linalg.norm(q1 - c), cap) > np.cos(th):
                        ok = False
                if ok:
                    score = marg - 2.0 * float(np.dot(d_, pd))           # (rather up in the print: the hole bridges less)
                    if best is None or score > best[0] + 1e-6:
                        best = (score, d_, p0, q1, ex)
            if best is not None:
                _, d_, p0, q1, ex = best
                cut.append(G.cyl(p0 - d_ * 0.2, q1, VENT_D / 2, seg=12))
                vent = dict(kind="hole", d=VENT_D, dir=[round(float(v), 3) for v in d_], length=round(ex, 2))
            else:                                                      # the groove along the bore's top, floor to mouth
                cut.append(MT.obox(a, u, w_, v_, [-0.2, -GROOVE / 2, r - 0.2], [mouth - rs + 1.0, GROOVE / 2, r + GROOVE]))
                vent = dict(kind="groove", w=GROOVE, depth=GROOVE)
            cuts.append(G.union(cut))
            rec.append(dict(part=name, node=s_["n"], member=D.members[s_["k"]]["name"], tube_od=s_["od"], bore=round(2 * r, 2),
                            teardrop=bool(flat), axis_off_vertical_deg=round(float(np.degrees(np.arccos(min(1.0, abs(float(np.dot(u, pd))))))), 1),
                            depth=round(mouth - rs, 2), chamfer=CHAMFER, vent=vent, at=[round(float(v), 2) for v in a],
                            axis=[round(float(v), 4) for v in u]))
        dm_ = D.solids.get(f"dome {name[5:]}") if name.startswith("node ") and FACE else None
        if dm_ is not None:                      # step 25: the node gives way to its own full dome (a print direction that turns a
            cuts.append(mf.Manifold(mf.Mesh(vert_properties=np.asarray(dm_.vertices, np.float32),   # teardrop off a collar left
                                            tri_verts=np.asarray(dm_.faces, np.uint32))))      # 0.6 mm3 of it in dome B0, L29)
        solid = G.diff(G.union([mf.Manifold(mf.Mesh(vert_properties=np.asarray(mesh.vertices, np.float32),
                                                    tri_verts=np.asarray(mesh.faces, np.uint32)))] + pads), cuts)
        # the socket cuts can leave zero-volume slivers (pod 3: 11), which the copy's solid check counts as inner shells: drop them
        # as manifold components (dropped from the trimesh instead, three nodes came out open and the fit check could not read them)
        comps = solid.decompose()
        keep = [q for q in comps if abs(q.volume()) >= 0.01]
        if keep and len(keep) < len(comps):
            solid = mf.Manifold.compose(keep)
        t = G.to_trimesh(solid)
        D.solids[name] = t
        from duet.lib import materials as MATS_
        rho = MATS_.rho(row["material"])
        row["mass_g"] = round(abs(float(t.volume)) * rho, 2)
        row["cg"] = [round(float(v), 2) for v in (t.center_mass if t.is_volume else t.centroid)]
        out += rec
        itf += [dict(part=r_["part"], kind="socket", at=r_["at"], axis=r_["axis"], d=r_["bore"], depth=r_["depth"],
                     what=f"{r_['tube_od']:g} tube, {r_['member']}" + (", teardrop" if r_["teardrop"] else "")) for r_ in rec]
    D.extra["sockets"] = dict(bore=BORE, flat_plus=BORE_FLAT, chamfer=CHAMFER, vent_d=VENT_D, groove=GROOVE, glue="J-B Weld Original (24 h) on "
                              "scuffed tube and socket", count=len(out), teardrops=sum(1 for r_ in out if r_["teardrop"]),
                              grooves=sum(1 for r_ in out if r_["vent"]["kind"] == "groove"), list=out)


def em_parts(D, p, x0, x1, z0, z1):
    """step 16's bought parts on their drawn mounts: the FC on its posts, the Radxa and its heatsink on theirs, the UBEC in its
    tray off the rear plate, the XR2, the switch, the 12 V step-down, the flow sensor in its drawer, the head round the DORHEA SG90 and the
    four usmile LEDs on the front diagonals (T0-B7, T6-B7)"""
    scr = D.extra.setdefault("screws", [])
    itf = D.extra.setdefault("interfaces", [])
    mi = D.extra.setdefault("mounts", {})
    # FC: four printed posts (O10, 2.5 wall round the inserts) up through the deck, an M3 heat-set insert in each, the kit's
    # M3 x 8 SHCS down through the board from above (a standoff would need a nut or screw from under the deck, where the Radxa is)
    fp = p["FC_POST"]
    D.bought_box("FC MicoAir743 AIO", [-18, -18, z1 + 2], [18, 18, z1 + 10], 10.0, color="#1b4332",
                 note="MicoAir743v2 AIO 35A: 36 x 36 x 8, 10 g, 25.5 x 25.5 O3 holes (maker); on four printed posts with M3 heat-set "
                      "inserts, four M3 x 8 SHCS from above (no grommets drawn: their height is not published, measure); USB-C at the tail")
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        scr.append(MT.screw(f"FC {i + 1}", "core", [sx * 12.75, sy * 12.75, z1 + 2 + 1.6], [0, 0, -1], "M3 x 8 SHCS",
                            excl=["FC MicoAir743 AIO"], length=MT.ACCESS["M3"],
                            note="down through the FC's O3 hole into the post's heat-set insert (board 1.6, E)"))
        itf.append(dict(part="core", kind="insert", at=[sx * 12.75, sy * 12.75, z1 + 2], axis=[0, 0, -1], d=fp["insert_d"],
                        depth=fp["insert_l"], what="M3 heat-set insert (Ruthex, on hand) for the FC"))
    mi["fc"] = dict(posts=f"O{2 * fp['r']:g} from z {fp['z0']:g} to the deck + 2, an M3 insert O{fp['insert_d']:g} x {fp['insert_l']:g} in each",
                    screws="4 x M3 x 8 SHCS (the FC kit's), from above", pattern=25.5)
    # Radxa and its heatsink: on the core's posts (core_mounts), M2.5 pan heads from above through the deck's windows
    board, sink = radxa_box(p)
    rx = radxa_solid(p)
    D.part("Radxa Zero 3W", rx, role="bought", material="bought", mass_g=10.0, protect=True, group="bought", color="#264653", tag="E",
           cg=((np.asarray(board[0]) + np.asarray(board[1])) / 2).tolist(),
           note="65 x 30, PCB 1.6, drawn from Radxa's STEP as dimensions.md H reads it (C): parts on top 1.6, the two USB-C (3.16) "
                "and the micro HDMI (3.03) over the ports edge (-y) by 1.5 / 1.25, parts under it 1.55, the microSD slot 2.86 under "
                "at the tail end and the card 2.5 past it (E); the underside clear 6.5 square round each hole (E, CHECK); M2.5 holes "
                "on 57.85 x 22.85; four M2.5 x 6 pan heads into the core's posts from above (E: mass)")
    D.bought_box("Radxa heatsink 5519A (E)", sink[0], sink[1], 19.2, color="#b87333", group="core",
                 note="Heatsink 5519A: 55 x 19 x 2 copper plate and its pad (retailer listing), 18.7 g by its size in copper + 0.5 pad (E); "
                      f"its top {p['RADXA']['sink'][2]:g} over the PCB, {fp['z0'] - sink[1][2]:.1f} of air under the FC's posts")
    # the heatsink sits on the SoC through its pad, the board's top parts under its plate: the fit check takes exactly the
    # volume the two drawn envelopes share as contact
    nest = float((rx ^ G.box(sink[0], sink[1])).volume())
    D.extra.setdefault("contact_pairs", []).append(["Radxa Zero 3W", "Radxa heatsink 5519A (E)", round(nest + 1.0, 1)])
    # UBEC flat in the core's tail tray (core_mounts)
    U = p["UBEC"]
    lo, hi = D.extra["ubec_box"]
    D.bought_box("UBEC 5 V", lo, hi, U["g"], color="#6c757d", group="core",
                 note="ZTW UBEC 8A G2 48 x 22 x 7, 14 g (MotionRC listing, E), flat in the tray off the core's rear plate on top of "
                      "the CQ lugs, foam tape under it and two zip ties round its rear end; its leads out of its front end, over the "
                      "rear plate into the deck's rear window")
    # XR2 Nano, light switch, 12 V step-down: in the core's pockets (core_mounts)
    lo, hi = D.extra["xr2_box"]
    D.bought_box("XR2 receiver", lo, hi, 0.8, color="#6c757d",
                 note="RadioMaster XR2 Nano 16 x 12 x 6, 0.8 g, tower antenna on the board (maker), upright in its sleeve, the tower "
                      "toward the rear plate's slot")
    lip_ = sum(float(np.prod(np.clip(np.minimum(hi, q1) - np.maximum(lo, q0), 0.0, None)))      # the sleeve's two 0.6 lips over its
               for q0, q1 in D.extra["xr2_lips"])                                                 # top corners: an overlap by design
    D.extra.setdefault("contact_pairs", []).append(["core", "XR2 receiver", round(lip_ + 1.0, 1)])  # (it snaps in under them, E)
    lo, hi = D.extra["switch_box"]
    D.bought_box("light switch", lo, hi, 2.0, color="#6c757d", note="the lights' switch in its pocket under the UBEC tray's rear end (not named: E)")
    lo, hi = D.extra["buck_box"]
    D.bought_box("12 V step-down (E)", lo, hi, p["BUCK"]["g"], color="#6c757d", group="core",
                 note="the LEDs are 12 V and the pack 4S: a Mini-360 class step-down set to 12 V (to buy, E), in its pocket on the "
                      "front plate; left out if the FC has a 12 V pad (CHECK: its maker drawing is an image)")
    # flow sensor in its drawer, its plug behind it
    lo, hi = D.extra["flow_box"]
    D.bought_box("flow MTF-02P", lo, hi, 1.5, color="#6c757d",
                 note="MicoAir MTF-02P 21.6 x 16 x 6.5, 1.5 g (maker), face down in its drawer under the shelf, one zip tie at the front")
    lo, hi = D.extra["flow_plug"]
    D.bought_box("flow plug SH1.0-4P (E)", lo, hi, 0.2, color="#6c757d", protect=False, group="core",
                 note="its SH1.0-4P plug on the rear short edge, the lead up through the stop's slot (repo reading of the maker drawing, E)")
    # head round the DORHEA SG90 (duet/scout/mounts.py)
    H, CAM = p["HEAD"], p["CAM"]
    cx0, cx1, zc = CAM["x1"] - CAM["L"], CAM["x1"], CAM["zc"]
    xr = H["xr"]

    def collar(n, other, sec):
        c = D.nodes[n]["p"]; o = D.nodes[other]["p"]; u = (o - c) / np.linalg.norm(o - c); S = SECTIONS[sec]
        return (G.cyl(c - u * 1.5, c + u * S["depth"], S["bore"] / 2 + S["wall"]), G.cyl(c, c + u * (S["depth"] + 1.0), S["bore"] / 2))
    ss = p["STRUCT_SECTION"] or "rod3"
    cols = [collar("HB", "CH", "tube64"), collar("HL", "CB0", ss), collar("HR", "CB3", ss)]
    tie = G.hull([G.cyl([xr + 2, H["yl"], H["zl"]], [xr + 5, H["yl"], H["zl"]], 4.0),
                  G.cyl([xr + 2, -H["yl"], H["zl"]], [xr + 5, -H["yl"], H["zl"]], 4.0)])
    frame, cradle, servo, hn, hscr, hinfo = MT.head(H, CAM, cols, tie)
    fr = D.part("head frame", frame, role="structure", material="pctg", printed=True, group="head", color="#e8e4da",
                note="boom and truss-rod sockets, the SG90's floor and its two ear bosses (self-tappers into O1.6 pilots, slotted +-0.5), "
                     "the idler's O3.3 journal")
    fr["socket_nodes"] = ["HB", "HL", "HR"]
    fr["print_down"] = [0.0, 0.0, -1.0]
    cr = D.part("camera cradle", cradle, role="structure", material="pctg", printed=True, group="head", color="#d9d2c3",
                note="tilts on the SG90's horn (+y arm, the horn screwed into its channel) and an M3 idler in the frame's journal (-y)")
    cr["print_down"] = [0.0, -1.0, 0.0]
    cam = D.bought_box("camera Arducam 12MP (metal case)", [cx0, -CAM["W"] / 2, zc - CAM["H"] / 2], [cx1, CAM["W"] / 2, zc + CAM["H"] / 2],
                       45.0, color="#111111", group="head",
                       note="Arducam B030401 IMX708 USB, metal case: 36 x 36 x 19.5 (E: not published, measure), board 32 x 32 x 1.6 (maker); "
                            "between the cradle's rails, its own two side screws through the rails' slots (E: holes not published)")
    D.part("tilt servo SG90", servo, role="bought", material="bought", mass_g=9.0, group="head", color="#264653", tag="E",
           note="DORHEA SG90 (Amazon B0DFKPVRC2, 2 pack: the one Spark bought; his v5 note and the parts list name a Miuzei "
                "B0FGQ432JP, CHECK): 22.8 x 12.5 body, ears 27.7 apart (Spark's head library, E; clones vary 27.2 to 28, the pilots "
                "are slotted +-0.5), 9 g (listing)")
    D.part("SG90 horn (E)", hn, role="bought", material="bought", mass_g=0.4, group="head", color="#f8f9fa", tag="E", protect=False,
           note="the single-arm horn from its bag (Spark's head library, E), two M1.6 self-tappers into the cradle's arm")
    scr += hscr
    t = np.array([H["tilt_x"], 0.0, zc])
    camsolid = G.box([cx0, -CAM["W"] / 2, zc - CAM["H"] / 2], [cx1, CAM["W"] / 2, zc + CAM["H"] / 2])
    hinfo["nod_sweep_mm3"] = MT.nod_sweep(frame, servo, cradle, camsolid, hn, t)
    mi["head"] = hinfo
    itf.append(dict(part="head frame", kind="ear bosses", at=[round(float(v), 2) for v in t], what="SG90 ears, pilots O1.6 slotted +-0.5"))
    itf.append(dict(part="head frame", kind="journal", at=[round(float(v), 2) for v in t], axis=[0, 1, 0], d=3.3, what="M3 idler"))
    itf.append(dict(part="camera cradle", kind="rails", lo=[cx0 - 1.0, -CAM["W"] / 2 - 0.6, zc - 7.0], hi=[cx0 + 16.0, CAM["W"] / 2 + 0.6, zc + 7.0],
                    what="camera case, 0.6 a side, two side-screw slots a rail"))
    rod_d = SECTIONS[p["CAGE_SECTION"]]["d_out"]
    if LEDSTRIP:                                # step 27: a strip a side on the front diagonal
        strips = led_strips(D, p, rod_d)
        for st_ in strips:
            r_ = D.part(f"LED strip {st_['side']}", st_["solid"], role="bought", material="bought", mass_g=st_["mass_g"], group="lights",
                        color="#ffd166", tag="E", protect=False,
                        note=f"12 V LED strip 8 x 100 (2835, 60 LED/m, cut at the 50 mm marks; to buy, E: {p['LED_STRIP']['g_per_m']:g} g/m "
                             f"+ {p['LED_STRIP']['tape_g']:g} g of tape) taped along {st_['member']} {st_['s_from_mm']:g} to "
                             f"{st_['s_to_mm']:g} from {st_['from_node']}, facing out; its leads soldered at the top end")
            r_["lump"] = {st_["from_node"]: round(1 - st_["s_mid"], 3), "B7": round(st_["s_mid"], 3)}
        mi["leds"] = dict(kind="strips", rods=["T0-B7", "T6-B7"], at=[{k: v for k, v in st_.items() if k != "solid"} for st_ in strips],
                          supply="12 V step-down in the front plate's pocket (DEFAULT; the FC's 12 V pad if it has one), through the "
                                 "switch under the UBEC tray",
                          route="each strip's lead from its top end up its diagonal to T0 / T6, along the roof rod to R0 and down into "
                                "the core, a 2.5 mm zip tie every 60 or so (E)")
        lead_s = {st_["from_node"]: st_["s_from_mm"] for st_ in strips}
    else:
        # the four usmile LEDs on the front diagonals, two a side, on drawn C-clips
        LD = p["LED"]
        leds = []
        for k_top, side in (("T0", "left"), ("T6", "right")):
            for j, s in enumerate(LD["s"]):
                clip, led, info = led_clip(D, k_top, "B7", s, rod_d, LD)
                r1 = D.part(f"LED clip {side} {j + 1}", clip, role="structure", material="pctg", printed=True, group="lights", color="#e8e4da",
                            note=f"a C-clip on {k_top}-B7 (bore {info['clip_bore']:g}) and a ring round the LED (O11.3, 2.0 wall)")
                r1["lump"] = {k_top: round(1 - s, 3), "B7": round(s, 3)}
                r1["print_down"] = [-1.0, 0.0, 0.0]
                r2 = D.part(f"LED {side} {j + 1}", led, role="bought", material="bought", mass_g=LD["g"], group="lights", color="#ffd166",
                            tag="E", protect=False, note="usmile 12 V 1.5 W head light O11 x 26, 5 g with its 80 mm JST lead (listing, E)")
                r2["lump"] = dict(r1["lump"])
                leds.append(info)
        mi["leds"] = dict(rods=["T0-B7", "T6-B7"], at=leds, supply="12 V step-down in the front plate's pocket (DEFAULT; the FC's 12 V pad "
                                                                     "if it has one), through the switch under the UBEC tray",
                          route="each pair's leads along its diagonal up to T0 / T6, along the roof rod to R0 and down into the core, a "
                                "2.5 mm zip tie every 60 or so (E)")
    # leads and their ties (E): the LEDs' extensions, the camera's USB lead, the SG90's lead, the UBEC's leads
    # each side's twin lead in its three runs, each a point mass on its own run (the keep-out check reads a lead as a point at its
    # cg: one lump for both sides sat at (76, 0, 30), 8.1 off the front prop discs, where no lead runs). On the roof rod the lead
    # rides on top (rod radius + 1.0), so the run over the prop disc stays 16.5 above the disc's centre plane band
    r0 = np.asarray(D.nodes["R0"]["p"], float) if "R0" in D.nodes else np.array([6.0, 0.0, 40.0])
    b7 = np.asarray(D.nodes["B7"]["p"], float)
    lead_mm = 0.0
    for k_top, side in (("T0", "left"), ("T6", "right")):
        a0 = np.asarray(D.nodes[k_top]["p"], float)
        s_d = (lead_s[k_top] / np.linalg.norm(b7 - a0)) if LEDSTRIP else max(p["LED"]["s"])
        runs = [("diagonal", a0 + (b7 - a0) * s_d / 2, np.linalg.norm(b7 - a0) * s_d),
                ("roof", (a0 + r0) / 2 + np.array([0.0, 0.0, rod_d / 2 + 1.0]), np.linalg.norm(r0 - a0)),
                ("drop", np.array([r0[0], 0.0, (r0[2] + z1) / 2]), r0[2] - z1)]
        for run_, cg_, L_ in runs:
            lead_mm += L_
            D.part(f"LED leads {side}, {run_} (E)", None, role="bought", material="bought", mass_g=round(L_ / 1000 * 2.6, 2),
                   cg=[round(float(v), 2) for v in cg_], tag="E", group="lights",
                   note=f"26 AWG twin, {L_:.0f} mm at 2.6 g/m (E): " + dict(
                       diagonal=(f"from the strip's top end up {k_top}-B7 to {k_top}" if LEDSTRIP else
                                 f"from the lower LED up {k_top}-B7 to {k_top}, the upper LED's joining it (JST at the LEDs' own leads)"),
                       roof=f"along the top of the roof rod {k_top}-R0, a 2.5 mm zip tie every 60 or so",
                       drop="down from R0 into the core's top to the 12 V buck")[run_])
    D.part("camera USB lead and plug (E)", None, role="bought", material="bought", mass_g=8.5,
           cg=[(10 + CAM["x1"] - 19.5) / 2, -10.0, z0 - 1.0], tag="E", group="core",
           note="the camera's own USB lead (B4B-ZR at the board, maker) cut short to the Radxa's USB-C along the boom (as v5: 8.5 g)")
    D.part("SG90 lead (E)", None, role="bought", material="bought", mass_g=1.5, cg=[(x1 + H["xr"]) / 2, 5.0, z0], tag="E",
           group="core", note="along the boom to the FC's servo output")
    ub = D.extra["ubec_box"]
    D.part("UBEC leads (E)", None, role="bought", material="bought", mass_g=2.5, cg=[(ub[1][0] + x0) / 2, 0.0, z1], tag="E", group="core",
           note="its input to the XT60W's leads and its 5 V output to the Radxa and the FC, about 100 mm each of 22 AWG pair (E)")


def hardware_rows(D, p):
    """step 16: every screw, washer, insert and zip tie counted from the screw list (replaces v5's 9 g allowance)"""
    cnt, cnt_in = {}, {}
    for s in D.extra.get("screws", []):
        t_ = cnt_in if s.get("mass_in") else cnt              # (a dome's screw, washer and insert: in the dome's mass)
        for k_ in (s["kind"], s.get("washer"), s.get("insert")):
            if k_:
                t_[k_] = t_.get(k_, 0) + 1
    cnt["M3 heat-set insert"] = cnt.get("M3 heat-set insert", 0) + 4 + (4 if p.get("REAR_PRINTED") else 0)
    cnt["2.5 mm zip tie"] = cnt.get("2.5 mm zip tie", 0) + 2 + 1 + 1 + 10   # round the UBEC, the flow sensor, the buck, the leads
    g = sum(MT.HW[k][2] * n for k, n in cnt.items())
    D.part("screws, inserts, ties (counted)", None, role="bought", material="bought", mass_g=round(g + 1.0, 2), cg=[0.0, 0.0, -5.0],
           tag="E", group="core", note="the screw list (D.extra screws) counted, the inserts, the zip ties and 1 g of tape: " +
           ", ".join(f"{n} x {k}" for k, n in sorted(cnt.items())) +
           ("; in the domes' own mass: " + ", ".join(f"{n} x {k}" for k, n in sorted(cnt_in.items())) if cnt_in else ""))
    D.extra["hardware"] = dict(counts=cnt, grams=round(g + 1.0, 2), in_domes=cnt_in,
                               all={k: cnt.get(k, 0) + cnt_in.get(k, 0) for k in set(cnt) | set(cnt_in)})


def bumper_dome(D, n, p, c, u, g, th, in_cam, sector):
    """step 20 (the bumper study's Scout pick S2, duet/bumpers/STUDY.md "Swap-in, Scout"): node n's dome, its seat, the node's
    clipped hub and its cuts from duet/lib/bumper.py, drawn in the node's own frame (axis u, origin the node centre c) and
    placed at the node centre. The node record as duet/bumpers/drones.py load builds it (socket collars: bore / 2 + wall to
    the mouth; a printed bar: a collar of its half-diagonal, at least 4.0, 15 long)"""
    from duet.lib import bumper as BU
    Rm = G._rot_z_to(u)
    T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = c
    stops = D.socket_stops(n, gap=NODE_KW.get("gap", 3.0))
    collars, socks, ro = [], [], []
    for k, w, sec in D.dirs_at(n):
        w = np.asarray(w, float)
        if sec.get("printed"):
            collars.append((w, max(4.0, float(np.hypot(sec["w"], sec["h"])) / 2), 15.0))
            continue
        wall = sec["wall"] if sec.get("wall_fixed") else (NODE_KW.get("wall_override") or sec["wall"])
        collars.append((w, sec["bore"] / 2 + wall, stops[k] + sec["depth"]))
        socks.append((w, sec["bore"], wall, sec["depth"], stops[k]))
        ro.append(sec["bore"] / 2 + wall)
    hub = max(ro) + NODE_KW.get("hub_extra", 0.5)
    nd = BU.local_node(c, u, collars, hub)
    nd["sockets"] = [(Rm.T @ w, b, wl, dp, st) for w, b, wl, dp, st in socks]
    fs, rs_ = float(g.get("sink", p.get("DOME_SINK", 0.0))), p["R_S"]
    scr = p.get("BUMPER_SCREW", "M2")

    def mk(R):                                    # the study's rule: sink = DOME_SINK x the unsunk dome's stroke (seat_R: of that dome)
        Rs = min(R, float(g.get("seat_R", R)))
        return BU.dome(R, th, rs_, g["rho"], sink=fs * BU.stroke(nd, BU.dome(Rs, th, rs_, g["rho"])), screw=scr)
    R = g["R"]; spec = mk(R)
    while in_cam(sector(c - u * spec["sink"], u, R, DD.shape(R, th, rs_)["cover_deg"])):   # a dome in the camera's field
        R -= 2.5                                                                           # drops in R until it clears
        assert R >= 12.5, f"{n}: no dome clears the camera field"
        spec = mk(R)
    place = lambda m: m.transform(T[:3, :])
    dome = place(BU.solid(nd, spec))              # the collar slots cut (open at the foot, 45 deg tent roofs)
    v0 = dome.volume()
    cut, Ls = [], R + 30.0                        # the build's rod sweep past each collar's mouth, along -u (it slides on along u)
    for k, w, sec in D.dirs_at(n):
        w = np.asarray(w, float)
        if sec.get("printed"):
            b_, r_ = c + w * 15.0, float(np.hypot(sec["w"], sec["h"])) / 2 + 0.3
        else:
            b_, r_ = c + w * (stops[k] + sec["depth"]), sec.get("d_out", sec["bore"] - 0.2) / 2 + 0.3
        e_ = c + w * (R + 10.0)
        cut.append(G.hull([G.cyl(b_, e_, r_, seg=24), G.cyl(b_ - u * Ls, e_ - u * Ls, r_, seg=24)]))
    dome = G.diff(dome, cut)
    sg = BU.screw_geo(spec)
    zf = sg["z_face"] - spec["sink"]
    hw = BU.SCREWS[scr]["hw_g"]
    law = BU.law(nd, spec)
    g = dict(g, R=round(float(R), 2), rs=rs_, th=th, kind="sunk dome on the cone boss, centre screw (bumper study S2)",
             mass=round(BU.mass(nd, spec, dome) + hw, 2), hw_g=hw, law=law,
             axis=[round(float(a), 4) for a in u],          # the crown's direction (swapcheck: the floor off it)
             sink=round(float(spec["sink"]), 2), hub_r=round(float(hub), 2), crown=round(float(BU.crown(spec)), 2),
             stroke=round(float(BU.stroke(nd, spec)), 2), proud_node=round(float(BU.crown(spec) - hub), 2),
             slot_cut_pct=round(100.0 * (1 - dome.volume() / max(v0, 1e-9)), 1), peak_N=round(float(law[-1][1]), 0),
             screw=BU.screw_report(nd, spec), insert_wall_overlap_mm3=BU.insert_check(nd, spec))
    D.extra.setdefault("screws", []).append(MT.screw(
        f"dome {n} centre screw", f"node {n}", c + u * (zf + BU.SHELF), -u, "M2 x 4 button (ISO 7380)", washer="M2 washer 8 x 0.6",
        length=MT.ACCESS["M2"], note=f"through the dome's counterbore (d {2 * sg['r_cb']:.1f}) into an M2 brass insert 3.0 long in "
        f"the boss's {sg['pilot_d']:.1f} pilot; washer on the PCTG face (the stop), its rim on the TPU shelf; 1.3 mm hex key down "
        "the axis"))
    D.extra["screws"][-1].update(mass_in=f"dome {n}", insert="M2 brass insert 3.0")
    itf = BU.interface(nd, spec)
    D.extra.setdefault("interfaces", []).append(dict(part=f"node {n}", kind="bumper seat", at=[round(float(v), 2) for v in c],
                                                     axis=g["axis"], d=round(2 * sg["r_face"], 2),
                                                     what=f"dome {n}: cone boss, insert face, M2 centre screw", detail=itf))
    return dict(
        nd=nd, spec=spec, g=g, dome=dome, T=T,
        seat=lambda t=2.2: place(BU.seat(nd, spec, t=t)),
        hub=place(G.sphere([0.0, 0.0, 0.0], hub, 28) ^ BU.under_boss(spec)),   # the hub only under the boss
        ro_max=max(ro),
        cuts=[place(BU.pilot(spec)), place(G.cyl([0.0, 0.0, zf], [0.0, 0.0, zf + 60.0], sg["r_cb"], seg=48)),
              # a 45 deg flare from 0.3 over the face: a collar that stands over the face (B1's 6.2 tube) meets the counterbore
              # at a grazing angle and left two crescent tips the solid gate reads as loose bodies; the flare cuts them away
              place(G.cyl([0.0, 0.0, zf + 0.3], [0.0, 0.0, zf + 20.3], sg["r_cb"], sg["r_cb"] + 20.0, seg=48))])


def face_dome(D, n, p, c, u, in_cam, sector):
    """step 25: node n's raised face (faces.py from duet/bumpers/interface.json v2, the 45 deg dish) and its full uncut dome (the
    stand-in until duet/bumpers draws it): the floor's height (raised past FACE_MODE's pick in 0.25 steps while a collar outside
    the face edge stands within 0.5 of the dome's underside), the floor's cover over the bores, the insert's wall to the bores,
    the dome's mass, crush law and crown, the screw"""
    sp = FACE_SPEC; rec = sp["nodes"][n]; ring = sp["rings"][n[0]]; d = FC.dims(sp)
    ua = np.asarray(rec["axis_world"], float)
    assert float(np.dot(ua, u)) > 0.999, f"{n}: the spec's axis {ua} is not the build's {u}"
    T = np.eye(4); T[:3, :3] = G._rot_z_to(u); T[:3, 3] = c
    place = lambda m: m.transform(T[:3, :])
    keep_r = float(rec["dome_keep_out"]["r"])
    base = D.build_node(n, **NODE_KW)
    face_cyl = G.cyl([0, 0, -60.0], [0, 0, 60.0], d["R_FACE"], seg=64)
    zf = D.extra["faces"][n]["z_f"]; z0 = zf
    while float(G.diff(base ^ place(FC.room(sp, zf, keep_r, down=0.5 * np.sqrt(2.0))), [place(face_cyl)]).volume()) > 0.05:
        zf += 0.25
        assert zf <= z0 + 10.0, f"{n}: a collar stands under the dome 10 mm over the pick"
    D.extra["faces"][n]["z_f"] = zf
    if zf > z0:
        D.extra["faces"][n]["raised_for_collar_mm"] = round(zf - z0, 2)
    zb = zf + d["RISE"]; R, H = float(ring["R"]), float(ring["H"]); crown = zb + H
    st = D.socket_stops(n, gap=NODE_KW.get("gap", 3.0))
    bores = []
    for k, w, sec in D.dirs_at(n, printed=False):
        w = np.asarray(w, float)
        bores.append(G.cyl(c + w * st[k], c + w * (st[k] + sec["depth"]), sec["bore"] / 2, seg=24))
    cover = place(FC.room(sp, zf, keep_r, down=sp["floor_over_bores"] - 0.05))
    ov_floor = float(sum((cover ^ b_).volume() for b_ in bores))
    wall_ = place(G.cyl([0, 0, zf - d["PILOT_L"] - d["BOSS"] + 0.05], [0, 0, zf], d["PILOT_D"] / 2 + d["BOSS"] - 0.05, seg=32))
    ov_ins = float(sum((wall_ ^ b_).volume() for b_ in bores))
    dome_l = FC.dome_solid(sp, zf, ring)
    shelf_v = float((dome_l ^ G.cyl([0, 0, zf - 1.0], [0, 0, zf + d["RING_H"] + FC.SHELF], FC.CB_R, seg=64)).volume())
    hw = sum(MT.HW[k][2] for k in (FC.SCREW, FC.WASHER, FC.INSERT))
    law = FC.law(sp, zf, ring)
    vd = np.asarray(dome_l.to_mesh().vert_properties)[:, :3]; rv = np.hypot(vd[:, 0], vd[:, 1]); i_ = int(np.argmax(rv))
    rmax = float(rv[i_])
    th = float(np.degrees(np.arctan2(rmax, vd[i_, 2] - (zb + H - R))))   # the edge's angle off the axis at the sphere's centre
    g = dict(R=R, H=H, rho=float(ring["rho"]), th=round(th, 1), walls=1, z_f=zf, z_b=zb, crown=round(crown, 2), sink=round(R - crown, 2),
             r_max=round(rmax, 2), axis=[round(float(x), 4) for x in u], law=law, peak_N=round(float(law[-1][1]), 0), hw_g=round(hw, 2),
             mass=round(FC.mass(dome_l, ring, shelf_v) + hw, 2), stroke=round(crown - FC.head_top(sp, zf), 2),
             proud_node=round(crown, 2), crown_today=float(rec["crown_now"]), slot_cut_pct=0.0, rs=p["R_S"],
             floor_over_bore_overlap_mm3=round(ov_floor, 3), insert_wall_overlap_mm3=round(ov_ins, 3),
             in_camera=bool(in_cam(sector(c + u * (crown - R), u, R, th))),
             kind="raised PCTG face (45 deg dish), full uncut dome (stand-in from duet/bumpers/interface.json until duet/bumpers "
                  "draws it), M3 centre screw", dome_tag="E",
             screw=dict(screw=FC.SCREW, washer=FC.WASHER, insert="Ruthex M3 x 5.7 heat-set insert"))
    D.extra.setdefault("screws", []).append(MT.screw(
        f"dome {n} centre screw", f"node {n}", c + u * (zf + d["RING_H"]), -u, FC.SCREW, washer=FC.WASHER,
        length=MT.ACCESS["M3"], clamps=[f"dome {n}"], squeeze=FC.SHELF, note="through the dome's counterbore (d 13) into the Ruthex M3 insert under the floor; the "
        "washer lands on the PCTG ring (the stop) and clamps the dome's TPU shelf 0.2; 2.0 mm hex key down the axis"))
    D.extra["screws"][-1].update(mass_in=f"dome {n}", insert="Ruthex M3 x 5.7")
    D.extra.setdefault("interfaces", []).append(dict(part=f"node {n}", kind="bumper face", at=[round(float(v), 2) for v in c],
                                                     axis=g["axis"], d=round(2 * d["R_FACE"], 2),
                                                     what=f"dome {n}: raised face, 45 deg dish, floor z_f {zf:g}, M3 insert, washer ring",
                                                     detail=dict(z_f=zf, z_b=zb, spec="duet/bumpers/interface.json")))
    return dict(g=g, dome=place(dome_l), T=T, place=place, zf=zf, keep_r=keep_r)


def face_node(D, n, b):
    """step 25: the node with its raised face: hub, collars, the pedestal and the insert's boss, less the dish and the dome's
    room and the pilot, with the washer ring on the floor"""
    sp = FACE_SPEC; place, zf = b["place"], b["zf"]
    sealed = lambda s_: DG2.inner_shells(s_) or DG2.sealed_voids(s_)
    for r_in, necks in ((3.0, True), (3.0, False)):
        kw = dict(NODE_KW)
        if not necks:
            kw["neck_r"] = None
        s = D.build_node(n, extra=[place(FC.face_add(sp, zf, r_in))], **kw)
        s = G.diff(s, [place(x) for x in FC.face_cuts(sp, zf, b["keep_r"])])
        s = G.union([s, place(FC.washer_ring(sp, zf))])
        D.node_solids[n] = s
        if not sealed(s):
            if not necks:
                D.extra.setdefault("face_full_collars", []).append(n)
            return s
    raise AssertionError(f"{n}: the face leaves a sealed sliver")


def bumper_node(D, n, b):
    """the node under a step-20 dome: hub (clipped), collars, the seat; a sealed sliver among the collars retried with a
    thicker foot ring, then with full collars (no necks), as the sunk seats were"""
    sealed = lambda s_: DG2.inner_shells(s_) or DG2.sealed_voids(s_)
    for t_, necks in ((2.2, True), (2.6, True), (3.0, True), (2.2, False)):
        kw = dict(NODE_KW, hub_extra=0.3 - b["ro_max"])        # build_node's own hub: a 0.3 ball inside the necks
        if not necks:
            kw["neck_r"] = None
        s = G.diff(D.build_node(n, extra=[b["hub"], b["seat"](t_)], **kw), b["cuts"])
        D.node_solids[n] = s                                  # (a group, the core or the rear foot prints it with these cuts)
        if not sealed(s):
            if (t_, necks) != (2.2, True):
                D.extra.setdefault("seat_ring_t", {})[n] = [t_, necks]
            return s
    raise AssertionError(f"{n}: bumper seat still leaves a sealed sliver")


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
            if capped(n) and FACE:                                # step 25: the raised face and its full dome
                c = v["p"]; u = cap_dir(n, c)
                bump = face_dome(D, n, p, c, u, in_cam, sector)
                D.extra["domes"][n] = bump["g"]
                caps.append((n, bump["dome"], None, bump["g"]))
            elif capped(n):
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
                        Pd = DG2.profile_points(min(g["R"], g.get("seat_R", g["R"])), th, rs) @ Rm.T
                        for w, rc, L in coll:
                            t = Pd @ w; perp = np.linalg.norm(Pd - np.outer(t, w), axis=1)
                            if np.any((t > -0.5) & (t < L) & (perp < rc + 0.5)):
                                ok = False; break
                    if ok:
                        break
                    th -= 1.0
                    assert th >= 20.0, f"{n}: dome half-angle under 20 deg (collars too close)"
                if BUMP:                                          # step 20: the bumper study's pick (bumper_dome)
                    bump = bumper_dome(D, n, p, c, u, g, th, in_cam, sector)
                    g = bump["g"]
                    D.extra["dome_half_angle_deg"][n] = round(float(th), 1)
                    D.extra["domes"][n] = g
                    caps.append((n, bump["dome"], None, g))
                else:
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
            s = (face_node(D, n, bump) if FACE else bumper_node(D, n, bump)) if capped(n) and BUMP else D.build_node(n, extra=extra, **NODE_KW)
            # a sunk seat's ring sits among the socket necks: under two necks it can close a pocket the outside reaches only
            # through a crack (the gate's voxels call it sealed, B1 and B5 at 1/2): checked as the gate checks it
            sealed = (lambda s_: DG2.inner_shells(s_) or DG2.sealed_voids(s_)) if p.get("DOME_SINK") else DG2.inner_shells
            if capped(n) and not BUMP and sealed(s):              # the cone root grazes a collar: a sphere root meets them all square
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
                if ov > 0.5 and not FACE:                         # a node feature they miss (a tie's wider collar, a neck): the
                    seg_ = G.cyl([0.0, 0.0, 0.0], -cap_dir(n, v["p"]) * (caps[-1][3]["R"] + 30.0), 0.05, seg=6)   # node swept
                    v0_ = caps[-1][1].volume()
                    caps[-1] = (n, caps[-1][1] - s.minkowski_sum(seg_), None, caps[-1][3])                        # out along -u
                    caps[-1][3]["mass"] = round(caps[-1][3]["mass"] * caps[-1][1].volume() / max(v0_, 1e-9), 2)
                    ov = float((caps[-1][1] ^ s).volume())
                caps[-1][3]["node_overlap_mm3"] = round(ov, 2)
            if any(n in g[1] for g in p.get("MERGE") or ()) or any(n == g[0] for g in p.get("CORE_MERGE") or ()) or (
                    p.get("REAR_PRINTED") and n == p["REAR_PRINTED"]["node"]):
                continue                                         # printed with its group below (or with the core, or the rear foot)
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
        if FACE:
            sr = g["screw"]
            row = D.part(f"dome {n}", dome, role="cage", material=p.get("DOME_MAT", "tpu"), printed=True, group="crush domes",
                         color="#3a7bd5", mass_g=g["mass"], tag="E",
                         note=("foaming TPU printed unfoamed (about 190 C, wall 1.20 g/cm3, E): " if p.get("DOME_MAT") == "tpu_foam" else "") +
                         f"full uncut dome R {g['R']:g}, crown {g['H']:g} over its base, widest r {g['r_max']:g}, {g['rho'] * 100:.0f} % gyroid, "
                         f"1 wall, on node {n}'s raised PCTG face (cup floor {g['z_f']:g} over the node centre): its plug snaps under the "
                         f"cup's lip, held by {sr['screw']} through a {sr['washer']} washer into the {sr['insert']} under the floor, "
                         f"the washer on the PCTG ring. Mass includes the screw, washer and insert ({g['hw_g']:.2f} g). A stand-in drawn "
                         "from duet/bumpers/interface.json until duet/bumpers draws the dome; crush law, stroke and mass from the bumper "
                         "column model on a flat face (E: the drop test sets the infill)")
            row["print_down"] = [round(-float(c), 3) for c in g["axis"]]   # its base on the bed, crown up
            continue
        if BUMP:
            sr = g["screw"]
            row = D.part(f"dome {n}", dome, role="cage", material=p.get("DOME_MAT", "tpu"), printed=True, group="crush domes",
                         color="#3a7bd5", mass_g=g["mass"], tag="E",
                         note=("foaming TPU printed unfoamed (about 190 C, wall 1.20 g/cm3, E): " if p.get("DOME_MAT") == "tpu_foam" else "") +
                         f"crush dome R {g['R']:.1f}, {g['th']:.0f} deg, {g['rho'] * 100:.0f} % gyroid, 1 wall, sunk {g['sink']:.2f} on the "
                         f"node's rs {g['rs']:.0f} cone boss (the bumper study's pick S2): printed crown up on its foot ring, slid on "
                         f"along its axis over the collars (slots), held by {sr['screw']} with a {sr['washer']} washer into the "
                         f"boss's {sr['insert']} insert, no glue; the collars in its slots stop spin. Mass includes the screw, "
                         f"washer and insert ({g['hw_g']:.2f} g). Crush law, stroke and mass from the bumper column model (E: the "
                         "drop test sets the infill)")
            row["print_down"] = [round(-float(c), 3) for c in g["axis"]]   # its foot ring on the bed, crown up
            continue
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
        mc = np.array([QUADS[k][0] * A, QUADS[k][1] * A, c[2]]) if EM else c   # step 16: the pad on the motor's axis
        pad = G.cyl([mc[0], mc[1], pad_top - p["PAD_T"]], [mc[0], mc[1], pad_top], p["PAD_R"])
        if EM:                                   # the web from the hub up to the pad, inside the screws' washers (r 5.5)
            web = G.hull([G.sphere(c, p["PAD_WEB_R"]), G.cyl([mc[0], mc[1], pad_top - p["PAD_T"] - 0.01],
                                                              [mc[0], mc[1], pad_top - p["PAD_T"] + 0.5], p["PAD_WEB_R"])])
        else:
            web = G.cyl(c, [c[0], c[1], pad_top - p["PAD_T"] + 0.5], 6.0)
        s = D.build_node(n, extra=[pad, web], **(dict(NODE_KW, hub_extra=p.get("POD_HUB_EXTRA", NODE_KW.get("hub_extra", 0.5)))
                                                  if LIGHT else {}))
        cuts = [G.cyl([mc[0], mc[1], pad_top - 3.0], [mc[0], mc[1], pad_top + 1], p.get("PAD_RELIEF_R", 3.6))]
        th0 = np.pi / 4
        if EM:                                   # the bolt pattern turned on the pad: each driver path clear of the sockets and rods
            mem = []
            for kk, w, sec in D.dirs_at(n):
                o_ = [m_["b"] if m_["a"] == n else m_["a"] for m_ in [D.members[kk]]][0]
                rc = sec["bore"] / 2 + (min(sec["wall"], PATH_WALL) if DEEP else sec["wall"])
                mem.append((w, rc, D.stops.get((kk, n), 3.0) + sec["depth"] + 0.5, sec["d_out"] / 2,
                            float(np.linalg.norm(D.nodes[o_]["p"] - c)), sec["bore"] / 2, D.stops.get((kk, n), 3.0), sec["depth"]))
            th_deg, marg = MT.pad_angle(mc, c, [m_[:5] for m_ in mem])
            th0 = np.radians(th_deg)
            D.extra.setdefault("motor_pads", {})[f"pod {k + 1}"] = dict(pattern_deg=round(th_deg, 1), plan_margin_mm=marg,
                                                                       hub_off_mm=round(float(np.linalg.norm((c - mc)[:2])), 2))
        holes = []
        for a in range(4):
            ang = th0 + a * np.pi / 2
            q = [mc[0] + 8.49 * np.cos(ang), mc[1] + 8.49 * np.sin(ang)]
            holes.append(q)
            cuts.append(G.cyl([q[0], q[1], pad_top - p["PAD_T"] - 1], [q[0], q[1], pad_top + 1], 1.1))
            if EM:                               # the head and its washer (O6 x 0.5 + M2 SHCS 2.0), 0.3 round
                cuts.append(G.cyl([q[0], q[1], pad_top - p["PAD_T"] - 2.8], [q[0], q[1], pad_top - p["PAD_T"] + 0.01], 3.3))
            if EM and DEEP:                      # step 24: the landing wall gives way to the driver's path (see PATH_WALL)
                zt = pad_top - p["PAD_T"] - 2.5                                   # the head's bottom: SHCS 2.0 + washer 0.5
                rp = MT.TOOL_D / 2 + PATH_CLR
                cuts.append(G.cyl([q[0], q[1], zt - MT.TOOL_L], [q[0], q[1], zt + 0.01], rp, seg=48))
                for w_, _, _, _, _, rb_, st_, dp_ in mem:                         # the wall left between the path and each bore
                    for t_ in np.linspace(st_, st_ + dp_, 60):
                        pt_ = c + np.asarray(w_, float) * t_
                        if pt_[2] < zt:
                            wl_ = float(np.linalg.norm(pt_[:2] - np.asarray(q))) - rp - rb_
                            mp_ = D.extra["motor_pads"][f"pod {k + 1}"]
                            mp_["path_wall_left_mm"] = round(min(mp_.get("path_wall_left_mm", 1e9), wl_), 2)
                D.extra.setdefault("screws", []).append(MT.screw(
                    f"motor {k + 1} screw {a + 1}", f"motor pod {k + 1}", [q[0], q[1], pad_top - p["PAD_T"]], [0, 0, 1], "M2 x 6 SHCS",
                    washer="M2 x 6 washer 6 x 0.5", excl=[f"motor {k + 1} (ECO II 2004)"],
                    note="from below through the pad into the motor's base (12 x 12, M2), 1.5 hex key"))
        s = G.diff(s, cuts)
        if EM and DEEP and D.extra["motor_pads"][f"pod {k + 1}"].get("path_wall_left_mm", 9.0) < PATH_WALL:
            raise SystemExit(f"motor pod {k + 1}: a motor screw's driver path leaves under {PATH_WALL} of socket wall")
        prow = D.part(f"motor pod {k + 1}", s, role="structure", material=p.get("POD_MAT", "pctg"), printed=True, group="pods", color="#e8e4da",
               note=f"motor pad {p['PAD_T']:g} mm on its floor rods: M2 x {int(round(p['PAD_T'] + 2.5 + (1.0 if EM else 0.0)))} on the 12 x 12 "
                    "pattern" + (f", turned {np.degrees(th0):.1f} deg so every screw's driver path is clear, an M2 washer under each head"
                                 if EM else "") + ", shaft relief")
        if SOCK:
            prow["print_down"] = [0.0, 0.0, 1.0]                 # the motor's seat on the bed: its flattest, truest face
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
    dw = (cy - 4.4, x1 - 3.5) if EM else (cy - 5, x1 - 5)          # step 16: the windows wide enough for the Radxa's front drivers
    deck = G.diff(G.rbox([xd0, -cy, z1 - 2.0], [x1, cy, z1], 1.0),
                  [G.rbox([xd0 + 5, 5.0, z1 - 3], [dw[1], dw[0], z1 + 1], 1.0 if EM else 2), G.rbox([xd0 + 5, -dw[0], z1 - 3], [dw[1], -5.0, z1 + 1], 1.0 if EM else 2)])
    deck_ties = [G.rbox([x0, sy * cy - (4.0 if sy > 0 else 0), z1 - 2.0], [xd0 + 1, sy * cy + (0 if sy > 0 else 4.0), z1], 1.0)
                 for sy in (1, -1)]
    xr2 = p["TIE_X_REAR"]
    zg = z1 + 1.8                                                      # the deck grid's top: 0.2 under the FC's grommet plane
    grid = [G.rbox([xr2 - 3.5, min(sy * 4.0, sy * 9.0), z1 - 2.0], [x1, max(sy * 4.0, sy * 9.0), zg], 1.0) for sy in (1, -1)]   # inboard of the FC posts' M3 holes; 1 mm into the deck strip, so no sealed sliver at the window edge
    grid.append(G.rbox([xr2 - 3.5, -9.0, z1 - 2.0], [xr2 + 3.5, 9.0, zg], 1.0))                          # the rear tie's cross bar
    floor = G.diff(G.rbox([x0, -cy, z0], [x1, cy, z0 + 2.0], 1.0),
                   [G.rbox([xs + 16, -cy + 6, z0 - 1], [x1 - 7, cy - 6, z0 + 3], 3)])
    seat_bar = G.rbox([xs - 5, -cy, z0 - 2.0], [xs + 5, cy, z0 + 2.0], 1.0)   # under the floor, through the cone's root
    zr_ = z0 + (5.0 if EM else 6.0)                # step 16: the rails' and the arm pads' tops 0.45 under the Radxa's underside parts
    rails = [G.rbox([x0, sy * cy - (4.0 if sy > 0 else 0), z0], [x1, sy * cy + (0 if sy > 0 else 4.0), zr_], 1.0) for sy in (1, -1)]
    cs_pads = [G.rbox([D.nodes[f"CS{k}"]["p"][0] - 5, sy * cy - (4.5 if sy > 0 else 0), z0],
                      [D.nodes[f"CS{k}"]["p"][0] + 5, sy * cy + (0 if sy > 0 else 4.5), zr_ if EM else z0 + 11], 1.0)
               for k, (sx, sy) in enumerate(QUADS) if f"CS{k}" in D.nodes]   # (step 16: under the Radxa's board)
    if EM:                                       # step 16: O10 posts down under the deck, an M3 heat-set insert in each from the top
        fp = p["FC_POST"]
        fc_posts = [G.cyl([sx * 12.75, sy * 12.75, fp["z0"]], [sx * 12.75, sy * 12.75, z1 + 2], fp["r"]) for sx in (1, -1) for sy in (1, -1)]
    else:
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
    em_sol, em_cut = [], []                      # step 16's drawn mounts in the core, and their holes
    if EM:
        em_sol, em_cut, em_info = core_mounts(D, p, x0, x1, cy, z0, z1)
        flow_land = G.union([flow_land] + em_sol.pop("flow"))
        D.extra["mounts"] = em_info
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
    sol += [s_ for v_ in (em_sol.values() if EM else ()) for s_ in v_]
    mount = []                                                   # the pack mount's printed solids on the drone (for its grams)
    if FAST_SWAP:
        mount = swap_drone_side(p, x0, x1, cy, z0) + [seat_bar, cone]
        sol += mount[:-2]
    xt_cuts = []
    if STRAP:                                                    # step 14: the tray under the core and the XT60's panel plate
        tray, tinfo = strap_tray(p, x0)
        S = p["STRAP"]; xt = S["xt"]
        if EM:                                                   # step 16: the XT60W's bonded pocket (core_mounts) in place
            xt_plate, xt_cuts = None, []                         # of the panel plate
        else:
            xt_plate = G.rbox([xt - 8.5, -cy, z0 - 2.5], [xt + 8.5, cy, z0 + 0.5], 1.0)   # under the floor's window, rail to rail
            xt_cuts = [G.box([xt - 4.3, -8.0, z0 - 3.5], [xt + 4.3, 8.0, z0 + 1.5])] + \
                      [G.cyl([xt, sy * 10.25, z0 - 3.5], [xt, sy * 10.25, z0 + 1.5], 1.1) for sy in (1, -1)]   # its body, two M2.5
        cq_lugs = [l for l in lugs[-2:]] if any(t[0] == "CQ" for t in p.get("CORE_TIES") or ()) and not p.get("REAR_PRINTED") else []
        mount = tray + ([xt_plate] if xt_plate is not None else em_sol.get("xt60", [])) + cq_lugs
        sol += tray + ([xt_plate] if xt_plate is not None else [])
        D.extra["pack_mount"] = dict(tinfo, xt_plate=dict(min=[xt - 8.5, -cy, z0 - 2.5], max=[xt + 8.5, cy, z0 + 0.5]) if not EM else None)
    for n, v in D.nodes.items():
        if v["body"] == "core" and D.dirs_at(n, printed=False):   # (the box leaves the keel's lugs bare; a boss whose only member
            ds_ = D.dirs_at(n, printed=False)                     # is a printed bar is that bar's end in the core)
            dk = [arm_core_depth(D, p, k, n) for k, _, _ in ds_]
            sc_ = dk[0] / ds_[0][2]["depth"] if dk and all(d == dk[0] for d in dk) and dk[0] else 1.0   # step 22: an arm-only boss
            sol.append(D.build_node(n, depth_scale=sc_))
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
    rf = None
    if p.get("REAR_PRINTED"):                    # step 17: the rear foot's struts printed, lapped onto the core's tongues
        rf = rear_foot(D, p)
        sol += rf[0]; em_cut = list(em_cut) + rf[1]
    if D.extra.get("ubec_box"):                  # the CQ lug cubes (and from step 17 the core's tongues) stop at the UBEC tray's
        lo_, hi_ = D.extra["ubec_box"]           # floor: they stood up to 0.6 into the UBEC's bottom (fit 65.2 mm3 at step 16,
        em_cut = list(em_cut) + [G.box([lo_[0] - 0.15, lo_[1] - 0.15, lo_[2]], [hi_[0] + 0.15, hi_[1] + 0.15, hi_[2] + 2.0])]   # 16.6 at 17)
    if LEDSTRIP and STRAP:                       # step 27: the strips' balance brings the pack 15.5 forward, under the CW / CWr hubs
        zc_ = PK["ztop"] + p["STRAP"]["strip"]   # (z -18, their bottoms 1.35 into the pack's top: fit 15.7 mm3, L27e); the core gives
        em_cut = list(em_cut) + [G.box([xs - PK["L"] / 2 - 0.3, -PK["W"] / 2 - 0.3, PK["ztop"] - PK["H"] - 1.0],   # way to the pack's
                                       [xs + PK["L"] / 2 + 0.3, PK["W"] / 2 + 0.3, zc_])]   # box and its strip (the B1-CW bore keeps 3.3)
        # and, under the pack's top, to the slide-in room (found by the whole-Scout recheck, 4 Dec): with the box alone the CW /
        # CWr hubs' bottoms stood 0.3 off the pack's front corners (the slide-in gap 1.0 to 0.3) and 0.62 into the listing's
        # envelope (70 x 35.5 x 36.5, the pack the guides are drawn for). Out to the end guides (c 1.0) and to the envelope's
        # width + 0.25 a side, from the envelope's bottom to the pack's top: the pack slides with 1.0, the envelope with 0.25;
        # the B1-CW / B5-CWr bores keep 2.37 (C, their bottom rims)
        env_ = p["STRAP"].get("env") or dict(W=PK["W"], H=PK["H"])
        em_cut.append(G.box([xs - PK["L"] / 2 - p["STRAP"]["c"], -env_["W"] / 2 - 0.25, PK["ztop"] - env_["H"] - 1.0],
                            [xs + PK["L"] / 2 + p["STRAP"]["c"], env_["W"] / 2 + 0.25, PK["ztop"]]))
    core = G.union(sol + merged)
    if EM:                                       # step 16: the M3 inserts' bores, O4.0 x 7 from the posts' tops (Ruthex, on hand)
        fp = p["FC_POST"]
        cuts = [G.cyl([sx * 12.75, sy * 12.75, z1 + 2 - fp["insert_l"]], [sx * 12.75, sy * 12.75, z1 + 3], fp["insert_d"] / 2)
                for sx in (1, -1) for sy in (1, -1)]
    else:
        cuts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 3], [sx * 12.75, sy * 12.75, z1 + 4], 1.6) for sx in (1, -1) for sy in (1, -1)]
    core = G.diff(core, cuts + xt_cuts + em_cut)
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
    if rf is not None:
        n_ = p["REAR_PRINTED"]["node"]
        rrow = D.part("rear foot B3", rf[2], role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da",
                      note=f"the rear foot {n_} and its two struts to the core ({p['REAR_PRINTED']['bar']}, printed in place of the 6 x 4 "
                           "tubes), each lapped onto the core's tongue by two M3 x 10 SHCS into heat-set inserts")
        rrow["nodes"] = [n_]
        rrow["print_down"] = print_down([w for _, w, _ in D.dirs_at(n_)] + ([cap_dir(n_, D.nodes[n_]["p"])] if capped(n_) else []))
        D.extra["rear_foot"] = rf[3]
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
    if EM:                                       # step 16: every bought part on its drawn mount (em_parts)
        em_parts(D, p, x0, x1, z0, z1)
    else:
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
    if not EM:                                   # (step 16: the LEDs and the switch are em_parts')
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
    def rsec(role):                     # the role's own section, from its rows (the ties B1-CW / B5-CWr are 6 x 4 tubes: before
        secs = {r["section"] for r in rows if r["role"] == role}      # 3 Dec they were labelled and drawn as the small tube)
        if len(secs) == 1:
            return SECTIONS[secs.pop()]
        return SECTIONS[p["CAGE_SECTION"]] if role == "cage" else st_sec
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
    if EM:
        hardware_rows(D, p)
    print_down_override(D, p)                    # before the sockets' finish: their teardrops and flat bores follow the build axis
    if SOCK:                                     # step 19: every socket re-cut to slide (socket_finish)
        socket_finish(D, p)


def bodies(D, p):
    """rigid bodies and lumped masses for the frame model"""
    def mass_of(pred):
        m = 0.0; mc = np.zeros(3)
        for r in D.parts:
            w = float(pred(r))
            if w > 0 and "cg" in r:
                m += w * r["mass_g"]; mc += w * r["mass_g"] * np.asarray(r["cg"])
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
        for n, w in (r.get("lump") or {}).items():   # step 16: a part on a cage rod (an LED and its clip), shared by the rod's ends
            D.nodes[n]["mass_g"] += w * r["mass_g"]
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
    head_parts = lambda r: (r["share"].get("head", 0.0) if r.get("share") else
                            r["group"] == "head" and not r["name"].startswith(("head boom", "head truss")))
    head_m, head_cg = mass_of(head_parts)
    head_m += sum(rods[k]["mass_g"] / 2 for k, m in enumerate(D.members) for e in ("a", "b") if D.nodes[m[e]]["body"] == "head" and k in rods)
    D.bodies["head"] = dict(mass_g=head_m, cg=head_cg.tolist(), nodes=["HB", "HL", "HR"])
    core_parts = lambda r: r["share"].get("core", 0.0) if r.get("share") else (not r.get("lump")) and (
        r["group"] in ("core", "lights") or r["name"] in (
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
    if p.get("PACK_X_HOLD") is not None:          # the pack held (step 21: the topology parts keep step 20's geometry)
        p["PACK"]["x"] = float(p["PACK_X_HOLD"]); iters = 0
    for _ in range(iters):
        D, props, _ = build(p)
        make_parts(D, props, p)
        m, cg = D.mass_cg()
        mov = sum(r["mass_g"] for r in D.parts if r["group"] == "pack")
        p["PACK"]["x"] = round(min(p["PACK"]["x"] - cg[0] * m / mov, p.get("PACK_X_MAX", np.inf)), 2)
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
                dict(part="flow MTF-02P", axis=[0, 0, -1], half_angle_deg=21.0 if EM else 20.0, skip_probes=True),
                dict(part="camera Arducam 12MP (metal case)", axis=[1, 0, 0], half_angle_deg=30.0, field=True)]
    man, fr = D.write(tc, dict(motor="EMAX ECO II 2004", kv=3000, prop="Gemfan Hurricane SL 5125", cells=4, pack_mAh=1500, pack_Wh=22.2),
                      [dict(name="FC", part="core", min_hz=100), dict(name="camera", part="head frame", min_hz=100)],
                      cage_open=[dict(ring=[f"K{k}" for k in range(4)] if p.get("KEEL") else [f"B{k}" for k in range(8)])] + (
                          # the camera's window: the front face's top triangle T0 T6 B7, its top edge split at M7 (no post down
                          # its middle: the camera's view), so the shell check sees a 4-node ring there, not a rod triangle
                          [dict(ring=["T0", "M7", "T6", "B7"])] if "M7" in D.nodes and 7 in (p.get("TOP_NOPOST") or ()) else []),
                      openings=openings, frame_extra=frame_extra)
    if p.get("ARM_CORE_DEPTH") or p.get("CORE_TIE_DEPTH"):   # step 22: the frame's arm sockets in the core at their drawn
        for m_ in fr["members"]:                                # depth; step 23: the rear ties' too
            for e_ in ("socket_i", "socket_j"):
                if not (m_.get(e_) and m_[e_]["printed_body"] == "core"):
                    continue
                if (p.get("CORE_TIE_DEPTH") or {}).get(m_["name"]):
                    m_[e_] = dict(m_[e_], depth_mm=float(p["CORE_TIE_DEPTH"][m_["name"]]))
                elif p.get("ARM_CORE_DEPTH") and m_["role"] == "arm":
                    m_[e_] = dict(m_[e_], depth_mm=float(p["ARM_CORE_DEPTH"]))
        with open(os.path.join(D.outdir, f"{D.name}.frame.json"), "w") as f_:
            json.dump(fr, f_, indent=1)
    if p.get("JOINTS"):         # the joint study's pick (duet/joints/STUDY.md, 4 Dec) as frame edits, off by default
        from duet.joints import frames as JF_
        fr = JF_.apply_pick("scout", fr, p["JOINTS"])
        with open(os.path.join(D.outdir, f"{D.name}.frame.json"), "w") as f_:
            json.dump(fr, f_, indent=1)
    printed =sum(r["mass_g"] for r in D.parts if r.get("printed"))
    carbon = sum(r["mass_g"] for r in D.parts if r["material"] == "carbon")
    print(f"all-up {m:.1f} g  CG {np.round(cg, 2)}  printed {printed:.1f} g  carbon {carbon:.1f} g  pack {pack_m:.0f}  core {core_m:.0f}")
    print("rods", len(D.members), "cage nodes", sum(1 for v in D.nodes.values() if v['kind'] == 'cage'),
          "clearance", D.extra["rod_clearance_min"], "boom", D.extra.get("boom_clearance_mm"), "shortest", D.extra["shortest_members"])
    big = sorted(D.parts, key=lambda r: -r["mass_g"])[:12]
    for r in big:
        print(f"  {r['mass_g']:7.1f}  {r['name']}")


if __name__ == "__main__":
    main()
