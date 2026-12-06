"""Overseer Duet: Spark's Overseer rebuilt as ONE carbon space frame round a printed core, with a floating pack and TPU
crushers on every outer node (Duet = two bodies in concert: the drone and its pack).

Parts on hand only (duet brief; dimensions.md O, M; parts-list): SunnySky X2216 II 880 KV x4 (68 + 13 g), 1045 props (10 g),
Unitree L2 (230 g, 75 x 75 x 65), 2 x DECXIN 2633V2 front cameras + 1 rear camera (15 g each), MicoAir743-Lite on the 55A
4-in-1 (24 g + ESC cap 5), Pi 5 + Active Cooler (55 g), 5 V UBEC (15), 12 V buck (6), XR2 (2), MTF-02P (1.5), Zeee 4S 5200
(138 x 47 x 48, 475 g), 3.0 mm carbon rod, 6 x 4 carbon tube, PCTG and TPU 95A on the A1 mini. No S500 plates.

The idea (the Scout Duet's, sized up):
  1. Truss arms. Each motor pod is a printed node on three carbon members: one arm in to the core, one brace out to its
     side's rim axis node (B1 / B5, a mirror pair) and a leg straight down to its foot (in the motor's own shadow, no wash).
     No cantilever arm anywhere (the printed arms are 86 to 97 g each and one snapped a motor off on 9 Nov).
  2. One frame. The cage (geodesic disk: an octagon roof ring over the props, an octagon rim under them, a triangulated roof,
     an antiprism side band, a floor down to four feet under the motors) is tied into the core by the pod arms, the foot
     ties, roof ties and floor ties along the axes (the axes are wash-free below the props). Every node has concurrent
     socket axes; every member is a 6 x 4 tube (as 3 mm rods the ties and braces buckled in the frame model's crash cases).
  3. Floating pack. The 475 g pack rides in a cartridge whose cone boss sits in a cone seat under the core, pulled up by two
     closed TPU 95A bands over hooks on the core (rigid below PRELOAD_G x its weight, then soft for STROKE mm, then a stop);
     swapped from below: push the bands off the hook tips and the pack, cartridge and bands drop out of the floor opening.
  4. Crushers. Every hull node carries a gyroid-filled TPU 95A crush dome centred on it (R 31, about 13 mm of crush), glued
     and snapped on a 45 deg cone boss printed with the node, so a wall or floor hit crushes TPU before any carbon or node takes
     the load (the domes study, 2 Dec: a hollow shell carries little force per gram; E until the drop test). One file per size.
  5. L2 at the nose, outside the cage, nothing of the drone in its 75 deg field; its mount is a braced truss (12 tubes: 2 to
     the core, 2 to the keel node BM, 8 to the cage's front nodes), never a stalk. The body (core and pack) sits behind the thrust centre to balance it,
     inside the wash-free strip along the x axis. The flow sensor hangs under node BM, ahead of the pack, looking down, inside
     a printed skirt that stands 14 mm under its face (the crash probes reach it last).
  6. Round 3: the L2 mode (the whole cage pitching on the core about the keel) is braced by a keel diagonal R0-CBF and two
     front-feet ties K0-CBR+, K3-CBR- (45.8 -> 78.5 Hz, F); the roof ring is 37 mm up and the side and rear flats 1 mm wider
     so the cage leads the L2 by 23.5 mm and every prop disc by 17 mm or more; DIAG sits at its buckling floor (0.982).
Frame: x nose, y left, z up; prop plane z 0, thrust centre (0, 0, 0). Units mm, g, N.
Run: python3 -m duet.overseer.design  (from /home/user/nox) -> duet/overseer/overseer_duet.assembly.json, .frame.json, meshes/
"""
import os, sys, json
import numpy as np
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.lib import geom as G                                   # noqa: E402
from duet.lib.design import Design, SECTIONS, PCTG_RHO, TPU_RHO   # noqa: E402
from duet.lib import domes as DD, dome_model as DM   # noqa: E402
from duet.lib import bumper as BU   # noqa: E402

DEG = np.pi / 180.0
# the two short roof ties (R2 to the core's CTR / CTF hubs, 81 and 65 mm between node centres in r4): 15 mm (2.5 d) sockets, so the
# node's and the core's socket bodies never meet on the tube (with 24 mm sockets they overlapped by 15 mm: fit FAIL R2 / core)
SECTIONS.setdefault("tube64s", dict(SECTIONS["tube64"], depth=15.0))
# the rear legs (pod to foot, 68 mm): 22 mm sockets, so the pod's and the foot node's socket bodies do not meet (24: 0.8 mm overlap)
SECTIONS.setdefault("tube64m", dict(SECTIONS["tube64"], depth=22.0))
# the three floor ties (BM to the nose hub CBF, B3 to the rear hubs CBR+-): 12 mm (2 d) sockets, so the core's hub sleeves, which
# point fore and aft along the spine, keep the core inside the A1 mini's 180 bed (with 24 mm sockets it was 199.7 long)
SECTIONS.setdefault("tube64t", dict(SECTIONS["tube64"], depth=12.0))
# socket depths from the system model (r4, 2 Dec): at the 35 g crash the worst socket reads moment util 0.09 (3.6 MPa at the mouth,
# p = 6M / (d L^2), against the research's 20 MPa, util 0.5) and pullout 0.19, so the 24 and 22 mm sleeves were far deeper than
# the loads need; both go to 3 d (18 mm), the research's bond floor (materials_and_joints.md rule 24). tube64s (15) and tube64t
# (12) stay under it as before (fit R2 / core and the core's 180 bed). DUET_DEPTHS="tube64=18,tube64m=18" overrides (variants).
DEPTHS = dict(tube64=18.0, tube64m=18.0)
if os.environ.get("DUET_DEPTHS"):
    DEPTHS.update({k.strip(): float(v) for k, v in (kv.split("=") for kv in os.environ["DUET_DEPTHS"].split(",") if kv.strip())})
for _k, _v in DEPTHS.items():
    SECTIONS[_k]["depth"] = _v
# weight pass (2 Dec): 3 mm rods in 3 d (9 mm) sockets, bore 3.2 (Spark 27 Oct), wall 2.4 (the research's 0.75 x bore at a crash-loaded
# mouth); the r4b sections as they stand here are SEC0, and every build sets SECTIONS from SEC0 and its own p["SOCK"] (walls, depths)
SECTIONS.setdefault("rod3d", dict(SECTIONS["rod3"], depth=9.0))
SEC0 = {k: dict(SECTIONS[k]) for k in ("tube64", "tube64s", "tube64m", "tube64t", "rod3", "rod3d")}
# row 28 (Spark 4 Dec: "for things like the camera we obviously dont need a bunch of rods"): each camera on one drawn PCTG bracket
# from its nearest cage node, printed with that node (MERGE), w x h across; A, I, J of the solid rectangle (E)
for _w, _h in ((12.0, 12.0), (10.0, 10.0), (14.0, 14.0)):
    _I = min(_w * _h ** 3, _h * _w ** 3) / 12.0; _a, _b = max(_w, _h), min(_w, _h)
    SECTIONS[f"bar{_w:.0f}{_h:.0f}"] = dict(SECTIONS["bar68"], d_out=_h, w=_w, h=_h, A=_w * _h, I=_I,
                                             J=_a * _b ** 3 * (1 / 3 - 0.21 * _b / _a * (1 - _b ** 4 / (12 * _a ** 4))),
                                             g_per_mm=_w * _h * PCTG_RHO)
KNOB = dict(gap=3.0, hub_extra=0.5)


def carbon_section(od, id_=0.0, E_GPa=120.0, g_per_m=None, strength_MPa=None, depth_d=3.0, wall=2.0, depth_mm=None, A=None, I=None):
    """a bought carbon rod or tube by its OD x ID (mm), E (GPa) and mass (g/m): socket bore OD + 0.2, depth 3 d, the node's socket
    wall 2.0 or more round the bore (Spark 2 Dec: nothing under 2.0; the 3.0 boss rule is for counterbores and access cuts, not
    tube sockets). The research pick drops in here"""
    ro, ri = od / 2, id_ / 2
    A = A or float(np.pi * (ro ** 2 - ri ** 2)); I = I or float(np.pi / 4 * (ro ** 4 - ri ** 4)); E = E_GPa * 1e3
    return dict(d_out=od, d_in=id_, bore=od + 0.2, wall=max(2.0, wall), depth=depth_mm or round(depth_d * od, 1), E=E, G=E / 2.6, A=A, I=I, J=2 * I,
                strength_MPa=strength_MPa or (1000.0 if id_ == 0 else 600.0), material="carbon rod" if id_ == 0 else "carbon tube",
                g_per_mm=(g_per_m / 1000.0) if g_per_m else A * 1.6e-3)


def set_sections(p):
    """SECTIONS for this build: SEC0 with p["SOCK"] on top; socket gap and hub size from p. The section of each member class is one
    parameter (CAGE_SEC, BRACE_SEC, TIE_SEC, BOOM_SEC, HEAD_SEC, ARM_SEC, CMB_SEC in v5); p["CARBON"] = {name: carbon_section kwargs}
    adds a bought section by name, so a new rod or tube is one line there and one class parameter"""
    for k, kw in p.get("CARBON", {}).items():
        SEC0[k] = carbon_section(**kw)
    for k, v in SEC0.items():
        SECTIONS[k] = dict(v, **p.get("SOCK", {}).get(k, {}))
    if p.get("LAND"):                         # V2 (row 29, the cage research): on the landing path every socket 1.5 x deep, walls 3.0
        for k in list(SEC0):
            SECTIONS[k + "L"] = dict(SECTIONS[k], depth=round(SECTIONS[k]["depth"] * p["LAND"].get("depth_x", 1.5), 2),
                                     wall=max(SECTIONS[k]["wall"], p["LAND"].get("wall", 3.0)), landing=True)
    KNOB["gap"] = p.get("GAP", 3.0); KNOB["hub_extra"] = p.get("HUB_EXTRA", 0.5)


def bn(D, n, p, **kw):
    """a printed socket node: neck NECK where a tube lands, NECK_ROD where only rods do; the build's gap and hub size. NECK_AT
    (V2, 5 Dec, the nose apex): {node: neck radius}, None for full collars to the centre (no slim neck)"""
    tube = any(not sec.get("printed") and sec["d_out"] > 4.0 for _, _, sec in D.dirs_at(n, printed=False))
    nk = p.get("NECK_AT", {})
    neck = nk[n] if n in nk else (p["NECK"] if tube else p.get("NECK_ROD", p["NECK"]))
    return D.build_node(n, neck_r=neck, gap=KNOB["gap"], hub_extra=KNOB["hub_extra"], **kw)
P_R4B = dict(
    A=133.35,                    # motor offset on x and y: tip gap 12.7 = 0.05 D (was 139.5, 0.1 D; r4: smaller, 2 Dec)
    R=127.0, HALF_T=7.0,         # 1045 swept radius, band half thickness (overseer.cage.json, the baseline's protected disc)
    CLR=12.0,                    # rod surface to swept band (the repo's 12 mm rule)
    MOTOR_H=26.0, MOTOR_R=13.85, PROP_GAP=11.0,   # X2216 II body (baseline mesh M): base z -37, top -11, prop plane 0
    PAD_T=5.0, PAD_R=16.0,
    FLAT=278.45, DIAG=330.58,    # cage octagon: front flat / diagonal flats (>= A + 127 + 12 + 3 and A sqrt 2 + 142). r4: every
    # flat 6.15 in with A, the L2 base with them (293.85), so the head keeps its place on the front flat (was 284.6 / 339.5 / 300:
    # past 284.6 the head's booms to T0 / T7 clipped the L2's envelope). DIAG at its floor A sqrt 2 + 142
    FLAT_Y=279.45, FLAT_R=279.45,  # side and rear flats: 1 mm wider than the front, so a crash probe meets the cage 16.75 mm or more
    # before any prop disc's rim (16.5 is the baseline's; at 284.6 all round prop 1 read 16.49)
    ZT=37.0, ZB=-100.0,          # roof ring (over the props) and rim ring (low: the floor ring is then nearly flat, so the
                                 # one bottom opening has no side slots, and a side hit splits 60 / 40 rim / roof, not 80 / 20).
    # The roof at 37 (26 before): an up-and-forward hit meets the front roof domes 23.5 mm before the L2's top (22.3 is the baseline's)
    RD=65.0, RD_R=50.0,          # roof spine nodes R0 (x +RD) and R2 (x -RD_R): their ties drop to the core and the keel inside the
    # free cross. r4 (props 12.7 apart): the cross is narrow by the motors, so R0 came in from 105 (BM-R0 6.6 -> 14.7 mm to the
    # swept band) and R2 from -105 (R2-CTR 6.0 -> 12.8, R2-CTF 9.8 -> 18.4); the 12 mm rule holds on every rod
    ZP=-50.0,                    # pod node centre (pad -42..-37 under the motor)
    CBF_DX=4.0,                  # front floor-tie hub 4 ahead of the core's front, over the pack's front edge (its hub 3.3 over the
    # pack's top): with the keel diagonal's sleeve on it the core is 179.4 long (16 made it 198, over the bed)
    ZK=-118.0,                   # foot node centre; its crusher reaches FOOT_L lower
    CORE=dict(L=130.0, w=34.0, z0=-66.0, z1=-20.0),   # printed core (spine in the wash-free strip)
    PACK=dict(L=138.0, W=47.0, H=48.0, m=475.0, ztop=-72.0),       # Zeee 4S 5200 (brief E)
    XP=-129.02,                  # pack centre x: solved for balance by balanced() with XP None (-129.02 on the r4 build: domes,
    # the 0.05 D gap and 18 mm sockets; -132.03 with 24 mm, -133.83 in r3); held here so the print files stay the solid-checked ones
    PRELOAD_G=10.0, STROKE=12.0, K_AFTER=9.0,                      # floating seat (E): two closed bands 2.4 x 8, 250 long, 5 % pre-stretch
    L2=dict(base=(293.85, 0.0, -20.0), tilt=15.0, side=75.0, h=65.0, m=230.0, half=75.0),   # base 17 mm ahead of the front
    # flat: the front rim node B7 (283) then sits clear behind the field cone and carries its own dome
    # TPU 95A crush domes, one round every hull node, centred on it: a wall's push on a sphere passes through its centre, so a
    # dome loads its node with no lever. Gyroid filled, not hollow (the domes study, 2 Dec, noxen/duet/domes/README.md): a
    # hollow TPU 95A shell only resists by bending and carries little force per gram; a gyroid core crushes at a plateau over
    # most of its depth. Sphere R about the node, a 45 deg chamfer down to a 2 mm foot ring, a 45 deg cone pocket over the
    # node's PCTG boss (seat sphere rs), printed crown up with no supports. Laws: the study's gyroid crush model at impact rate
    # (E: the drop test, DROP_TEST.md, sets the infill on the real spool), last point the stop. Half-angle: the node's own,
    # at most theta, stepped down until the dome's underside clears every socket collar by 0.5 mm.
    DOME_T=dict(R=31.0, theta=70.0, infill=0.20, walls=1, rs=12.0, wall=2.4, win=0.50),   # roof: 9.9 g, ~830 N at 11 mm
    DOME_B=dict(R=31.0, theta=70.0, infill=0.25, walls=1, rs=12.0, wall=3.0, win=0.30),   # rim: 11.6 g, ~1300 N at 11 mm
    DOME_K=dict(R=31.0, theta=70.0, infill=0.20, walls=2, rs=12.0, wall=2.4, win=0.0),    # feet: 12.1 g (two walls: landings)
    # wall / win: only for a dome turned down out of the L2's field (B7), which keeps the hollow shell it had (its law and mass
    # from the study's thin-shell model, not the old credited law)
    WIN=0.40,                    # share of each dome cut away in six windows (mass; the apex stays whole)
    NECK=4.5,
    CKR=(-6.0, 28.0, 7.0),        # rear foot-tie hub: x from the core's rear face, |y|, depth under the core's top. Aft, wide and
    # low: clear of the Pi 5 + cooler's rear top corners and 12 mm or more from prop bands 2 and 3 (at (3, 20, 3) it clipped the
    # Pi by 76 mm3 a side and stood 10.1 mm from the band); its bore axis stays 8.6 mm off the CRU pod-arm bore's (2.4 mm of wall)
    CKF_D=6.0,                   # front foot tie hubs CKF+-: depth under the core's top (r4: 3 -> 6; the rear props' discs now pass
    # over the core's front corners, and at 3 the hubs' tops stood 9.6 mm off band 2, under the 12 mm rule)
    CTR=(-97.0, 10.5), CTF_D=7.0, CTF_DX=4.0,   # rear roof tie's core node: x, depth under the core's top (beside the power
    # shelf); r4: -107.5 -> -97 so R2-CTR crosses the prop plane inside the narrower free cross (12 mm rule), and 9.2 -> 10.5 deep
    # so its R2 socket's top stands 12.1 mm off band 2 (11.2 at 9.2; at 11.5 the hub meets the RX). CTF_DX: the front
    # roof tie's hub from the core's front (r4: -10 -> +4, on the nose over CBF), so the V R2-CTF / R2-CTR opens 25 deg at R2
    # (with CTF at -10 it was 14 deg and R2's tie sockets ran down into the core: fit 512 mm3)
    SEC=dict(brace="tube64", tie="tube64"),    # frame model (T3): 3 mm rods buckle in every crash case they carry
    KEEL_DIAG=True, KEEL_SEC="tube64t",       # keel diagonal R0-CBF (12 mm sockets: the core stays in the bed)
    FOOT_TIE="CBR", FOOT_SEC="tube64t",       # front feet to the core's rear floor hubs (12 mm sockets: 5 g lighter)
    SKIRT_D=14.0, SKIRT_R=40.0,               # flow sensor skirt: depth under the sensor's face, rim radius
    B7_IN=0.75,                               # nose rim node 0.75 aft: the HU to B7 booms clear the L2 (0.35 mm3 clip at 0); probes hold 17.46
    DOMES=True,
)

# ---- weight pass (2 Dec): the ladder, each step on the last kept one (duet/overseer/ladder.py measures every step)
STEPS = [
    dict(step="r4b (start)", kept="yes", set={}),
    dict(step="drop the 20 crush domes and their seats (reference)", kept="no, Spark keeps the domes as bumpers (2 Dec)",
         set=dict(DOMES=False, XP=None)),
    dict(step="slim nodes: socket walls 2.4, 2 mm between bores, hub no bigger than its collars", kept="yes",
         set=dict(SOCK={k: dict(wall=2.4) for k in ("tube64", "tube64s", "tube64m", "tube64t")}, GAP=2.0, HUB_EXTRA=0.0, XP=None)),
    dict(step="3 mm rods (3.2 bore, 9 mm sockets) on every cage member and head boom; 6 x 4 tubes kept on arms, braces, ties",
         kept="yes", set=dict(ROLESEC=dict(cage="rod3d", boom="rod3d"), NECK_ROD=3.0, XP=None)),
    dict(step="v5: core at the thrust centre, pack behind it on its own carrier, open-bottom drum cage (no floor, no feet, no "
              "keel), ties only along the axes, three cameras on wall-face mounts", kept="yes", replace=True,
         set=dict(TOPO="v5", ROLESEC={}, ZB=-121.0, RC_X=0.0, CORE5=dict(x=0.0, L=100.0, W=64.0, z0=-86.0, z1=-20.0),
                  PACK=dict(L=138.0, W=47.0, H=48.0, m=475.0, ztop=-64.0), CAM_Z=-10.0, CAM_RZ=-30.0, CAM_OUT=17.0, XP=None,
                  KR_DX=-12.0, KF_DX=2.0, KC_DX=30.0, HU_U=32.0, HU_Y=24.0, KR_SEC="tube64t")),
    dict(step="lighter core: floor 3.0, rings 7 and 6 wide, top ring 4.0 deep", kept="yes",
         set=dict(CORE_T=3.0, CORE_INS=7.0, CORE_TR=4.0, CORE_TOPW=6.0, XP=None)),
    dict(step="smaller crush domes R 26 (occasional, speed-limited hits): roof and rim", kept="yes",
         set=dict(DOME_T=dict(R=26.0), DOME_B=dict(R=26.0), XP=None)),
    dict(step="socket walls 2.0 on every carbon socket (Spark 2 Dec: nothing under 2.0, the 3.0 boss is for counterbores), bore OD + 0.2",
         kept="yes", set=dict(SOCK={k: dict(wall=2.0) for k in ("tube64", "tube64s", "tube64m", "tube64t", "rod3", "rod3d")}, XP=None)),
    dict(step="carbon pick: Rock West 45099 7.24 x 6.35 tube for every 6 x 4 member (bore 7.44, socket wall 2.0)", kept="no, L2 61 Hz (< 85.1: EA 0.71 MN vs the 6 x 4's 1.88) and net -9 g only (< 40): tubes -37 g, printed parts +28 g round the 7.44 bore; core and carrier pass 180",
         set=dict(CARBON=dict(rw7=dict(od=7.24, id_=6.35, E_GPa=75.0, g_per_m=14.9, strength_MPa=450.0, A=9.50, I=55.06),
                              rw7t=dict(od=7.24, id_=6.35, E_GPa=75.0, g_per_m=14.9, strength_MPa=450.0, A=9.50, I=55.06, depth_mm=12.0)),
                  ARM_SEC="rw7", TIE_SEC="rw7t", CARRIER_SEC="rw7t", HEAD_SEC="rw7t", CMB_SEC="rw7", KR_SEC="rw7t", XP=None)),
    dict(step="carbon runner-up: DragonPlate 6.27 x 4.75 roll-wrapped twill for every 6 x 4 member (bore 6.47, socket wall 2.0)", kept="no, L2 68 Hz (< 85.1) and net -11 g only (< 40): tubes -17 g, printed +6 g; core 180.1 long; kept the 6 x 4",
         set=dict(CARBON=dict(dp6=dict(od=6.27, id_=4.75, E_GPa=80.0, g_per_m=20.4, strength_MPa=600.0, A=13.16, I=50.88),
                              dp6t=dict(od=6.27, id_=4.75, E_GPa=80.0, g_per_m=20.4, strength_MPa=600.0, A=13.16, I=50.88, depth_mm=12.0)),
                  ARM_SEC="dp6", TIE_SEC="dp6t", CARRIER_SEC="dp6t", HEAD_SEC="dp6t", CMB_SEC="dp6", KR_SEC="dp6t", XP=None)),
    dict(step="fast swap: cartridge with the pack's XT60 clamped in, blind mate to an XT60E1-M, PCTG snap latch (no bands)",
         kept="yes", set=dict(SWAP="latch", KF_Y=22.0, XP=None)),
    dict(step="mesh-check fixes: pack 16 mm lower under the carrier (the KC V and the KR-B3 sockets crossed its top), plug on the "
              "rear wall, rear hubs out to y 24, core floor 4.0 and top 1 mm lower, pod webs 8, camera nodes 8 mm lower (prop keep-out), the carrier's KM ties to the rear arm hubs and its yaw V to the rear "
              "pillar feet (KF's two ties then have their core sockets to themselves: the sleeves met on 36 mm tubes, fit core / carrier)",
         kept="yes", set=dict(PACK=dict(ztop=-80.0), CARRIER_DZ=22.0, PLUG_END="rear", KR_Y=24.0, CORE_T=4.0, CORE5=dict(z1=-21.0),
                              POD_WEB=8.0, CAM_Z=-18.0, KM_TO="CA", KC_TO="CKD", XP=None)),
    dict(step="dome-first cage (Spark 2 Dec, the research rules): the 8 pod braces to the axis rim nodes (under the discs, across "
              "the annulus) become 4 radial spokes, pod to its diagonal rim dome under the hub, and 4 chords in the arm's shadow "
              "to the core's pillar feet (3 mm rods: 6 x 4 chords were 13 g more for pods at 64 to 72 Hz against 53 to 62): each rim dome's hit "
              "runs dome, spoke, pod, chord, core on one line",
         kept="yes", set=dict(BRACE="spoke", CHORD_SEC="rod3d", XP=None)),
    dict(step="materials (Spark 2 Dec): motor pods and the core (it holds the arm roots) in PCTG-CF, domes from the foaming TPU "
              "spool printed unfoamed (the TPU 95A law), cage nodes, carrier, head, cartridge PCTG",
         kept="yes", set=dict(POD_MAT="pctg_cf", CORE_MAT="pctg_cf", DOME_MAT="tpu_foam", XP=None)),
    dict(step="PCTG-CF thinning: motor pads 5.0 to 3.0, pad R 16 to 14 (the M3 holes keep 2.0 round them), pod webs 8 to 6",
         kept="yes", set=dict(PAD_T=3.0, PAD_R=14.0, POD_WEB=6.0, XP=None)),
    dict(step="sensors inside the cage (Spark 3 Dec): front flat 278 to 350 so the L2 sits 9.5 inside the hull with no prop in "
              "its 75 deg field (cage may cross it: 6.8 %), nose domes kept whole; cameras sunk 15 (rear 8) behind their wall "
              "nodes, 32 lower, their rods re-anchored off the bands; HL-B7, HL-T0 / T7 (closes the cell beside the L2) and HL-B0 / B6 booms "
              "(the head's sideways mode 79 to 93 Hz); rear flat 6 back (the carrier's KR-B3 ties cleared the cartridge)",
         kept="yes", set=dict(SENSORS_IN=True, DOMES_IN_L2=True, FLAT=350.0, FLAT_R=285.5, HEAD_B7="L", HEAD_RIM=True, HEAD_LO_NOSE=True,
                              CAM_IN=15.0, CAM_IN_R=8.0, CAM_Z=-50.0, CAM_RODS_L=("T0", "B0", "B1"), CAM_RODS_R=("T7", "B6", "B5"),
                              KR_DX=-14.0, XP=None)),
    dict(step="L2 mount stiffened: the carrier's front hubs KF back up to the core, 12 behind its rear face on a "
              "webbed rail (45 in row 15: the pack went 34 back and took the pin the core pitches about with it); the plug on the "
              "front wall, the KR hubs 29 forward and out to y 48 on webbed lugs, the spine stopped behind them (the carrier keeps "
              "to the 180 bed); the rear rim node B3's ties from a hub KB out on each lug at y 64 (from KR at y 48 they ran through "
              "the cartridge; to B2 / B4 instead the rear hit fell to 0.71 m/s), KB-B3 and KR-RB in deep sockets, the KC hub 15 back "
              "(its V to CKD touched the cartridge's front plug clamp)",
         kept="yes", set=dict(KF_AT=12.0, PLUG_END="front", KR_DX=-41.0, KR_Y=48.0, KRB_TO="KB", KB_Y=64.0, KRB_SEC="tube64",
                              KR_SEC="tube64", KC_DX=15.0, SPINE_R=-33.0, HUB_WEB=(10.0, 8.0), XP=None)),
    dict(step="Bottom domes as feet (Spark 3 Dec): the eight rim domes turn from the hull's normal (60 deg off down, so the floor met "
              "them near the rim) to straight down tipped 15 deg out; the rim is level, so all eight crowns meet a flat floor at once, "
              "15 deg off their axis, and a bottom-corner hit lands 57 to 60 deg off the axis, inside the 70 deg cap (straight down: 72 to 75, "
              "past the rim)",
         kept="yes", set=dict(FEET_TILT=15.0)),
    dict(step="Domes sunk into the nodes (Spark 3 Dec): a third of each dome's height in a cup grown on its node (the domes study, "
              "duet/results/overseer_domes_study.json: three orientations, sunk 1/3, 1/2, 2/3, side flats in, roof lower). Not kept: "
              "the domes stand proud because their 11 mm crush stroke is the crash speed; the cups cost 47 g and 0.3 min for the same "
              "crash and leave the rear camera 1.7 mm inside the cage (3 needed); pulling the side flats in saves 0.5 g of rod for an "
              "8 % slower side hit",
         kept="no", set=dict(DOME_SINK=1.0 / 3.0)),
    dict(step="Pack on velcro straps, slides in from below (Spark 3 Dec): the snap-latch cartridge goes; the bare pack slides up "
              "between the carrier's side guides until its top meets the two strap bars' feet (2 mm TPU pads), its front corners the "
              "front claws' returns and its rear face a bonded rear stop; two 20 x 450 hook-and-loop straps (to buy) loop round the "
              "bars and close under it; its lead plugs into the fixed XT60E1-M under the carrier's front tab by hand",
         kept="yes", set=dict(SWAP="strap")),
    dict(step="Short rods merged into printed bodies (Spark 3 Dec): every rod between two cage nodes with under 45 mm of carbon "
              "showing (measured on the meshes) becomes a drawn 6 x 8 PCTG bar inside one print with its two nodes: CMB-RB (33.0 "
              "showing), CML-B0 and CMR-B6 (42.5). The KF-CKB / CKT ties (1 to 3 mm showing) stay: they dowel the carrier to the core, "
              "and one print of both would be over the 180 bed",
         kept="yes", set=dict(MERGE=(("CMB", "RB"), ("CML", "B0"), ("CMR", "B6")),
                              MSEC={"CMB-RB": "bar68", "CML-B0": "bar68", "CMR-B6": "bar68"})),
    dict(step="Print layers (Spark 3 Dec): with the weaker between-layer strength (duet/tests/layers.py) the head mount (HU-T7 "
              "pull-out 1.27) and node B7 (HL-B7 1.14) failed and three sockets set crash speeds across the layers (T1-B1 the side "
              "hit, T4-T5 the rear hit and the roof corners). Their rods go in the full 15 mm sockets (rod3, from 9): the head's eight "
              "rods, T1-B1 / B5-T6, T2-T3 / T4-T5; B7 and the head mount print on a flat face their loads cross least (print_down)",
         kept="yes", set=dict(MSEC={"HU+-T0": "rod3", "HU--T7": "rod3", "HL+-B7": "rod3", "HL--B7": "rod3", "HL+-B0": "rod3",
                                    "HL--B6": "rod3", "HL+-T0": "rod3", "HL--T7": "rod3", "T1-B1": "rod3", "B5-T6": "rod3",
                                    "T2-T3": "rod3", "T4-T5": "rod3"},
                              PRINT_DOWN={"node B7": (-0.3747, -0.9271, 0.0), "head mount": (-0.0087, 0.9112, -0.4119)})),
    dict(step="Electronics mounts (Spark 3 Dec): every bought part held by a drawn mount (Pi 5 on M2.5 standoffs over floor pads, "
              "FC stack on insert posts, a power deck with seats and zip-tie slots, capacitor saddles, a flow cup on insert bosses, "
              "camera posts with self-tapping pilots, the L2 on its own 4 x M3 on Ø51); motors on bench-bolted PCTG-CF plates (16 of 16 "
              "screws installable); the XT60W-M in a pocket; 4 LED head lights in two clips on the front diagonals; the top bumper's "
              "four side roof domes off (T1, T2, T5, T6); the bumper study's OS1 domes (R 20 on an rs 7 boss, sunk 2.84, T 20 % / B "
              "25 %, an M2 centre screw into a brass insert, slots over the collars; 135 g lighter in the study) with the cameras "
              "moved in to stay 3 mm inside the cage and bumpers; 3.0 x 1.5 tubes in 3.2 bores (the head's HL-B7 and HL-B0 / B6, the "
              "cameras' rods to T0 / T7 and B1 / B5 to 6 x 4, and a 6 x 4 tie from the carrier's KC hub up to the roof node RC, for "
              "the L2's two modes); gluing sockets (teardrop, lead-in, vent, the bore to the floor); and the fit check's finds: the rear "
              "camera's node 4 further in with its plate run back to it, the stems flush, the ESC cap's groove its full length, the XT60W "
              "sleeve 7.5 deep, B7's socket web (37 deg); the nose ring rods B6-B7 and B7-B0 in 15 deep sockets (the flat drop on "
              "the softer domes pulled B6-B7 out of B7 across its layers at 1.66 m/s)",
         kept="yes",
         set=dict(ELEC=True, MOTOR_PLATE=True, LIGHTS=True, ZP=-52.0, NO_DOME=("T1", "T2", "T5", "T6"),
                  HL_U=36.0, POST_A=12.0,   # the head's lower hubs 6 down and its four posts flush: clear of the L2 (fit 439 mm3, 250 allowed)
                  XP=-177.0,   # balanced, the pack went to -183.5 and the carrier to 183.4 long (over the bed); here 178.2, CG 1.9 off
                  KC_DX=25.0,  # KC 10 forward: its tie to RC rises steeper past the rear props (11.1 mm off their band at 15, 13.6 here)
                  DOME_T=dict(R=20.0, rs=7.0, theta=70.0, infill=0.20, walls=1), DOME_B=dict(R=20.0, rs=7.0, theta=70.0, infill=0.25, walls=1),
                  BUMPER=dict(sink=2.84, screw="M2", cb_node=5.0), CAM_IN=18.5, CAM_IN_R=14.0, KF_AT=24.0,
                  CAM_OUT_R=21.0,   # the rear node 4 further in behind its camera (its rods cut the board's back parts at 17)
                  WEB_DEG=37.0,     # B7's three sockets B7-CF, HL+-B7, HL--B7 at 36.6 / 36.6 / 31.0 deg (HL 6 lower) closed a sealed
                  # pocket at the hub (0.08 mm3, the gate's inner shell) with no web (30 deg); 37 webs B7 alone
                  L2=dict(base=(291.85, 0.0, -20.0), tilt=15.0, side=75.0, h=65.0, m=230.0, half=75.0),   # 2.0 back (E): OS1's smaller
                  # front domes left its top front corner 1.6 inside the hull (the facet the T0 / T7 / B7 domes make, normal +x)
                  CARBON=dict(rod3=dict(od=3.0, id_=1.5, strength_MPa=1000.0, depth_mm=15.0, wall=2.0),
                              rod3d=dict(od=3.0, id_=1.5, strength_MPa=1000.0, depth_mm=9.0, wall=2.0)),
                  # the L2's two modes, pack held (3.0 x 1.5 tubes, the pack 15 back to balance the lights and mounts): its nod on
                  # the carrier ties read 91.1 and its sway with the front cage 94.9 (head share 0.249, one rounding from counting).
                  # A tie from the carrier's KC hub up to the roof node RC (6 x 4) takes the nod to 102.9 (hubs lowered or
                  # raised 10 to 14 on posts reached 100.1 to 100.8, and the pack's top limits them); the cameras' two long rods
                  # to T0 / T7 and B1 / B5 in 6 x 4 take the sway to 102.7 with HL 6 lower (101.5 without) and the camera
                  # mounts to 170 (frame model, F)
                  EXTRA_TIES=(("KC", "RC", "tube64t"),),
                  MSEC={"HL+-B7": "tube64s", "HL--B7": "tube64s", "HL+-B0": "tube64s", "HL--B6": "tube64s",
                        "CML-T0": "tube64", "CMR-T7": "tube64", "CML-B1": "tube64", "CMR-B5": "tube64",
                        # the nose ring rods in 15 deep sockets (rod3, 9 before): in the flat drop on the softer OS1 domes
                        # B6-B7 pulled out of B7 across its layers (B7 prints on that mouth) at 60 g, T4 2.15 -> 1.66 m/s;
                        # at 15 the drop holds to 2.12 (side hits limit) and B7's mouth is its lowest face again (the 6 x 4
                        # HL--B7 collar stood past the 9 deep one: no bed face)
                        "B6-B7": "rod3", "B7-B0": "rod3"})),
    # Rods back where lighter (Spark 3 Dec: "I think we should use rods wherever possible where it saves weight"): the three printed
    # 6 x 8 bars of row 20 (the only printed spans between two cage nodes) against a 3.0 x 1.5 tube and its two sockets, each a full
    # build on its own wash with every ladder case (duet/results/overseer_rods_back.json). Three references, then the pick.
    dict(step="Rods back where lighter, reference: CMB-RB, CML-B0 and CMR-B6 as 3.0 x 1.5 tubes in 9 mm sockets (rod3d)",
         kept="no, 0.5 g lighter than the pick but CMB-RB's socket in node RB reads pull-out 0.99 in the 35 g corner hit on XB3 "
              "(15 mm: 0.59)",
         set=dict(MERGE=(), CAM_OUT_F=24.0, MSEC={"CMB-RB": "rod3d", "CML-B0": "rod3d", "CMR-B6": "rod3d"})),
    dict(step="Rods back where lighter, reference: the three as 3.0 x 1.5 tubes in 15 mm sockets (rod3)",
         kept="no, the front pair's 15 mm sockets add 0.9 g the frame does not need (CML-B0 in 9 mm: pull-out 0.20, moment 0.22)",
         set=dict(MERGE=(), CAM_OUT_F=24.0, MSEC={"CMB-RB": "rod3", "CML-B0": "rod3", "CMR-B6": "rod3"})),
    dict(step="Rods back where lighter, reference: only CMB-RB back to carbon (rod3), the front pair stays merged and the front "
              "camera nodes where row 23 had them",
         kept="no, 1.2 g lighter than row 23 (T4 mean 2.72, front cameras 170 Hz); the pick is 1.8 g lighter again for T4 mean "
              "2.61 (the flat bottom drop, B6-B7 out of B7, 2.89 -> 2.58 m/s) and front cameras 130 Hz: rods wherever they save "
              "weight (Spark 3 Dec), every gate still holds",
         set=dict(MERGE=(("CML", "B0"), ("CMR", "B6")), MSEC={"CMB-RB": "rod3"})),
    dict(step="Rods back where lighter (Spark 3 Dec): row 20's three printed 6 x 8 bars go back to carbon, each lighter than its bar "
              "at the strength the frame's cases need: CML-B0 / CMR-B6 3.0 x 1.5 tubes in 9 mm sockets (rod3d), CMB-RB a 3.0 x 1.5 "
              "tube in 15 mm sockets (rod3: in 9 mm its socket in RB pulled out at 0.99 in the corner hit on XB3). The six nodes print "
              "on their own again, the front two 7 further in behind their cameras (CAM_OUT_F 24, plates kept 3.0, stems longer: "
              "the straight CML-B0 rod crossed the board's lower edge, which the bar had been notched round). No 6 x 4 needed: L2 "
              "and cameras stay over 100 Hz on 3 mm. Nothing else printed spans two cage nodes",
         kept="yes",
         set=dict(MERGE=(), CAM_OUT_F=24.0, MSEC={"CMB-RB": "rod3", "CML-B0": "rod3d", "CMR-B6": "rod3d"})),
]

# ---- row 28: the rebuild from the loads (Spark 4 Dec). V7 is its geometry; GROUND_ADD the candidate members duet/overseer/ground.py
# starts from (with every member of row 27 but the rear camera's rods); its result is the row's DROP and MSEC.
# L2 (Spark 4 Dec: "the lidar ... looks very blocked"; dimensions.md M: its field is the whole hemisphere ahead of its base plane, 3 deg
# behind it in the negative-angle mode, nothing in it): the L2 keeps its place (base 291.85, 0, -20, axis 15 deg below +x) and the cage's
# front comes back behind its field instead, as Spark's own Overseer has it (every member behind the base plane, the L2 out ahead,
# guarded from behind; cage first gated outside its 75 deg cone): the front flat 350 -> 266 (T0 / T7 out to y 201.5 on the same
# diagonal flats, so the front props keep their margin), the nose rim node B7 to x 229 and B0 / B6 6 back, each node with its dome
# (a 24 mm sphere, E) 3 mm or more behind the -3 deg cone. Cameras (Spark 4 Dec: "for things like the camera we obviously dont need a
# bunch of rods"): each on one drawn 12 x 12 PCTG bracket printed with its nearest node (B0, B6, RB). The rear one holds 130 Hz on its
# bracket alone; a side camera on its bracket alone is a lever on B0's rotation, which only the rods' bending holds (62 to 76 Hz, 100
# needed), so its two old rods stay in the ground as 3 mm candidates (they were 6 x 4) and the greedy keeps the fewest that hold 100.
V7 = dict(FLAT=266.0, B7_IN=37.0, B_IN=6.0, L2_OUT=True, L2_NEG=3.0, HEAD_C=-36.0,
          CAM_IN=20.0,      # the side cameras 1.5 further in: with the front pulled back they stood 1.8 inside the hull (3 needed)
          KR_DX=-14.0,      # the lighter front balances with the pack 27 forward (XP -177 -> -150): KR 27 further back on the pack
          # (row 27's x -210 again), so its tie up to RB keeps its 12 mm off the rear props' band (11.8 with KR moved with the pack)
          TF=True,          # the front roof edge's midpoint (bare, no dome: it sits on the T0-T7 hull edge): the front face closes
          TF_DZ=-20.0,      # TF 20 down (z 17): TF-B0 / TF-B6 come 16.1 off the front props' bands (5.9 at the roof's z 37), so
          # the front face closes in two triangles a side (T0-TF-B0, TF-B0-B7) with no new rod; 25 behind the L2's -3 deg field (E)
          NO_DOME=("T1", "T2", "T5", "T6", "TF"),
          XP=-150.0,        # the ground is built with the pack near where the rebuilt frame balances it (row 28: -150.9)
          MERGE=(("CML", "B0"), ("CMR", "B6"), ("CMB", "RB")),
          MSEC={"CML-B0": "bar1212", "CMR-B6": "bar1212", "CMB-RB": "bar1212",
                "CML-B1": "rod3", "CMR-B5": "rod3"})
CAM_RODS = ("CMB-T3", "CMB-T4", "CMB-B3", "CMB-KR+", "CMB-KR-")     # the rear camera's rods (its bracket alone holds it)
# the front face's two wall rods from the nose rim node up to the roof's front corners: with B7 back behind the L2's field they cross
# the front prop discs (1.5 mm into the swept band at z 0; 12 needed), so they are no candidates
FRONT_WALL = ("B7-T0", "T7-B7")
GROUND_ADD = (
    # pods: a lateral brace to each axis rim node beside it, and pod to pod across the front, the rear and the sides
    ("P0", "B1", "rod3d", "arm"), ("P0", "B7", "rod3d", "arm"), ("P1", "B1", "rod3d", "arm"), ("P1", "B3", "rod3d", "arm"),
    ("P2", "B3", "rod3d", "arm"), ("P2", "B5", "rod3d", "arm"), ("P3", "B5", "rod3d", "arm"), ("P3", "B7", "rod3d", "arm"),
    ("P0", "P3", "rod3d", "arm"), ("P1", "P2", "rod3d", "arm"), ("P0", "P1", "rod3d", "arm"), ("P3", "P2", "rod3d", "arm"),
    # the side cameras: their old rods to T0 / T7 cross the front props' band with the front flat at 266 (1.1 mm; 12 needed), so the
    # third member at each camera node (with its bracket to B0 / B6 and its rod to B1 / B5) is one of these, all below the prop plane
    ("CML", "P0", "rod3d", "cage"), ("CMR", "P3", "rod3d", "cage"), ("CML", "B7", "rod3d", "cage"), ("CMR", "B7", "rod3d", "cage"),
    # the front face, closed in triangles round TF (the shell rule; T0 to B7 straight crosses the front props' band): the roof's
    # front edge in two, TF down to the nose rim node and out to the two front diagonal rim nodes (14 mm or more off the bands)
    ("T0", "TF", "rod3d", "cage"), ("TF", "T7", "rod3d", "cage"), ("TF", "B7", "rod3d", "cage"), ("TF", "B0", "rod3d", "cage"),
    ("TF", "B6", "rod3d", "cage"), ("RC", "TF", "rod3d", "cage"),     # RC-TF: the roof's front two triangles
    # the rear face: with the rear camera's rods out (CMB on its bracket at RB), RB down to B3 closes T3-RB-B3 and RB-T4-B3
    ("RB", "B3", "rod3d", "cage"),
    # (the head's upper nodes to TF are no candidates: with TF 20 down they would be 31 long, under the 33 break-even)
    # the head: Spark's 3-rod mount (27 Oct: 3 x 6 x 4 to the cage, none to the body) and the other candidate supports
    ("HC", "B7", "tube64", "boom"), ("HU+", "CA0", "tube64t", "boom"), ("HU-", "CA3", "tube64t", "boom"),
    ("HL+", "CF", "tube64t", "boom"), ("HL-", "CF", "tube64t", "boom"), ("HC", "CF", "tube64t", "boom"),
    ("HL+", "CQF+", "tube64t", "boom"), ("HL-", "CQF-", "tube64t", "boom"))
SPARK_HEAD = ("HU+-T0", "HU--T7", "HC-B7")          # his mount: the three rods (6 x 4)


ROW27 = len(STEPS)                                    # the ladder up to row 27, the ground's base


def ground_params(head="spark"):
    """the ground structure's build: row 27 + V7 + every candidate (the cameras' rods out). head "spark": only his three head rods
    (6 x 4) to the cage; "open": every head candidate"""
    p = apply_step(final_params(STEPS[:ROW27]), dict(set=V7))
    p["ADD"] = GROUND_ADD
    drop = list(CAM_RODS) + list(FRONT_WALL) + ["CML-T0", "CMR-T7"]     # the side cameras' rods up to the roof cross the band
    if head == "spark":
        drop += [n for n in ("HU+-RC", "HU--RC", "HU+-CF", "HU--CF", "HL+-CH+", "HL--CH-", "HL+-B7", "HL--B7", "HL+-B0", "HL--B6",
                             "HL+-T0", "HL--T7", "HU+-CA0", "HU--CA3", "HL+-CF", "HL--CF", "HC-CF", "HL+-CQF+", "HL--CQF-",
                             )]
        p["MSEC"] = dict(p["MSEC"], **{n: "tube64" for n in SPARK_HEAD})
    p["DROP"] = tuple(drop)
    return p


def apply_step(p, st):
    import copy
    q = copy.deepcopy(p)
    for k, v in st["set"].items():
        if isinstance(v, dict) and isinstance(q.get(k), dict) and not st.get("replace"):
            q[k] = {**q[k], **v}
        else:
            q[k] = v
    return q


def final_params(steps=None):
    p = P_R4B
    for st in (STEPS if steps is None else steps):
        if st["kept"].startswith("yes"):
            p = apply_step(p, st)
    return p


# ---- row 28's result: duet/overseer/ground.py on each ground (duet/results/overseer_ground_spark.json, _open.json): the members it
# took out (with those under 12 mm from a swept band, never candidates) and the sections it changed (sized up first where the
# crash or a flight case needed it, then removal and downsizing, heaviest mirror pair first, every gate on the frame model)
GROUND_RESULT = dict(
    spark=dict(drop=("P0-P3", "P1-CA1", "P2-CA2", "RC-CA0", "RC-CA3", "RC-T3", "RC-T4"),
               sec={"T7-T0": "tube64t", "T0-T1": "rod3", "T6-T7": "rod3", "RB-T4": "tube64", "T3-RB": "tube64", "B1-CS+": "rod3",
                    "B5-CS-": "rod3", "RC-CA1": "rod3", "RC-CA2": "rod3"}),
    open=dict(drop=("HL+-B7", "HL+-CF", "HL+-CH+", "HL+-CQF+", "HL+-T0", "HL--B7", "HL--CF", "HL--CH-", "HL--CQF-", "HL--T7", "HU+-CA0",
                    "HU--CA3", "P0-CA0", "P3-CA3", "T1-T2", "T5-T6"),
              sec={"T0-T1": "rod3", "T6-T7": "rod3", "RB-T4": "tube64", "T3-RB": "tube64", "HU+-T0": "rod3", "HU--T7": "rod3",
                   "HU+-RC": "rod3", "HU--RC": "rod3", "HU+-CF": "rod3", "HU--CF": "rod3", "B1-CS+": "rod3", "B5-CS-": "rod3",
                   "RC-CA0": "rod3", "RC-CA3": "rod3", "RC-CA1": "rod3", "RC-CA2": "rod3", "HC-B7": "rod3"}))


def row28(head, xp=None):
    """row 28's set from row 27: V7, the ground's candidates, every member the ground took out, its sections, the pack's x"""
    g = GROUND_RESULT[head]; p = ground_params(head)
    s = {k: v for k, v in V7.items() if k != "MSEC"}
    s.update(ADD=GROUND_ADD, DROP=tuple(p["DROP"]) + tuple(g["drop"]), XP=xp,
             MSEC=dict(V7["MSEC"], **({n: "tube64" for n in SPARK_HEAD} if head == "spark" else {}), **g["sec"]))
    return s


# row 28 (Spark 4 Dec, "rebuild the structure on the overseer first"; the L2 mount as his own is the default, the lightest set that
# holds 100 Hz the alternative, both measured side by side: "don't pick for him"). The alternative comes first in the ladder so each
# is applied on row 27 alone. Pack x balanced on each (CG on the thrust axis, frame and parts C, masses E).
STEPS.append(dict(
    step="Rebuild from the loads, alternative: the L2 head on the lightest set that holds 100 Hz (two 3 mm rods up to the roof's front "
         "corners, two to RC, two to the core's front, one down to B7; the ground's other head candidates out)",
    kept="no, Spark's call: his own 3-rod head mount is the default (row 28); this one holds the L2 at 100 Hz where his holds 82 "
         "in this frame (duet/results/overseer_rebuild.json)",
    set=row28("open", xp=-149.68)))
STEPS.append(dict(
    step="Rebuild from the loads: the front behind the L2's whole field, each pod braced three ways, the cameras on printed brackets "
         "with one or two 3 mm rods, Spark's 3-rod L2 head mount (6 x 4 to T0, T7, B7), every member kept only where a gate needs it "
         "(duet/overseer/ground.py)",
    kept="no, parked (Spark 4 Dec 6:42 PM: electronics layout and fit coupons first, rods after his go): the ground's shell was "
         "still open (TF lowered 20, RC-TF and RB-B3 added close it on the start, greedies not rerun); row 27 stays the build",
    set=row28("spark", xp=-150.86)))


def _row29():
    from duet.overseer import v2 as V2               # (lazy: v2 reads this module's helpers at call time only)
    return V2.ROW29


# row 29, the V2 Overseer (Spark 4 Dec 03:47Z: "okay lets use those designs for the new v2 for both drones, keep in mind we need to
# stay as conpact and lightweight as possible still"): the cage research's pick on row 27 (duet/overseer/v2.py has every item)
STEPS.append(dict(
    step="V2: the L2 60 back inside a 3 mm pyramid nose (4 rods and NA-B7, the shell closed), the ring behind its field, a raised "
         "face and one TPU dome on every hull node (8 feet), landing-path sockets 1.5 x deep with 3.0 walls, PCTG core and pods, the "
         "head on 3 mm rods to RC with 6 x 4 ties down to the front feet and the front pods, the side cameras out of the front props' "
         "wash (3 mm rods in 22.5 sockets), the roof's V to the core, the core 10 up on Spark's electronics mounts with the pack's "
         "front under its floor (B), the Pi turned on 8.5 posts, LED strips, KR off (CMB-KL ties), KM at the core, KC off, KF "
         "with the pack, 6 x 4 ties from the carrier's rear lugs to the rear arm hubs (the L2 over 100 Hz)",
    kept="yes (final)",
    set=_row29()))


def _row30():
    from duet.overseer import v2 as V2
    return V2.ROW30


# row 30, the L2 guard on the least blocked share (Spark 4 Dec: "make sure the guard for the lidar blocks as little of its viewing range
# as possible"): duet/overseer/NOTES.md "The L2 field" has the research, every layout and why this one. Flip kept to "yes" to build it.
STEPS.append(dict(
    step="The L2 guard on the least blocked share: NA-B7 out, B7 3.0 forward onto the straight line B0-B6 so the rim closes the nose's "
         "bottom face, NA 14 up to (360, 0, -20), B7-CF back (6 x 4); the L2 still inside the cage. 3.60 % of its field against 5.52 (E)",
    kept="no: landing worst 35.2 cm against 40.5 and flat 68.9 against 93.0 (F; NA-B7 also stiffens B7, the front foot). Set to yes "
         "to build it once B7 is braced another way (duet/overseer/NOTES.md, The L2 field)",
    set=_row30()))


def _row31():
    from duet.overseer import v2 as V2
    return V2.ROW31


# row 31, B7 braced behind the L2's field (4 Dec: "find a brace for B7 behind the L2's field"; SPEC 0: research, then a broad tested
# field): 85 layouts in 17 families screened on the frame model, 6 built whole (duet/overseer/NOTES.md "The L2 field", B7 brace;
# duet/results/overseer_l2_brace.json). Applied on row 29 (row 30 stays the unbraced record, kept "no").
STEPS.append(dict(
    step="B7 braced behind the L2's field: row 30's four-rod nose with NA at (360, 0, -12), B7 to the core's side hubs CS+- and up to "
         "CTF in 3 mm rods, the joints that then govern a landing one socket size deeper (RC-T0 / RC-T7, T0-T1 / T6-T7, CMB-RB, "
         "B1 / B5-CS). 3.45 % of the L2's field against 5.52 (E), worst landing 44.2 cm against 40.5, L2 mount 100.2 Hz (F), +29.0 g (M)",
    kept="no: every changed node, dome, pod and the head mount pass nox/solid_check.py; the core's check was killed for memory twice on "
         "this box (OOM, 5 Dec; it needs about 9.5 GB, E), so it is built only once the core reads PASS; set yes then",
    set=_row31()))


P = final_params()
QUADS = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def octagon(flat, diag, fy=None, fr=None):
    """the cage's octagon: front flat x = flat, side flats y = +-fy, rear flat x = -fr (each defaults to flat), the four diagonal
    flats at diag; left-right mirror symmetric"""
    fy = flat if fy is None else fy; fr = flat if fr is None else fr; d2 = diag * np.sqrt(2)
    af, ay, ar = d2 - flat, d2 - fy, d2 - fr
    return np.array([(flat, af), (ay, fy), (-ay, fy), (-fr, ar), (-fr, -ar), (-ay, -fy), (ay, -fy), (flat, -af)])


def core_box(p):
    """the core box centred over the pack (its x solved for balance), CORE["L"] long"""
    C = dict(p["CORE"]); xp = p["XP"] if p["XP"] is not None else -110.0
    C["x0"], C["x1"] = xp - C["L"] / 2, xp + C["L"] / 2
    return C


def l2_frame(p):
    t = p["L2"]["tilt"] * DEG
    a = np.array([np.cos(t), 0.0, -np.sin(t)])          # L2 axis: forward, 15 deg down (Spark, layout v1)
    u = np.array([np.sin(t), 0.0, np.cos(t)])           # base plane "up"
    y = np.array([0.0, 1.0, 0.0])
    return np.asarray(p["L2"]["base"], float), a, u, y


def obox(c, ax, half, ):
    """oriented box: centre c, axes (3 unit vectors as rows), half sizes"""
    R = np.asarray(ax, float).T
    M = np.zeros((3, 4)); M[:, :3] = R; M[:, 3] = c
    return G.mf.Manifold.cube([2 * h for h in half], True).transform(M) if hasattr(G, "mf") else None


def in_l2_field(q, p, margin_deg=0.0):
    """True if point q is inside the L2's field cone (apex at its base point: conservative, the optical centre is ahead). V2: its
    whole field, the hemisphere ahead of its optical centre and 3 deg behind it (dimensions.md M, duet/tests/l2_field.py)"""
    if p.get("V2"):
        base, a, _, _ = l2_frame(p); d = np.asarray(q, float) - (base + 40.0 * a); L = np.linalg.norm(d)
        return bool(L > 1e-6 and float(d @ a) > -np.sin((3.0 + margin_deg) * DEG) * L)
    base, a, _, _ = l2_frame(p)
    d = np.asarray(q, float) - base; L = np.linalg.norm(d)
    return bool(L > 1e-6 and float(d @ a) > L * np.cos((p["L2"]["half"] + margin_deg) * DEG))


# ---- the three cameras (weight pass, 2 Dec: Spark "the rear camera looks blocked ... three sides evenly spaced"): two 60 deg out
# beside the L2 and one at the tail looking straight back, all 10 deg down (duet/tests/cameras.py), each on a mount node set in a cage
# wall face (the diagonal faces T0-B0-T1 / T6-B6-T7, the rear face T3-B3-T4), outside the cage with the wall behind it
CAM_HF, CAM_VF = 89.0, 73.0                 # DECXIN 2633V2 frame (dimensions.md)


def cam_axis_yp(yaw, pitch=-10.0):
    y, q = yaw * DEG, pitch * DEG
    return np.array([np.cos(q) * np.cos(y), np.cos(q) * np.sin(y), np.sin(q)])


def frame_of(a):
    a = np.asarray(a, float); s = np.cross([0, 0, 1.0], a); s /= np.linalg.norm(s); up = np.cross(a, s)
    return np.array([a, s, up])


def cams_v5(p):
    """name, mount node, node position, optical axis, camera centre (outside its wall face)"""
    oc = octagon(p["FLAT"], p["DIAG"], p.get("FLAT_Y"), p.get("FLAT_R")); mids = (oc + np.roll(oc, -1, axis=0)) / 2
    out = []
    for nm, node, yaw, xy, z in (("camera left", "CML", 60.0, mids[0], p["CAM_Z"]), ("camera right", "CMR", -60.0, mids[6], p["CAM_Z"]),
                                 ("camera rear", "CMB", 180.0, (-p["FLAT_R"], 0.0), p["CAM_RZ"])):
        a = cam_axis_yp(yaw); pos = np.array([xy[0], xy[1], z]) - a * p.get("CAM_IN_R" if node == "CMB" else "CAM_IN", p.get("CAM_IN", 0.0))   # CAM_IN (Spark 3 Dec): the node and its
        # camera sunk along the optical axis, so the camera sits inside the cage hull and looks out through its wall cell
        # CAM_OUT_R (row 23): the rear node further in behind its camera, the camera kept where CAM_IN_R put it:
        # at 17 the CMB-B3 socket and the CMB-RB bar, sloping back to the rear face, cut 2 mm into the board's back parts (fit 127.5 mm3)
        dn = p.get("CAM_OUT_R", p["CAM_OUT"]) - p["CAM_OUT"] if node == "CMB" else 0.0
        # CAM_OUT_F (rods back, Spark 3 Dec): the front nodes further in behind their cameras too, so the CML-B0 / CMR-B6 rod and
        # its socket pass under the board's lower edge (at 17 the line from the node to B0 crossed the board 2 mm inside its edge);
        # their plates stay 3.0 (only the stem runs back to the node: a plate run back would cost about 0.9 g a mm)
        dnf = p.get("CAM_OUT_F", p["CAM_OUT"]) - p["CAM_OUT"] if node != "CMB" else 0.0
        if node in p.get("CAM_AT", {}):      # V2 (row 29): the camera's view apex c given (duet/overseer/v2.py), its node behind it
            pos = np.asarray(p["CAM_AT"][node], float) - a * p["CAM_OUT"]
        out.append(dict(name=nm, node=node, p=pos - a * (dn + dnf), a=a, c=pos + a * p["CAM_OUT"], yaw=yaw, dn=dn, dnf=dnf))
    return out


def in_cam_field(q, cam, margin_deg=2.0):
    d = np.asarray(q, float) - cam["c"]; F = frame_of(cam["a"]); z = float(d @ F[0])
    if z <= 1e-6:
        return False
    return (abs(float(d @ F[1])) / z <= np.tan((CAM_HF / 2 + margin_deg) * DEG)
            and abs(float(d @ F[2])) / z <= np.tan((CAM_VF / 2 + margin_deg) * DEG))


def in_fields(q, p, l2=False):
    """inside the L2's cone, or (v5) inside any camera's frame"""
    if (l2 or not p.get("DOMES_IN_L2")) and in_l2_field(q, p):   # DOMES_IN_L2 (Spark 3 Dec: cage may cross the L2's field, props may not):
        return True                                       # the front domes keep their full size and direction
    return p.get("TOPO") == "v5" and any(in_cam_field(q, c) for c in cams_v5(p))


def core_v5(p):
    C = dict(p["CORE5"]); C["x0"], C["x1"] = C["x"] - C["L"] / 2, C["x"] + C["L"] / 2; C["w"] = C["W"] / 2
    return C


def kf_x(p):
    """the carrier's front hubs KF: KF_DX ahead of the pack's front, or (KF_AT, L2 mount) KF_AT behind the core's rear
    face whatever the pack's x. The KF pair is the pin the core pitches about on the carrier; the far ties (KM, KC) hold it, with
    a moment arm that shrinks as the pin moves away from the core (row 15, KF 45 behind the core after the pack went 34 mm back:
    arms 12 to 16 mm, the L2 mode 93.2 Hz and two lower modes at 24 to 25 % head energy; KF 12 behind: arms about 25 mm).
    KF_PX (V2, row 29): KF_PX from the pack's centre, so the pin rides with the pack just ahead of the front strap's bar while
    KM and KC stay at the core (KM_AT, KC_AT): the arm grows as the pack goes back instead of shrinking"""
    xp = p["XP"] if p["XP"] is not None else -190.0
    if p.get("KF_PX") is not None:
        return xp + p["KF_PX"]
    if p.get("KF_AT") is not None:
        return core_v5(p)["x0"] - p["KF_AT"]
    return xp + p["PACK"]["L"] / 2 + p.get("KF_DX", 6.0)


def km_x(p):
    """the carrier's far ties' hubs KM: KM_DX from the pack's centre, or (KM_AT, V2) KM_AT behind the core's rear face"""
    if p.get("KM_AT") is not None:
        return core_v5(p)["x0"] - p["KM_AT"]
    return (p["XP"] if p["XP"] is not None else -190.0) + p.get("KM_DX", 20.0)


def kc_x(p):
    """the carrier's yaw V hub KC: KC_DX from the pack's centre, or (KC_AT, V2) KC_AT behind the core's rear face"""
    if p.get("KC_AT") is not None:
        return core_v5(p)["x0"] - p["KC_AT"]
    return (p["XP"] if p["XP"] is not None else -190.0) + p.get("KC_DX", 30.0)


def _topo_v5(D, p):
    """v5 (weight pass, 2 Dec): the core at the thrust centre (the free square between the four slipstreams), the pack behind it
    in the wash-free strip along x on its own carrier, an open-bottomed octagonal drum for the cage (roof ring and a fan to one roof
    node, vertical antiprism walls, the rim low under the pack: the one bottom opening is the whole floor), each pod on its arm from
    the core and one brace out to its diagonal rim node, ties to the core along the axes only (wash-free), three cameras on wall-face
    nodes. Nothing under a prop disc inside its slipstream but the four arms and braces and the pods."""
    A = p["A"]
    props = [np.array([sx * A, sy * A, 0.0]) for sx, sy in QUADS]
    C = core_v5(p); x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    oc = octagon(p["FLAT"], p["DIAG"], p.get("FLAT_Y"), p.get("FLAT_R"))
    for k, (x, y) in enumerate(oc):
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    for k, (x, y) in enumerate(mids):
        D.node(f"B{k}", [x - (p.get("B7_IN", 0.0) if k == 7 else 0.0) - (p.get("B_IN", 0.0) if k in (0, 6) else 0.0), y, p["ZB"]],
               "cage")                                   # B_IN (row 28): the front diagonal rim nodes back behind the L2's field
    D.node("RC", [p["RC_X"], 0.0, p["ZT"]], "cage")
    D.node("RB", [-p.get("FLAT_R", p["FLAT"]), 0.0, p["ZT"]], "cage")     # rear roof edge's midpoint: the carrier's up-ties land on it
    if p.get("TF"):     # row 28: the front roof edge's midpoint, so the front face closes in triangles clear of the front props
        D.node("TF", [p["FLAT"], 0.0, p["ZT"] + p.get("TF_DZ", 0.0)], "cage")   # (T0 to B7 straight crosses their band, 1.5 into
        # the 12; TF_DZ: TF down so TF-B0 / TF-B6 clear them too)
    for cm in cams_v5(p):
        D.node(cm["node"], cm["p"], "cage")
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"P{k}", [sx * A, sy * A, p["ZP"]], "pod")
    # core hubs (on the core's stock: pillar tops, top rails, floor rim). V2 (row 29 B): "zt_n" holds the top hubs at an absolute
    # height (the core's top ring went up 9 for the raised stack, its hubs only 1.5: the arms and ties to them keep 12 off the props'
    # band), "zb_rear" lifts the rear floor hubs (CKB, CKD) over the pack's front, which tucks under the floor
    zt_ = C.get("zt_n", z1 - 3.0); zbr_ = z0 + C.get("zb_rear", 2.0)
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"CA{k}", [C["x"] + sx * (C["L"] / 2 - 3.0), sy * (w - 3.0), zt_], "core", body="core")   # arm hubs
    if p.get("RC_TIE", "pyramid") != "pyramid":
        D.node("CTF", [x1 - 3.0, 0.0, zt_], "core", body="core"); D.node("CTR", [x0 + 3.0, 0.0, zt_], "core", body="core")
    D.node("CF", [x1 - 3.0, 0.0, z0 + 2.0], "core", body="core")
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"CS{s}", [C["x"], sy * (w - 3.0), z0 + 2.0], "core", body="core")
        if p.get("HEAD_LOW", "CH") == "CH":                # V2 B: "zch" lifts CH off the flow clip's flange under the floor
            D.node(f"CH{s}", [x1 - 3.0, sy * 16.0, z0 + C.get("zch", 2.0)], "core", body="core")
        D.node(f"CKT{s}", [x0 + 3.0, sy * 16.0, zt_], "core", body="core")
        D.node(f"CKB{s}", [x0 + 3.0, sy * 16.0, zbr_], "core", body="core")
        if p.get("KC_TO") == "CKS":           # the carrier's yaw V lands on a rear post, level with the carrier (no socket dips into the pack)
            D.node(f"CKS{s}", [x0 + 3.0, sy * 16.0, p.get("KS_Z", -43.0)], "core", body="core")
        if p.get("KC_TO") == "CKD" or p.get("BRACE") == "spoke":   # ... or on the rear corner pillar's foot, so CKB keeps one socket
            D.node(f"CKD{s}", [x0 + 3.0, sy * (w - 3.0), zbr_], "core", body="core")   # (KF's tie clears the core)
        if p.get("BRACE") == "spoke":         # dome-first (v6): the front pillar feet take the front pods' chords
            D.node(f"CQF{s}", [x1 - 3.0, sy * (w - 3.0), z0 + 2.0], "core", body="core")
    # pack carrier hubs (its own printed body over the pack)
    PK = p["PACK"]; xp = p["XP"] if p["XP"] is not None else -190.0
    zc0 = PK["ztop"] + (p.get("CARRIER_DZ", 6.0) if p.get("SWAP") in ("latch", "strap") else 6.0)   # the carrier's plate over the pack
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"KF{s}", [kf_x(p), sy * p.get("KF_Y", 16.0), zc0 + p.get("KZ", 3.0)], "core", body="carrier")
        if p.get("KR_SEP"):                   # V2 (row 29): KR off the carrier on its own printed node, held from the carrier's rear lug
            D.node(f"KL{s}", [xp - PK["L"] / 2 - p["KL_DX"], sy * p.get("KR_Y", 16.0), zc0 + p.get("KZ", 3.0)], "core", body="carrier")
            D.node(f"KR{s}", [xp - PK["L"] / 2 - p.get("KR_DX", 6.0), sy * p.get("KR_Y", 16.0), zc0 + p.get("KZ", 3.0) + p.get("KR_DZ", 0.0)], "brace")
        else:
            D.node(f"KR{s}", [xp - PK["L"] / 2 - p.get("KR_DX", 6.0), sy * p.get("KR_Y", 16.0), zc0 + p.get("KZ", 3.0)], "core", body="carrier")
        D.node(f"KM{s}", [km_x(p), sy * 16.0, zc0 + p.get("KZ", 3.0)], "core", body="carrier")
        if p.get("KRB_TO") == "KB":           # KB (L2 mount): a hub out on KR's lug for the tie down to B3 alone, wide enough that
            q_ = D.nodes[f"K{'L' if p.get('KR_SEP') else 'R'}{s}"]["p"]   # the tie passes beside the cartridge (KR itself stays in, its tie up to RB 12 off the band)
            if p.get("KB_SEP"):               # KB_SEP (5 Dec, the carrier's system pass): KB off the carrier, its own printed lug
                D.node(f"KB{s}", [q_[0] + p.get("KB_DX", 0.0), sy * p["KB_Y"], q_[2]], "brace")   # node on carbon into the core
            else:
                D.node(f"KB{s}", [q_[0] + p.get("KB_DX", 0.0), sy * p["KB_Y"], q_[2]], "core", body="carrier")
    if p.get("KC_TO", "CKB") != "none":
        D.node("KC", [kc_x(p), 0.0, zc0 + p.get("KZ", 3.0)], "core", body="carrier")
    # head
    base, a, u, yv = l2_frame(p)
    hc = base - 16.0 * a
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"HU{s}", hc + p.get("HU_U", 30.0) * u + sy * p.get("HU_Y", 30.0) * yv, "head", body="head")   # (32, 24: its two
        # tubes to RC and CF stand 12.8 mm off the front bands; at 30, 30 they stood 10.8 and 11.4)
        D.node(f"HL{s}", hc - p.get("HL_U", 30.0) * u + sy * 30.0 * yv, "head", body="head")   # HL_U 36 (row 23): its 6 x 4 tube
        # to B7 and that tube's socket pass under the L2's bottom back edge (at 30 they ran 1.9 and 4 mm into its envelope)
    if p.get("HEAD_C") is not None:           # HEAD_C (row 28): a head node on the plate's centre line, HEAD_C up the plate (u) from
        D.node("HC", hc + p["HEAD_C"] * u, "head", body="head")   # its centre: the centre rod of Spark's 3-rod head (27 Oct)
    for n_, q_ in p.get("NODE_AT", {}).items():   # V2 (row 29): ring nodes placed by the nose search (duet/overseer/v2.py)
        D.nodes[n_]["p"] = np.asarray(q_, float)
    for n_, q_ in p.get("NOSE", {}).items():      # V2: the nose's apex node ahead of the L2
        D.node(n_, q_, "cage")
    T = lambda k: f"T{k % 8}"
    B = lambda k: f"B{k % 8}"
    cs = p.get("CAGE_SEC", "rod3d")
    # roof: ring (the front flat is the head plate's top edge HU+ HU-) and a fan to RC
    for k in range(7):
        if k == 3:
            D.member("T3", "RB", cs, "cage"); D.member("RB", "T4", cs, "cage")
        else:
            D.member(T(k), T(k + 1), cs, "cage")
    for k in range(8):
        D.member("RC", T(k), cs, "cage")
    D.member("RC", "RB", cs, "cage")
    if p.get("FRONT_EDGE"):                   # the front flat's own roof edge (the nose run forward, Spark 3 Dec)
        D.member("T7", "T0", p.get("FRONT_EDGE_SEC", cs), "cage")
    # walls (vertical antiprism faces) and the rim
    for k in range(8):
        D.member(T(k), B(k), cs, "cage"); D.member(B(k), T(k + 1), cs, "cage"); D.member(B(k), B(k + 1), cs, "cage")
    # camera mount nodes: three rods each to their face's corners
    for nd, face in (("CML", p.get("CAM_RODS_L", ("T0", "T1", "B0"))), ("CMR", p.get("CAM_RODS_R", ("T7", "T6", "B6"))),
                     ("CMB", ("T3", "T4", "B3"))):     # CAM_RODS (Spark 3 Dec): a sunk side camera's node, held clear of the bands
        for q in face:
            D.member(nd, q, cs, "cage")
    if "RB" in D.nodes:                       # the rear face's roof edge runs T3-RB-T4: CMB-RB closes the shell there (T6: 1 % gap)
        D.member("CMB", "RB", cs, "cage")
    # pods: arm in to the core and two braces out to the two axis rim nodes beside it (a tripod: the arm and one brace alone were
    # nearly in line, the pod a hinge at 53 Hz)
    axis_b = {0: (7, 1), 1: (1, 3), 2: (3, 5), 3: (5, 7)}
    for k in range(4):
        D.member(f"P{k}", f"CA{k}", p.get("ARM_SEC", "tube64"), "arm")
        if p.get("BRACE") == "spoke":         # dome-first (v6): one spoke straight out under the hub to the diagonal rim dome
            # (radial, so it crosses the disc on one radius) and a chord in under the arm to the core's pillar foot (in the arm's
            # shadow): the rim dome's hit runs dome, spoke, pod, chord, core on one near-straight line
            D.member(f"P{k}", B(2 * k), p.get("BRACE_SEC", "rod3d"), "arm")
            D.member(f"P{k}", {0: "CQF+", 1: "CKD+", 2: "CKD-", 3: "CQF-"}[k], p.get("CHORD_SEC", "tube64t"), "arm")
            continue
        for j in axis_b[k]:
            D.member(f"P{k}", B(j), p.get("BRACE_SEC", "rod3d"), "arm")
    # ties along the axes (wash-free): roof node to the core (a V), the side rim nodes and the front rim node to the core floor
    # (6 x 4 tubes in 12 mm sockets wherever a member lands on the core or the carrier: the core and the carrier stay in the bed)
    ts = p.get("TIE_SEC", "tube64t")
    if p.get("RC_TIE", "pyramid") == "pyramid":       # the roof node on a pyramid to the core's four top corners: fixed in x, y
        for k in range(4):                           # and z (the V to CTF / CTR left it free sideways: the head's 52 Hz)
            D.member("RC", f"CA{k}", ts, "tie")
    else:
        D.member("RC", "CTF", ts, "tie"); D.member("RC", "CTR", ts, "tie")
    D.member("B1", "CS+", ts, "tie"); D.member("B5", "CS-", ts, "tie"); D.member("B7", "CF", ts, "tie")
    for a_, b_, sec_ in p.get("EXTRA_TIES", ()):  # Spark 3 Dec: the nose run forward round the L2 and the pack 20 mm back softened
        D.member(a_, b_, sec_, "tie")               # the core's pitch on the carrier (L2 mode 70 Hz); a tie up to the roof node holds it
    ks = p.get("CARRIER_SEC", "tube64t")
    kc = p.get("KC_TO", "CKB")                 # a V in plan: the carrier cannot yaw on the core (to CKT: its sockets rise, clear of the pack)
    if kc == "none":                           # no KC (its sockets reached down into the pack's top)
        pass
    else:
        D.member("KC", f"{kc}+", ks, "tie"); D.member("KC", f"{kc}-", ks, "tie")
    # the pack carrier: two triangles to the core's rear face, a V down to the rear rim node and up to the rear roof corners
    for s in ("+", "-"):
        # the carrier's ties to the core: a triangle in each side's vertical plane plus a
        D.member(f"KF{s}", f"CKT{s}", ks, "tie"); D.member(f"KF{s}", f"CKB{s}", ks, "tie")   # back diagonal, so the carrier
        km_to = dict(CKT=f"CKT{s}", CA=("CA1" if s == "+" else "CA2"))[p.get("KM_TO", "CKT")]   # cannot pitch on the core (52 Hz);
        D.member(f"KM{s}", km_to, ks, "tie")     # KM_TO "CA": to the rear arm hub, so CKT's two sockets no longer crowd (fit core / carrier)
        if p.get("KRB_TO") == "KB":           # (L2 mount) the rear hit's path into the pack: B3 to its own hub KB out on the lug
            D.member(f"KB{s}", "B3", p.get("KRB_SEC", p.get("KR_SEC", "rod3d")), "tie")
        else:                                 # to B2 / B4 (row 16's first try) left B3 on CMB-B3 alone: the rear hit 0.71 m/s
            krb = dict(B3="B3", side=("B2" if s == "+" else "B4"))[p.get("KRB_TO", "B3")]   # KRB_TO "side": down to
            D.member(f"KR{s}", krb, p.get("KRB_SEC", p.get("KR_SEC", "rod3d")), "tie")   # the rear diagonal rim node on its own
        D.member(f"KR{s}", "RB", p.get("KR_SEC", "rod3d"), "tie")                     # side: from KR ahead of x -220 a tie to B3
        #                                                                               runs through the cartridge's rear wall
        D.member("CMB", f"KR{s}", p.get("CMB_SEC", "tube64"), "tie")   # the rear camera's mount braced in x (73.7 Hz on its face alone)
        if p.get("KR_SEP"):
            D.member(f"KL{s}", f"KR{s}", p.get("KR_SEC", "rod3d"), "tie")
    # head truss
    bs = p.get("BOOM_SEC", "rod3d")
    hb = p.get("HEAD_SEC", "tube64t")         # the head's three ties to the core (its stiffness: the L2 mode)
    for s, sy in (("+", 1), ("-", -1)):
        D.member(f"HU{s}", "RC", hb, "boom")
        if p.get("HEAD_NOSE", True):          # the head's booms to the cage's nose (T0 / T7, B7)
            D.member(f"HU{s}", T(0) if sy > 0 else T(7), bs, "boom")
            D.member(f"H{p.get('HEAD_B7', 'U')}{s}", B(7), bs, "boom")   # HEAD_B7 "L" (Spark 3 Dec): with the nose rim node ahead of the
        # L2's lower edge the HU-B7 booms ran through the L2; from the head's lower nodes they pass under it
        D.member(f"HU{s}", "CF", hb, "boom")    # the X in the head's vertical plane (HU to the core's floor, HL to its floor front):
        # with the HU-RC and HL-CH pairs alone the head slid up and down (13 Hz); HL to the core's top front corner, HU to its floor:
        # a true X in each side's vertical plane (HL to CH, both ends low, gave 79 Hz)
        D.member(f"HL{s}", (f"CA{0 if sy > 0 else 3}" if p.get("HEAD_LOW", "CH") == "CA" else f"CH{s}"), hb, "boom")
        if p.get("HEAD_RIM", False):
            D.member(f"HL{s}", B(0) if sy > 0 else B(6), bs, "boom")
        if p.get("HEAD_LO_NOSE", False):      # Spark 3 Dec: with the B7 booms off the head's lower nodes, HL-T0 / T7 closes the
            D.member(f"HL{s}", T(0) if sy > 0 else T(7), bs, "boom")   # quad T0, HU, HL, B7 beside the L2 (shell closed)
    return props


def dome_of(n, p):
    return p["DOME_K"] if n.startswith("K") else p["DOME_T"] if n.startswith("T") else p["DOME_B"]


def _perp(v):
    v = np.asarray(v, float); e1 = np.cross(v, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([1.0, 0.0, 0.0])
    e1 = e1 / np.linalg.norm(e1); return e1, np.cross(v, e1)


def cap_points(c, v, R, theta_deg, n_ring=16, n_lat=5):
    """points on a spherical cap (centre c, axis v, radius R, half angle theta)"""
    v = np.asarray(v, float); e1, e2 = _perp(v); out = [c + v * R]
    for th in np.linspace(theta_deg / n_lat, theta_deg, n_lat) * DEG:
        for ph in np.linspace(0, 2 * np.pi, n_ring, endpoint=False):
            out.append(c + R * (np.cos(th) * v + np.sin(th) * (np.cos(ph) * e1 + np.sin(ph) * e2)))
    return out


def dome_c(D, n, q):
    """the centre of a dome's sphere: the node centre, or behind it along the axis by the dome's sink (DOME_SINK)"""
    return np.asarray(D.nodes[n]["p"], float) - q.get("sink", 0.0) * np.asarray(q["v"], float)


def cut_law(curve, d):
    """a crush law cut at d mm (a rigid rim there): the points before d, then the force at d as the stop"""
    cv = [list(x) for x in curve if x[0] < d - 1e-6]
    xs, fs = [x[0] for x in curve], [x[1] for x in curve]
    return cv + [[round(float(d), 3), round(float(np.interp(d, xs, fs)), 2)]]


def dome_points(q, step=1.0, dphi=5.0):
    """points over a filled dome's whole surface (sphere, chamfer, foot ring, pocket cone), its own frame (axis +z)"""
    p, _ = DD.DG.profile(q["R"], q["theta"], q["rs"])
    pts2 = []
    for a, b in zip(p[:-1], p[1:]):
        k = max(2, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)
        pts2 += [a * (1 - t) + b * t for t in np.linspace(0.0, 1.0, k)]
    pts2 = np.array(pts2); ph = np.radians(np.arange(0.0, 360.0, dphi))
    return np.array([(x * np.cos(f), x * np.sin(f), z) for x, z in pts2 for f in ph])


def cup_local(q, gap=0.4, wall=3.0):
    """the node's cup round a sunk dome, the dome's frame: a ring wall `gap` off the dome's chamfer (45 deg) or sphere, `wall`
    thick across, from the seat ring's underside up to where the dome's foot sat unsunk (its rim)"""
    R, th, rs = q["R"], q["theta"] * DEG, q["rs"]
    zb = rs * np.cos(th); xf = rs * np.sin(th) + DD.FOOT; zr = zb - 2.2; zt = zb + q["sink"]
    p, info = DD.DG.profile(R, q["theta"], rs)
    def r_out(z):
        if z <= zb:
            return xf
        zc = float(p[-4][1])                                   # where the 45 deg chamfer meets the sphere
        return xf + (z - zb) if z <= zc else float(np.sqrt(max(R * R - z * z, 0.0)))
    zs = np.linspace(zb, zt, max(3, int(np.ceil(q["sink"] / 1.0)) + 1))
    inner = [(xf + gap, zr)] + [(r_out(z) + gap, z) for z in zs]
    outer = [(r_out(z) + gap + wall, z) for z in zs[::-1]] + [(xf + gap + wall, zr)]
    return _revolve(inner + outer, 72)


def _revolve(prof, seg=64, deg=360.0):
    """a closed (rho, z) profile revolved about z (exact profile: no facet slivers); counter-clockwise either way"""
    pr = np.asarray(prof, float)
    area = 0.5 * np.sum(pr[:, 0] * np.roll(pr[:, 1], -1) - np.roll(pr[:, 0], -1) * pr[:, 1])
    if area < 0:
        pr = pr[::-1]
    return G.mf.Manifold.revolve(G.mf.CrossSection([pr.tolist()]), seg, deg)


def dome_frame(v):
    """local -> world rotation for a dome on axis v: columns e1, e2, v (e1 from v x z), so a left-right mirror pair maps
    phase phi to pi - phi: the six windows (0, 60, ..) and the seat's three windows (90, 210, 330) stay mirror pairs"""
    v = np.asarray(v, float); v = v / np.linalg.norm(v); e1, e2 = _perp(v)
    return np.column_stack([e1, e2, v])


def _rotz(m, deg):
    return m.rotate([0.0, 0.0, float(deg)])


def dome_local(q, win=0.4):
    """TPU 95A crush dome in its own frame (axis +z, centre at the origin): a spherical shell sector R - wall .. R, half angle
    theta, revolved from its exact profile, six round windows mid-cap kept >= 5 mm off the rim and >= 5 mm webs apart"""
    R, w, th = q["R"], q["wall"], q["theta"] * DEG
    ri = R - w
    t = np.linspace(0.0, th, 33)
    prof = [(R * np.sin(x), R * np.cos(x)) for x in t] + [(ri * np.sin(x), ri * np.cos(x)) for x in t[::-1]]
    shell = _revolve(prof)
    tw = th / 2 + 3.0 * DEG                                        # window centres
    rho = min(np.sqrt(win * (1 - np.cos(th)) / 3.0),               # the share of the cap
              th - tw - 5.0 / R,                                    # rim band >= 5 mm
              tw - 4.0 / R,                                         # crown >= 4 mm round the apex
              (2 * np.pi * R * np.sin(tw) / 6 - 5.0) / (2 * R))     # webs >= 5 mm
    if rho * R < 3.0:
        return shell
    cuts = []
    for k in range(6):
        ph = k * np.pi / 3
        d = np.array([np.sin(tw) * np.cos(ph), np.sin(tw) * np.sin(ph), np.cos(tw)])
        cuts.append(G.cyl(d * (ri - 3.0), d * (R + 3.0), rho * R, seg=32))
    return G.diff(shell, cuts)


def seat_local(q, t=3.0):
    """the node's PCTG seat for its dome, own frame: a conical flange along the dome's rim cone from r 4 (inside the hub) to
    R + 1, t thick outside the cone (the dome's rim face lands and is glued on it), three windows between three spokes"""
    R, th = q["R"], q["theta"] * DEG
    s, c = np.sin(th), np.cos(th); n = np.array([c, -s]); g = np.array([s, c])
    r0, r1 = 4.0, R + 1.0
    ring = _revolve([g * r0, g * r1, g * r1 + n * t, g * r0 + n * t])
    a0, a1 = 7.5, R - 3.0                                          # ring band R - 3 .. R + 1 under the dome's rim
    if a1 - a0 < 6.0:
        return ring
    wp = [g * a0 - n * 1.0, g * a1 - n * 1.0, g * a1 + n * (t + 1.0), g * a0 + n * (t + 1.0)]
    cuts = [_rotz(_revolve(wp, 24, 90.0), ph - 45.0) for ph in (90.0, 210.0, 330.0)]    # 90 deg windows, 30 deg spokes
    return G.diff(ring, cuts)


def dome_clear_theta(D, n, v, q, air=0.5, step=1.0):
    """the dome's half-angle: q["theta"] at most, stepped down until its underside (foot ring, chamfer, pocket rim) sits
    `air` mm or more off every socket collar (bore / 2 + wall, out to the socket's bottom + depth) and the rod beyond it"""
    c = np.asarray(D.nodes[n]["p"], float); Rm = dome_frame(v)
    stops = D.socket_stops(n, gap=KNOB["gap"])
    segs = []
    for k, w, sec in D.dirs_at(n, printed=False):
        L = stops[k] + sec["depth"]
        segs.append((w, 0.0, L, sec["bore"] / 2 + sec["wall"]))
        segs.append((w, L, q["R"] + 15.0, sec.get("d_out", sec["bore"]) / 2))
    for th in np.arange(q["theta"], 19.9, -step):
        P = DD.profile_points(q["R"], float(th), q["rs"]) @ Rm.T
        ok = True
        for w, a, b, r in segs:
            t = np.clip(P @ w, a, b)
            if float(np.min(np.linalg.norm(P - t[:, None] * w[None, :], axis=1))) - r < air:
                ok = False; break
        if ok:
            return float(th)
    return None


def placed(local, c, v):
    """(world solid, 4x4 pose) of a local dome-frame solid at node c on axis v"""
    Rm = dome_frame(v); T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = c
    return local.transform(G._affine(Rm, np.asarray(c, float))), T


def socket_webs(D, n, max_deg=30.0):
    """a solid web inside every cluster of three sockets whose axes lie within max_deg of each other (three collars that
    close round a channel leave a sealed pocket at the hub otherwise); the bores are cut after it"""
    c = D.nodes[n]["p"]; ds = D.dirs_at(n, printed=False); out = []   # sockets only (a merged pair's printed bar has none)
    W = [w for _, w, _ in ds]
    stops = D.socket_stops(n, gap=KNOB["gap"])
    L = [stops[k] + sec["depth"] for k, _, sec in ds]
    import itertools
    for i, j, k in itertools.combinations(range(len(W)), 3):
        if all(np.degrees(np.arccos(np.clip(W[a] @ W[b], -1, 1))) < max_deg for a, b in ((i, j), (i, k), (j, k))):
            out.append(G.hull([G.cyl(c, c + W[m] * (L[m] - 4.0), 2.0, seg=12) for m in (i, j, k)]))
    return out


def tube_ring(c, v, r, n=12):
    """points on a ring of radius r round axis v at c"""
    v = np.asarray(v, float); e1 = np.cross(v, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([1.0, 0.0, 0.0])
    e1 = e1 / np.linalg.norm(e1); e2 = np.cross(v, e1)
    return [c + r * (np.cos(t) * e1 + np.sin(t) * e2) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)] + [c]


# ---- BUMPER (the bumper study's pick OS1, 3 Dec; duet/bumpers/STUDY.md "Swap-in, Overseer"): the research dome R 20 on an rs 7
# PCTG cone boss, sunk 2.84 mm into its node, held by a centre M2 button head (washer 8 x 0.6) into a brass heat-set insert 3.0
# long in the boss, slotted over every socket collar it meets; geometry, law and mass from duet/lib/bumper.py
def bumper_node(D, n, v, p=None):
    """the node as duet/lib/bumper.py reads it (bumper frame: axis v, node centre at the origin): hub, collars, sockets. The
    shared socket stops (the dome's slots clear the collars, so no socket moves); a horizontal socket's collar (within 45 deg
    of the bed in the node's print pose, its PRINT_DOWN or -v; the gluing rule's teardrop) is redrawn grow + ecc (0.7) fatter
    on its up side, so the dome's slot is cut round that (E)"""
    stops = Design.socket_stops(D, n, gap=KNOB["gap"])
    collars, socks, bars = [], [], []
    vv = np.asarray(v, float) / np.linalg.norm(v)
    up_ = vv if not p or f"node {n}" not in p.get("PRINT_DOWN", {}) else -np.asarray(p["PRINT_DOWN"][f"node {n}"], float)
    up_ = up_ / np.linalg.norm(up_)
    for k, w, sec in D.dirs_at(n, printed=True):
        if sec.get("printed"):                              # a printed bar (MERGE): its half diagonal, out past the dome
            m_ = D.members[k]; L_ = float(np.linalg.norm(D.nodes[m_["a"]]["p"] - D.nodes[m_["b"]]["p"]))
            collars.append((w, 0.5 * float(np.hypot(sec["w"], sec["h"])), L_)); bars.append(collars[-1])
            continue
        horiz = abs(float(w @ up_)) < SOCKET_FX["horiz_cos"]
        collars.append((w, sec["bore"] / 2 + sec["wall"] + (SOCKET_FX["ecc"] + SOCKET_FX["grow"] if horiz else 0.0),
                        stops[k] + sec["depth"]))
        socks.append((w, sec["bore"], sec["wall"], sec["depth"], stops[k]))
    hub = max(b / 2 + wl for _, b, wl, _, _ in socks) + KNOB["hub_extra"]
    nd = BU.local_node(D.nodes[n]["p"], vv, collars, hub)
    nd.update(name=n, sockets=[(nd["Rm"].T @ w, b, wl, dp, st) for w, b, wl, dp, st in socks],
              bars=[(nd["Rm"].T @ w, r, L) for w, r, L in bars])
    return nd


def bumper_spec(q):
    return BU.dome(q["R"], q["theta"], q["rs"], q["infill"], sink=q["sink"], screw=q["screw"])


def bumper_affine(nd):
    return G._affine(nd["Rm"], np.asarray(nd["p"], float))


class OverseerDesign(Design):
    """the shared Design, plus crusher tips as contact nodes (frame_json)"""

    def socket_stops(self, n, min_stop=3.0, gap=3.0):
        """the shared stops, and at a node whose dome is sunk (DOME_SINK) every socket whose collar would reach into the dome
        moved out past it (0.8 mm air): its rod ends there, shorter by as much"""
        st = super().socket_stops(n, min_stop, gap)
        so = self.extra.get("stop_out", {}).get(n)          # V2 faces: sockets moved out for the inserts' pilots (v2.face_of)
        if so:
            for k, s_ in so.items():
                if k in st:
                    st[k] = max(st[k], s_)
        q = self.extra.get("tips", {}).get(n)
        if not q or not q.get("sink") or q.get("bumper") or q.get("face"):
            return st
        Rm = dome_frame(q["v"]); P = dome_points(q) @ Rm.T - q["sink"] * np.asarray(q["v"], float)   # node-centred
        for k, u, sec in self.dirs_at(n, printed=False):
            r = sec["bore"] / 2 + sec["wall"] + 0.8
            a = P @ u; d = np.linalg.norm(P - a[:, None] * u[None, :], axis=1)
            hit = (d < r) & (a > 0)
            if hit.any():
                st[k] = max(st[k], float(a[hit].max()) + 0.8)
        return st

    def frame_json(self, extra):
        out = super().frame_json(extra)
        names = list(self.nodes)
        tips = self.extra.get("tips", {})
        out["contact_nodes"] = [i for i, n in enumerate(names)
                                if self.nodes[n]["kind"] == "tip" or (self.nodes[n]["kind"] == "cage" and n not in tips)]
        # each dome's crown (the harness finds a crash's touching face on these points; loads still go in at the nodes)
        reach = []
        for i in out["contact_nodes"]:
            n = names[i]
            q = tips.get(n[1:]) if self.nodes[n]["kind"] == "tip" else None
            reach.append((np.asarray(q["v"]) * (q["R"] - q.get("sink", 0.0) - 0.2)).round(3).tolist() if q else [0.0, 0.0, 0.0])
        out["contact_reach"] = reach
        from duet.overseer import v2 as V2_
        if V2_.JOINTS:                           # the joint study's pick (duet/joints/STUDY.md), off by default
            from duet.joints import frames as JF_
            out = JF_.apply_pick("overseer", out, V2_.JOINTS)
        return out


def _topo_r4(D, p):
    """r4b: roof diamond, antiprism walls, floor down to four feet, core behind the thrust centre over the pack"""
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A, sy * A, 0.0]) for sx, sy in QUADS]
    C = core_box(p)

    # ---- cage: roof ring T (octagon vertices), rim B (edge midpoints: B0 diag ++, B1 axis +y, ..., B7 axis +x), roof diamond R
    oc = octagon(p["FLAT"], p["DIAG"], p.get("FLAT_Y"), p.get("FLAT_R"))
    for k, (x, y) in enumerate(oc):
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    for k, (x, y) in enumerate(mids):
        D.node(f"B{k}", [x - (p.get("B7_IN", 0.0) if k == 7 else 0.0), y, p["ZB"]], "cage")
    rd = p["RD"]
    for k, (x, y) in ((0, (rd, 0)), (2, (-p.get("RD_R", rd), 0))):       # roof spine nodes on the mirror plane
        D.node(f"R{k}", [x, y, p["ZT"]], "cage")
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"K{k}", [sx * A, sy * A, p["ZK"]], "cage")            # feet, under the motors
        D.node(f"P{k}", [sx * A, sy * A, p["ZP"]], "pod")             # pods

    # ---- core attachment points (slaved to the core body)
    x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    zu, zl = z1 - 4.0, z0 + 4.0
    fi = 15.0                                                            # front nodes inset so their collars stay in the print
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"CFU{s}", [x1 - fi, sy * w, zu], "core", body="core")   # front upper: pod arm
        D.node(f"CRU{s}", [x0, sy * w, zu], "core", body="core")        # rear upper: pod arm
        D.node(f"CSL{s}", [x1 - 45.0, sy * w, zl], "core", body="core")  # side floor tie
        D.node(f"CHL{s}", [x1 - 20.0, sy * 25.0, zl], "core", body="core")  # head boom
        D.node(f"CKF{s}", [x1 - 3.0, sy * 20.0, z1 - p["CKF_D"]], "core", body="core")  # front foot tie, top corner (steep)
        D.node(f"CKR{s}", [x0 + p["CKR"][0], sy * p["CKR"][1], z1 - p["CKR"][2]], "core", body="core")  # rear foot tie (steep)
    D.node("CTF", [x1 + p.get("CTF_DX", -10.0), 0.0, z1 - p["CTF_D"]], "core", body="core")   # front roof tie (7 mm under the top: both its
    # tubes 33 mm or longer, so carbon earns its length)
    D.node("CTR", [max(p["CTR"][0], x0 + 12.0), 0.0, z1 - p["CTR"][1]], "core", body="core")   # rear roof tie (in the rear free cross,
    # x > -113), 9 mm down in the core so its tube is 33 mm or longer (carbon where its length earns it), clear over the Pi
    if p.get("FLOOR_TIES", True):
        # the floor ties' hubs stay off the pack's top: the front one on a nose ahead of the pack, the rear pair on the core's
        # rear corners outside the pack's width (on the floor over the pack their sockets cut 3 to 7 mm into its top edges)
        D.node("CBF", [x1 + p["CBF_DX"], 0.0, zl], "core", body="core")                  # front floor tie (nose)
        for s, sy in (("+", 1), ("-", -1)):
            D.node(f"CBR{s}", [x0, sy * (w + 1.0), z0 + 8.0], "core", body="core")       # rear floor ties (a V to B3)
    # keel mid node: splits the 365 mm front floor tie (B7 to the core) and takes a post up to the roof diamond R0 and a V back
    # to the head's lower nodes, so the keel is held at its middle both ways (a bare-B7 corner hit buckled the whole keel)
    zbm = p["ZB"] + (zl - p["ZB"]) * (p["FLAT"] / 2 - 100.0) / (p["FLAT"] / 2 - (x1 - 20.0))
    D.node("BM", [100.0, 0.0, zbm], "brace")

    # ---- head (L2 mount): four socket nodes behind the mount plate, slaved to the head body
    base, a, u, yv = l2_frame(p)
    hc = base - 16.0 * a
    for s, sy in (("+", 1), ("-", -1)):
        D.node(f"HU{s}", hc + 30.0 * u + sy * 30.0 * yv, "head", body="head")
        D.node(f"HL{s}", hc - 30.0 * u + sy * 30.0 * yv, "head", body="head")

    # ---- members
    T = lambda k: f"T{k % 8}"
    B = lambda k: f"B{k % 8}"
    # roof: the ring and a spine R0-R2 on the mirror plane, fanned symmetrically (left half, then its mirror). The front flat
    # T0-T7 is the L2 plate's top edge (HU+ to HU-, rigid): the head's booms close that cell.
    for e in (("R0", "R2"), ("T1", "T2"), ("T2", "T3"), ("T3", "T4"), ("T4", "T5"), ("T5", "T6")):
        D.member(*e, "tube64", "cage")
    for a_, b_ in (("T0", "T1"), ("R0", "T0"), ("R0", "T1"), ("T1", "R2"), ("R2", "T2"), ("R2", "T3")):
        D.member(a_, b_, "tube64", "cage")
        m_ = {"T0": "T7", "T1": "T6", "T2": "T5", "T3": "T4"}
        if (a_, b_) != ("T0", "T1"):
            D.member(m_.get(a_, a_), m_.get(b_, b_), "tube64", "cage")
        else:
            D.member("T7", "T6", "tube64", "cage")
    # side band (antiprism) and rim
    for k in range(8):
        D.member(T(k), B(k), "tube64", "cage")
        D.member(B(k), T(k + 1), "tube64", "cage")
        D.member(B(k), B(k + 1), "tube64", "cage")
    # floor: each foot to its diagonal rim node and the two axis rim nodes beside it
    diag = {0: 0, 1: 2, 2: 4, 3: 6}                       # foot k -> diagonal rim node
    axes = {0: (7, 1), 1: (1, 3), 2: (3, 5), 3: (5, 7)}  # foot k -> (x-side axis node, y-side axis node)
    for k in range(4):
        D.member(f"K{k}", B(diag[k]), "tube64", "cage")
        for b in axes[k]:
            D.member(f"K{k}", B(b), "tube64", "cage")
    # pods: arm in to the core, braces out to the rim's axis nodes, leg down to the foot
    for k, (sx, sy) in enumerate(QUADS):
        s = "+" if sy > 0 else "-"
        cu = f"CFU{s}" if sx > 0 else f"CRU{s}"
        D.member(f"P{k}", cu, "tube64", "arm")
        D.member(f"P{k}", B(1 if sy > 0 else 5), p["SEC"]["brace"], "arm")   # one brace out to its side's rim node (B1 / B5:
        # left-right mirror pairs; a brace to B7 / B3 added little: the arm already runs fore-aft, those nodes carry the most sockets)
        D.member(f"P{k}", f"K{k}", "tube64" if sx > 0 else "tube64m", "arm")
        D.member(f"K{k}", f"CKF{s}" if sx > 0 else f"CKR{s}", "tube64", "tie")   # foot tie to the core's top: the arm's
        # triangle (pod, foot, core) is closed and steep, and the cage's pitch is held at +-139.5; under the arm (its shadow)
    # roof ties (through the free cross) and floor ties (along the axes, wash-free under the props)
    st = p["SEC"]["tie"]
    D.member("R2", "CTR", "tube64t", "tie")
    D.member("R2", "CTF", "tube64s", "tie")                                    # the roof's V into the core (pitch); as a 3 mm rod it
    # halves the ties' socket side load but drops the L2 head mode under 44.5 Hz (T5), so it stays a tube
    D.member(B(7), "BM", st, "tie"); D.member("BM", "R0", st, "tie")
    # the keel's diagonal: R0 down to the nose hub CBF closes the keel quad (CBF, BM, R0 and the core) into two triangles. The
    # old R0-CTF tie ran 16 deg off the spine R0-R2, so the roof's front and the head hung on a near-mechanism: the L2's first
    # mode (T5) was the whole cage pitching on the core at 45.8 Hz; R0-CBF alone makes it 61.5, and the ties' socket loads drop
    keel = "CBF" if p.get("FLOOR_TIES", True) and p.get("KEEL_DIAG", True) else "CTF"
    D.member("R0", keel, p.get("KEEL_SEC", st), "tie")
    if p.get("FLOOR_TIES", True):
        D.member("BM", "CBF", "tube64t", "tie")
        # the front feet to the core's rear floor hubs (K0-CBR+, K3-CBR-): the first ties off the cage's pitch pivot (every other tie
        # points at the core). With the keel diagonal they lift the L2 mode from 45.8 to 78.5 Hz for 28 g and two carbon cuts
        # (0.72 m); they run under the core's sides, above the pack's drop (|y| 35 or more)
        if p.get("FOOT_TIE"):
            fs = p.get("FOOT_SEC", "tube64")
            D.member("K0", f"{p['FOOT_TIE']}+", fs, "tie"); D.member("K3", f"{p['FOOT_TIE']}-", fs, "tie")
        D.member(B(3), "CBR+", "tube64t", "tie"); D.member(B(3), "CBR-", "tube64t", "tie")
    D.member(B(1), "CSL+", st, "tie"); D.member(B(5), "CSL-", st, "tie")
    # head truss: 4 tubes back to the core's front corners, 4 to the cage's front nodes
    for s, sy in (("+", 1), ("-", -1)):
        D.member(f"HU{s}", "R0", "tube64", "boom")
        D.member(f"HL{s}", f"CHL{s}", "tube64", "boom")
        D.member(f"HU{s}", T(0) if sy > 0 else T(7), "tube64", "boom")
        D.member(f"HL{s}", B(0) if sy > 0 else B(6), "tube64", "boom")
        D.member(f"HU{s}", B(7), "tube64", "boom")                # the head's vertical leg: down to the front rim node
        D.member(f"HL{s}", "BM", "tube64", "boom")                # the keel's side hold (a V from the head)

    return props


def build(p=P, outdir=HERE):
    set_sections(p)
    D = OverseerDesign("overseer_duet", "overseer", outdir)
    D.dedupe = True                                       # a mirror pair of printed parts is one file
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = (_topo_v5 if p.get("TOPO") == "v5" else _topo_r4)(D, p)
    # ADD / DROP (row 28, the rebuild from the loads, Spark 4 Dec): members added to the topology (a, b, section, role) and members
    # taken out of it by name (either order), as duet/overseer/ground.py's member removal on the real load cases left them
    for a_, b_, sec_, role_ in p.get("ADD", ()):
        D.member(a_, b_, sec_, role_)
    drop_ = set(p.get("DROP", ()))
    if drop_:
        D.members = [m for m in D.members if m["name"] not in drop_ and f"{m['b']}-{m['a']}" not in drop_]
        used_ = {n for m in D.members for n in (m["a"], m["b"])}
        for n in [n for n, v in D.nodes.items() if v["body"] is None and n not in used_]:
            del D.nodes[n]                                   # a node with no member left goes with them

    # ---- sections by role, then by member (weight pass: 3 mm rods wherever the frame model passes them, Spark's rule)
    rs_, ms_ = p.get("ROLESEC", {}), p.get("MSEC", {})
    for m in D.members:
        if m["name"] in ms_ or "{}-{}".format(m["b"], m["a"]) in ms_:
            m["section"] = ms_.get(m["name"], ms_.get("{}-{}".format(m["b"], m["a"])))
        elif m["role"] in rs_:
            m["section"] = rs_[m["role"]]
    if p.get("LAND"):                         # V2: the landing path's sockets 1.5 x deep, walls 3.0 (duet/overseer/v2.py landing_member)
        from duet.overseer import v2 as V2
        for m in D.members:
            if V2.landing_member(D, m) and not SECTIONS[m["section"]].get("printed") and not m["section"].endswith("L"):
                m["section"] = m["section"] + "L"
    # SOCK_AT (V2, 5 Dec, the nose split's S0): {"node:other": section}, that node's socket of the member to other in that section
    # (the same rod, a deeper socket at that end only; the other end keeps the member's)
    # "node:*" (5 Dec, the nodes that fail handling at a long rod's middle): every 3 mm socket of that node, only where the new one is
    # deeper and of the same bore (printed bars and tubes keep theirs)
    for key_, sec_ in p.get("SOCK_AT", {}).items():
        n_, o_ = key_.split(":")
        for m in D.members:
            if n_ not in (m["a"], m["b"]):
                continue
            if o_ == "*":
                cur_, new_ = SECTIONS[(m.get("sec_at") or {}).get(n_, m["section"])], SECTIONS[sec_]
                if cur_.get("printed") or abs(cur_["bore"] - new_["bore"]) > 1e-6 or new_["depth"] <= cur_["depth"]:
                    continue
            elif o_ not in (m["a"], m["b"]):
                continue
            m.setdefault("sec_at", {})[n_] = sec_

    # ---- crusher tips: one on every hull node of the cage, along its outward normal
    cage = [n for n, v in D.nodes.items() if v["kind"] == "cage"]
    X = np.array([D.nodes[n]["p"] for n in cage])
    hull = ConvexHull(X)
    nrm = {i: [] for i in hull.vertices}
    for eq, s in zip(hull.equations, hull.simplices):       # each distinct face plane once (coplanar facets are one face)
        for i in s:
            if i in nrm and not any(np.allclose(eq[:3], q, atol=1e-3) for q in nrm[i]):
                nrm[i].append(eq[:3])
    nrm = {i: np.sum(v, axis=0) for i, v in nrm.items()}
    D.extra["tips"] = {}
    items_ = [(cage[i], v) for i, v in nrm.items()] + [(n_, np.asarray(v_, float)) for n_, v_ in p.get("FACE_EXTRA", {}).items()]
    for n, v in (items_ if p.get("DOMES", True) else ()):    # FACE_EXTRA (V2): a node in a hull face (not a vertex) that still
        if n.startswith("CM"):                               # gets a foot (B7, 3 behind the B0-B6 line in the bottom face)
            continue                                         # a camera mount: the camera itself sits out there, guarded from behind
        if n in p.get("NO_DOME", ()):                        # NO_DOME (top bumper, Spark 3 Dec): a bare node, no dome or seat
            continue
        q = dict(dome_of(n, p))
        if n.startswith("K"):
            v = np.array([0.0, 0.0, -1.0])
        elif n.startswith("T") and p.get("DOME_ORIENT", "current") == "current":   # roof ring: 45 deg up and out (a ceiling or a wall)
            c_ = D.nodes[n]["p"]; v = np.array([c_[0], c_[1], 0.0]); v = v / np.linalg.norm(v) + np.array([0, 0, 1.0])
        elif n.startswith("T") and p.get("DOME_ORIENT") == "snap":   # DOME_ORIENT (domes study, Spark 3 Dec): "normal" keeps the
            h_ = np.array([v[0], v[1], 0.0]); h_ = h_ / np.linalg.norm(h_); v0 = v / np.linalg.norm(v)   # hull's own normal here;
            v = np.array([0.0, 0.0, 1.0]) if v0[2] >= float(h_ @ v0) else h_   # "snap" the nearer of straight up and level out
        elif n.startswith("B") and (p.get("FEET_TILT") is not None or p.get("DOME_ORIENT") == "snap"):   # FEET_TILT (Spark 3 Dec): the
            ft_ = 0.0 if p.get("DOME_ORIENT") == "snap" else p["FEET_TILT"]  # rim domes are the feet, axis down, tipped FEET_TILT deg out
            h_ = np.array([v[0], v[1], 0.0]); h_ = h_ / np.linalg.norm(h_)   # along the hull's side normal ("snap": straight down); the
            v = np.cos(ft_ * DEG) * np.array([0.0, 0.0, -1.0]) + np.sin(ft_ * DEG) * h_   # rim is level (every B at one z, one R), so
            # every crown meets a flat floor at once, on the dome's own axis
        v = v / np.linalg.norm(v)
        c = D.nodes[n]["p"]
        if p.get("FACES"):                                   # V2 (row 29): one full TPU dome on a raised PCTG face (duet/bumpers
            from duet.overseer import v2 as V2              # interface b0be70a8); a dome reaching a sensor's field turns away
            q = V2.place_face(D, n, v, c, p)                 # from it (roof up, rim down) until clear
            if q is None:
                continue
            D.node(f"X{n}", c.copy(), "tip")
            D.extra["tips"][n] = q
            continue
        ok = False
        for th in np.arange(q["theta"], 19.0, -5.0):         # a dome in the L2's field turns down and narrows until clear (B7)
            for t in np.linspace(0.0, 1.0, 21):              # (its seat's flange too: 6 deg wider than the cap at R + 1)
                w = (1 - t) * v + t * np.array([0.0, 0.0, -1.0]); w = w / np.linalg.norm(w)
                if not any(in_fields(x, p, n in p.get("L2_SHELL", ())) for x in cap_points(c, w, q["R"] + 1.0, th + 6.0)):
                    ok = True; break
            if ok:
                break
        if not ok:
            continue                                         # no dome here: a bare node
        turned = th < q["theta"] or float(np.dot(w, v)) < 0.9999
        if turned:                                           # turned down out of the L2's field: today's hollow shell, its law and
            q["theta"] = float(th); q["shell"] = True        # mass from the study's thin-shell model (Reissner, then Pogorelov)
            cv, ms = DM.shell(q["R"], q["theta"], q["wall"], win=q["win"], r_hub=10.0)
            q["curve"] = [list(x) for x in DM.thin(cv, 12)]; q["mass"] = round(float(ms), 2)
        else:                                                # gyroid filled: the node's own half-angle, collar-clear
            tc_ = q["theta"] if p.get("BUMPER") else dome_clear_theta(D, n, w, q)   # BUMPER: slots clear the collars
            if tc_ is None:
                continue
            q["theta"] = tc_
            q["curve"] = DD.law(q["R"], tc_, q["rs"], q["infill"]); q["mass"] = round(DD.mass(q["R"], tc_, q["rs"], q["infill"], q["walls"]), 2)
        q["stroke"] = float(q["curve"][-1][0])               # the stop: the core crushed to the pocket
        if p.get("BUMPER") and not q.get("shell"):           # BUMPER (bumper study OS1, 3 Dec): the full cap (its slots clear the
            q["theta"] = float(dome_of(n, p)["theta"])       # collars), sunk BUMPER sink mm, the M2 centre screw; law, stroke and
            q.update(sink=float(p["BUMPER"]["sink"]), screw=p["BUMPER"]["screw"], bumper=True)   # mass (+ the screw, washer and
            nd_ = bumper_node(D, n, w, p); sp_ = bumper_spec(q)                               # insert) from duet/lib/bumper.py
            q["curve"] = [[round(float(a_), 3), round(float(b_), 2)] for a_, b_ in BU.law(nd_, sp_)]
            q["stroke"] = round(float(BU.stroke(nd_, sp_)), 3)
            q["mass"] = round(float(BU.mass(nd_, sp_)) + BU.SCREWS[q["screw"]]["hw_g"], 2)
            q["proud"] = round(float(BU.crown(sp_)) - nd_["hub"], 2)
            q["hub"] = round(float(nd_["hub"]), 2)
        f_ = 0.0 if q.get("bumper") else p.get("DOME_SINK", 0.0)                         # DOME_SINK (domes study, Spark 3 Dec): the dome sunk into its node by
        if f_ > 0 and not q.get("shell"):                    # this share of its height over its foot ring; the node grows a cup up
            h_ = q["R"] - q["rs"] * np.cos(q["theta"] * DEG)  # to where the foot was, so the crown stands (1 - f) h proud of the rim:
            q["sink"] = round(f_ * h_, 2)                    # past that the cup's rim stops the crush (the law cut there)
            q["proud"] = round(h_ - q["sink"], 2)
            if q["proud"] - 0.5 < q["stroke"]:
                q["curve"] = cut_law(q["curve"], q["proud"] - 0.5); q["stroke"] = float(q["curve"][-1][0])
        D.node(f"X{n}", c.copy(), "tip")                     # the dome's spring acts at the node centre (no lever)
        D.extra["tips"][n] = dict(v=w.round(4).tolist(), **q)

    # ---- bare nodes a wall cannot reach (report): deeper inside the hull of the dome caps than a dome's stroke plus the
    # node's own socket radius (the roof spine R sits 31 mm under the roof domes' crowns). The frame model gets the crowns
    # through contact_reach, so these never land on a crash face there either.
    pts = [D.nodes[n]["p"] for n in cage]
    for n, q in D.extra["tips"].items():
        pts += cap_points(dome_c(D, n, q), q["v"], q["R"], q["theta"])
    hq = ConvexHull(np.array(pts)).equations
    smax = max([q["stroke"] for q in D.extra["tips"].values()], default=0.0)
    D.extra["shielded"] = {}
    for n in cage:
        if n in D.extra["tips"]:
            continue
        depth = -float(np.max(hq[:, :3] @ D.nodes[n]["p"] + hq[:, 3]))
        if depth >= smax + SECTIONS["tube64"]["bore"] / 2 + SECTIONS["tube64"]["wall"]:   # stroke + the socket radius
            D.extra["shielded"][n] = round(depth, 1)

    # ---- clearance of every cage / tie / boom rod to the swept bands (rod surface)
    clear = []
    for m in D.members:
        if m["role"] == "arm":
            continue
        pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
        rr = SECTIONS[m["section"]]["d_out"] / 2
        d = min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - rr
        clear.append((d, m["name"]))
    clear.sort()
    D.extra["rod_clearance_min"] = dict(mm=round(clear[0][0], 2), rod=clear[0][1], worst5=[(round(d, 2), n) for d, n in clear[:5]])
    return D, props, p


# ------------------------------------------------------------------------------------------------------------------ parts
MASS = dict(motor=81.0, prop=10.0, L2=230.0, cam=15.0, fc=24.0, esc_cap=5.0, pi=55.0, ubec=15.0, buck=6.0, rx=2.0, flow=1.5,
            wires=80.0, pack=475.0)          # brief / baseline manifest (M where weighed, E otherwise)


def l2_box(p):
    base, a, u, y = l2_frame(p)
    S, H = p["L2"]["side"], p["L2"]["h"]
    return base + a * H / 2, np.array([a, u, y]), (H / 2, S / 2, S / 2)




def make_parts(D, props, p):
    """printed solids, bought envelopes and their masses"""
    C, PK = core_box(p), p["PACK"]
    x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    xp = p["XP"]
    tips = D.extra["tips"]
    V5 = p.get("TOPO") == "v5"
    camn = {c["node"]: c for c in cams_v5(p)} if V5 else {}
    # ---- cage nodes: each hull node carries its dome's seat (a conical flange the dome's rim is glued on)
    seats, domes, merged_ = {}, {}, {}
    for n, v in list(D.nodes.items()):
        if v["kind"] not in ("cage", "brace"):
            continue
        extra = socket_webs(D, n, p.get("WEB_DEG", 30.0))
        pil_ = []
        if n in camn and p.get("ELEC"):                 # ELEC (Spark 3 Dec): the 38 x 38 board on four posts, M2.5 from the front
            ex_, pil_ = cam_mount(D, camn[n], p); extra += ex_
        elif n in camn:                                 # camera mount: a 2.4 plate behind the camera on a stem from the hub (v5)
            cm = camn[n]; F_ = frame_of(cm["a"]); pc_ = cm["c"] - cm["a"] * (10.0 + 1.2)
            extra += [obox(pc_, F_, (1.2, 12.0, 12.0)), G.hull([G.sphere(v["p"], 4.0), G.sphere(pc_ - cm["a"] * 0.6, 4.0)])]
        if n == "BM":                                   # flow sensor tray under the hub: clear view down through the floor opening
            c = v["p"]; zt_ = c[2] - 9.0                 # tray 4 thick, the sensor's face 3 under it
            if p.get("SKIRT", True):
                # a conical skirt round the sensor (PCTG, 3.0 radial = 2.4 normal wall): SKIRT_D deep under the sensor's face, its
                # inside 2.4 mm or more outside the sensor's 40 deg view cone (taken from the face's corners) down to its rim. Every edge
                # or post outside that cone meets the rim 16.5 mm or more before the sensor (the 2.5 mm lip it replaces gave 2.8)
                dk = p.get("SKIRT_D", 14.0); zr = zt_ - 7.0 - dk; tn = np.tan(40.0 * DEG)
                ro = p.get("SKIRT_R", 40.0)                                                       # rim outside radius
                k = (ro - 16.0) / dk; dz = 2.4 * np.hypot(1.0, k) / k                            # 2.4 normal wall
                assert ro - 16.0 * 0 - k * dz >= 7.0 * np.sqrt(2) + tn * dk + 2.0, "skirt in the flow sensor's view"
                collar = G.diff(G.cyl([c[0], 0.0, zt_ - 2.0], [c[0], 0.0, zt_ - 8.0], 16.0, seg=48),
                                [G.cyl([c[0], 0.0, zt_ - 1.9], [c[0], 0.0, zt_ - 8.1], 11.0, seg=48)])
                view = G.cyl([c[0], 0.0, zt_ - 6.9], [c[0], 0.0, zr - 1.0], 11.0, 7.0 * np.sqrt(2) + tn * (dk + 1.0) + 2.0, seg=48)
                skirt = G.diff(G.cyl([c[0], 0.0, zt_ - 7.0], [c[0], 0.0, zr], 16.0, ro, seg=48),
                               [G.cyl([c[0], 0.0, zt_ - 7.0 - dz], [c[0], 0.0, zr - dz], 16.0, ro, seg=48), view])
                rim = G.diff(G.cyl([c[0], 0.0, zr], [c[0], 0.0, zr + 3.0], ro + 0.5, seg=48),
                             [G.cyl([c[0], 0.0, zr - 0.1], [c[0], 0.0, zr + 3.1], ro - k * dz - 1.5, seg=48)])   # square bead: no knife rim
                skirt = G.union([collar, skirt, rim])
                skirt = G.diff(skirt, [G.box([c[0] - 18.0, -2.5, zt_ - 8.0], [c[0] - 9.0, 2.5, zt_ - 3.5])])   # lead notch, aft
                extra += [G.cyl(c, [c[0], c[1], zt_ - 1.0], 5.0), G.cyl([c[0], 0.0, zt_ - 4.0], [c[0], 0.0, zt_], 16.0, seg=48),
                          skirt]
            else:
                lip = G.diff(G.rbox([c[0] - 10.0, -10.0, zt_ - 4.0 - 5.5], [c[0] + 10.0, 10.0, zt_ - 3.5], 1.0),
                             [G.box([c[0] - 7.6, -7.6, zt_ - 11.0], [c[0] + 7.6, 7.6, zt_ - 3.0]),
                              G.box([c[0] - 11.0, -2.5, zt_ - 6.5], [c[0] - 7.0, 2.5, zt_ - 3.0])])     # lead notch, aft wall
                extra += [G.cyl(c, [c[0], c[1], zt_ - 1.0], 5.0), G.rbox([c[0] - 10.0, -10.0, zt_ - 4.0], [c[0] + 10.0, 10.0, zt_], 1.0), lip]
        root = None; bq_ = tips[n] if n in tips and tips[n].get("bumper") else None
        fq_ = tips[n] if n in tips and tips[n].get("face") else None; fcut_ = []
        if fq_ is not None:                                  # V2: the raised face (pedestal, 45 deg dish, the inserts' pilots)
            from duet.overseer import v2 as V2
            fadd_, fcut_ = V2.face_solids(D, n, fq_); extra = extra + fadd_
        elif bq_ is not None:                                # BUMPER: the screwed seat (cone boss, foot ring, insert boss), node frame
            q = bq_; nd_ = bumper_node(D, n, q["v"], p); sp_ = bumper_spec(q); A_ = bumper_affine(nd_)
            root = BU.seat(nd_, sp_).transform(A_)
        elif n in tips:
            q = tips[n]; key = (q["R"], q["theta"], q.get("shell", False), "cone")
            if key not in seats:                             # filled: the 45 deg cone boss and foot ring; shell: the conical flange
                seats[key] = seat_local(q) if q.get("shell") else DD.seat(q["theta"], q["rs"])
            root = placed(seats[key], dome_c(D, n, q), q["v"])[0]
            if q.get("sink"):                                # sunk: the cup round the dome's foot, up to the old foot's level
                root = G.union([root, placed(cup_local(q), dome_c(D, n, q), q["v"])[0]])
        if root is not None:                                 # the seat's own mass (an upper bound: it overlaps the hub)
            D.extra["seat_mass_g"] = round(D.extra.get("seat_mass_g", 0.0) + abs(float(G.to_trimesh(root).volume)) * PCTG_RHO, 1)
        s = bn(D, n, p, extra=extra + ([root] if root is not None else []))
        if fcut_:                                            # the dish and the dome's room over it, the two pilots
            s = G.diff(s, fcut_)
        if root is not None and bq_ is None and not q.get("shell") and DD.inner_shells(s):   # the cone root grazed a socket collar: sealed
            key = (q["R"], q["theta"], False, "sphere")                        # slivers; a sphere root leaves every collar square on
            if key not in seats:
                seats[key] = DD.seat(q["theta"], q["rs"], root="sphere")
            rt_ = placed(seats[key], dome_c(D, n, q), q["v"])[0]
            if q.get("sink"):
                rt_ = G.union([rt_, placed(cup_local(q), dome_c(D, n, q), q["v"])[0]])
            s = bn(D, n, p, extra=extra + [rt_])
            D.extra.setdefault("sphere_root", []).append(n)
        if bq_ is not None:                                  # the dome's room: the hub and anything else over the boss's cone and
            g_ = BU.screw_geo(sp_); zf_ = g_["z_face"] - sp_["sink"]   # foot ring cut away (every collar kept: the dome's slots
            col_ = G.union([G.cyl([0.0, 0.0, 0.0], d_ * (st_ + dp_), b_ / 2 + wl_ - 0.05, seg=28)               # clear
                            for d_, b_, wl_, dp_, st_ in nd_["sockets"]] +
                           [G.cyl([0.0, 0.0, 0.0], d_ * s1_, c_ + 0.05, seg=24) for d_, c_, s1_ in nd_["bars"]])
            room_ = G.diff(G.sphere([0.0, 0.0, -sp_["sink"]], sp_["R"] + 0.3, 64),                     # them), then the insert's
                           [BU.under_boss(sp_).translate([0.0, 0.0, -0.05]), col_])                    # pilot and the counterbore
            s = G.diff(s, [room_.transform(A_), BU.pilot(sp_).transform(A_),    # (the room 0.05 into the boss: no face shared)
                           G.cyl([0.0, 0.0, zf_ - 0.05], [0.0, 0.0, zf_ + 60.0], p["BUMPER"].get("cb_node", g_["r_cb"]), seg=48).transform(A_)])
        elif root is not None and q.get("sink"):            # the dome's own room in the node (hub and necks inside it cut away)
            s = G.diff(s, [placed(DD.solid(q["R"] + 0.3, q["theta"], q["rs"]), dome_c(D, n, q), q["v"])[0]])
        if pil_:                                             # the camera posts' blind pilots
            s = G.diff(s, pil_)
        mg_ = next((tuple(g_) for g_ in p.get("MERGE", ()) if n in g_), None)
        if mg_ is not None:                                  # MERGE (Spark 3 Dec): nodes close together are one printed body, the
            merged_.setdefault(mg_, {})[n] = s               # short rod between them a drawn PCTG bar (MSEC bar68, no sockets)
            if len(merged_[mg_]) == len(mg_):
                bars_ = [D.bar(x_, y_) for x_, y_ in zip(mg_[:-1], mg_[1:])]
                camc_ = ([cam_env(cm, 0.3) if p.get("ELEC") else obox(cm["c"], frame_of(cm["a"]), (10.3, 12.3, 12.3))
                          for cm in cams_v5(p) if cm["node"] in mg_] if p.get("TOPO") == "v5" else [])
                if camc_:                                    # a camera on one of its nodes: the bar keeps 0.3 off the module
                    bars_ = [G.diff(b_, camc_) for b_ in bars_]
                rodc_ = [G.cyl(D.nodes[x_]["p"], D.nodes[m_["b"] if m_["a"] == x_ else m_["a"]]["p"], SECTIONS[m_["section"]]["bore"] / 2 + 0.3)
                         for x_ in mg_ for m_ in D.members if x_ in (m_["a"], m_["b"]) and not SECTIONS[m_["section"]].get("printed")]
                bars_ = [G.diff(b_, rodc_) for b_ in bars_]  # and 0.3 off every rod that leaves its nodes
                D.part("node " + "+".join(mg_), G.union(list(merged_[mg_].values()) + bars_),
                       role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da",
                       note="one printed body (Spark 3 Dec, short rods merged): the nodes " + ", ".join(mg_) + " and the drawn 6 x 8 "
                            "bar between them, in place of a rod with little carbon showing; printed with the bar flat (its 6 mm "
                            "face on the bed, as D.bar draws it), so its push, pull and bending run along the layers")
                ax_ = D.nodes[mg_[-1]]["p"] - D.nodes[mg_[0]]["p"]; ax_ = ax_ / np.linalg.norm(ax_)
                up_ = np.array([0.0, 0.0, 1.0]) - ax_ * ax_[2]          # the bar's own up (D.bar's ez): its lower face on the bed
                dn_ = -up_ / np.linalg.norm(up_) if np.linalg.norm(up_) > 1e-6 else np.array([-1.0, 0.0, 0.0])
                D.parts[-1]["print_down"] = [round(float(c), 3) + 0.0 for c in dn_]
            continue
        if n in p.get("NODE_MAT", {}):          # NODE_MAT (5 Dec): a node in another material (its sockets' bearing in the frame too)
            D.nodes[n]["material"] = p["NODE_MAT"][n]
        row_ = D.part(f"node {n}", s, role="cage", material=p.get("NODE_MAT", {}).get(n, "pctg"), printed=True, group="cage nodes",
                      color="#e8e4da",
               note="moment-free socket node (concurrent axes)" + (", dome seat" if n in tips else "")
                    + (", with the flow sensor's guard skirt under it (not a dome seat: the sensor looks down through it, and a "
                       "rod or post from below meets its rim 16.5 mm before the sensor)" if n == "BM" and p.get("SKIRT", True) else ""))
        if n in tips and (tips[n].get("sink") or tips[n].get("face")):   # a dome's cup or face: printed opening up
            row_["print_down"] = [round(-float(c), 3) for c in tips[n]["v"]]
    for n, q in tips.items():
        c = D.nodes[n]["p"]; foot = n.startswith("K")
        if q.get("face"):                                    # V2: the TPU dome on its face (duet/bumpers draws the real one)
            from duet.overseer import v2 as V2
            V2.dome_part(D, n, q, p)
            continue
        if q.get("bumper"):                                  # BUMPER: its own slots, so one file per node
            nd_ = bumper_node(D, n, q["v"], p); sp_ = bumper_spec(q); g_ = BU.screw_geo(sp_)
            key = f"dome_{n}_r{q['R']:.0f}_t{q['theta']:.0f}_g{q['infill'] * 100:.0f}".replace(".", "p")
            domes[key] = BU.solid(nd_, sp_)
            T = np.eye(4); T[:3, :3] = nd_["Rm"]; T[:3, 3] = nd_["p"]
            world = domes[key].transform(bumper_affine(nd_))
            mat_ = p.get("DOME_MAT", "tpu")
            note = (f"{'Foaming TPU printed unfoamed (about 190 C)' if mat_ == 'tpu_foam' else 'TPU 95A'} crush dome (bumper study OS1, "
                    f"3 Dec): gyroid {q['infill'] * 100:.0f} %, 1 wall, sphere R {q['R']:.0f} sunk {q['sink']:.2f} mm into its node, "
                    f"{q['theta']:.0f} deg cap on the node's PCTG cone boss (rs {q['rs']:.0f}), a slot over every socket collar it meets; "
                    f"held by an M2 x {g_['screw_L']:g} button head and an M2 8 x 0.6 washer deep in its counterbore (Ø{2 * g_['r_cb']:.0f}) "
                    f"into an M2 brass insert 3.0 long in the boss (all E). Prints crown up on its foot ring, no supports. Crushes "
                    f"{q['stroke']:.1f} mm to the screw head (E: the drop test sets the infill)")
            D.part(f"dome {n}", world, role="cage", material=mat_, printed=True, share=(key, domes[key], T), group="crushers",
                   color="#3a7bd5", mass_g=q["mass"], note=note)
            zf_ = g_["z_face"] - sp_["sink"]
            add_screw(D, f"bumper {n}", "bumper", 0, np.asarray(nd_["p"]) + nd_["Rm"] @ np.array([0.0, 0.0, zf_]), q["v"],
                      f"M2 x {g_['screw_L']:g}", "M2 brass insert 3.0 long in the node's boss", clamps=[f"dome {n}"], node=n,
                      note="down the dome's counterbore, 1.3 hex key; washer 8 x 0.6 on the boss's face (E)")
            continue
        if q.get("shell"):
            win = q.get("win", p["WIN"])
            key = f"{'foot' if foot else 'dome'}_r{q['R']:.0f}_w{q['wall']:.1f}_t{q['theta']:.0f}_win{win:.2f}".replace(".", "p")
            if key not in domes:
                domes[key] = dome_local(q, win)
            note = (f"TPU 95A hollow crush dome R {q['R']:.0f}, wall {q['wall']}, {q['theta']:.0f} deg cap, turned down out of the "
                    f"L2's field (a filled dome there would reach into it); law from the thin-shell model (E)")
        else:
            key = f"{'foot' if foot else 'dome'}_r{q['R']:.0f}_t{q['theta']:.0f}_g{q['infill'] * 100:.0f}".replace(".", "p")
            if key not in domes:
                domes[key] = DD.solid(q["R"], q["theta"], q["rs"])
            note = (f"TPU 95A crush dome, gyroid filled {q['infill'] * 100:.0f} %, {q['walls']} wall{'s' if q['walls'] > 1 else ''}: "
                    f"sphere R {q['R']:.0f} round the node, {q['theta']:.0f} deg, 45 deg chamfer to a 2 mm foot ring, cone pocket "
                    f"over the node's boss; prints crown up, no supports (TPU dried 70 C 8 h, 0.2 mm, 220-230 C, 20-30 mm/s). "
                    f"Glued (sanded, IPA, 770 primer, CA) and held by the boss lip. Crushes {q['stroke']:.0f} mm (E: the drop "
                    f"test sets the infill); one file per size")
        world, T = placed(domes[key], dome_c(D, n, q), q["v"])
        if not foot and p.get("DOME_MAT") == "tpu_foam":           # Spark 2 Dec: domes from the foaming TPU spool, printed unfoamed
            note = note.replace("TPU 95A", "Foaming TPU printed unfoamed (about 190 C, wall 1.20 g/cm3: the TPU 95A law, E)").replace(
                "220-230 C", "190 C")
        D.part(f"{'foot' if foot else 'dome'} {n}", world, role="cage", material=("tpu" if foot else p.get("DOME_MAT", "tpu")), printed=True, share=(key, domes[key], T),
               group="crushers", color="#3a7bd5", mass_g=q["mass"], note=note)
    # ---- pods: motor pad on three members (arm, brace, leg)
    zb = -p["PROP_GAP"] - p["MOTOR_H"]                       # motor base z (-37)
    if p.get("MOTOR_PLATE"):
        _pods_plates(D, p, zb)
    for k in (range(4) if not p.get("MOTOR_PLATE") else ()):
        n = f"P{k}"; c = D.nodes[n]["p"]
        D.nodes[n]["material"] = p.get("POD_MAT", "pctg")       # its sockets' bearing in the frame model (duet/lib/materials.py)
        pad = G.cyl([c[0], c[1], zb - p["PAD_T"]], [c[0], c[1], zb], p["PAD_R"])
        web = G.cyl(c, [c[0], c[1], zb - 1.0], p.get("POD_WEB", 5.0))
        s = bn(D, n, p, extra=[pad, web], wall_override=p.get("POD_WALL"))
        cuts = [G.cyl([c[0], c[1], zb - 3.0], [c[0], c[1], zb + 1.0], 4.0)]          # shaft and circlip relief, blind
        for j, (r_, ang) in enumerate(((8.0, 0.0), (9.5, 90.0), (8.0, 180.0), (9.5, 270.0))):   # X2216: 16 / 19 mm, M3
            q = [c[0] + r_ * np.cos((ang + 45.0) * DEG), c[1] + r_ * np.sin((ang + 45.0) * DEG)]
            cuts.append(G.cyl([q[0], q[1], zb - p["PAD_T"] - 1.0], [q[0], q[1], zb + 1.0], 1.65))
        D.part(f"motor pod {k + 1}", G.diff(s, cuts), role="structure", material=p.get("POD_MAT", "pctg"), printed=True, group="pods",
               color="#e8e4da", note="motor pad (X2216 16 / 19 mm M3) on three members: arm, brace, leg")
    if not V5:
        # ---- core: a frame of 4 to 5 mm stock (floor plate, top rails and cross bars, pillars) with 2.4 mm panels in its sides
        # and ends; every socket hub sits on that stock (solid check: a hub hung on 2.4 mm skins is a neck)
        t, tr, tp = 4.0, 5.0, 2.4                                                            # floor, rails and pillars, panels
        xa1, xa2 = xp - 36.0, xp + 32.0                                                      # the two band hooks (clear of the
        # Pi's and the FC's posts, the side and keel hubs)
        sol = [G.diff(G.rbox([x0, -w, z0], [x1, w, z0 + t], 1.0),
                      [G.rbox([xa1 - 3.4, -18.0, z0 - 1], [xp - 18.0, 18.0, z0 + t + 1], 3.0)])]       # floor, one window
        xs = [x0, xp - 22.5, xp + 20.0, x1]                                                  # pillar stations (xp + 20: the side hubs)
        for sy in (1, -1):
            ya, yb_ = (w - tr, w) if sy > 0 else (-w, -w + tr)
            sol.append(G.rbox([x0, ya, z1 - tr], [x1, yb_, z1], 1.0))                        # top rail
            for xc in xs:
                xa_ = min(max(xc - 3.0, x0), x1 - 6.0)
                sol.append(G.rbox([xa_, ya, z0], [xa_ + 6.0, yb_, z1], 1.0))                # pillar
            yp = (w - tp, w) if sy > 0 else (-w, -w + tp)
            panel = G.rbox([x0, yp[0], z0], [x1, yp[1], z1], 1.0)
            wins = [G.rbox([xs[i] + 8.0, sy * w - 4, z0 + t + 5.0], [xs[i + 1] - 8.0, sy * w + 4, z1 - tr - 5.0], 4.0)
                    for i in range(len(xs) - 1) if xs[i + 1] - xs[i] > 26.0]
            sol.append(G.diff(panel, wins))
        for xc in (x0 + 3.0, x1 - 3.0, D.nodes["CTR"]["p"][0], D.nodes["CTF"]["p"][0]):    # top cross bars (the top hubs sit on them)
            xc = min(max(xc, x0 + 3.0), x1 - 3.0)
            sol.append(G.rbox([xc - 3.0, -w, z1 - tr], [xc + 3.0, w, z1], 1.0))
        for xe, sx in ((x0, 1), (x1, -1)):                                                   # end panels
            lo, hi = min(xe, xe + sx * tp), max(xe, xe + sx * tp)
            yw = 29.2 if sx > 0 else w - 9                                                  # the rear window clears the Pi 5 (56 wide)
            sol.append(G.diff(G.rbox([lo, -w, z0], [hi, w, z1], 0.8),
                              [G.rbox([lo - 1, -yw, z0 + t + 5], [hi + 1, yw, z1 - tr - 5], 4.0)]))
        xf = x1 - 20.5                                                                       # FC stack centre (30.5 pattern)
        posts = [G.cyl([xf + sx * 15.25, sy * 15.25, z0 + t - 0.5], [xf + sx * 15.25, sy * 15.25, z0 + t + 8.0], 3.8)
                 for sx in (1, -1) for sy in (1, -1)]
        xpi = x0 + 43.0                                                                      # Pi 5 centre (58 x 49 holes)
        posts += [G.cyl([xpi + sx * 29.0, sy * 24.5, z0 + t - 0.5], [xpi + sx * 29.0, sy * 24.5, z0 + t + 8.0], 3.6)
                  for sx in (1, -1) for sy in (1, -1)]
        # the pack's cone seat: a hollow cone under the floor (the cartridge's boss rises into it), 4.5 mm of floor over it
        seat = G.diff(G.cyl([xp, 0, z0 - 3.4], [xp, 0, z0 + t], 13.0, 9.0), [G.cyl([xp, 0, z0 - 3.8], [xp, 0, z0 - 0.5], 9.75, 5.0)])
        # band hooks: a 4 x 4 bar under each side of the floor on a 5 x 4 post, open toward the nose (a band slides off its tip)
        hooks = []
        for xa_ in (xa1, xa2):
            for sy in (1, -1):
                ya, yb_ = sorted((sy * 27.0, sy * 31.0))
                hooks.append(G.rbox([xa_ - 10.0, ya, z0 - 7.0], [xa_ - 5.0, yb_, z0 + 2.0], 0.8))
                hooks.append(G.rbox([xa_ - 10.0, ya, z0 - 7.0], [xa_ + 6.0, yb_, z0 - 3.0], 0.8))
        sol += posts + [seat] + hooks                       # the flow sensor sits under node BM (the pack fills the view under the core)
        if p["CBF_DX"] > 0:                                 # nose under the FC, over the pack's front: carries the front floor-tie hub
            sol.append(G.rbox([x1 - 6.0, -7.0, z0], [x1 + p["CBF_DX"], 7.0, z0 + 8.0], 1.5))
        for n, v in D.nodes.items():
            if v["body"] == "core":
                sol.append(bn(D, n, p))
        core = G.union(sol)
        cuts = [G.cyl([xf + sx * 15.25, sy * 15.25, z0 - 1], [xf + sx * 15.25, sy * 15.25, z0 + t + 9.0], 1.6) for sx in (1, -1) for sy in (1, -1)]
        cuts += [G.cyl([xpi + sx * 29.0, sy * 24.5, z0 - 1], [xpi + sx * 29.0, sy * 24.5, z0 + t + 9.0], 1.25) for sx in (1, -1) for sy in (1, -1)]
        for n in ("CFU+", "CFU-", "CRU+", "CRU-"):            # the pod-arm hubs' tops and collars trimmed level 12 mm under the prop
            c = D.nodes[n]["p"]                                 # bands (z -19.1; they stood 10.1 mm off bands 2 and 3); 2.1 mm or more of
            xa_ = 16.0 if n.startswith("CFU") else 8.0         # wall left over the bores (the CFU collars run shallow toward the nose)
            cuts.append(G.box([c[0] - 8.0, c[1] - 8.0, -7.0 - p["CLR"] - 0.1], [c[0] + xa_, c[1] + 8.0, z1 + 10.0]))
        for k, m in enumerate(D.members):                                                     # re-bore every socket the walls crossed
            for end in ("a", "b"):
                n = m[end]
                if D.nodes[n]["body"] == "core":
                    pa, pb = D.nodes[n]["p"], D.nodes[m["b" if end == "a" else "a"]]["p"]
                    u = (pb - pa) / np.linalg.norm(pb - pa); st = D.stops[(k, n)]; S = SECTIONS[m["section"]]
                    cuts.append(G.cyl(pa + u * st, pa + u * (st + S["depth"] + 8.0), S["bore"] / 2))
        D.part("core", G.diff(core, cuts), role="structure", material=p.get("CORE_MAT", "pctg"), printed=True, group="core", color="#e8e4da",
               note="frame of 4 to 5 mm stock round the FC stack and the Pi (floor, rails, cross bars, pillars, 2.4 panels): 16 socket "
                    "hubs on it, the pack's cone seat, two pairs of band hooks")
    else:
        _core_v5(D, p)
    # ---- head: L2 plate behind the L2's base, four socket nodes on posts, two camera brackets (all behind the L2's base plane)
    base, a, u, yv = l2_frame(p)
    S = p["L2"]["side"]
    Rm = np.array([a, u, yv])
    plate_c = base - a * 2.0
    plate = obox(plate_c, Rm, (2.0, S / 2, S / 2))
    win = obox(plate_c, Rm, (3.0, S / 2 - 9.0, S / 2 - 9.0))
    if p.get("ELEC"):                                    # ELEC: the window keeps four Ø12 pads under the L2's Ø51 bolt circle, each
        pads_ = []                                       # run out into the plate's rim (web 4.3 round each Ø3.4 hole)
        for k_ in range(4):
            th = (22.5 + 90.0 * k_) * DEG; dvec = -u * np.cos(th) + yv * np.sin(th)
            pads_.append(G.hull([G.cyl(plate_c + dvec * ELEC["l2_r"] - a * 3.5, plate_c + dvec * ELEC["l2_r"] + a * 3.5, 6.0, seg=40),
                                 G.cyl(plate_c + dvec * (ELEC["l2_r"] + 12.0) - a * 3.5, plate_c + dvec * (ELEC["l2_r"] + 12.0) + a * 3.5, 6.0, seg=40)]))
        win = G.diff(win, pads_)
    hn_ = [n for n, v in D.nodes.items() if v["body"] == "head" and any(n in (m["a"], m["b"]) for m in D.members)]
    hs = [bn(D, n, p) for n in hn_]                     # every head node that holds a member (row 28: HC; no post where none lands)
    pa_ = p.get("POST_A", 14.0)                         # the posts' plate end along a (POST_A 12, row 23: its Ø8 end stops flush
    posts = [G.hull([G.sphere(D.nodes[n]["p"], 4.0), G.sphere(D.nodes[n]["p"] + a * pa_, 4.0)])   # with the L2's base face;
             for n in hn_]                                                                         # at 14 it ran 2 mm into the L2)
    cam = []
    for sy in ((1, -1) if not V5 else ()):
        cc = cam_centre(p, sy)
        cam.append(G.hull([G.sphere(D.nodes[f"HU{'+' if sy > 0 else '-'}"]["p"], 3.5), G.sphere(cc - cam_axis(sy) * 12.0, 3.5)]))
        cam.append(obox(cc - cam_axis(sy) * 11.0, cam_frame(sy), (1.2, 12.0, 12.0)))     # camera back plate
    head = G.union([G.diff(plate, [win])] + posts + hs + cam)
    if not p.get("ELEC"):
        cuts = [G.cyl(base - a * 6.0 + u * su * 26.0 + yv * sy * 26.0, base + a * 1.0 + u * su * 26.0 + yv * sy * 26.0, 1.7)
                for su in (1, -1) for sy in (1, -1)]                                      # L2 screws (E: 52 mm square, M3)
    else:                                                # the L2's own pattern (spec): 4 x M3, 6 deep, on Ø51, 22.5 deg off its cable
        cuts = []                                        # axis; the cable leaves its base on -u (down), so the holes sit at 22.5 + k 90
        for k_ in range(4):                              # deg from -u; M3 x 10 from behind the 4 mm plate, washer: 5.2 in (<= 6)
            th = (22.5 + 90.0 * k_) * DEG; dvec = -u * np.cos(th) + yv * np.sin(th); hq = base + dvec * ELEC["l2_r"]
            cuts.append(G.cyl(hq - a * 6.0, hq + a * 1.0, 1.7, seg=24))
            add_screw(D, f"L2 {k_ + 1}", "L2", 7, hq - a * 4.0, -a, "M3 x 10", "the L2's base, M3, 6 deep (spec)",
                      note="from behind the head plate")
    for k, m in enumerate(D.members):
        for end in ("a", "b"):
            n = m[end]
            if D.nodes[n]["body"] == "head":
                pa, pb = D.nodes[n]["p"], D.nodes[m["b" if end == "a" else "a"]]["p"]
                uu = (pb - pa) / np.linalg.norm(pb - pa); st = D.stops[(k, n)]; Sx = SECTIONS[m["section"]]
                cuts.append(G.cyl(pa + uu * st, pa + uu * (st + Sx["depth"] + 8.0), Sx["bore"] / 2))
    if p.get("HEAD_B7", "U") == "U":
        cuts.append(G.box([280.0, -20.0, -70.0], [296.0, 20.0, -44.0]))                 # notch in the plate's lower middle: the two
    # HU to B7 booms pass there (through-bores left a necked blob between them)
    D.part("head mount", G.diff(head, cuts), role="structure", material="pctg", printed=True, group="head", color="#e8e4da",
           note="the L2's plate (behind its base plane), four tube sockets, the two front cameras' plates")
    # ---- bought: L2 and the cameras (head), motors and props
    c_, R_, h_ = l2_box(p)
    D.part("Unitree L2", obox(c_, R_, h_), role="bought", material="bought", mass_g=MASS["L2"], protect=True, group="head",
           color="#111111", tag="M", note="75 x 75 x 65, 230 g; axis 15 deg down; " + ("inside the cage hull at the nose, no prop in its 75 deg field (cage "
                     "members may cross it, Spark 3 Dec)" if p.get("SENSORS_IN") else "nothing of the drone in its 75 deg field"))
    for sy, nm in (((1, "camera left"), (-1, "camera right")) if not V5 else ()):
        D.part(nm, obox(cam_centre(p, sy), cam_frame(sy), (10.0, 12.0, 12.0)), role="bought", material="bought", mass_g=MASS["cam"],
               protect=True, group="head", color="#111111", tag="E", note="front camera, 30 deg out, 10 deg down")
    for k, c in enumerate(props):
        D.bought_cyl(f"motor {k + 1}", c + [0, 0, zb], c + [0, 0, -p["PROP_GAP"]], p["MOTOR_R"], MASS["motor"], color="#444444",
                     group="motors", note="SunnySky X2216 II 880 KV with screws (M)")
        D.bought_cyl(f"prop {k + 1} (1045 swept)", c + [0, 0, -p["HALF_T"]], c + [0, 0, p["HALF_T"]], p["R"], MASS["prop"], color="#9aa5b1",
                     group="props", note="1045 swept disc")
        D.props.append(dict(centre=c.tolist(), axis=[0, 0, 1], r_mm=p["R"], half_t_mm=p["HALF_T"], motor=f"motor {k + 1}",
                            hub_r_mm=p["MOTOR_R"]))   # T7: the bell's own footprint (13.85), as the baseline overlay declares
    if not V5:
        # ---- electronics (core): FC stack ahead, Pi aft, power and radio between
        zf = z0 + t + 8.0
        D.bought_box("FC stack (MicoAir743-Lite on 55A 4-in-1)", [xf - 18, -18, zf], [xf + 18, 18, zf + 14], MASS["fc"], color="#1b4332", group="core")
        D.bought_box("ESC cap", [xf - 18, 19, zf], [xf - 6, 27, zf + 9], MASS["esc_cap"], color="#1b4332", group="core")
        D.bought_box("Pi 5 + Active Cooler", [xpi - 42.5, -28, zf], [xpi + 42.5, 28, zf + 21], MASS["pi"], color="#264653", group="core")
        zs = zf + 16.0                                                                        # power and radio on a shelf over the FC
        D.bought_box("UBEC 5 V", [xf - 17, -24, zs], [xf + 1, -8, zs + 8], MASS["ubec"], color="#6c757d", group="core")   # outboard:
        # the two roof-tie hubs drop into the shelf's middle
        D.bought_box("buck 12 V", [xf + 2, -24, zs - 1.0], [xf + 16, -10, zs + 5.0], MASS["buck"], color="#6c757d", group="core")
        # r4: 1 mm lower than the shelf (1 mm over the FC stack), under the CKF- hub that now sits 3 mm deeper (fit 0.9 mm3 at zs)
        D.bought_box("RX XR2", [xf - 6, 4, zs], [xf + 6, 14, zs + 3], MASS["rx"], color="#6c757d", group="core")
        cbm = D.nodes["BM"]["p"]; zfl = cbm[2] - 13.0
        D.bought_box("flow MTF-02P", [cbm[0] - 7.0, -7.0, zfl - 3.0], [cbm[0] + 7.0, 7.0, zfl], MASS["flow"], color="#2a9d8f", group="core",
                     note="under node BM's tray (x 100), looking down through the floor opening; under the core the pack would fill its view")
        D.bought_box("wires and plugs", [x0 + 24, -11, z0 + t + 0.5], [x0 + 99, 11, zf - 0.5], MASS["wires"], color="#6c757d", group="core",
                     protect=False, note="80 g as the baseline (E): the core bundle in the 8 mm under the boards, between the posts and the tie hubs; motor leads along the arms")
        rc = np.array([x0 - 15.0, 0.0, z0 + 14.0])                                      # 7 mm aft of the core: the plate clears the Pi
        D.part("camera rear", obox(rc, [[-0.766, 0, -0.643], [0, 1, 0], [-0.643, 0, 0.766]], (8.0, 10.0, 10.0)), role="bought",
               material="bought", mass_g=MASS["cam"], protect=True, group="core", color="#111111", tag="E",
               note="on the core's rear wall, looking back and down through the cage")
        rcb = G.union([obox(rc + np.array([0.766, 0, 0.643]) * 9.0, [[-0.766, 0, -0.643], [0, 1, 0], [-0.643, 0, 0.766]], (1.2, 11.0, 11.0)),
                       G.rbox([x0 - 9.0, -11.0, z0 + 6.0], [x0 + 0.5, 11.0, z0 + 12.0], 1.0)])
        D.part("rear camera plate", rcb, role="structure", material="pctg", printed=True, group="core", color="#e8e4da")
        # ---- floating pack: cartridge (top frame with the cone boss, sole, end walls) + two closed TPU 95A bands. Each band runs
        # under the sole, up both sides and over the core's two hooks on its station: its tension pulls the boss up into the seat
        # (preload); swap: push both bands' tops forward off the hook tips and the pack, its cartridge and the bands drop out below
        L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
        zbk = zt - H
        tc = 2.4; Wo = W / 2 + tc
        cart = G.union([
            G.diff(G.rbox([xp - L / 2 - tc, -Wo, zt], [xp + L / 2 + tc, Wo, zt + tc], 1.0),
                   [G.rbox([xa_, -W / 2 + 7, zt - 1], [xb_, W / 2 - 7, zt + tc + 1], 3.0) for xa_, xb_ in
                    ((xp - L / 2 + 8, xp - 16.0), (xp + 16.0, xp + L / 2 - 8))]),
            G.cyl([xp, 0, zt], [xp, 0, z0 - 1.0], 12.5, 5.2),                               # cone boss (0.5 mm off the seat's cone)
            G.diff(G.rbox([xp - L / 2 - tc, -Wo, zbk - tc], [xp + L / 2 + tc, Wo, zbk], 1.0),
                   [G.rbox([xp - L / 2 + 10, -W / 2 + 7, zbk - tc - 1], [xp + L / 2 - 10, W / 2 - 7, zbk + 1], 3.0)]),
        ] + [G.rbox([xp + sx * (L / 2) + (0 if sx > 0 else -tc), -Wo, zbk - tc], [xp + sx * (L / 2) + (tc if sx > 0 else 0),
                    Wo, zt + tc], 0.8) for sx in (1, -1)])
        cart = G.diff(cart, [G.rbox([xp + sx * (L / 2 + tc / 2) - 2.0, -W / 2 + 6, zbk + 8], [xp + sx * (L / 2 + tc / 2) + 2.0, W / 2 - 6, zt - 8], 2.0)
                             for sx in (1, -1)])
        D.part("pack cartridge", cart, role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
               note="the pack's sled: top frame with the cone boss, sole, end walls; one strap round it")
        zb_in, zb_out = zbk - tc, zbk - 2 * tc
        for xa_, nm in ((xa2, "fore"), (xa1, "aft")):
            band = G.diff(G.rbox([xa_ - 4.0, -33.4, zb_out], [xa_ + 4.0, 33.4, z0 - 0.3], 1.0),
                          [G.rbox([xa_ - 5.0, -31.0, zb_in], [xa_ + 5.0, 31.0, z0 - 2.7], 0.5)])
            D.part(f"TPU band {nm}", band, role="structure", material="tpu", printed=True, group="pack band", color="#3a7bd5",
                   note="closed TPU 95A loop 2.4 x 8: under the sole, up both sides, over the core's two hooks (preload E)")
        D.bought_box("battery Zeee 4S 5200", [xp - L / 2, -W / 2, zbk], [xp + L / 2, W / 2, zt], MASS["pack"], color="#2d6a4f",
                     group="pack", tag="M", protect=False, note="138 x 47 x 48, 475 g (brief); not a protected part, as the baseline's "
                     "manifest (the swap part in the bottom opening); protected, a bar rising 15 deg from below reaches it under the feet")
        D.parts[-1]["swap"] = True
        strap = G.diff(G.box([xp + 14.5, -Wo - 1.5, zbk - tc - 1.5], [xp + 21.5, Wo + 1.5, zt + tc + 1.5]),
                       [G.box([xp + 13.5, -Wo, zbk - tc], [xp + 22.5, Wo, zt + tc])])           # a loop round the sled, between seat and hooks
        D.part("pack strap", strap, role="bought", material="bought", mass_g=5.0, protect=False, group="pack", color="#555555", tag="E",
               note="hook-and-loop strap round the pack and its sled (E), 1.5 thick, between the cone seat and the fore band's hooks")
        D.parts[-1]["swap"] = True
    else:
        _elec_pack_v5(D, p)
    # ---- carbon (trimmed to the socket bottoms) and epoxy
    rows = D.carbon()
    def fam(s):                                                  # tube64s / m / t: short-socket tubes; rod3d: short-socket rods
        S = SECTIONS[s]
        return (f"tubes {S['d_out']:g} x {S['d_in']:g}" if S["d_in"] > 0 else f"rods {S['d_out']:.1f}"), S["d_out"] / 2
    for role in ("cage", "arm", "tie", "boom"):
        for fname, rr in sorted({fam(r["section"]) for r in rows if r["role"] == role}):
            sel = [r for r in rows if r["role"] == role and fam(r["section"])[0] == fname]
            if not sel:
                continue
            nm = f"carbon {fname}: {role} ({len(sel)})"
            D.part(nm, G.carbon_mesh([r["ends"] for r in sel], rr), role="cage", material="carbon",   # every tube is a member of the
                   # one space frame (arms, ties and booms included); the frame's own members stand for them in T7
                   mass_g=sum(r["mass_g"] for r in sel), group="carbon", color="#222222",
                   note=f"{len(sel)} pieces, {sum(r['cut_mm'] for r in sel):.0f} mm", tag="C")
            if role != "cage":            # T7: every tube is also one of the frame's members, so its mesh never counts twice
                D.parts[-1]["downwash"] = False
    n_joints = 2 * len(D.members)
    D.part("epoxy (E)", None, role="structure", material="epoxy", mass_g=n_joints * 0.08,
           cg=np.mean([(D.nodes[m["a"]]["p"] + D.nodes[m["b"]]["p"]) / 2 for m in D.members], axis=0).round(1).tolist() if V5 else [x1 / 2, 0, -20],
           tag="E", group="carbon")
    if p.get("ELEC"):
        _finish_elec(D, p)


def _rebore(D, body, cuts):
    """re-bore every socket of the body's hubs that its own walls crossed"""
    for k, m in enumerate(D.members):
        for end in ("a", "b"):
            n = m[end]
            if D.nodes[n]["body"] == body:
                pa, pb = D.nodes[n]["p"], D.nodes[m["b" if end == "a" else "a"]]["p"]
                uu = (pb - pa) / np.linalg.norm(pb - pa); st = D.stops[(k, n)]; S = SECTIONS[m["section"]]
                cuts.append(G.cyl(pa + uu * st, pa + uu * (st + S["depth"] + 8.0), S["bore"] / 2))
    return cuts


def _core_v5(D, p):
    """v5 core at the thrust centre: an open frame (floor ring with a cross, top ring, four corner pillars, a shelf of bars over the
    Pi 5's cooler for the FC stack and the power boards) with its socket hubs on that stock"""
    if p.get("ELEC2"):                        # V2 (row 29): the core round Spark's mounts (duet/overseer/v2.py, elec_layout)
        from duet.overseer import v2 as V2
        return V2.core_v2(D, p)
    C = core_v5(p); x0, x1, w, z0, z1, xc = C["x0"], C["x1"], C["w"], C["z0"], C["z1"], C["x"]
    t, tr, ins, tw = p.get("CORE_T", 4.0), p.get("CORE_TR", 5.0), p.get("CORE_INS", 9.0), p.get("CORE_TOPW", 7.0)
    zf = z0 + t + 8.0                                                                      # Pi's posts
    zsh = zf + 21.0 + 2.0                                                                  # shelf, 2 mm over the cooler
    xpi, xf = xc, x1 - 24.0
    sol = [G.diff(G.rbox([x0, -w, z0], [x1, w, z0 + t], 1.0), [G.rbox([x0 + ins, -w + ins, z0 - 1], [x1 - ins, w - ins, z0 + t + 1], 3.0)]),
           G.rbox([xc - 3.0, -w, z0], [xc + 3.0, w, z0 + t], 1.0), G.rbox([x0, -3.0, z0], [x1, 3.0, z0 + t], 1.0),   # floor cross
           G.diff(G.rbox([x0, -w, z1 - tr], [x1, w, z1], 1.0), [G.rbox([x0 + tw, -w + tw, z1 - tr - 1], [x1 - tw, w - tw, z1 + 1], 3.0)]),
           G.diff(G.rbox([x0, -w, zsh], [x1, w, zsh + 3.0], 1.0), [G.rbox([x0 + 6, -w + 6, zsh - 1], [x1 - 6, w - 6, zsh + 4], 3.0)])]
    if p.get("ELEC"):
        xf = ELEC["fc_x"]
    for xb in ((xf - 15.25, xf + 15.25, x0 + 16.0, x0 + 33.0) if not p.get("ELEC") else ()):   # shelf bars: FC posts, UBEC and buck, RX
        sol.append(G.rbox([xb - 3.5, -w, zsh], [xb + 3.5, w, zsh + 3.0], 1.0))
    for sx in (1, -1):
        for sy in (1, -1):
            xa_ = x1 - 6.0 if sx > 0 else x0; ya_ = w - 6.0 if sy > 0 else -w
            sol.append(G.rbox([xa_, ya_, z0], [xa_ + 6.0, ya_ + 6.0, z1], 1.0))               # corner pillars
    if "CKS+" in D.nodes:                                                                  # rear posts under CKT, through CKS, to CKB
        sol += [G.rbox([x0, sy * 16.0 - 3.0, z0], [x0 + 6.0, sy * 16.0 + 3.0, z1], 1.0) for sy in (1, -1)]
    if not p.get("ELEC"):
        sol += [G.cyl([xpi + sx * 29.0, sy * 24.5, z0 + t - 0.5], [xpi + sx * 29.0, sy * 24.5, zf], 3.6) for sx in (1, -1) for sy in (1, -1)]
        sol += [G.cyl([xf + sx * 15.25, sy * 15.25, zsh + 2.5], [xf + sx * 15.25, sy * 15.25, zsh + 9.0], 3.8) for sx in (1, -1) for sy in (1, -1)]
        cuts = [G.cyl([xpi + sx * 29.0, sy * 24.5, z0 - 1], [xpi + sx * 29.0, sy * 24.5, zf + 1.0], 1.25) for sx in (1, -1) for sy in (1, -1)]
        cuts += [G.cyl([xf + sx * 15.25, sy * 15.25, zsh - 1], [xf + sx * 15.25, sy * 15.25, zsh + 10.0], 1.6) for sx in (1, -1) for sy in (1, -1)]
    else:
        add_, cuts = _core_elec(D, p, C, zsh, zf)
        sol += add_
    for n, v in D.nodes.items():
        if v["body"] == "core":
            v["material"] = p.get("CORE_MAT", "pctg")
            sol.append(bn(D, n, p))
    D.part("core", G.diff(G.union(sol), _rebore(D, "core", cuts)), role="structure", material=p.get("CORE_MAT", "pctg"), printed=True, group="core",
           color="#e8e4da", note="open frame at the thrust centre (floor ring and cross, top ring, corner pillars, a shelf of bars over "
                                 "the Pi 5's cooler for the FC stack and power boards), its socket hubs on that stock")
    D.extra["core_v5"] = dict(zsh=zsh, xf=xf, xpi=xpi, zf=zf)


def _elec_pack_v5(D, p):
    """v5 electronics in the core, the three cameras on their mounts, the pack's carrier behind the core and the floating pack"""
    C = core_v5(p); x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]
    e = D.extra["core_v5"]; zsh, xf, xpi, zf = e["zsh"], e["xf"], e["xpi"], e["zf"]
    if p.get("ELEC2"):
        from duet.overseer import v2 as V2
        V2.elec_v2(D, p)
    elif p.get("ELEC"):
        _elec_bought(D, p, C, zsh, zf)
    else:
        _elec_bought_old(D, p, C, zsh, zf, xf, xpi)
    if p.get("SWAP") in ("latch", "strap"):
        return _latch_pack_v5(D, p) if p.get("SWAP") == "latch" else _strap_pack_v5(D, p)
    _float_pack_v5(D, p)


def _elec_bought(D, p, C, zsh, zf):
    """ELEC: the core's bought parts in their mounts (envelopes E from ELEC), the flow sensor's printed cup, the cameras"""
    E_ = ELEC; x0, x1, w, z0 = C["x0"], C["x1"], C["w"], C["z0"]; t = p.get("CORE_T", 4.0); zt = zsh + 3.0
    # Pi 5: board on four M2.5 x 8 F-F standoffs over the floor pads, Active Cooler, the USB / Ethernet block forward, GPIO on +y
    xb0 = E_["pi_xh"] - E_["pi_dx"] / 2 - 3.5; L_, W_, T_ = E_["pi_board"]; zb1 = zf + T_
    pi = [G.box([xb0, -W_ / 2, zf], [xb0 + L_, W_ / 2, zb1]),
          G.box([E_["pi_xh"] - E_["pi_cooler"][0] / 2, -E_["pi_cooler"][1] / 2, zb1], [E_["pi_xh"] + E_["pi_cooler"][0] / 2, E_["pi_cooler"][1] / 2, zb1 + E_["pi_cooler"][2]]),
          G.box([xb0 + L_ - E_["pi_ports"][0] + 2.0, -E_["pi_ports"][1] / 2, zb1], [xb0 + L_ + 2.0, E_["pi_ports"][1] / 2, zb1 + E_["pi_ports"][2]]),
          G.box([xb0 + 7.0, 22.0, zb1], [xb0 + 58.0, 27.0, zb1 + 8.5])]
    D.part("Pi 5 + Active Cooler", G.union(pi), role="bought", material="bought", mass_g=MASS["pi"], protect=True, group="core",
           color="#264653", tag="E", note="85 x 56 board (holes 58 x 49, M), Active Cooler, ports 2 over its forward edge (E): on four "
                                          "M2.5 x 8 F-F standoffs, slides in from the side between the corner pillars")
    so = [G.cyl([q[0], q[1], z0 + t], [q[0], q[1], zf], 2.5, seg=6) for q in D.extra["core_elec"]["pi_holes"]]
    D.part("Pi 5 standoffs", G.union(so), role="bought", material="bought", mass_g=4 * PART_G["standoff"], protect=False, group="core",
           color="#c9a227", tag="E", note="4 x M2.5 x 8 F-F brass hex standoffs (to buy)")
    # FC stack: ESC on the four posts (Ruthex inserts), the FC over it on the kit's grommets; M3 from above through both
    xf = E_["fc_x"]; ztp = zt + E_["fc_post_h"]; ex_, ey_, eh_ = E_["esc"]; ztop = ztp + E_["stack_h"]
    fc = [G.box([xf - ex_ / 2, -ey_ / 2, ztp], [xf + ex_ / 2, ey_ / 2, ztp + eh_]),
          G.box([xf - 18.0, -18.0, ztop - 9.5], [xf + 18.0, 18.0, ztop - 5.5]),
          G.box([xf - 12.0, -12.0, ztop - 5.5], [xf + 12.0, 12.0, ztop])]
    fc += [G.cyl([xf + sx * 15.25, sy * 15.25, ztp + eh_], [xf + sx * 15.25, sy * 15.25, ztop - 9.5], 2.5, seg=16) for sx in (1, -1) for sy in (1, -1)]
    D.part("FC stack (MicoAir743-Lite on 55A 4-in-1)", G.union(fc), role="bought", material="bought", mass_g=MASS["fc"], protect=True,
           group="core", color="#1b4332", tag="E", note="ESC 44 x 43.5 x 5.2 (E) on the posts, FC 36 x 36 on the 30.5 pattern (spec), "
                                                        "17.5 tall (E); 4 x M3 x 18 from above into the posts' inserts")
    cx0, cy = E_["cap_at"]; cr, cl = E_["cap"]
    D.bought_cyl("ESC cap", [cx0, cy, zt + cr], [cx0 + cl, cy, zt + cr], cr, MASS["esc_cap"], color="#1b4332", group="core",
                 note="the ESC's low-ESR capacitor Ø10 x 18 (E) in two saddles on the shelf ring, a zip tie round each")
    for key, nm, mass, col in (("ubec", "UBEC 5 V", MASS["ubec"], "#6c757d"), ("buck", "buck 12 V", MASS["buck"], "#6c757d"),
                               ("rx", "RX XR2", MASS["rx"], "#6c757d"), ("sw", "light switch", 3.0, "#6c757d")):
        bx0, by0 = E_[key + "_at"]; L_, W_, H_ = E_[key]
        if key == "sw" and not p.get("LIGHTS"):
            continue
        D.bought_box(nm, [bx0, by0, zt], [bx0 + L_, by0 + W_, zt + H_], mass, color=col, group="core",
                     note=f"on the power deck between its rims, held by zip ties through the deck's slots ({L_:g} x {W_:g} x {H_:g}, E)")
    # flow sensor: a printed cup under the floor's centre cross, the lens on the thrust axis; two ears to the floor's insert bosses
    fl, fw, fh = E_["flow"]; lx, ly = E_["flow_lens"]; bcx, bcy = -lx, -ly
    pk = [bcx - fl / 2 - 0.2, bcy - fw / 2 - 0.2, z0 - fh - 0.2], [bcx + fl / 2 + 0.2, bcy + fw / 2 + 0.2, z0 + 0.1]
    zc_ = pk[0][2] - 2.4
    cup = [G.rbox([pk[0][0] - 2.0, pk[0][1] - 2.0, zc_], [pk[1][0] + 2.0, pk[1][1] + 2.0, z0], 1.0)]
    for sy in (1, -1):
        q = [0.0, sy * E_["flow_ear_y"]]
        ye = pk[1][1] + 1.0 if sy > 0 else pk[0][1] - 1.0
        cup.append(G.hull([G.cyl([0.0, q[1], z0 - 3.0], [0.0, q[1], z0], 6.0, seg=40), G.box([-6.0, ye - 0.5, z0 - 3.0], [6.0, ye + 0.5, z0])]))
        ya_, yb_ = sorted((ye, q[1] - sy * 5.2))   # the gusset stops 5.2 off the screw axis (head room)
        cup.append(G.hull([G.box([-1.5, ye - 0.5, zc_], [1.5, ye + 0.5, z0 - 2.9]), G.box([-1.5, ya_, z0 - 3.0], [1.5, yb_, z0 - 2.9])]))   # gusset
    cut = [G.box(*pk), G.box([pk[0][0] - 3.0, bcy - 3.0, z0 - 4.5], [pk[0][0] + 0.5, bcy + 3.0, z0 + 1.0])]   # pocket, plug notch aft
    cut.append(G.box([-8.0, -6.0, zc_ - 0.1], [8.0, 6.0, pk[0][2] + 0.01]))   # window 16 x 12 (E): the lens's 42 deg cone clears it
    for sy in (1, -1):
        cut.append(G.cyl([0.0, sy * E_["flow_ear_y"], z0 - 4.0], [0.0, sy * E_["flow_ear_y"], z0 + 1.0], 1.7, seg=24))
        add_screw(D, f"flow cup {sy:+d}", "flow", 5, [0.0, sy * E_["flow_ear_y"], z0 - 3.0], [0, 0, -1], "M3 x 8",
                  "Ruthex M3 insert in the floor boss", note="up through the cup's ear")
    D.part("flow cup", G.diff(G.union(cup), cut), role="structure", material="pctg", printed=True, group="core", color="#e8e4da",
           note="the MTF-02P's cup: a 22.4 x 16.4 x 8.2 pocket (walls 2.0, floor 2.4) closed by the floor's centre cross, a 16 x 12 "
                "window under the lens (straight: a chamfer left a feather edge in the floor), a plug notch aft, two ears to the floor's insert bosses (2 x M3 x 8 "
                "from below)")["print_down"] = [0.0, 0.0, 1.0]
    D.bought_box("flow MTF-02P", [bcx - fl / 2, bcy - fw / 2, z0 - fh - 0.1], [bcx + fl / 2, bcy + fw / 2, z0 - 0.1], MASS["flow"],
                 color="#2a9d8f", group="core", note="MTF-02P (board 22 x 16, 8 tall, E) in its cup under the floor's centre cross, "
                                                     "the lens on the thrust axis looking down through the open bottom")
    D.bought_box("wires and plugs", [x0 + 12, -11, z0 + t + 0.5], [x1 - 12, 11, zf - 0.5], MASS["wires"], color="#6c757d", group="core",
                 protect=False, note="80 g as the baseline (E): the core bundle under the Pi; motor leads along the arms")
    for cm in cams_v5(p):
        r = D.part(cm["name"], cam_env(cm), role="bought", material="bought", mass_g=MASS["cam"], protect=True, group="camera",
                   color="#111111", tag="E", note=f"camera at {cm['yaw']:.0f} deg yaw, 10 deg down: the 38 x 38 board (DECXIN 2633V2, "
                   f"P) on its mount's four posts, 4 x M2.5 x 6 self-tapping from the front, lens block 16 x 16 (E)")
        r["at_node"] = cm["node"]


def _elec_bought_old(D, p, C, zsh, zf, xf, xpi):
    x0, x1, w, z0, z1 = C["x0"], C["x1"], C["w"], C["z0"], C["z1"]; t = p.get("CORE_T", 4.0); zs = zsh + 9.0
    D.bought_box("Pi 5 + Active Cooler", [xpi - 42.5, -28, zf], [xpi + 42.5, 28, zf + 21], MASS["pi"], color="#264653", group="core")
    D.bought_box("FC stack (MicoAir743-Lite on 55A 4-in-1)", [xf - 18, -18, zs], [xf + 18, 18, zs + 14], MASS["fc"], color="#1b4332", group="core")
    D.bought_box("ESC cap", [xf - 18, 19, zs], [xf - 6, 25, zs + 9], MASS["esc_cap"], color="#1b4332", group="core")
    D.bought_box("UBEC 5 V", [x0 + 7, -24, zsh + 3.0], [x0 + 25, -8, zsh + 11.0], MASS["ubec"], color="#6c757d", group="core")
    D.bought_box("buck 12 V", [x0 + 9, 8, zsh + 3.0], [x0 + 23, 22, zsh + 9.0], MASS["buck"], color="#6c757d", group="core")
    D.bought_box("RX XR2", [x0 + 28, -6, zsh + 3.0], [x0 + 38, 6, zsh + 6.0], MASS["rx"], color="#6c757d", group="core")
    D.bought_box("flow MTF-02P", [C["x"] - 7.0, -7.0, z0 - 3.0], [C["x"] + 7.0, 7.0, z0], MASS["flow"], color="#2a9d8f", group="core",
                 note="under the core's floor cross at the thrust centre, looking down through the open bottom")
    D.bought_box("wires and plugs", [x0 + 12, -11, z0 + t + 0.5], [x1 - 12, 11, zf - 0.5], MASS["wires"], color="#6c757d", group="core",
                 protect=False, note="80 g as the baseline (E): the core bundle under the Pi; motor leads along the arms")
    for cm in cams_v5(p):
        r = D.part(cm["name"], obox(cm["c"], frame_of(cm["a"]), (10.0, 12.0, 12.0)), role="bought", material="bought", mass_g=MASS["cam"],
                   protect=True, group="camera", color="#111111", tag="E",
                   note=f"camera at {cm['yaw']:.0f} deg yaw, 10 deg down, on mount node {cm['node']} " + ("sunk inside the cage hull, looking out through its wall cell"
                        if p.get("SENSORS_IN") else "outside its wall face, guarded from behind"))
        r["at_node"] = cm["node"]


def _float_pack_v5(D, p):
    # ---- the pack's carrier (behind the core, in the wash-free strip along x) and the floating pack under it: the cartridge's cone
    # boss sits in the carrier's cone seat, two closed TPU 95A bands over the carrier's hooks pull it up; swap: bands off, pack drops
    PK = p["PACK"]; xp = p["XP"]; L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zc0 = zt + 6.0; ct = 4.0; tc = 2.4; Wo = W / 2 + tc; zbk = zt - H
    xa1, xa2 = xp - 36.0, xp + 32.0
    sol = [G.diff(G.rbox([xp - L / 2 - 9.0, -20.0, zc0], [xp + L / 2 + 9.0, 20.0, zc0 + ct], 1.0),
                  [G.rbox([xp - L / 2 + 4.0, -12.0, zc0 - 1], [xa1 - 12.0, 12.0, zc0 + ct + 1], 3.0),
                   G.rbox([xa1 + 8.0, -12.0, zc0 - 1], [xp - 15.0, 12.0, zc0 + ct + 1], 3.0),
                   G.rbox([xp + 15.0, -12.0, zc0 - 1], [xa2 - 12.0, 12.0, zc0 + ct + 1], 3.0),
                   G.rbox([xa2 + 8.0, -12.0, zc0 - 1], [xp + L / 2 + 4.0, 12.0, zc0 + ct + 1], 3.0)])]
    for xa_ in (xa1, xa2):
        sol.append(G.rbox([xa_ - 10.0, -31.0, zc0], [xa_ + 6.0, 31.0, zc0 + ct], 1.0))           # hook station
        for sy in (1, -1):
            ya, yb_ = sorted((sy * 27.0, sy * 31.0))
            sol.append(G.rbox([xa_ - 10.0, ya, zc0 - 7.0], [xa_ - 5.0, yb_, zc0 + 2.0], 0.8))
            sol.append(G.rbox([xa_ - 10.0, ya, zc0 - 7.0], [xa_ + 6.0, yb_, zc0 - 3.0], 0.8))
    sol.append(G.diff(G.cyl([xp, 0, zc0 - 3.4], [xp, 0, zc0 + ct], 13.0, 9.0), [G.cyl([xp, 0, zc0 - 3.8], [xp, 0, zc0 - 0.5], 9.75, 5.0)]))
    for n, v in D.nodes.items():
        if v["body"] == "carrier":
            sol.append(bn(D, n, p))
    D.part("pack carrier", G.diff(G.union(sol), _rebore(D, "carrier", [])), role="structure", material="pctg", printed=True,
           group="carrier", color="#e8e4da", note="the pack's carrier behind the core: cone seat, two pairs of band hooks, four rod hubs")
    cart = G.union([
        G.diff(G.rbox([xp - L / 2 - tc, -Wo, zt], [xp + L / 2 + tc, Wo, zt + tc], 1.0),
               [G.rbox([xa_, -W / 2 + 7, zt - 1], [xb_, W / 2 - 7, zt + tc + 1], 3.0) for xa_, xb_ in
                ((xp - L / 2 + 8, xp - 16.0), (xp + 16.0, xp + L / 2 - 8))]),
        G.cyl([xp, 0, zt], [xp, 0, zc0 - 1.0], 12.5, 5.2),
        G.diff(G.rbox([xp - L / 2 - tc, -Wo, zbk - tc], [xp + L / 2 + tc, Wo, zbk], 1.0),
               [G.rbox([xp - L / 2 + 10, -W / 2 + 7, zbk - tc - 1], [xp + L / 2 - 10, W / 2 - 7, zbk + 1], 3.0)]),
    ] + [G.rbox([xp + sx * (L / 2) + (0 if sx > 0 else -tc), -Wo, zbk - tc], [xp + sx * (L / 2) + (tc if sx > 0 else 0), Wo, zt + tc], 0.8)
         for sx in (1, -1)])
    cart = G.diff(cart, [G.rbox([xp + sx * (L / 2 + tc / 2) - 2.0, -W / 2 + 6, zbk + 8], [xp + sx * (L / 2 + tc / 2) + 2.0, W / 2 - 6, zt - 8], 2.0)
                         for sx in (1, -1)])
    D.part("pack cartridge", cart, role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
           note="the pack's sled: top frame with the cone boss, sole, end walls; one strap round it")
    zb_in, zb_out = zbk - tc, zbk - 2 * tc
    for xa_, nm in ((xa2, "fore"), (xa1, "aft")):
        band = G.diff(G.rbox([xa_ - 4.0, -33.4, zb_out], [xa_ + 4.0, 33.4, zc0 - 0.3], 1.0),
                      [G.rbox([xa_ - 5.0, -31.0, zb_in], [xa_ + 5.0, 31.0, zc0 - 2.7], 0.5)])
        D.part(f"TPU band {nm}", band, role="structure", material="tpu", printed=True, group="pack band", color="#3a7bd5",
               note="closed TPU 95A loop 2.4 x 8: under the sole, up both sides, over the carrier's two hooks (preload E)")
    D.bought_box("battery Zeee 4S 5200", [xp - L / 2, -W / 2, zbk], [xp + L / 2, W / 2, zt], MASS["pack"], color="#2d6a4f",
                 group="pack", tag="M", protect=False, note="138 x 47 x 48, 475 g (brief); the swap part: drops out of the open bottom")
    D.parts[-1]["swap"] = True
    strap = G.diff(G.box([xp + 14.5, -Wo - 1.5, zbk - tc - 1.5], [xp + 21.5, Wo + 1.5, zt + tc + 1.5]),
                   [G.box([xp + 13.5, -Wo, zbk - tc], [xp + 22.5, Wo, zt + tc])])
    D.part("pack strap", strap, role="bought", material="bought", mass_g=5.0, protect=False, group="pack", color="#555555", tag="E",
           note="hook-and-loop strap round the pack and its sled (E)")
    D.parts[-1]["swap"] = True


LATCH = dict(arm_x=6.0, arm_y0=26.5, arm_t=3.0, lip=1.8, lip_dz=-42.0, gap=0.4, cheek_t=2.4, cheek_x=9.0, cheek_dz=-46.5,
             tab_dz=-54.4, xt_h=16.0, xt_w=8.2, xt_l=15.6, flange=(12.1, 27.1, 3.0), screw=20.5)   # *_dz: from the pack's top


def _latch_pack_v5(D, p):
    """fast swap (Spark 2 Dec): the pack lives in its own cartridge (strapped once, stays on through charges) whose front end wall
    clamps the pack's own XT60 plug facing up. The cartridge goes up into the carrier from below, centred by the cone boss and two
    cheeks (short rails), the plug mates blind with an XT60E1-M panel mount under the carrier's front tab, and two PCTG cantilever
    arms on the cartridge snap their lips into the cheeks' windows. Swap: squeeze the two thumb tabs under the pack, pull down;
    push the next one up until both click. A rigid latch: no float (a floating pack would pull its own plug)."""
    PK = p["PACK"]; xp = p["XP"]; L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zc0 = zt + p.get("CARRIER_DZ", 6.0); ct = 4.0; tc = 2.4; Wo = W / 2 + tc; zbk = zt - H; Q = LATCH
    ax, ay0, at, lip = Q["arm_x"], Q["arm_y0"], Q["arm_t"], Q["lip"]
    ay1 = ay0 + at; cy0 = ay1 + Q["gap"]; cy1 = cy0 + Q["cheek_t"]; cx = Q["cheek_x"]
    zl = zt + Q["lip_dz"]; zw0, zw1 = zl - 0.3, zl + 5.0               # the lip's flat catch face, the cheek's window
    zch, ztb = zt + Q["cheek_dz"], zt + Q["tab_dz"]                     # cheeks' bottom, thumb tabs' bottom
    se = -1.0 if p.get("PLUG_END", "front") == "rear" else 1.0          # the end wall that carries the plug
    xe = xp + se * (L / 2 + tc)                                         # that end wall's outer face
    xc = xe + se * (2.4 + Q["xt_w"] / 2)                                # the plug's centre (long side along y)
    zm = zc0 - Q["flange"][2]                                           # the mating plane: the panel flange's underside
    fx, fy, ft = Q["flange"]
    # ---- carrier: spine plate, cone seat, the cheek yoke, the front tab with the panel mount, its rod hubs
    xs0 = xp - L / 2 - p.get("SPINE_R", 9.0)                           # the spine's rear end (SPINE_R: past the pack's rear end;
    xs1 = xp + L / 2 + 2.0                                              # with the plug at the front only the KR hubs need it)
    sol = [G.diff(G.rbox([xs0, -20.0, zc0], [xs1, 20.0, zc0 + ct], 1.0),
                  [G.rbox([max(xp - L / 2 + 4.0, xs0 + 5.0), -12.0, zc0 - 1], [xp - cx - 6.0, 12.0, zc0 + ct + 1], 3.0),
                   G.rbox([xp + cx + 6.0, -12.0, zc0 - 1], [xp + L / 2 - 4.0, 12.0, zc0 + ct + 1], 3.0)]),
           G.rbox([xp - cx, -cy1, zc0], [xp + cx, cy1, zc0 + ct], 1.0),                                          # yoke over the cheeks
           G.diff(G.cyl([xp, 0, zc0 - 3.4], [xp, 0, zc0 + ct], 13.0, 9.0), [G.cyl([xp, 0, zc0 - 3.8], [xp, 0, zc0 - 0.5], 9.75, 5.0)])]
    if "KC" in D.nodes:
        sol.append(G.rbox([kc_x(p) - 4.0, -20.0, zc0], [kc_x(p) + 4.0, 20.0, zc0 + ct], 1.0))   # KC's bar
    ta0, tb0 = sorted((xp + se * (L / 2 - 2.0), xc + se * (fx / 2 + 3.0)))
    win = [G.rbox([xc - Q["xt_w"] / 2 - 0.2, -Q["xt_l"] / 2 - 0.2, zc0 - 1], [xc + Q["xt_w"] / 2 + 0.2, Q["xt_l"] / 2 + 0.2, zc0 + ct + 1], 0.5)]
    tab = G.diff(G.rbox([ta0, -16.0, zc0], [tb0, 16.0, zc0 + ct], 1.0),
                 win + [G.cyl([xc, sy * Q["screw"] / 2, zc0 - 1], [xc, sy * Q["screw"] / 2, zc0 + ct + 1], 1.6) for sy in (1, -1)])
    sol.append(tab)
    for sy in (1, -1):
        ya, yb_ = sorted((sy * cy0, sy * cy1))
        cheek = G.diff(G.rbox([xp - cx, ya, zch], [xp + cx, yb_, zc0 + 1.0], 1.0),
                       [G.box([xp - ax - 0.5, ya - 1, zw0], [xp + ax + 0.5, yb_ + 1, zw1])])                   # the catch window
        ra, rb = sorted((sy * (ay0 + 0.3), sy * cy0))
        ribs = [G.rbox([xp + sx * (ax + Q["gap"]) + (0 if sx > 0 else -2.4), ra - (0.5 if sy < 0 else 0), zch],
                       [xp + sx * (ax + Q["gap"]) + (2.4 if sx > 0 else 0), rb + (0.5 if sy > 0 else 0), zt - 0.5], 0.5) for sx in (1, -1)]
        sol += [cheek] + ribs
    for n, v in D.nodes.items():
        if v["body"] == "carrier":
            sol.append(bn(D, n, p))
            q = D.nodes[n]["p"]
            wf, wr = p.get("HUB_WEB", (0.0, 0.0))                       # HUB_WEB (L2 mount): a 3 mm web over each rail / lug, so a hub
            sg = np.sign(q[1])                                          # held out past the plate is not on a bare 4 mm strip
            if abs(q[1]) > 18.0:                                        # a hub out past the plate's rail: a lug back to it
                sol.append(G.rbox([q[0] - 6.0, min(q[1], sg * 14.0), zc0], [q[0] + 6.0, max(q[1], sg * 14.0), zc0 + ct], 1.0))
                if wr > 0 and not n.startswith("KF"):
                    sol.append(G.rbox([q[0] - 1.5, min(q[1], sg * 14.0), zc0 + ct - 0.5], [q[0] + 1.5, max(q[1], sg * 14.0), zc0 + ct + wr], 0.8))
            if n.startswith("KF") and q[0] > xs1 - 3.0:                 # KF_AT (L2 mount): a front hub ahead of the spine, on a rail
                ya, yb_ = sorted((sg * 12.0, q[1]))                       # from the spine (the tab's side) up to its lug
                sol.append(G.rbox([xs1 - 3.0, ya, zc0], [q[0], yb_, zc0 + ct], 1.0))
                if wf > 0:
                    ya, yb_ = sorted((sg * 12.0, sg * 15.0))
                    sol.append(G.rbox([xs1 - 3.0, ya, zc0 + ct - 0.5], [q[0] - 4.0, yb_, zc0 + ct + wf], 0.8))
    D.part("pack carrier", G.diff(G.union(sol), _rebore(D, "carrier", win)), role="structure", material="pctg", printed=True,   # the cups'
           group="carrier", color="#e8e4da",                                                                                 # window through the spine too
           note="the pack's carrier behind the core: cone seat, two cheeks with catch windows and guide ribs (the short rails), the "
                f"{'rear' if se < 0 else 'front'} tab with the XT60E1-M panel mount (2 x M3, 20.5 apart), its rod hubs. Printed on "
                "its side (y down): the spine's bending under the L2's nod, the KF rail and webs, and the cheeks' pull from the "
                "cartridge all run along the layers")["print_down"] = [0.0, 1.0, 0.0]
    D.bought_box("XT60E1-M panel mount", [xc - fx / 2, -fy / 2, zm], [xc + fx / 2, fy / 2, zc0], 5.0, color="#e9c46a", group="carrier",
                 protect=False, note="male panel mount (dimensions.md M: flange 27.1 x 12.1 x 3.0, screws 20.5): flange under the tab")
    D.bought_box("XT60E1-M cups and leads", [xc - Q["xt_w"] / 2, -Q["xt_l"] / 2, zc0], [xc + Q["xt_w"] / 2, Q["xt_l"] / 2, zc0 + 9.0], 0.0,
                 color="#e9c46a", group="carrier", protect=False, note="solder cups through the tab's window; the 12 AWG pair runs forward to the core (mass in the wiring)")
    # ---- cartridge: top frame with the cone boss, sole, end walls, the plug clamp, two snap arms
    cart = [G.diff(G.rbox([xp - L / 2 - tc, -Wo, zt], [xp + L / 2 + tc, Wo, zt + tc], 1.0),
                   [G.rbox([xa_, -W / 2 + 7, zt - 1], [xb_, W / 2 - 7, zt + tc + 1], 3.0) for xa_, xb_ in
                    ((xp - L / 2 + 8, xp - 16.0), (xp + 16.0, xp + L / 2 - 8))]
                   + [G.cyl([xp, 0, zt - 1.0], [xp, 0, zt + tc + 1.0], 6.6, 6.6)]),     # the boss's bore opens through the frame
            G.diff(G.cyl([xp, 0, zt + 1.0], [xp, 0, zc0 - 3.7], 9.0, 9.0), [G.cyl([xp, 0, zt - 1.0], [xp, 0, zc0 - 5.0], 6.6, 6.6)]),   # (no sealed void); wall 2.4, the bore stops 1.3 under the cap
            G.cyl([xp, 0, zc0 - 3.7], [xp, 0, zc0 - 1.0], 9.2, 5.2),   # the boss: a 2.4-wall column, closed 1.3 under a 2.7 cone cap in the
                                                                       # carrier's seat (no lump on the 2.4 frame: solid check)
            G.diff(G.rbox([xp - L / 2 - tc, -Wo, zbk - tc], [xp + L / 2 + tc, Wo, zbk], 1.0),
                   [G.rbox([xp - L / 2 + 10, -W / 2 + 7, zbk - tc - 1], [xp + L / 2 - 10, W / 2 - 7, zbk + 1], 3.0)])]
    cart += [G.rbox([xp + sx * (L / 2) + (0 if sx > 0 else -tc), -Wo, zbk - tc], [xp + sx * (L / 2) + (tc if sx > 0 else 0), Wo, zt + tc], 0.8)
             for sx in (1, -1)]
    zpk0 = zm - Q["xt_h"]                                               # plug: z zm - 16 .. zm, its mating face up
    ca0, cb0 = sorted((xe - se * tc, xc + se * (Q["xt_w"] / 2 + 2.4)))   # over the end wall's full thickness, 12 mm down its face
    clamp = G.diff(G.rbox([ca0, -Q["xt_l"] / 2 - 2.4, min(zpk0 - 2.4, zt - 12.0)], [cb0, Q["xt_l"] / 2 + 2.4, zm - 5.0], 0.8),
                   [G.box([xc - Q["xt_w"] / 2 - 0.15, -Q["xt_l"] / 2 - 0.15, zpk0], [xc + Q["xt_w"] / 2 + 0.15, Q["xt_l"] / 2 + 0.15, zm]),
                    G.box([xc - 3.0, -5.5, min(zpk0 - 2.4, zt - 12.0) - 1.0], [xc + 3.0, 5.5, zpk0 + 0.1])])   # pocket, lead slot
    cart.append(clamp)
    for sy in (1, -1):
        ya, yb_ = sorted((sy * ay0, sy * ay1))
        la, lb = sorted((sy * (Wo - 1.0), sy * ay1))
        cart.append(G.rbox([xp - ax, la, zt], [xp + ax, lb, zt + tc], 0.8))                                        # root lug
        cart.append(G.rbox([xp - ax, ya, ztb + 2.0], [xp + ax, yb_, zt + tc], 0.8))                                 # the arm
        l0, l1 = sorted((sy * ay1, sy * (ay1 + lip)))
        cart.append(G.hull([G.box([xp - ax, ya, zl], [xp + ax, l1 if sy > 0 else yb_, zl + 1.4]) if sy > 0 else
                            G.box([xp - ax, l0, zl], [xp + ax, yb_, zl + 1.4]),
                            G.box([xp - ax, ya, zl + 1.4 + lip - 0.1], [xp + ax, yb_, zl + 1.4 + lip])]))            # lip, 45 deg lead-in
        ta, tb = sorted((sy * ay0, sy * ay1))                                                                     # as thick as the arm
        cart.append(G.rbox([xp - ax - 2.0, ta, ztb], [xp + ax + 2.0, tb, ztb + 7.0], 1.0))                         # thumb tab
    D.part("pack cartridge", G.union(cart), role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
           note="the pack's own sled (one per pack, stays on through charges): top frame with the cone boss, sole, end walls, the "
                f"plug clamp on the {'rear' if se < 0 else 'front'} wall (the pack's XT60 pressed in, mating face up, lead out the slot), two 3.0 x 12 PCTG snap "
                "arms with 1.8 mm lips and thumb tabs under the sole; one strap holds the pack in it")
    D.bought_box("XT60 plug (pack's own)", [xc - Q["xt_w"] / 2, -Q["xt_l"] / 2, zpk0], [xc + Q["xt_w"] / 2, Q["xt_l"] / 2, zm], 0.0,
                 color="#e9c46a", group="pack", protect=False, note="the pack's own XT60 (in its 475 g), in the cartridge's clamp")
    D.parts[-1]["swap"] = True
    D.bought_box("battery Zeee 4S 5200", [xp - L / 2, -W / 2, zbk], [xp + L / 2, W / 2, zt], MASS["pack"], color="#2d6a4f",
                 group="pack", tag="M", protect=False, note="138 x 47 x 48, 475 g (brief); the swap part: drops out of the open bottom")
    D.parts[-1]["swap"] = True
    strap = G.diff(G.box([xp + 14.5, -Wo - 1.5, zbk - tc - 1.5], [xp + 21.5, Wo + 1.5, zt + tc + 1.5]),
                   [G.box([xp + 13.5, -Wo, zbk - tc], [xp + 22.5, Wo, zt + tc])])
    D.part("pack strap", strap, role="bought", material="bought", mass_g=5.0, protect=False, group="pack", color="#555555", tag="E",
           note="hook-and-loop strap round the pack and its sled (E): threaded once per pack, never on the drone")
    D.parts[-1]["swap"] = True


STRAP = dict(w=20.0, t=1.5, mass_g=8.0, at=(-46.0, -10.0), bar=24.0, wall=3.0, foot=8.0, gap=0.5, gt=4.0, gd=12.0,
             claw=20.0, ret=6.0, ret_t=5.0, ret_top=4.0, pad=2.0, rs_x=10.0, rs_y=(14.0, 22.0), rs_lap=8.0, cap_N=450.0, win_y=8.0)
# x from the pack's centre, z from its top. The two straps sit clear of the KR lugs (x -34 .. -22) and the KC hub (x +6 on): one
# behind the KR lugs, one between them and KC. The rear stop is its own small print bonded under the aft bar: on the carrier it
# would take it to 187 mm (the bed is 180). Holds (E): guides 4 thick, about 300 N each off the wall's end; returns 5 thick,
# about 600 N each; the rear stop's two 10 x 8 posts about 260 N each; the straps about 400 N each downward (2 legs x 200 N of
# hook-and-loop grip, 20 x 100 overlap). The frame model takes 450 N (the rear stop's pair, the weakest positive hold) every way


def _strap_pack_v5(D, p):
    """velcro pack (Spark 3 Dec: "lets just make it use a valcro streap and slide in from under"): the bare pack goes up from below
    into the carrier, between side guides, until its top meets two TPU anti-slip pads under the strap bars' feet, its front corners
    the front claws' returns and its rear face the bonded rear stop; two 20 mm hook-and-loop straps (20 x 450, threaded once round
    the bars, they stay on the drone) close under it. The pack's own lead plugs into the XT60E1-M panel mount under the carrier's
    front tab by hand, from below. Holds: up the bars' feet, sideways the guides, forward the returns, back the rear stop, down the
    straps (E)."""
    PK = p["PACK"]; xp = p["XP"]; L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zc0 = zt + p.get("CARRIER_DZ", 6.0); ct = 4.0; zbk = zt - H; Q = LATCH; S = STRAP
    yi = W / 2 + S["gap"]; yo = yi + S["gt"]                            # the guides' inner and outer faces
    bars = [(xp + a_ - S["bar"] / 2, xp + a_ + S["bar"] / 2) for a_ in S["at"]]   # the saddle: a bar over each strap
    xa, xb = bars[0][0], bars[-1][1]
    xf = xp + L / 2 + S["gap"]                                          # the returns' back face (the pack's front face + gap)
    xe = xp + L / 2 + 2.4                                               # as the latch: the plug's tab ahead of the pack
    xc = xe + 2.4 + Q["xt_w"] / 2
    zm = zc0 - Q["flange"][2]; fx, fy, ft = Q["flange"]
    xs0 = xp - L / 2 - p.get("SPINE_R", 9.0); xs1 = xp + L / 2 + 2.0
    fcore = bool(p.get("PACK_FRONT_CORE"))                              # V2 (row 29 B): the pack's front tucks under the raised core: the
    if fcore:                                                           # carrier ends 3 behind the core, its front claws, returns and the
        xs1 = min(xs1, core_v5(p)["x0"] - 3.0)                          # XT60W sleeve hang from the core's floor (v2.core_v2)
    wy_ = S["win_y"]                                                    # the spine's windows stop short of the KM hubs (y 16)
    win = [G.rbox([xb + 4.0, -wy_, zc0 - 1], [min(xp + L / 2 - 4.0, xs1 - 5.0), wy_, zc0 + ct + 1], 3.0)]
    if xa - 4.0 - max(xp - L / 2 + 4.0, xs0 + 5.0) > 8.0:
        win.append(G.rbox([max(xp - L / 2 + 4.0, xs0 + 5.0), -wy_, zc0 - 1], [xa - 4.0, wy_, zc0 + ct + 1], 3.0))
    sol = [G.diff(G.rbox([xs0, -20.0, zc0], [xs1, 20.0, zc0 + ct], 1.0), win)]
    for b0_, b1_ in bars:                                              # each bar: its top, a wall down its middle with a foot (the
        xm_ = (b0_ + b1_) / 2                                          # pad under it), the side guides
        sol.append(G.rbox([b0_, -yo, zc0], [b1_, yo, zc0 + ct], 1.0))
        sol.append(G.rbox([xm_ - S["wall"] / 2, -yo, zt + S["pad"] + 3.0], [xm_ + S["wall"] / 2, yo, zc0 + 1.0], 0.8))
        sol.append(G.rbox([xm_ - S["foot"] / 2, -W / 2 + 1.5, zt + S["pad"]], [xm_ + S["foot"] / 2, W / 2 - 1.5, zt + S["pad"] + 3.0], 0.8))
        for sy in (1, -1):
            ya, yb_ = sorted((sy * yi, sy * yo))
            sol.append(G.rbox([b0_, ya, zt - S["gd"]], [b1_, yb_, zc0 + 1.0], 0.8))
    if "KC" in D.nodes:
        sol.append(G.rbox([kc_x(p) - 4.0, -20.0, zc0], [kc_x(p) + 4.0, 20.0, zc0 + ct], 1.0))
    ta0, tb0 = sorted((xp + L / 2 - 2.0, xc + fx / 2 + 3.0))
    if fcore:
        xwin = []
    elif not p.get("ELEC"):
        xwin = [G.rbox([xc - Q["xt_w"] / 2 - 0.2, -Q["xt_l"] / 2 - 0.2, zc0 - 1], [xc + Q["xt_w"] / 2 + 0.2, Q["xt_l"] / 2 + 0.2, zc0 + ct + 1], 0.5)]
        sol.append(G.diff(G.rbox([ta0, -16.0, zc0], [tb0, 16.0, zc0 + ct], 1.0),
                          xwin + [G.cyl([xc, sy * Q["screw"] / 2, zc0 - 1], [xc, sy * Q["screw"] / 2, zc0 + ct + 1], 1.6) for sy in (1, -1)]))
    else:                                                # ELEC (Spark bought Amass XT60W pairs, 3 Dec): no panel mount; the XT60W-M's
        xw_, xl_, xh_ = ELEC["xt60w"]; dp_ = ELEC["xt60w_depth"]; ww_, wl_ = ELEC["xt60w_win"]   # body in a pocket sleeve under the tab
        xwin = [G.box([xc - xw_ / 2, -xl_ / 2, zc0 - dp_ - 1.0], [xc + xw_ / 2, xl_ / 2, zc0]),    # (slide fit 8.7 x 16.1, E), bonded
                G.rbox([xc - ww_ / 2, -wl_ / 2, zc0 - 1.0], [xc + ww_ / 2, wl_ / 2, zc0 + ct + 1.0], 1.0)]   # the solder cups' window
        sol.append(G.rbox([ta0, -16.0, zc0], [tb0, 16.0, zc0 + ct], 1.0))
        sol.append(G.rbox([xc - xw_ / 2 - 2.4, -xl_ / 2 - 2.4, zc0 - dp_], [xc + xw_ / 2 + 2.4, xl_ / 2 + 2.4, zc0 + 0.5], 1.0))
    for sy in ((1, -1) if not fcore else ()):
        ya, yb_ = sorted((sy * yi, sy * yo))
        ca = xp + L / 2 - S["claw"]
        sol.append(G.rbox([ca, ya, zt - S["gd"]], [xf + S["ret_t"], yb_, zc0 + 1.0], 0.8))                     # front claw
        ra, rb = sorted((sy * (W / 2 - S["ret"]), sy * yo))
        sol.append(G.rbox([xf, ra, zt - S["gd"]], [xf + S["ret_t"], rb, zt - S["ret_top"]], 0.8))              # its return
        la, lb = sorted((sy * 14.0, sy * yo))
        sol.append(G.rbox([ca, la, zc0], [xf + S["ret_t"], lb, zc0 + ct], 1.0))                                # the claw's lug
    for n, v in D.nodes.items():
        if v["body"] == "carrier":
            sol.append(bn(D, n, p))
            q = D.nodes[n]["p"]
            wf, wr = p.get("HUB_WEB", (0.0, 0.0)); sg = np.sign(q[1])
            if abs(q[1]) > 18.0:
                sol.append(G.rbox([q[0] - 6.0, min(q[1], sg * 14.0), zc0], [q[0] + 6.0, max(q[1], sg * 14.0), zc0 + ct], 1.0))
                if wr > 0 and not n.startswith("KF"):
                    sol.append(G.rbox([q[0] - 1.5, min(q[1], sg * 14.0), zc0 + ct - 0.5], [q[0] + 1.5, max(q[1], sg * 14.0), zc0 + ct + wr], 0.8))
            if n.startswith("KF") and q[0] > xs1 - 3.0:
                ya, yb_ = sorted((sg * 12.0, q[1]))
                sol.append(G.rbox([xs1 - 3.0, ya, zc0], [q[0], yb_, zc0 + ct], 1.0))
                if wf > 0:
                    ya, yb_ = sorted((sg * 12.0, sg * 15.0))
                    sol.append(G.rbox([xs1 - 3.0, ya, zc0 + ct - 0.5], [q[0] - 4.0, yb_, zc0 + ct + wf], 0.8))
    D.part("pack carrier", G.diff(G.union(sol), _rebore(D, "carrier", xwin)), role="structure", material="pctg", printed=True,
           group="carrier", color="#e8e4da",
           note="the pack's carrier behind the core: spine plate, two strap bars (each a wall with a foot over the pack's top and "
                "side guides) the straps loop round, front claws whose returns stop the pack's front corners, the front tab with the "
                "XT60E1-M panel mount (2 x M3, 20.5 apart), its rod hubs. Printed on its side (y down): the plate's bending under the "
                "L2's nod, the guides' and walls' bending and the straps' pull all run along the layers")["print_down"] = [0.0, 1.0, 0.0]
    xr = xp - L / 2 - S["gap"]                                          # the rear stop: two posts on the pack's rear face, two arms
    rs = []                                                             # forward under the aft bar, bonded to its underside
    for sy in (1, -1):
        ya, yb_ = sorted((sy * S["rs_y"][0], sy * S["rs_y"][1]))
        rs.append(G.rbox([xr - S["rs_x"], ya, zt - S["gd"]], [xr, yb_, zc0 - 0.05], 1.0))
        rs.append(G.rbox([xr - S["rs_x"], ya, zc0 - 4.0], [bars[0][0] + S["rs_lap"], yb_, zc0 - 0.05], 1.0))
    rs.append(G.rbox([xr - S["rs_x"], -S["rs_y"][1], zc0 - 4.0], [xr, S["rs_y"][1], zc0 - 0.05], 1.0))   # the posts' cross tie
    D.part("pack rear stop", G.union(rs), role="structure", material="pctg", printed=True, group="carrier", color="#e8e4da",
           note="the pack's rear stop: two 10 x 8 posts on its rear face tied across their tops, their arms bonded (epoxy) 8 mm under "
                "the aft strap bar; its own print, since on the carrier it would make that 187 mm long. Printed on its side, so the "
                "posts' bending and the arms' pull run along the layers")["print_down"] = [0.0, 1.0, 0.0]
    for (b0_, b1_), nm in zip(bars, ("aft", "fore")):
        fa = (b0_ + b1_) / 2 - S["foot"] / 2
        D.part(f"anti-slip pad {nm}", G.box([fa, -W / 2 + 1.5, zt], [fa + S["foot"], W / 2 - 1.5, zt + S["pad"]]), role="structure",
               material="tpu", printed=True, group="carrier", color="#3a7bd5",
               note="TPU 95A strip 2 mm under a strap bar's foot: the pack's top grips it")["print_down"] = [0.0, 0.0, 1.0]
    if not p.get("ELEC"):
        D.bought_box("XT60E1-M panel mount", [xc - fx / 2, -fy / 2, zm], [xc + fx / 2, fy / 2, zc0], 5.0, color="#e9c46a", group="carrier",
                     protect=False, note="male panel mount (dimensions.md M: flange 27.1 x 12.1 x 3.0, screws 20.5): flange under the tab, "
                                         "the pack's lead plugs in from below by hand")
        D.bought_box("XT60E1-M cups and leads", [xc - Q["xt_w"] / 2, -Q["xt_l"] / 2, zc0], [xc + Q["xt_w"] / 2, Q["xt_l"] / 2, zc0 + 9.0], 0.0,
                     color="#e9c46a", group="carrier", protect=False, note="solder cups through the tab's window; the 12 AWG pair runs forward to the core (mass in the wiring)")
        zpk0 = zm - Q["xt_h"]
        D.bought_box("XT60 plug (pack's own)", [xc - Q["xt_w"] / 2, -Q["xt_l"] / 2, zpk0], [xc + Q["xt_w"] / 2, Q["xt_l"] / 2, zm], 0.0,
                     color="#e9c46a", group="pack", protect=False, note="the pack's own XT60 on its lead (in its 475 g), pushed up into the panel mount")
    else:
        xw_, xl_, xh_ = ELEC["xt60w"]
        zx_ = core_v5(p)["z0"] if fcore else zc0                       # (fcore: its sleeve under the core's floor, v2.core_v2)
        D.bought_box("XT60W-M (drone side)", [xc - xw_ / 2, -xl_ / 2, zx_ - xh_], [xc + xw_ / 2, xl_ / 2, zx_], 4.5, color="#e9c46a",
                     group="core" if fcore else "carrier", protect=False,
                     note=f"Amass XT60W male (on hand): its body bonded (J-B Weld) {ELEC['xt60w_depth']:g} deep in the "
                          + ("core floor's pocket sleeve, just ahead of the pack's front" if fcore else "tab's pocket sleeve")
                          + ", open end down; the 12 AWG pair up through the window to the core")
        D.bought_box("XT60W-F plug (pack's own)", [xc - xw_ / 2, -xl_ / 2, zx_ - xh_ - 12.0], [xc + xw_ / 2, xl_ / 2, zx_ - xh_], 0.0,
                     color="#e9c46a", group="pack", protect=False, note="the pack's XT60W female on its lead (in its 475 g), pushed up "
                                                                       "onto the drone's by hand")
        zm = zx_ - xh_
    D.parts[-1]["swap"] = True
    D.bought_box("battery Zeee 4S 5200", [xp - L / 2, -W / 2, zbk], [xp + L / 2, W / 2, zt], MASS["pack"], color="#2d6a4f",
                 group="pack", tag="M", protect=False, note="138 x 47 x 48, 475 g (brief); the swap part: straps open, it drops out of the open bottom")
    D.parts[-1]["swap"] = True
    t_ = S["t"]; paths = {}
    for xs_, nm in zip(S["at"], ("aft", "fore")):
        x_ = xp + xs_; w2 = S["w"] / 2; ztop_ = zc0 + ct + t_ / 2 + 0.1; yo_ = yo + t_ / 2 + 0.1; ys_ = W / 2 + t_ / 2 + 0.1
        zg = zt - S["gd"]; zbt = zbk - t_ / 2 - 0.1
        pts = [[x_, 0.0, ztop_], [x_, yo_, ztop_], [x_, yo_, zg - 1.5], [x_, ys_, zg - 5.5], [x_, ys_, zbt], [x_, -ys_, zbt],
               [x_, -ys_, zg - 5.5], [x_, -yo_, zg - 1.5], [x_, -yo_, ztop_], [x_, 0.0, ztop_]]       # past the guides' feet, then in
        segs = [G.hull([G.box([x_ - w2, a[1] - t_ / 2, a[2] - t_ / 2], [x_ + w2, a[1] + t_ / 2, a[2] + t_ / 2]),
                        G.box([x_ - w2, b[1] - t_ / 2, b[2] - t_ / 2], [x_ + w2, b[1] + t_ / 2, b[2] + t_ / 2])])
                for a, b in zip(pts[:-1], pts[1:])]
        D.part(f"velcro strap {nm}", G.union(segs), role="bought", material="bought", mass_g=S["mass_g"], protect=False, group="carrier",
               color="#555555", tag="E", note="20 x 450 hook-and-loop strap (to buy, E 8 g): threaded once round its bar, it stays on the "
                                               "drone; opened for a swap, closed under the pack with about 100 mm of overlap")
        paths[nm] = [[round(float(c), 2) for c in q] for q in pts]
    D.extra["strap"] = dict(paths=paths, pack=[[xp - L / 2, -W / 2, zbk], [xp + L / 2, W / 2, zt]], xt60=[round(float(xc), 2), 0.0, round(float(zm), 2)],
                            bars=[[[b0_, -yo], [b1_, -yo], [b1_, yo], [b0_, yo]] for b0_, b1_ in bars],
                            claws=[[[xp + L / 2 - S["claw"], sy * yi], [xf + S["gt"], sy * yi], [xf + S["gt"], sy * yo], [xp + L / 2 - S["claw"], sy * yo]]
                                   for sy in (1, -1)],
                            returns=[[[xf, sy * (W / 2 - S["ret"])], [xf + S["gt"], sy * (W / 2 - S["ret"])], [xf + S["gt"], sy * yo], [xf, sy * yo]]
                                     for sy in (1, -1)])


# ------------------------------------------------------------------------------------------------------------------ electronics mounts
# Spark 3 Dec: "yes we need to make sure all the electronics are actually mountable". ELEC: every bought part gets a drawn mount
# (screws with their head room, heat-set inserts or blind self-tapping pilots in PCTG, standoffs, clips, or a seat with zip-tie
# slots). Every screw is listed in D.extra["screws"] with its seat, axis and assembly stage; duet/overseer/screws.py probes its head
# room and a straight 60 mm tool path on the built meshes, with only the parts fitted before it in place. Maker numbers from
# dimensions.md M / A (tag spec / P); the rest E and listed in NOTES.md "Electronics mounts (Spark 3 Dec)".
SCREWS = {"M3": dict(head_d=5.5, head_h=3.0, washer_d=9.0, washer_t=0.8),       # ISO 4762 head; M3 x 9 x 0.8 washer (3 Dec)
          "M2.5": dict(head_d=4.5, head_h=2.5, washer_d=6.0, washer_t=1.0),     # nylon washer Ø6 x 1.0 (parts list, E)
          "M2": dict(head_d=3.5, head_h=1.3, washer_d=8.0, washer_t=0.6)}       # ISO 7380 button head, washer 8 x 0.6 (bumpers, E)
SCREW_G = {"M3 x 6": 0.62, "M3 x 8": 0.75, "M3 x 10": 0.85, "M3 x 18": 1.25, "M3 x 20": 1.35, "M3 x 30": 1.90, "M2.5 x 6": 0.40, "M2.5 x 8": 0.45, "M2 x 4": 0.15}   # E, steel
PART_G = dict(insert=0.30, washer=0.30, tie=0.30, standoff=0.90)   # E: Ruthex M3, M3 washer, 100 mm zip tie, M2.5 x 8 F-F brass
INS = dict(d=4.0, depth=6.7)            # Ruthex M3 (dimensions.md M: hole Ø4.0, OD 4.6 x 5.7, depth >= L + 1)
PILOT25 = dict(d=2.2, depth=5.4)        # M2.5 self-tapping into PCTG, blind (E)
MOTOR_PLATE = dict(t=3.0, r_disc=15.5, r_lug=21.0, lug_w=12.0, hole=3.4, r16=8.0, r19=9.5, shaft=10.0, boss_d=12.0, rib_d=6.0)
ELEC = dict(
    pi_xh=-11.0, pi_y=24.5, pi_dx=58.0, pi_so=8.0,          # Pi 5: holes 58 x 49 (parts list, M: Pi 5); board x -43.5 .. 41.5, USB end
    # forward: the board and its ports pass between the corner pillars (x +-44) when it slides in from the side; M2.5 x 8 F-F standoffs
    pi_board=(85.0, 56.0, 1.6), pi_cooler=(63.5, 42.5, 13.7), pi_ports=(22.0, 53.0, 16.0),   # E (Raspberry Pi drawing, typical)
    fc_x=21.0, fc_pat=30.5, fc_post_d=10.0, fc_post_h=4.5,    # MicoAir743-Lite 30.5 (spec); posts on two 15 wide shelf bars,
    # 4.5 tall so the stack's top clears the core's top ring by 1.0 as it slides in from the right (the RC legs close the top)
    esc=(44.0, 43.5, 5.2), stack_h=17.5,                      # 55A 4-in-1 E; FC + ESC stack 17.5 tall (spec, MicoAir drawing)
    deck_x=(-44.0, 0.75),                                     # power deck: the shelf between the rear ring and the FC's rear bar
    ubec=(9.0, 45.0, 20.0), ubec_at=(-41.0, -22.5),           # UBEC 45 x 20 x 9 E (dimensions.md M: Q4, 43-50 x 17-25 x 7-10), on edge
    buck=(15.2, 17.8, 4.0), buck_at=(-29.0, 6.0),             # Pololu D24V22F12 class 17.8 x 15.2 (parts list), 4 tall E
    rx=(12.0, 16.0, 6.0), rx_at=(-29.0, -22.0),               # RadioMaster XR2 16 x 12 x 6 (spec)
    sw=(10.0, 20.0, 10.0), sw_at=(-12.0, -10.0),              # light switch E (12 V, to buy)
    cap=(5.0, 18.0), cap_at=(12.0, 27.5),                     # ESC capacitor E Ø10 x 18, along x on the shelf ring
    flow=(22.0, 16.0, 8.0), flow_lens=(5.0, -2.0), flow_ear_y=18.0,   # MTF-02P board 22 x 16, 8 tall, lens 6 / 6 in (dimensions.md A, P)
    cam_board=38.0, cam_pat=28.0, cam_front=8.0, cam_post_h=4.5, cam_post_d=8.5, cam_plate=3.0,   # DECXIN 2633V2 38 x 38, M2.5 on 28
    # (P); lens block 16 x 16 x 18 to the field apex, back parts 20 x 20 x 3.5 behind the board (E: lens and thickness open, Q3)
    l2_r=25.5, l2_win=19.5,                                   # L2: 4 x M3 6 deep on Ø51, 22.5 deg off the cable axis (spec)
    xt60w=(8.7, 16.1, 16.0), xt60w_depth=7.5, xt60w_win=(6.0, 12.0),   # XT60W-M slide fit 16.1 x 8.7 (as the Scout, E), body 16 E
    # (sleeve 7.5 deep, E: at 10 its lower side edges stood 0.6 into the carrier's two KC-CKD ties, fit 1.0 mm3)
    led_d=10.0, led_l=20.0, led_g=4.0, led_down=10.0, led_n=2,          # usmile 12 V 1.5 W head light, E Ø10 x 20, 4 g
)
SOCKET_FX = dict(horiz_cos=0.7071, horiz_add=0.1, chamfer=0.6, vent_d=1.0, tear_top=0.5, ecc=0.25, grow=0.45, lip=0.3, back=0.5)
# Spark 3 Dec (J-B Weld Original): every tube slides in for gluing. Bores 3.2 (3.0 tube) and 6.2 (6 x 4), one constant each; a
# socket whose axis lies within 45 deg of the bed +0.1 with a teardrop roof (flat-topped 0.5 over the bore, its collar 0.45
# fatter and 0.25 off-centre toward the roof so no wall goes under 2.0); a 0.6 x 45 deg lead-in at every mouth; a 1.0 vent from
# the bore's floor out through the collar for air and spare epoxy, left blind where it would leave a wall under 2.0 (the part's
# solid check). Values other than 3.2 and 6.2 are E


def add_screw(D, name, group, stage, seat, out, size, into, washer=True, bench=None, note="", clamps=None, node=None):
    S = SCREWS[size.split(" x ")[0]]
    o = np.asarray(out, float); o = o / np.linalg.norm(o)
    D.extra.setdefault("screws", []).append(dict(
        name=name, group=group, stage=stage, seat=[round(float(c), 3) for c in seat], out=[round(float(c), 4) for c in o], size=size,
        head_d=S["head_d"], head_h=S["head_h"], washer_d=S["washer_d"] if washer else 0.0, washer_t=S["washer_t"] if washer else 0.0,
        into=into, bench=bench, clamps=clamps or [], note=note, node=node))


STAGES = ["frame: printed parts, carbon, epoxy, the XT60W-M bonded in its pocket", "Pi 5 on its standoffs (side slide, screws from "
          "below)", "power deck: UBEC, buck, RX, light switch (zip ties)", "ESC capacitor (saddles, zip ties)", "FC stack (in from the right "
          "under the top ring, screws from above)", "flow sensor in its cup (screws from below)", "cameras (screws from the front)",
          "L2 (screws from behind its plate)", "motors on their plates (bench), plates onto the pods (screws from above)",
          "lights (clips snap on the rods)", "wiring", "pack (slides up, straps)", "props"]


def stage_of(r):
    nm, g = r["name"], r.get("group")
    for key, st in (("Pi 5", 1), ("standoff", 1), ("UBEC", 2), ("buck", 2), ("RX", 2), ("light switch", 2), ("ESC cap", 3),
                    ("FC stack", 4), ("power board", 4), ("FC MicoAir", 4), ("flow", 5), ("camera", 6), ("Unitree L2", 7), ("motor plate", 8), ("LED", 9),
                    ("wires", 10), ("XT60W-F", 11), ("battery", 11), ("velcro", 11), ("prop", 12)):
        if key in nm:
            return st
    if g == "motors":
        return 8
    return 0


def socket_parts(D, p):
    """printed part -> the nodes whose sockets it holds"""
    out = {}
    for r in D.parts:
        if not r.get("printed"):
            continue
        nm = r["name"]
        if nm.startswith("node "):
            out[nm] = [nm[5:]] if nm[5:] in D.nodes else nm[5:].split("+")   # a node named KR+ (V2) is one node
        elif nm.startswith("motor pod"):
            out[nm] = [f"P{int(nm.split()[-1]) - 1}"]
        else:
            b = {"core": "core", "pack carrier": "carrier", "head mount": "head"}.get(nm)
            if b:
                out[nm] = [n for n, v in D.nodes.items() if v.get("body") == b]
    return out


def socket_features(D, p, part_name, solid, nodes, down, no_vent=()):
    """the gluing features (SOCKET_FX) on every carbon socket of these nodes: returns the new solid and one row per socket.
    A horizontal socket's collar is redrawn 0.45 fatter and 0.25 off its axis toward the print's up (0.2 to 0.7 over the
    collar, never on its face), so its +0.1 bore and teardrop roof keep 2.0 of wall all round; no_vent: (node, member) pairs left blind (their vent left a wall under 2.0)"""
    F = SOCKET_FX
    dn = np.asarray(down, float); dn = dn / np.linalg.norm(dn); up = -dn
    socks = []
    for n in nodes:
        c = np.asarray(D.nodes[n]["p"], float)
        for k, m in enumerate(D.members):
            if n not in (m["a"], m["b"]) or (k, n) not in D.stops:
                continue
            S = SECTIONS[m["section"]]
            if S.get("printed"):
                continue
            o_ = np.asarray(D.nodes[m["b"] if m["a"] == n else m["a"]]["p"], float); u = (o_ - c) / np.linalg.norm(o_ - c)
            socks.append((n, m["name"], c, u, D.stops[(k, n)], S))
    if not socks:
        return solid, []
    adds, cuts, rows = [], [], []
    for n, mname, c, u, rs, S in socks:
        R0, w, L = S["bore"] / 2, S["wall"], S["depth"]
        horiz = abs(float(u @ dn)) < F["horiz_cos"]
        pu = up - u * float(u @ up)
        if np.linalg.norm(pu) < 0.3:                      # an upright socket: its vent toward the side away from the node's others
            others = sum((u2 for n2, _, _, u2, _, _ in socks if n2 == n), np.zeros(3)) - u
            pu = -(others - u * float(u @ others))
            if np.linalg.norm(pu) < 1e-3:
                pu = np.cross(u, [0.0, 0.0, 1.0]) if abs(u[2]) < 0.9 else np.cross(u, [1.0, 0.0, 0.0])
        pu = pu / np.linalg.norm(pu)
        a0, a1 = c + u * rs, c + u * (rs + L)
        R = R0 + (F["horiz_add"] / 2 if horiz else 0.0)
        if horiz:
            adds.append(G.cyl(a0 - u * F["back"] + pu * F["ecc"], a1 - u * 0.1 + pu * F["ecc"], R0 + w + F["grow"], seg=32))
            # 0.5 behind the floor and 0.1 short of the mouth, and the wider bore from 0.3 above the floor (lip): no face of the
            # add or the cut shares a plane with the node's own floor or mouth (a shared face leaves zero-volume sheets the solid
            # check's ray test trips on)
            s0 = a0 + u * F["lip"]
            hw = max(0.05, np.sqrt(2.0) * R - (R + F["tear_top"]))
            sd = np.cross(pu, u); sd = sd / np.linalg.norm(sd)
            slab = obox((s0 + a1 + u) / 2 + pu * (R + F["tear_top"] - 0.05), [u, sd, pu], ((L - F["lip"] + 1.0) / 2, hw, 0.05))
            cuts.append(G.hull([G.cyl(s0, a1 + u * 1.0, R, seg=32), slab]))
            if p.get("SOCKET_FLOOR", True):
                cuts.append(G.cyl(a0 - u * 0.05, s0 + u * 0.05, R0, seg=32))   # the floor's first 0.3 at the plain bore: the collar
            # filled it and the tube's end stood 0.3 in solid (fit 8.0 mm3 a 6 x 4 socket, 1.6 a 3 mm one); its floor 0.05 deeper,
            # off the tube's end face
        cuts.append(G.cyl(a0 + u * (F["lip"] if horiz else 0.0), a1 + u * 1.0, R, seg=32))
        cuts.append(G.cyl(a1 - u * F["chamfer"], a1 + u * 0.3, R, R + F["chamfer"] + 0.3, seg=32))   # lead-in 0.6 x 45 deg
        rows.append(dict(node=n, member=mname, horizontal=bool(horiz), bore=round(2 * R, 2), vent=pu, a0=a0, u=u, R=R, w=w, L=L))
    if p.get("FACES"):                                    # V2: a redrawn horizontal collar stood up to 1.6 into its node's dish and
        from duet.overseer import v2 as V2               # the dome's room (fit 29.5 mm3 node B3 / dome B3): the face's cuts again
        for n in nodes:
            q_ = D.extra.get("tips", {}).get(n)
            if q_ and q_.get("face"):
                cuts += V2.face_solids(D, n, q_, eps=0.02)[1]
    if adds:
        solid = G.union([solid] + adds)
    # vents: 1.0 from the bore's floor out through the collar, the first of 12 directions round the axis (print-up first) whose
    # outer end is in free air
    vents_ = []
    for r in rows:
        u, a0, pu = r["u"], r["a0"], r["vent"]; sd = np.cross(pu, u)
        vb = a0 + u * (F["vent_d"] / 2 + 0.2)
        best = None
        for t in (np.radians([0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]) if (r["node"], r["member"]) not in no_vent else ()):
            d = np.cos(t) * pu + np.sin(t) * sd
            tip = vb + d * (r["R"] + r["w"] + F["ecc"] + 1.0)
            if any(BU._seg_dist(vb, tip, o["a0"], o["a0"] + o["u"] * (o["L"] + 1.0)) < o["R"] + F["vent_d"] / 2 + 2.0
                   for o in rows if o is not r) or any(BU._seg_dist(vb, tip, v0_, v1_) < F["vent_d"] + 2.0 for v0_, v1_ in vents_):
                continue                                      # 2.0 of wall to every other bore and vent in the part
            q_ = D.extra.get("tips", {}).get(r["node"])
            if q_ and q_.get("bumper"):                        # a vent under a bumper's dome would fill it with epoxy: its exit
                v_ = np.asarray(q_["v"], float); c_ = np.asarray(D.nodes[r["node"]]["p"], float)   # clear of the dome (R + 0.5
                kc_ = c_ - v_ * q_["sink"]; zl_ = DD.DG.shape(q_["R"], q_["theta"], q_["rs"])["zb"] - q_["sink"] - 2.5   # round its
                if np.linalg.norm(tip - kc_) < q_["R"] + 0.5 and float((tip - c_) @ v_) > zl_:       # centre, over its foot)
                    continue
            if float(G.mf.Manifold.batch_boolean([solid, G.sphere(tip, 0.4, 12)], G.mf.OpType.Intersect).volume()) < 1e-4:
                best = d; break
        r["vent_open"] = best is not None
        if best is not None:
            cuts.append(G.cyl(vb, vb + best * (r["R"] + r["w"] + F["ecc"] + 1.0), F["vent_d"] / 2, seg=16))
            vents_.append((vb, vb + best * (r["R"] + r["w"] + F["ecc"] + 1.0)))
    solid = G.diff(solid, cuts)
    return solid, [dict(part=part_name, node=r["node"], member=r["member"], horizontal=r["horizontal"], bore=r["bore"],
                        vent_at=np.round(r["a0"] + r["u"] * (F["vent_d"] / 2 + 0.2), 2).tolist(),
                        vent=r["vent_open"]) for r in rows]


def apply_socket_features(D, p):
    """SOCKET_FX on every printed part that holds sockets, in its print orientation (its print_down, else the layer test's
    pick recorded in print_down.json, else drone -z); masses and CGs updated"""
    table = {}
    fp = os.path.join(HERE, "print_down.json")
    if p.get("PRINT_DOWN_FILE", True) and os.path.exists(fp):
        table = json.load(open(fp))
    rows = []
    for nm, nodes in socket_parts(D, p).items():
        r = next(x for x in D.parts if x["name"] == nm)
        if nm in p.get("PRINT_DOWN", {}):
            r["print_down"] = [float(c) for c in p["PRINT_DOWN"][nm]]
        if r.get("print_down") is None and nm in table:
            r["print_down"] = [float(c) for c in table[nm]]
        dn = r.get("print_down") or [0.0, 0.0, -1.0]
        t = D.solids[nm]
        m0 = G.mf.Manifold(G.mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
        s, rr = socket_features(D, p, nm, m0, nodes, dn)
        if nm.startswith(("node ", "motor pod")) and p.get("VENT_CHECK", True):   # the solid check on the part: a vent that left a wall
            no_vent = set()                                                   # under 2.0 near it is left blind and the part recut
            for _ in range(3):
                ok_, info_ = _solid_check(G.to_trimesh(s))
                if ok_:
                    break
                pts_ = [np.asarray(w_["at"], float) for w_ in info_.get("thin_walls", [])] + \
                       [np.asarray(k_["at"], float) for k_ in info_.get("necks", [])]
                near_ = {(x["node"], x["member"]) for x in rr if x["vent"] and pts_ and
                         min(float(np.linalg.norm(np.asarray(D.nodes[x["node"]]["p"], float) - q_)) for q_ in pts_) < 40.0 and
                         min(float(np.linalg.norm(np.asarray(x["vent_at"], float) - q_)) for q_ in pts_) < 4.0}
                if not near_:
                    break
                no_vent |= near_
                s, rr = socket_features(D, p, nm, m0, nodes, dn, no_vent=no_vent)
            r["solid_check_fx"] = bool(ok_)
        tt = _drop_null_shells_rt(G.to_trimesh(s))
        D.solids[nm] = tt
        r["mass_g"] = round(abs(float(tt.volume)) * MATS_RHO(r["material"]), 2)
        r["cg"] = [round(float(v), 2) for v in tt.center_mass]
        rows += rr
    D.extra["socket_fx"] = dict(rule=SOCKET_FX, sockets=len(rows), horizontal=sum(r["horizontal"] for r in rows),
                                vents_blind=[f"{r['part']}: {r['member']} at {r['node']}" for r in rows if not r["vent"]],
                                note="bores 3.2 / 6.2 (one constant each), +0.1 teardrop on sockets within 45 deg of the bed, "
                                     "0.6 lead-in, 1.0 vent from the floor; values other than 3.2 and 6.2 E")


NULL_SHELL_MM3 = 1.0   # E: a sealed shell (body or pocket) under this is a graze sliver, never a feature (T1 and T6 kept a 0.67 mm3
                       # pocket where two collars graze at (187, +-276, 34), 6 Dec: under 0.01 only the folded zero-volume faces went)


def _drop_null_shells_rt(t, min_mm3=NULL_SHELL_MM3):
    """the part as its STL file reads (float32, vertices merged), less any closed shell under min_mm3: a boolean's folded
    zero-volume faces (the writer drops them in memory, where some still share vertices with the part and so do not split
    off; T3 and T4 kept one, 3 off their T3-RB and CMB-T3 collars, which the gate counts as an inner shell) and a graze's
    sealed sliver pocket or loose sliver body (dropping a pocket fills it). Unchanged if none"""
    import io, trimesh
    r = trimesh.load(io.BytesIO(t.export(file_type="stl")), file_type="stl", force="mesh")
    bodies = r.split(only_watertight=False)
    keep = [b for b in bodies if abs(float(b.volume)) >= min_mm3]
    if len(bodies) <= 1 or len(keep) == len(bodies) or not keep:
        return t
    return trimesh.util.concatenate(keep)


def _solid_check(t):
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "nox"))
    from solid_check import solid_check
    return solid_check(t)


def MATS_RHO(material):
    from duet.lib import materials as MATS
    return MATS.rho(material)


def oriented_cyl(c, a, r, h):
    """a cylinder of radius r, height h, centred on c along a"""
    a = np.asarray(a, float) / np.linalg.norm(a)
    return G.cyl(np.asarray(c) - a * h / 2, np.asarray(c) + a * h / 2, r)


def pod_frame(D, k):
    """plan unit vectors at pod k: e1 toward its arm's core hub (the motor's leads go that way), e2 = e1 turned 90 deg"""
    c = D.nodes[f"P{k}"]["p"]; q = D.nodes[f"CA{k}"]["p"]
    e1 = np.array([q[0] - c[0], q[1] - c[1], 0.0]); e1 /= np.linalg.norm(e1)
    return e1, np.array([-e1[1], e1[0], 0.0])


def motor_plate_local():
    """the motor plate in its own frame (x toward the core, z up, its underside at z 0): a disc under the motor, four lugs on the
    diagonals out to the pod's insert bosses; four radial slots take the X2216's M3 pairs at 16 and 19 either way round"""
    M = MOTOR_PLATE; t = M["t"]
    body = [G.cyl([0, 0, 0], [0, 0, t], M["r_disc"], seg=64)]
    holes = [G.cyl([0, 0, -1], [0, 0, t + 1], M["shaft"] / 2, seg=32)]
    for ang in (45.0, 135.0, -135.0, -45.0):
        e = np.array([np.cos(ang * DEG), np.sin(ang * DEG), 0.0])
        body.append(G.hull([G.cyl(e * 8.0, e * 8.0 + [0, 0, t], M["lug_w"] / 2, seg=32),
                            G.cyl(e * M["r_lug"], e * M["r_lug"] + [0, 0, t], M["lug_w"] / 2, seg=32)]))
        holes.append(G.cyl(e * M["r_lug"] - [0, 0, 1], e * M["r_lug"] + [0, 0, t + 1], M["hole"] / 2, seg=24))
        holes.append(G.hull([G.cyl(e * r_ - [0, 0, 1], e * r_ + [0, 0, t + 1], M["hole"] / 2, seg=24) for r_ in (M["r16"], M["r19"])]))
    return G.diff(G.union(body), holes)


def cam_env(cm, pad=0.0):
    """the camera (board 38 x 38 x 1.6, lens block 16 x 16 to the field apex c + 10 a, parts behind the board 20 x 20 x 3.5: E)"""
    E_ = ELEC; F_ = frame_of(cm["a"]); a = F_[0]; c = cm["c"]; h = E_["cam_board"] / 2 + pad; zf = E_["cam_front"]
    board = obox(c - a * (zf + 0.8), F_, (0.8 + pad, h, h))
    lens = obox(c + a * (10.0 - (10.0 + zf) / 2), F_, ((10.0 + zf) / 2 + pad, 8.0 + pad, 8.0 + pad))
    back = obox(c - a * (zf + 1.6 + 1.75), F_, (1.75 + pad, 10.0 + pad, 10.0 + pad))
    return G.union([board, lens, back])


def cam_parts(cm):
    """the camera's envelope and its four screw seats on the board's front (M2.5 on 28 x 28)"""
    E_ = ELEC; F_ = frame_of(cm["a"]); a, s, up = F_[0], F_[1], F_[2]; c = cm["c"]; zf = E_["cam_front"]
    seats = [c - a * zf + s * i * E_["cam_pat"] / 2 + up * j * E_["cam_pat"] / 2 for i in (1, -1) for j in (1, -1)]
    return cam_env(cm), seats


def _core_elec(D, p, C, zsh, zf):
    """ELEC in the v5 core: the Pi's floor pads, the FC's shelf bars and insert posts, the power deck with its seats, the ESC
    capacitor's saddles, the flow cup's insert bosses. Returns (solids to add, cuts)"""
    E_ = ELEC; x0, x1, w, z0 = C["x0"], C["x1"], C["w"], C["z0"]; t = p.get("CORE_T", 4.0); zt = zsh + 3.0
    add, cuts = [], []
    # Pi 5: four Ø12 pads in the floor ring under its holes, through Ø2.9; on the bench four M2.5 x 8 F-F standoffs go on the Pi
    # (M2.5 x 6 from above), it slides in from the side between the corner pillars and four M2.5 x 8 come up through the pads
    for x_ in (E_["pi_xh"] - E_["pi_dx"] / 2, E_["pi_xh"] + E_["pi_dx"] / 2):
        for sy in (1, -1):
            q = [x_, sy * E_["pi_y"]]
            add.append(G.cyl([q[0], q[1], z0], [q[0], q[1], z0 + t], 6.0, seg=40))
            cuts.append(G.cyl([q[0], q[1], z0 - 1], [q[0], q[1], z0 + t + 1], 1.45, seg=20))
            add_screw(D, f"Pi 5 floor {x_:+.0f} {sy:+d}", "Pi 5", 1, [q[0], q[1], z0], [0, 0, -1], "M2.5 x 8",
                      "the standoff's lower thread (M2.5 x 8 F-F)", washer=False, note="up through the floor pad")
            add_screw(D, f"Pi 5 board {x_:+.0f} {sy:+d}", "Pi 5", 1, [q[0], q[1], zf + E_["pi_board"][2]], [0, 0, 1], "M2.5 x 6",
                      "the standoff's upper thread", washer=False, bench=["Pi 5 + Active Cooler", "Pi 5 standoffs"],
                      note="on the bench: the standoffs onto the Pi")
    # FC stack: two 15 wide, 4 thick shelf bars on its 30.5 pattern (a 3 thick bar under the post read as a neck), Ø10 posts 6
    # tall over the bar with a cone gusset inside the bar's width, Ruthex M3 inserts from the top
    xf = E_["fc_x"]; pat = E_["fc_pat"] / 2
    for sx in (1, -1):
        xb = xf + sx * pat
        add.append(G.rbox([xb - 7.5, -w, zsh], [min(xb + 7.5, x1 - 5.5), w, zt + 1.0], 1.0))
        for sy in (1, -1):
            q = [xb, sy * pat]
            add.append(G.cyl([q[0], q[1], zt - 0.5], [q[0], q[1], zt + E_["fc_post_h"]], E_["fc_post_d"] / 2, seg=40))
            add.append(G.cyl([q[0], q[1], zt + 0.5], [q[0], q[1], zt + 3.0], E_["fc_post_d"] / 2 + 2.0, E_["fc_post_d"] / 2, seg=40))
            cuts.append(G.cyl([q[0], q[1], zsh - 1.0], [q[0], q[1], zt + E_["fc_post_h"] + 1], INS["d"] / 2, seg=24))   # through post
            # and bar (7.5): the insert (5.7) from the top, no thin floor under it
            zs_ = zt + E_["fc_post_h"] + E_["stack_h"] - 5.5                   # the FC board's top face (E)
            add_screw(D, f"FC stack {sx:+d} {sy:+d}", "FC stack", 4, [q[0], q[1], zs_], [0, 0, 1], "M3 x 18",
                      "Ruthex M3 insert in the shelf post", washer=False, clamps=["FC stack (MicoAir743-Lite on 55A 4-in-1)"],
                      note="through the FC's and the ESC's grommets (Ø4 holes); length E: the stack's own kit decides")
    # power deck: a 3 mm plate over the Pi's cooler, rear ring to the FC's rear bar; four seats (2.0 rims across their ends),
    # zip-tie slots 3.2 x 1.6 beside each board (a tie up through one, over the board, down the other), a vent window
    xd0, xd1 = E_["deck_x"]
    deck = G.rbox([xd0 - 1.0, -w + 5.0, zsh], [xd1 + 0.25, w - 5.0, zt], 1.0)
    dcut = [G.rbox([-27.0, -2.2, zsh - 1], [-16.0, 2.2, zt + 1], 1.0)]
    for key, ties in (("ubec", (-11.0, 11.0)), ("buck", (None,)), ("rx", (None,)), ("sw", (None,))):
        bx0, by0 = E_[key + "_at"]; L_, W_, H_ = E_[key]; bx1, by1 = bx0 + L_, by0 + W_
        for ya, yb in ((by0 - 2.3, by0 - 0.3), (by1 + 0.3, by1 + 2.3)):
            add.append(G.box([bx0 - 0.3, ya, zt - 0.5], [bx1 + 0.3, yb, zt + 3.0]))
        for yc in ties:
            yc = (by0 + by1) / 2 if yc is None else yc
            for xa in (bx0 - 1.9, bx1 + 0.3):
                dcut.append(G.box([xa, yc - 1.6, zsh - 1], [xa + 1.6, yc + 1.6, zt + 1]))
    add.append(G.diff(deck, dcut)); cuts += dcut
    # ESC capacitor: two saddles on the side ring, cradles r 5.3 (walls 2.0), one zip tie each round the cap and the ring. Each saddle
    # runs the shelf's full depth (zsh up: a 2.7 floor under the cradle, where a 0.2 skin left its inner wall loose), and its walls stop
    # 1.0 under the cap's axis, 0.5 under the FC stack's ESC (which sits 1.5 inboard of them on its 4.5 posts)
    cx0, cy = E_["cap_at"]; cr, cl = E_["cap"]
    for xa in (cx0 + 1.0, cx0 + cl - 7.0):
        sad = G.box([xa, cy - cr - 2.3, zsh], [xa + 6.0, w, zt + cr - 1.0])
        add.append(G.diff(sad, [G.cyl([xa - 1, cy, zt + cr], [xa + 7, cy, zt + cr], cr + 0.3, seg=40)]))
    cuts.append(G.cyl([cx0 - 0.5, cy, zt + cr], [cx0 + cl + 0.5, cy, zt + cr], cr + 0.3, seg=40))   # its whole length: the FC
    # shelf bars (to zt + 1) ran 1.0 into the cap's two ends (fit 7.6 mm3); 2.7 of bar left under the groove
    # flow sensor: two Ø12 bosses on the floor's x = 0 bar with cone gussets, Ruthex M3 inserts from below for the cup's ears
    for sy in (1, -1):
        q = [0.0, sy * E_["flow_ear_y"]]
        add.append(G.cyl([q[0], q[1], z0], [q[0], q[1], z0 + INS["depth"] + 2.0], 6.0, seg=40))
        add.append(G.cyl([q[0], q[1], z0], [q[0], q[1], z0 + t + 2.0], 8.0, 6.0, seg=40))   # gusset from the floor's underside
        cuts.append(G.cyl([q[0], q[1], z0 - 1.0], [q[0], q[1], z0 + INS["depth"]], INS["d"] / 2, seg=24))
    D.extra["core_elec"] = dict(deck_top=zt, deck_x=[xd0, xd1], fc_x=xf, pi_holes=[[E_["pi_xh"] + sx * E_["pi_dx"] / 2, sy * E_["pi_y"]]
                                                                                   for sx in (1, -1) for sy in (1, -1)])
    return add, cuts


def _pods_plates(D, p, zb):
    """MOTOR_PLATE (Spark 3 Dec: "the motor mount screw orientation needs to be possible to install"). The X2216's four M3 go up
    into its base from below, so on a pad over the pod's hub their heads and a driver met the hub, its necks and the arm (0 of 16
    passed). Now each motor bolts to its own PCTG-CF plate on the bench (4 x M3 x 6 + washers from below, nothing round them), and
    the plate drops onto four Ø12 insert bosses on the pod, 20 out on the diagonals, held by 4 x M3 x 8 + washers from above into
    Ruthex M3 inserts: the driver comes straight down past the motor's side. The pod is its hub with the four bosses on Ø6 ribs."""
    M = MOTOR_PLATE; zp = zb - M["t"]                            # plate underside (-40); motor base on its top (-37)
    local = motor_plate_local()
    for k in range(4):
        n = f"P{k}"; c = D.nodes[n]["p"]
        D.nodes[n]["material"] = p.get("POD_MAT", "pctg")
        e1, e2 = pod_frame(D, k)
        bosses, ribs, cuts = [], [], []
        zbot = zp - INS["depth"] - 2.0
        for ang in (45.0, 135.0, -135.0, -45.0):
            e = np.cos(ang * DEG) * e1 + np.sin(ang * DEG) * e2
            q = np.array([c[0], c[1], 0.0]) + e * M["r_lug"]
            bosses.append(G.cyl([q[0], q[1], zbot], [q[0], q[1], zp], M["boss_d"] / 2, seg=40))
            ribs.append(G.hull([G.cyl([q[0], q[1], zbot], [q[0], q[1], zbot + 4.1], M["rib_d"] / 2, seg=24), G.sphere(c, M["rib_d"] / 2 + 0.5, 24)]))
            cuts.append(G.cyl([q[0], q[1], zp - INS["depth"]], [q[0], q[1], zp + 1.0], INS["d"] / 2, seg=24))
            add_screw(D, f"plate {k + 1} to pod {ang:+.0f}", "motor plate", 8, [q[0], q[1], zb], [0, 0, 1], "M3 x 8",
                      "Ruthex M3 insert in the pod boss", note="through the plate's lug, washer under the head", node=n)
        for r_, a2 in ((M["r16"], 45.0), (M["r19"], 135.0), (M["r16"], -135.0), (M["r19"], -45.0)):
            e = np.cos(a2 * DEG) * e1 + np.sin(a2 * DEG) * e2
            q = np.array([c[0], c[1], 0.0]) + e * r_
            add_screw(D, f"motor {k + 1} {'16' if r_ == M['r16'] else '19'} {a2:+.0f}", "motor", 8, [q[0], q[1], zp], [0, 0, -1],
                      "M3 x 6", "the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in",
                      bench=[f"motor plate {k + 1}", f"motor {k + 1}"], note="on the bench, plate off the drone", node=n)
        s = bn(D, n, p, extra=bosses + ribs, wall_override=p.get("POD_WALL"))
        D.part(f"motor pod {k + 1}", G.diff(s, cuts), role="structure", material=p.get("POD_MAT", "pctg"), printed=True, group="pods",
               color="#e8e4da", note="the pod: hub on three members (arm, brace, leg) and four Ø12 boss on Ø6 ribs, 21 out on the "
                                     "diagonals, Ruthex M3 inserts (Ø4.0 x 6.7) for the motor plate's screws")
        T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = e1, e2, [0, 0, 1.0], [c[0], c[1], zp]
        world = local.transform(G._affine(np.column_stack([e1, e2, [0, 0, 1.0]]), np.array([c[0], c[1], zp])))
        D.part(f"motor plate {k + 1}", world, role="structure", material="pctg_cf", printed=True, group="pods", color="#5a5a5a",
               share=("motor_plate", local, T),
               note="PCTG-CF motor plate, 3 thick: disc under the X2216, four lugs to the pod's bosses; radial slots take the "
                    "16 / 19 mm M3 pairs either way round, so one file serves all four (printed flat)")["print_down"] = [0.0, 0.0, -1.0]


def cam_mount(D, cm, p):
    """the camera's mount on its node: a 2.4 plate behind the board, four Ø8.5 posts 4.5 tall with cone gussets and Ø2.2 pilots
    through post and plate (M2.5 x 6 self-tapping from the front, through the board); the plate keeps 0.3 off every rod leaving
    the node"""
    E_ = dict(ELEC, **p.get("ELEC_CAM", {})); F_ = frame_of(cm["a"]); a = F_[0]; c = cm["c"]; h = E_["cam_board"] / 2 + 1.0
    zb = E_["cam_front"] + 1.6                                            # the board's back face, behind c
    z1 = zb + E_["cam_post_h"]; z2 = z1 + E_["cam_plate"] + cm.get("dn", 0.0)   # the rear's plate runs back to its node (CAM_OUT_R):
    # 3.0 thick and 4 off the node, its upper arms read as necks under 3.0 under the posts (solid check)
    _, seats = cam_parts(cm)
    pc = c - a * (z1 + z2) / 2                                            # an X of four 8.5 wide arms, the stem at its centre
    plate = G.union([G.hull([obox(pc, F_, ((z2 - z1) / 2, 4.25, 4.25)),   # each arm as wide as its post's gusset at the end
                             G.cyl(q - a * (z1 - E_["cam_front"]), q - a * (z2 - E_["cam_front"]), E_["cam_post_d"] / 2 + 2.0, seg=32)])
                     for q in seats])
    n = cm["node"]; pn = D.nodes[n]["p"]
    rodc = [G.cyl(pn, D.nodes[m["b"] if m["a"] == n else m["a"]]["p"], SECTIONS[m["section"]]["d_out"] / 2 + 0.3)
            for m in D.members if n in (m["a"], m["b"]) and not SECTIONS[m["section"]].get("printed")]
    plate = G.diff(plate, rodc)
    posts, pilots = [], []
    for q in seats:
        qb = q - a * 1.6                                                 # the post's top, under the board
        posts.append(G.cyl(qb, qb - a * (E_["cam_post_h"] + 0.5), E_["cam_post_d"] / 2, seg=32))
        posts.append(G.cyl(qb - a * (E_["cam_post_h"] - 1.5), qb - a * (E_["cam_post_h"] + 0.5), E_["cam_post_d"] / 2, E_["cam_post_d"] / 2 + 2.0, seg=32))
        pl_ = E_.get("pilot_l", E_["cam_post_h"] + E_["cam_plate"] + 1.0)   # V2: his blind Ø3.2 x 6 insert holes
        pilots.append(G.cyl(qb + a * 0.1, qb - a * pl_, E_.get("pilot_d", PILOT25["d"]) / 2, seg=16))   # through
        # the plate: a blind floor there would be 1.5 (under 2.0); the M2.5 x 6 takes 4.4 of it
        add_screw(D, f"{cm['name']} {len(pilots)}", "camera", 6, q, a, "M2.5 x 6", E_.get("into", "blind Ø2.2 pilot, self-tapping (E)"),
                  note="through the board's corner hole into the post", node=n)
    stem = G.hull([G.sphere(pn, 4.0), G.sphere(c - a * (z1 + 4.0), 4.0)])   # its end flush with the plate's front: at the
    # plate's middle the Ø8 end stood 1.5 proud of the plate into the board's back parts (fit 23.6 mm3 at the rear camera)
    return [plate, stem] + posts, pilots


def led_layout(D, p):
    """two usmile LEDs a side on the front diagonals (45 deg left and right of the nose): beside the cage member that crosses the
    45 deg plane outside the prop discs (B0-T1 / T6-B6), in its cell, aimed out along the diagonal and 10 deg down, the front of
    each 3 mm or more inside the cage hull. Returns [(side, member (a, b), rod point, ring centres, LED axis)]"""
    E_ = ELEC; out = []
    pts = [D.nodes[n]["p"] for n, v in D.nodes.items() if v["kind"] == "cage"]
    for n, q in D.extra["tips"].items():
        pts += cap_points(dome_c(D, n, q), q["v"], q["R"], q["theta"])
    hq = ConvexHull(np.array(pts)).equations
    for sy, (na, nb) in ((1, ("B0", "T1")), (-1, ("B6", "T6"))):
        pa, pb = D.nodes[na]["p"], D.nodes[nb]["p"]
        f = lambda t: (pa + t * (pb - pa))[1] - sy * (pa + t * (pb - pa))[0]   # on the 45 deg plane y = sy x
        t0 = float(np.clip(-f(0.0) / (f(1.0) - f(0.0)), 0.1, 0.9)); Q = pa + t0 * (pb - pa)
        m = (pb - pa) / np.linalg.norm(pb - pa)
        ax = np.array([np.cos(45 * DEG) * np.cos(E_["led_down"] * DEG), sy * np.sin(45 * DEG) * np.cos(E_["led_down"] * DEG),
                       -np.sin(E_["led_down"] * DEG)])
        cell = D.nodes["T0" if sy > 0 else "T7"]["p"]                     # the LED sits beside the rod, toward this cell's apex
        wv = (cell - Q) - m * float((cell - Q) @ m); wv = wv / np.linalg.norm(wv)
        best = None
        for depth in np.arange(8.0, 40.0, 0.5):
            cs = [Q + m * j * (E_["led_d"] + 6.0) / 2 * (1 if E_["led_n"] > 1 else 0) + wv * 12.0 - ax * depth for j in ((-1, 1) if E_["led_n"] > 1 else (0,))]
            ok = True
            for cc in cs:
                for z_ in (-E_["led_l"] / 2, E_["led_l"] / 2):
                    for th in np.linspace(0, 2 * np.pi, 9)[:-1]:
                        e1 = np.cross(ax, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(ax, e1)
                        x = cc + ax * z_ + (np.cos(th) * e1 + np.sin(th) * e2) * (E_["led_d"] / 2 + 2.0)
                        if -float(np.max(hq[:, :3] @ x + hq[:, 3])) < 3.5:
                            ok = False
            if ok:
                best = (depth, cs); break
        out.append(dict(side="left" if sy > 0 else "right", sy=sy, member=(na, nb), Q=Q, m=m, w=wv, ax=ax,
                        depth=best[0], centres=best[1]))
    return out


def led_clip(L):
    """the clip: a C-snap saddle on the 3.0 rod (bore 3.2, wall 2.0, open 2.6 toward the outside), a 3.8 x 8.8 web arm, and one ring a
    LED (its diameter + 0.3, wall 2.0, 10 long) aimed along the LED's axis; a zip tie round the saddle backs the snap"""
    E_ = ELEC; Q, m, ax = L["Q"], L["m"], L["ax"]
    sad = G.cyl(Q - m * 7.0, Q + m * 7.0, 1.6 + 2.0, seg=32)
    rings, bores = [], []
    for cc in L["centres"]:
        rings.append(oriented_cyl(cc, ax, E_["led_d"] / 2 + 0.15 + 2.0, 10.0))
        bores.append(oriented_cyl(cc, ax, E_["led_d"] / 2 + 0.15, 12.0))
        wq_ = (cc - Q) - m * float((cc - Q) @ m); wq_ = wq_ / np.linalg.norm(wq_)    # the arm: a web 3.8 thick, 8.8 wide along
        q0_ = Q + m * float(np.clip((cc - Q) @ m * 0.6, -2.6, 2.6)) + wq_ * 2.6     # the rod (a Ø6 round arm on 2.0 walls read
        # as a neck), rooted in the saddle's wall on the rings' side and within its length (rooted on the rod's axis past the
        # saddle's end, the bore left 0.3 slivers of it),
        d_ = Q - cc; dp_ = d_ - ax * float(d_ @ ax); dp_ = dp_ / np.linalg.norm(dp_)
        ce_ = cc + dp_ * (E_["led_d"] / 2 + 0.15 + 1.0) + ax * float(np.clip(d_ @ ax, -2.0, 2.0))   # ending in the ring's wall on the
        rings.append(G.hull([G.sphere(q0_ + m * j_ * 2.5, 1.9, 16) for j_ in (-1, 1)] +     # rod's side (aimed at the centre it
                            [G.sphere(ce_ + m * j_ * 2.5, 1.9, 16) for j_ in (-1, 1)]))     # slipped through the open bore)
    v = np.mean(L["centres"], axis=0) - Q; v = v - m * float(v @ m)
    nrm = -v / np.linalg.norm(v)                                          # the snap opens away from the rings, across the rod
    opening = obox(Q + nrm * 3.0, [m, np.cross(nrm, m), nrm], (8.0, 1.3, 3.0))
    body = G.diff(G.union([sad] + rings), bores + [G.cyl(Q - m * 8.0, Q + m * 8.0, 1.6, seg=32), opening])
    return body


def carbon_cut_list(rows, stock=300.0, kerf=1.0):
    """3 mm tube pieces (cut lengths) into stock lengths, first fit decreasing; the members longer than the stock"""
    sel = sorted([r for r in rows if r["section"].startswith("rod3")], key=lambda r: -r["cut_mm"])
    long_ = [dict(member=r["name"], cut_mm=r["cut_mm"]) for r in sel if r["cut_mm"] > stock]
    bins = []
    for r in sel:
        L = r["cut_mm"]
        if L > stock:
            continue
        for b in bins:
            if b["left"] >= L + kerf:
                b["pieces"].append([r["name"], L]); b["left"] = round(b["left"] - L - kerf, 1); break
        else:
            bins.append(dict(pieces=[[r["name"], L]], left=round(stock - L - kerf, 1)))
    return dict(stock_mm=stock, kerf_mm=kerf, n_pieces=len(sel) - len(long_), total_mm=round(sum(r["cut_mm"] for r in sel), 1),
                stock_needed=len(bins), over_stock=long_, bins=bins,
                note="3.0 x 1.5 x 300 pultruded tube (listing); cut = socket bottom to socket bottom (both socket depths in); "
                     "kerf 1.0 E; the members over 300 need splitting at a node (listed, not changed in this pass)")


def _lights(D, p):
    """LIGHTS (Spark 3 Dec, his 4 usmile 12 V 1.5 W head lights): two a side on the front diagonals in one drawn clip each"""
    E_ = ELEC; rows = []
    for L in led_layout(D, p):
        r = D.part(f"LED clip {L['side']}", led_clip(L), role="structure", material="pctg", printed=True, group="lights", color="#e8e4da",
                   note=f"PCTG clip on the {L['member'][0]}-{L['member'][1]} rod: a C-snap saddle (bore 3.2, walls 2.0, a zip tie round "
                        f"it) and two rings Ø{E_['led_d'] + 0.3:g} (walls 2.0) aiming the LEDs out along the 45 deg diagonal, 10 deg down; "
                        f"their fronts 3.5 or more inside the cage hull, out of every prop disc, its wash and the sensor fields")
        r["at_nodes"] = list(L["member"])
        for j, cc in enumerate(L["centres"]):
            rr = D.bought_cyl(f"LED {L['side']} {j + 1}", cc - L["ax"] * E_["led_l"] / 2, cc + L["ax"] * E_["led_l"] / 2, E_["led_d"] / 2,
                              E_["led_g"], color="#f1faee", group="lights",
                              note="usmile 12 V 1.5 W RC LED head light (on hand), Ø10 x 20 E (measure: the clip's ring is the one size to change)")
            rr["at_nodes"] = list(L["member"])
        rows.append(dict(side=L["side"], member="-".join(L["member"]), rod_point=[round(float(c), 1) for c in L["Q"]],
                         axis=[round(float(c), 3) for c in L["ax"]], inset_mm=float(L["depth"]),
                         centres=[[round(float(c), 1) for c in cc] for cc in L["centres"]]))
    D.part("LED leads (E)", None, role="bought", material="bought", mass_g=6.0, cg=[0.0, 0.0, -45.0], group="core", tag="E",
           note="two 2-core 26 AWG leads along the front cage rods from the clips to the switch on the power deck (E)")
    D.extra["lights"] = dict(rows=rows, n=2 * len(rows), note="usmile 12 V 1.5 W x 4 (on hand), 12 V from the buck through the switch; "
                                                              "a COB strip (Clearhill COB 75 x 8) would have to be bought")


def _fasteners(D, p):
    """the screws, washers, inserts and zip ties of the mounts as mass (E), on the node or body they sit on"""
    acc = {}
    for s_ in D.extra.get("screws", []):
        if s_["group"] == "bumper":                           # the bumpers' screw, washer and insert are in each dome's mass (+0.49)
            continue
        own = s_["group"] == "motor"                          # the X2216's own M3 screws are in its 81 g (M): their washers only
        g = (0.0 if own else SCREW_G[s_["size"]]) + (PART_G["washer"] if s_["washer_d"] > 0 else 0.0) + (PART_G["insert"] if "insert" in s_["into"] else 0.0)
        key = s_.get("node") or ("head" if s_["group"] == "L2" else "core")
        a = acc.setdefault(key, [0.0, [], 0])
        a[0] += g; a[1].append(s_["seat"]); a[2] += 1
    if "core" in acc:
        acc["core"][0] += 7 * PART_G["tie"]                    # zip ties: UBEC 2, buck, RX, switch, the capacitor's 2
    for key, (g, seats, n) in acc.items():
        cg = np.mean(np.asarray(seats, float), axis=0).tolist()
        if key in ("core", "head"):
            D.part(f"fasteners {key} (E)", None, role="bought", material="bought", mass_g=round(g, 2), cg=cg, group=key, tag="E",
                   note=f"{n} screws with their washers and inserts" + (", 7 zip ties" if key == "core" else ""))
        else:
            r = D.part(f"fasteners at {key} (E)", None, role="bought", material="bought", mass_g=round(g, 2), cg=cg, group="fasteners",
                       tag="E", note=f"{n} screws with their washers and inserts")
            r["at_node"] = key


def _finish_elec(D, p):
    """ELEC: lights, fastener masses, assembly stages, the slide-in paths the screw probe sweeps, the gluing features, the cut list"""
    if p.get("LIGHTS") == "strip":           # V2: two plain 12 V LED strips on the front diagonals (Spark 4 Dec 02:51Z)
        from duet.overseer import v2 as V2
        V2.lights_v2(D, p)
    elif p.get("LIGHTS"):
        _lights(D, p)
    _fasteners(D, p)
    for r in D.parts:
        r["stage"] = stage_of(r)
        if r["name"] == "pack carrier":
            r["note"] = r["note"].replace("the front tab with the XT60E1-M panel mount (2 x M3, 20.5 apart)",
                                          f"the front tab with the XT60W-M's pocket sleeve (8.7 x 16.1, {ELEC['xt60w_depth']:g} deep, bonded) and its cups' window")
    D.extra["stages"] = STAGES if not p.get("ELEC2") else \
        [STAGES[0], "Pi 5 on its four posts (side slide, M2.5 self-tapping from above through the shelf's Ø7 holes)"] + STAGES[2:4] + \
        ["FC stack (power board and FC in from the -y side under the top ring or down from above, onto the shelf's insert bosses, "
         "4 x M3 x 20 from above)"] + STAGES[5:]
    D.extra["slides"] = [
        dict(name="Pi 5 in from the side", parts=["Pi 5 + Active Cooler", "Pi 5 standoffs"], stage=1, lift=[0.0, 0.0, 1.0],
             dirs=[[0.0, 1.0, 0.0], [0.0, -1.0, 0.0]], travel=75.0,
             note="the standoffs on the Pi on the bench; it slides in 1 mm over the floor pads between the corner pillars"),
        dict(name="FC stack in from the right", parts=["FC stack (MicoAir743-Lite on 55A 4-in-1)"], stage=4, lift=[0.0, 0.0, 0.5],
             dirs=[[0.0, -1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.5, 0.0, 0.866], [-0.5, 0.0, 0.866], [0.0, 0.5, 0.866], [0.0, -0.5, 0.866], [0.707, 0.0, 0.707],
                   [0.0, 0.707, 0.707], [0.0, -0.707, 0.707], [1.0, 0.0, 0.0]], travel=90.0,
             note="the stack goes in assembled; the first clear direction is reported (E: a 5 mm board can also go in tilted)")]
    if p.get("ELEC2"):                        # V2: the core round Spark's mounts slides its boards in from the -y side
        D.extra["slides"] = D.extra.pop("slides_v2", [])
    apply_socket_features(D, p)
    D.extra["carbon_cut"] = carbon_cut_list(D.carbon())


def cam_axis(sy):
    yaw, pitch = 30.0 * DEG, -10.0 * DEG
    return np.array([np.cos(pitch) * np.cos(yaw), sy * np.cos(pitch) * np.sin(yaw), np.sin(pitch)])


def cam_frame(sy):
    a = cam_axis(sy); s = np.cross([0, 0, 1.0], a); s /= np.linalg.norm(s); up = np.cross(a, s)
    return np.array([a, s, up])


def cam_centre(p, sy):
    base, a, u, yv = l2_frame(p)
    return base - a * 4.0 + yv * sy * 65.0 + u * 15.0


# ------------------------------------------------------------------------------------------------------------------ frame model
def _inertia(rows, cg, extra_pts=()):
    """body inertia about its CG (g mm2): every part's mesh inertia (scaled to its mass) + parallel axis; point masses too"""
    I = np.zeros(3)
    for r, sol in rows:
        m = r["mass_g"]; c = np.asarray(r["cg"]) - cg
        I += m * (np.sum(c ** 2) - c ** 2)
        if sol is not None and abs(sol.volume) > 1e-6:
            Iself = np.diag(sol.moment_inertia) * m / abs(sol.volume)
            I += np.abs(Iself)
    for m, x in extra_pts:
        c = np.asarray(x) - cg; I += m * (np.sum(c ** 2) - c ** 2)
    return I.round(0).tolist()


def landing_names(D, p):
    """the cage nodes the drone stands on: the four feet when it has them, else every cage node within 1 mm of the lowest"""
    feet = [f"K{k}" for k in range(4) if f"K{k}" in D.nodes]
    if feet:
        return feet
    cage = [n for n, v in D.nodes.items() if v["kind"] == "cage"]
    zmin = min(D.nodes[n]["p"][2] for n in cage)
    return [n for n in cage if D.nodes[n]["p"][2] <= zmin + 1.0]


def bodies(D, p):
    """lumped node masses, the rigid bodies (core, head, pack) and the springs (floating seat, crushers)"""
    rods = {r["k"]: r for r in D.carbon()}
    for v in D.nodes.values():
        v["mass_g"] = 0.0
    for r in D.parts:
        nm = r["name"]
        if nm.startswith("node "):                           # a merged body ("node A+B"): its mass split over its nodes
            ns_ = [nm[5:]] if nm[5:] in D.nodes else nm[5:].split("+")
            for x_ in ns_:
                D.nodes[x_]["mass_g"] += r["mass_g"] / len(ns_)
        elif nm.startswith(("dome ", "foot ")):
            D.nodes["X" + nm.split()[1]]["mass_g"] += r["mass_g"]
        elif nm.startswith("motor pod"):
            D.nodes[f"P{int(nm.split()[-1]) - 1}"]["mass_g"] += r["mass_g"]
        elif nm.startswith("motor plate"):                    # ELEC: the motor plate on its pod
            D.nodes[f"P{int(nm.split()[-1]) - 1}"]["mass_g"] += r["mass_g"]
        elif r.get("at_node"):                                # v5 cameras: on their mount nodes
            D.nodes[r["at_node"]]["mass_g"] += r["mass_g"]
        elif r.get("at_nodes"):                               # the lights: split over their rod's two nodes
            for x_ in r["at_nodes"]:
                D.nodes[x_]["mass_g"] += r["mass_g"] / len(r["at_nodes"])
    for k in range(4):
        D.nodes[f"P{k}"]["mass_g"] += MASS["motor"] + MASS["prop"]
    for k, m in enumerate(D.members):
        if k not in rods:                                     # a printed bar (merged pair): its mass is in its body's part
            continue
        for e in ("a", "b"):
            if D.nodes[m[e]]["body"] is None:
                D.nodes[m[e]]["mass_g"] += rods[k]["mass_g"] / 2
    ep = next(r for r in D.parts if r["name"].startswith("epoxy"))
    ep_cage = ep["mass_g"]
    sol = D.solids

    def body(name, pred, extra_nodes=()):
        rows = [(r, sol.get(r["name"])) for r in D.parts if pred(r)]
        pts = [(rods[k]["mass_g"] / 2, D.nodes[m[e]]["p"]) for k, m in enumerate(D.members) for e in ("a", "b")
               if D.nodes[m[e]]["body"] == name and k in rods]
        m = sum(r["mass_g"] for r, _ in rows) + sum(q for q, _ in pts)
        cg = (sum(r["mass_g"] * np.asarray(r["cg"]) for r, _ in rows) + sum(q * x for q, x in pts)) / m
        D.bodies[name] = dict(mass_g=m, cg=cg.tolist(), I=_inertia(rows, cg, pts),
                              nodes=[n for n, v in D.nodes.items() if v["body"] == name] + list(extra_nodes))
        return m, cg

    V5 = p.get("TOPO") == "v5"
    head_m, head_cg = body("head", lambda r: r["group"] == "head")
    core_m, core_cg = body("core", lambda r: r["group"] in (("core",) if V5 else ("core", "pack band")) or r["name"].startswith("epoxy"))
    seat_body = "core"
    if V5:                                                    # the pack's carrier: its own rigid body on four rod hubs
        body("carrier", lambda r: r["group"] in ("carrier", "pack band")); seat_body = "carrier"
    pack_rows = lambda r: r["group"] == "pack"
    pk_m = sum(r["mass_g"] for r in D.parts if pack_rows(r))
    pk_cg = sum(r["mass_g"] * np.asarray(r["cg"]) for r in D.parts if pack_rows(r)) / pk_m
    D.node("PACK", pk_cg, "pack", body="pack")
    D.node("SEAT", pk_cg, "core", body=seat_body)
    D.bodies[seat_body]["nodes"].append("SEAT")
    D.bodies["pack"] = dict(mass_g=pk_m, cg=pk_cg.tolist(), I=_inertia([(r, sol.get(r["name"])) for r in D.parts if pack_rows(r)], pk_cg),
                            nodes=["PACK"])
    if p.get("SWAP") == "latch":                  # the snap latch: rigid up to its capacity (two lips, E), no float
        D.springs.append(dict(i="SEAT", j="PACK", role="seat", isotropic=True, k_axial=1e5, k_lateral=1e5, k_rot=1e9,
                              preload_N=p.get("LATCH_N", 1200.0), k_after=1e4, stroke_mm=0.5, capacity_N=p.get("LATCH_N", 1200.0),
                              note="fast-swap latch: cone boss in its seat, two PCTG snap arms in the cheeks' windows, rigid (E: two "
                                   "lips 12 x 3.2 in shear and the arms in tension, about 1200 N together across the layers)"))
    elif p.get("SWAP") == "strap":                # the velcro straps: rigid (pack against pads, guides, returns) up to the weakest hold
        D.springs.append(dict(i="SEAT", j="PACK", role="seat", isotropic=True, k_axial=1e5, k_lateral=1e5, k_rot=1e9,
                              preload_N=STRAP["cap_N"], k_after=1e4, stroke_mm=0.5, capacity_N=STRAP["cap_N"],
                              note="velcro pack: up the two strap bars' feet, sideways the guides (E about 300 N each off the wall's "
                                   "end), forward the claws' returns (about 600 N each), back the bonded rear stop (two posts, about "
                                   "260 N each), down the two straps (about 400 N each: 2 legs x 200 N, 20 x 100 mm of hook-and-loop "
                                   "overlap). The model takes 450 N, under the rear stop's pair, the weakest, as the capacity in every "
                                   "direction (conservative)"))
    else:
        F0 = p["PRELOAD_G"] * pk_m * 9.81e-3
        D.springs.append(dict(i="SEAT", j="PACK", role="seat", isotropic=True, k_axial=1e5, k_lateral=1e5, k_rot=1e9,
                              preload_N=round(F0, 2), k_after=p["K_AFTER"], stroke_mm=p["STROKE"], capacity_N=800.0,
                              note="floating pack: cone seat preloaded by two TPU 95A bands (E): rigid to PRELOAD_G x its weight, "
                                   "then soft for its stroke, then the cartridge's frame lands on the core floor"))
    for n, q in D.extra["tips"].items():
        cv = q["curve"]
        D.springs.append(dict(i=n, j=f"X{n}", role="bumper", isotropic=True, curve=cv, k_rigid=round(cv[0][1] / cv[0][0], 2),
                              k_rot=1.0e7, axis=q["v"],
                              note=(q["law_note"] if q.get("law_note") else f"TPU 95A hollow dome (E, thin-shell model), " if q.get("shell") else
                                    f"TPU 95A crush dome, gyroid {q['infill'] * 100:.0f} % (E, the domes study's crush model at impact "
                                    f"rate), ") + f"centred on its node (the push passes through the centre, no lever): "
                                   f"{cv[len(cv) // 2][1]:.0f} N at {cv[len(cv) // 2][0]:.1f} mm, stop at {cv[-1][0]:.1f} mm. No "
                                   f"force limit of its own: past the stop the node and its rods take it (their checks)"))
    return dict(head=(head_m, head_cg), core=(core_m, core_cg), pack=(pk_m, pk_cg))


def balanced(p=P, iters=6, outdir=HERE):
    """solve the pack's x so the CG sits on the thrust axis with the pack in (the pack is the one mass free to move)"""
    import copy
    p = copy.deepcopy(p)
    V5 = p.get("TOPO") == "v5"
    if p["XP"] is None:
        p["XP"] = -170.0 if V5 else -100.0
    else:
        iters = 0                                                                   # held: build as given
    for _ in range(iters):
        D, props, _ = build(p, outdir)
        make_parts(D, props, p)
        m, cg = D.mass_cg()
        mg = ("pack", "pack band", "carrier") if V5 else ("pack", "pack band", "core")   # r4: the core follows the pack
        mov = sum(r["mass_g"] for r in D.parts if r["group"] in mg)
        p["XP"] = round(p["XP"] - cg[0] * m / mov, 2)
    D, props, _ = build(p, outdir)
    make_parts(D, props, p)
    return D, props, p


# ------------------------------------------------------------------------------------------------------------------ self checks
def self_checks(D, p, props):
    out = {}
    m, cg = D.mass_cg(); mo, cgo = D.mass_cg(exclude_swap=True)
    out["cg_pack_in_mm"] = round(float(np.hypot(cg[0], cg[1])), 2)
    out["cg_pack_out_mm"] = round(float(np.hypot(cgo[0], cgo[1])), 2)
    out["rod_clearance_min_mm"] = D.extra["rod_clearance_min"]["mm"]
    # cage first: the convex hull of the crusher tips and bare cage nodes must hold every protected part, with 3 mm,
    # except the L2 and the front cameras inside their own fields (they sit outside by design: guarded from behind)
    pts = [v["p"] for n, v in D.nodes.items() if v["kind"] == "cage"]
    for n, q in D.extra["tips"].items():
        pts += cap_points(dome_c(D, n, q), q["v"], q["R"], q["theta"])
    pts = np.array(pts)
    hull = ConvexHull(pts)
    worst = (1e9, None)
    for r in D.parts:
        if not r.get("protect") or (r["name"] in ("Unitree L2", "camera left", "camera right", "camera rear") and not p.get("SENSORS_IN")):
            continue
        if r["name"] == "Unitree L2" and p.get("L2_OUT"):   # row 28: out ahead of the cage, its own test below
            continue
        t = D.solids.get(r["name"])
        if t is None:
            continue
        V = np.asarray(t.vertices)
        d = -(V @ hull.equations[:, :3].T + hull.equations[:, 3])   # distance inside every face plane
        dm = float(d.min(axis=1).min())
        if dm < worst[0]:
            worst = (dm, r["name"])
    out["cage_first_hull_margin_mm"] = dict(mm=round(worst[0], 1), part=worst[1],
                                            note="inside the hull of the domes and cage nodes by this much")
    if p.get("L2_OUT") and "Unitree L2" in D.solids:     # row 28: the L2 out ahead of the cage (Spark 26 Oct: a field sensor outside the
        base_, a_, _, _ = l2_frame(p)                    # cage is held to cage first outside its field cone): for every direction more
        VL = np.asarray(D.solids["Unitree L2"].vertices)  # than the cone's half angle off its axis, the cage's support beats the L2's
        k_ = np.arange(4000) + 0.5; ph_ = np.arccos(1 - 2 * k_ / 4000); th_ = np.pi * (1 + 5 ** 0.5) * k_
        dirs_ = np.column_stack([np.cos(th_) * np.sin(ph_), np.sin(th_) * np.sin(ph_), np.cos(ph_)])
        dirs_ = dirs_[dirs_ @ a_ < np.cos(p["L2"]["half"] * DEG)]
        mg_ = (pts @ dirs_.T).max(axis=0) - (VL @ dirs_.T).max(axis=0)
        i_ = int(np.argmin(mg_))
        out["l2_cage_first_outside_cone_mm"] = dict(mm=round(float(mg_[i_]), 1), dir=dirs_[i_].round(3).tolist(), half_deg=p["L2"]["half"],
                                                    note="cage support minus the L2's, worst direction outside its field cone (>= 3)")
        nd_ = p.get("L2_NEG", 3.0)                       # the whole field: the hemisphere ahead of its base plane and NEG below it
        bad_ = []
        for r in D.parts:
            if r["name"] in ("Unitree L2", "head mount") or D.solids.get(r["name"]) is None:
                continue
            V = np.asarray(D.solids[r["name"]].vertices)[:: max(1, len(D.solids[r["name"]].vertices) // 4000)] - base_
            if np.any(V @ a_ > -np.sin(nd_ * DEG) * np.linalg.norm(V, axis=1)):
                bad_.append(r["name"])
        out["l2_whole_field_intruders"] = bad_
    # the L2's field: nothing else of the drone inside its 75 deg cone
    bad = []
    for r in D.parts:
        if r["name"] == "Unitree L2":
            continue
        t = D.solids.get(r["name"])
        if t is None:
            continue
        V = np.asarray(t.vertices)
        if r["material"] == "carbon":
            for row in D.carbon():
                for s_ in np.linspace(0, 1, 30):
                    q = np.asarray(row["ends"][0]) + s_ * (np.asarray(row["ends"][1]) - np.asarray(row["ends"][0]))
                    if in_l2_field(q, p):
                        bad.append(row["name"]); break
            continue
        if any(in_l2_field(q, p) for q in V[:: max(1, len(V) // 2000)]):
            bad.append(r["name"])
    out["l2_field_intruders"] = sorted(set(bad))
    # the front cameras' fields (55 deg half angle): the largest half angle with nothing of the drone in it
    cams = {}
    V5 = p.get("TOPO") == "v5"
    clist = ([(cm["name"], cm["c"] + cm["a"] * 10.0, cm["a"], cm) for cm in cams_v5(p)] if V5 else
             [(nm, cam_centre(p, sy) + cam_axis(sy) * 10.0, cam_axis(sy), None) for sy, nm in ((1, "camera left"), (-1, "camera right"))])
    for nm, c, a, cm in clist:
        best = 90.0; who = None; inside = set()
        for r in D.parts:
            if r["name"] == nm:
                continue
            t = D.solids.get(r["name"])
            if t is None:
                continue
            V = np.asarray(t.vertices); V = V[:: max(1, len(V) // 3000)]
            if r["material"] == "carbon":                    # a tube's mesh: sample its axis too
                V = np.vstack([V] + [np.asarray(row["ends"][0]) + s_ * (np.asarray(row["ends"][1]) - np.asarray(row["ends"][0]))
                                     for row in D.carbon() if f": {row['role']} (" in r["name"]
                                     and ("6 x 4" in r["name"]) == row["section"].startswith("tube64")
                                     for s_ in np.linspace(0, 1, 40)[:, None]])
            d = V - c; L = np.linalg.norm(d, axis=1); ang = np.degrees(np.arccos(np.clip((d @ a) / np.maximum(L, 1e-9), -1, 1)))
            k = int(np.argmin(ang))
            if ang[k] < best:
                best, who = float(ang[k]), r["name"]
            if cm is not None and any(in_cam_field(q, dict(cm, c=c), margin_deg=0.0) for q in V):
                inside.add(r["name"])
        cams[nm] = dict(clear_half_angle_deg=round(best, 1), first_in_view=who)
        if cm is not None:
            cams[nm]["in_frame_89x73"] = sorted(inside)
    out["camera_fields"] = cams
    # printed parts: 180 cube (min-area rectangle on the largest flat face is T8's; here: the smallest box over 12 turns)
    fits = {}
    for r in D.parts:
        if not r.get("printed"):
            continue
        t = D.solids[r["name"]]
        ext = bed_box(t, r.get("print_down"))
        fits[r["name"]] = [round(e, 1) for e in ext]
    out["printed_over_180"] = {k: v for k, v in fits.items() if max(v) > 180.0}
    out["printed_largest_extent_mm"] = max((max(v), k) for k, v in fits.items())
    return out


def bed_box(t, down=None):
    """the part's box on the bed, sorted extents: in its print orientation (print_down to -z) with its footprint turned to the
    least rectangle, or its oriented box where that is smaller (trimesh's oriented box is not the least-extent box)"""
    import trimesh
    best = sorted(float(e) for e in t.bounding_box_oriented.primitive.extents)
    dn = np.asarray(down if down is not None else [0.0, 0.0, -1.0], float)
    V = np.asarray(t.vertices) @ G._rot_z_to(-dn / np.linalg.norm(dn))     # print_down onto -z
    _, rect = trimesh.bounds.oriented_bounds_2D(V[:, :2])
    ext = sorted([float(rect[0]), float(rect[1]), float(np.ptp(V[:, 2]))])
    return ext if max(ext) < max(best) else best


def main(p=P, outdir=HERE, quiet=False):
    D, props, p = balanced(p, outdir=outdir)
    bb = bodies(D, p)
    m, cg = D.mass_cg()
    chk = self_checks(D, p, props)
    D.extra["self_checks"] = chk
    # mated bought parts on their printed mounts (as the baseline manifest declares its mounts): the envelopes are E boxes, so
    # each mate gets a limit of about 1.5 x its embed on this build; every other pair keeps the 0.5 mm3 rule
    V5 = p.get("TOPO") == "v5"
    if V5:
        nn_ = lambda n: "node " + "+".join(next((g_ for g_ in p.get("MERGE", ()) if n in g_), [n]))   # merged bodies keep their pairs
        D.extra["contact_pairs"] = [["head mount", "Unitree L2", 250.0]] + [[nn_(cm["node"]), cm["name"], 60.0] for cm in cams_v5(p)]
        names_ = {r["name"] for r in D.parts}
        # V1's electronics models (V2, 5 Dec): V1's own Pi model has its cooler's base over the SoC, RAM and PMIC and its first fin
        # in the Ethernet jack (821 mm3, as V1 draws it); the 4-in-1 sits inside the power board's keep-out
        for a_, b_, v_ in (("Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)", 900.0), ("power board keep-out", "power board", 6000.0)):
            if a_ in names_ and b_ in names_:
                D.extra["contact_pairs"].append([a_, b_, v_])
    else:
        D.extra["contact_pairs"] = [["camera rear", "rear camera plate", 900.0], ["core", "rear camera plate", 50.0],
                                    ["core", "camera rear", 40.0], ["head mount", "Unitree L2", 250.0],
                                    ["head mount", "camera left", 200.0], ["head mount", "camera right", 200.0]]
    D.extra["design_params"] = {k: v for k, v in p.items() if not isinstance(v, np.ndarray)}
    tc = [0.0, 0.0, 0.0]
    base, a, u, yv = l2_frame(p)
    frame_extra = dict(
        landing_nodes=[f"X{n}" if n in D.extra["tips"] else n for n in landing_names(D, p)],
        protected=[dict(name=f"prop {k + 1}", node=f"P{k}", clearance_mm=p["CLR"],
                        disc=dict(centre=props[k].tolist(), axis=[0, 0, 1], r_mm=p["R"], half_h_mm=p["HALF_T"])) for k in range(4)],
        sensors=[dict(name="FC", body="core", min_hz=100), dict(name="L2 (head)", body="head", min_hz=100)]
                + ([dict(name=cm["name"], node=cm["node"], min_hz=100) for cm in cams_v5(p)] if V5 else []),
        pods=[dict(name=f"motor {k + 1}", node=f"P{k}", axis=[0, 0, 1]) for k in range(4)],
        note="Overseer Duet: one carbon space frame (6 x 4 tubes, 3 mm rods), TPU crushers on every hull node, floating pack",
    )
    openings = [dict(part="battery Zeee 4S 5200", axis=[0, 0, -1], half_angle_deg=40.0, skip_probes=True),
                dict(part="pack cartridge", axis=[0, 0, -1], half_angle_deg=40.0, skip_probes=True),
                dict(part="flow MTF-02P", axis=[0, 0, -1], half_angle_deg=40.0, skip_probes=True),
                dict(part="Unitree L2", axis=a.round(4).tolist(), half_angle_deg=p["L2"]["half"], field=True,
                     note="outside the cage at the nose, nothing of the drone in its 75 deg field; guarded only from behind"),
                ] + ([dict(part=cm["name"], axis=cm["a"].round(4).tolist(), half_angle_deg=55.0, field=True,
                           note="89 x 73 frame (its corners 51 deg off axis): outside the cage, guarded only from behind") for cm in cams_v5(p)]
                     if V5 else
                     [dict(part="camera left", axis=cam_axis(1).round(4).tolist(), half_angle_deg=55.0, field=True),
                      dict(part="camera right", axis=cam_axis(-1).round(4).tolist(), half_angle_deg=55.0, field=True)])
    names_ = {r["name"] for r in D.parts}
    openings = [o for o in openings if o["part"] in names_]   # the velcro pack (SWAP strap) has no cartridge
    if p.get("SENSORS_IN"):                   # Spark 3 Dec: the L2 and the cameras sit inside the cage, so no field exemption: cage
        openings = [dict(part=o["part"], axis=o["axis"], half_angle_deg=o["half_angle_deg"], min_mm=3.0, skip_probes=True,
                         note="inside the cage hull (cage first gated everywhere, its field cone too); a sensor's view is a clear "
                              "line out through a cell, so the line probes skip its field cone only")
                    if o.get("field") and not (p.get("L2_OUT") and o["part"] == "Unitree L2") else o for o in openings]
    prop_blk = dict(motor="SunnySky X2216 II 880KV", kv=880, prop="1045", cells=4, pack_mAh=5200, pack_Wh=76.96, chemistry="lipo")
    sensors = [dict(name="FC", part="core", min_hz=100), dict(name="L2", part="head mount", min_hz=100)]
    if V5:                                    # the one bottom opening: the whole rim octagon (flat, z ZB)
        cage_open = [dict(ring=[f"B{k}" for k in range(8)])]
    else:
        # the one bottom opening (K0 B1 K1 B3 K2 B5 K3 B7) is not flat (feet at -118, rim axis nodes at -100): it is declared as its
        # flat pieces, the feet's square and the four triangles on it, so the shell test reads the exact opening
        cage_open = [dict(ring=["K0", "K1", "K2", "K3"])] + [dict(ring=[a, b, c]) for a, b, c in
                                                             (("K0", "B1", "K1"), ("K1", "B3", "K2"), ("K2", "B5", "K3"), ("K3", "B7", "K0"))]
    for r in D.parts:                         # print orientations set by name (the print-layer check, duet/tests/layers.py)
        if r["name"] in p.get("PRINT_DOWN", {}):
            r["print_down"] = [float(c) for c in p["PRINT_DOWN"][r["name"]]]
    D.write(tc, prop_blk, sensors, cage_open=cage_open, openings=openings, frame_extra=frame_extra)
    # the head closes the cage's front cell (R0, T0, B7, T7): its plate's top edge (HU+ to HU-, printed, rigid) and the head's
    # booms to R0, T0 / T7 and B7 are that cell's edges, so the shell lists the two upper head nodes and those rods
    mp = os.path.join(outdir, f"{D.name}.assembly.json"); man = json.load(open(mp)); cs = man["cage_shell"]
    if not p.get("FRONT_EDGE") and not p.get("L2_OUT"):   # (with FRONT_EDGE the rod T0-T7 closes that cell itself, and with L2_OUT
        # (row 28) the L2 sits out ahead of the cage's front face: either way the head stays out of the shell)
        hn = ("HU+", "HU-") + (("HL+", "HL-") if p.get("HEAD_B7", "U") == "L" else ())   # HEAD_B7 "L": the B7 booms leave the
        for h in hn:                                                                    # plate's lower nodes, so its sides close it
            cs["node_names"].append(h); cs["nodes"].append(D.nodes[h]["p"].round(3).tolist())
        ix = {n: i for i, n in enumerate(cs["node_names"])}
        cs["rods"].append([ix["HU+"], ix["HU-"]])
        if len(hn) == 4:
            cs["rods"] += [[ix["HL+"], ix["HL-"]], [ix["HU+"], ix["HL+"]], [ix["HU-"], ix["HL-"]],
                           [ix["HU+"], ix["HL-"]], [ix["HU-"], ix["HL+"]]]     # the plate itself spans its four nodes
        for mb in D.members:
            if mb["role"] == "boom" and mb["a"] in hn and mb["b"] in ix:
                cs["rods"].append([ix[mb["a"]], ix[mb["b"]]])
        cs["note"] = ("cage nodes and rods, plus the head's plate nodes: the L2 plate's edges (printed, rigid) and its booms close the "
                      "front cell")
    if p.get("RIM_LINE"):                     # row 30 (the L2 guard, 4 Dec): B7 on the straight line B0-B6, so the rim's two rods are one
        a_, m_, b_ = p["RIM_LINE"]              # straight edge and the nose's bottom face NA-B0-B6 is a triangle (no NA-B7 into the L2's field)
        pa, pm, pb = (np.asarray(D.nodes[n]["p"], float) for n in (a_, m_, b_))
        u_ = (pb - pa) / np.linalg.norm(pb - pa); off = float(np.linalg.norm((pm - pa) - ((pm - pa) @ u_) * u_))
        assert off <= 0.5, f"RIM_LINE: {m_} is {off:.2f} mm off the line {a_}-{b_}"
        ix = {n: i for i, n in enumerate(cs["node_names"])}
        cs["rods"].append([ix[a_], ix[b_]])
        cs["note"] = (cs.get("note") or "cage nodes and rods") + (f"; the rim {a_}-{m_}-{b_} is one straight edge ({off:.2f} mm off "
                                                                   f"the line, C), listed as {a_}-{b_}")
    from duet.overseer.relpaths import rel as _rel
    json.dump(_rel(man), open(mp, "w"), indent=1)   # repo-relative mesh paths (coordinator, 5 Dec)
    printed = sum(r["mass_g"] for r in D.parts if r.get("printed"))
    carbon = sum(r["mass_g"] for r in D.parts if r["material"] == "carbon")
    tpu = sum(r["mass_g"] for r in D.parts if r.get("printed") and r["material"] == "tpu")
    print(f"all-up {m:.1f} g (baseline 2907.8)  CG {np.round(cg, 2)}  pack x {p['XP']}")
    print(f"printed {printed:.1f} g (TPU {tpu:.1f})  carbon {carbon:.1f} g  members {len(D.members)}  "
          f"cage nodes {sum(1 for v in D.nodes.values() if v['kind'] == 'cage')}  crushers {len(D.extra['tips'])}")
    print("bodies:", {k: (round(v[0], 1), np.round(v[1], 1).tolist()) for k, v in bb.items()})
    for k, v in chk.items():
        print(f"  {k}: {v}")
    big = sorted(D.parts, key=lambda r: -r["mass_g"])[:14]
    for r in big:
        print(f"  {r['mass_g']:7.1f}  {r['name']}")
    return D, p


if __name__ == "__main__":
    main()
