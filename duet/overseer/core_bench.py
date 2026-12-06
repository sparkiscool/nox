"""Overseer V2 core bench: the electronics stack on the core's pad interface (Spark 6 Dec, relayed: "yes it should be just like the
final core if it all fits then the final core should fit as well make sure the coupon is installable for all parts and screws are
able to be mounted"; then "for the core i would have parts stack ontop of eachother with adapters from one layer to another than to
have holes in the core structure to reach screws that comprimise the structure, the electroni9cs mounting should not get in the way of
the structure of the core").

The electronics are a stack (duet/overseer/elec_stack.py): two PCTG-CF decks, the Pi on brass standoffs between them, the FC stack on
top, every screw driven from above as the stack goes up. The stack meets the core only at four pads (elec_stack_interface.json). So the
bench is the core's side of that interface and nothing else: the four pads at their true places (Ø12, top faces at z -69, Ruthex M3
inserts), on four Ø12 columns joined by 6 x 4 bars on the bed, every bar out of the stack's envelope, the flow sensor's clip and its
field. The real decks are printed with it and the real stack is built on it: a fit on the bench is a fit on the core's pads.

Print files (coupons/core_bench/): core_bench.stl (the bench, PCTG), stack_deck0.stl and stack_deck1.stl (the stack's decks, the real
parts, PCTG-CF). Each must read PASS in nox/solid_check.py on the exact file or the run stops.

Install check (`install` in core_bench.json): each part along its way in (1 mm steps on the real meshes: V1's models in pose as the
assembly has them, deck 1's parts 1.6 up) against the bench and the parts already in, each screw, standoff and heat-set insert along a
straight tool from outside (hex key Ø5 x 60, insert iron Ø5 x 15 tip on a Ø10 x 45 barrel, 5 mm socket Ø8 x 40, E), each zip tie's
pass under its slots; an order that works, every pair that must go in a fixed order, and how each part comes out of the finished
stack. The repo's screw probe (duet/overseer/screws.py) runs on bench_assembly.json.

Regenerate (repo root), whenever the stack, its interface or the electronics change:
    python3 duet/overseer/elec_stack.py               # the interface JSON
    python3 duet/overseer/core_bench.py               # -> duet/overseer/coupons/core_bench/
Writes the three STLs (print pose), core_bench.json, a picture of each print file, core_bench_parts.png (the stack on the bench),
bench_assembly.json + bench_screws.json (the screw probe) and README.md (with the slicing prompt).

Tags: M mesh (this build), C drawn, E estimate, spec maker datasheet.
"""
import argparse, copy, itertools, json, os, sys, tempfile, time
import numpy as np
import trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "nox"))
from duet.lib import geom as G                                  # noqa: E402
from duet.lib import materials as MATS                          # noqa: E402
from duet.overseer import design as DS                          # noqa: E402
from duet.overseer import v2 as V2                              # noqa: E402
from duet.overseer import elec_layout as EL                     # noqa: E402
from duet.overseer import elec_stack as ST                      # noqa: E402
from duet.overseer import coupons as OC                         # noqa: E402  (orient, print time, solid check)
from duet.overseer import screws as SC                          # noqa: E402

OUT = os.path.join(HERE, "coupons", "core_bench")
ASM = os.path.join(HERE, "overseer_duet.assembly.json")
EPS = 0.05        # mm3: a touch, not a clash (screws.py uses 0.02 on its own probes)
STEP = 1.0        # mm: the way-in sweep's step
TOOLS = dict(key=dict(d=5.0, L=60.0, label="hex key / driver Ø5 x 60 (screws.py TOOL)"),
             iron=dict(d=5.0, L=15.0, d2=10.0, L2=45.0, label="insert iron: Ø5 x 15 tip on a Ø10 x 45 barrel (E)"),
             socket=dict(d=8.0, L=40.0, label="5 mm hex socket Ø8 x 40 for the standoffs (E; fingers do it too)"))
TIE = dict(w=3.6, t=1.3, under=2.0)   # 100 mm zip tie (coupons README: 3.6 held, E); its pass needs 2.0 under the plate (E)

# the bench (core side of the interface): C
FOOT_Z = -88.0          # the bed: 2.2 under the flow clip's lowest point (-85.8), so the bench stands on its bars, not the clip
BAR = (6.0, 4.0)        # bars 6 wide, 4 tall, on the bed
COL_D = 12.0            # the pads' columns Ø12 (the pad's own Ø), a Ø18 to Ø12 cone at the foot (the gusset into the bars)

HELD = ["Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)", "power board", "FC MicoAir743-Lite", "UBEC 5 V", "ESC cap",
        "RX XR2", "light switch", "buck 12 V", "flow MTF-02P", "flow clip"]
UPPER = {"power board", "FC MicoAir743-Lite", "UBEC 5 V", "ESC cap", "RX XR2", "light switch", "power board keep-out"}
FLOW_PARTS = {"flow MTF-02P", "flow clip"}
HOW = [   # what holds each part in the stack
    ("Pi 5 + Active Cooler", "deck 0's four Ø8 posts (Ruthex M2.5 x 5.7), 4 brass M2.5 x 20 + 6 M-F standoffs turned down through "
     "its holes from above; plugs forward, GPIO plug up under deck 1"),
    ("buck 12 V", "deck 0's 0.5 pocket between 2.0 rails under the Pi's front, two zip ties through deck 0"),
    ("flow MTF-02P in his clip v1", "under deck 0 at x 23 (33 back off the core's floor hubs CH+-): two Ø12 x 6.5 bosses, Ruthex M3 "
     "from below, 2 x M3 x 10 up through the clip's flange (deck 0 in hand, before it goes on the pads)"),
    ("power board (55A 4-in-1)", "deck 1's four Ø10 x 3 bosses, Ruthex M3 x 5.7 from above; its 60 x 60 x 10 keep-out (E) clear"),
    ("FC MicoAir743-Lite", "over the board on 10 nylon spacers and soft rubber grommets, 4 x M3 x 20 from above into deck 1's inserts"),
    ("UBEC 5 V", "deck 1's front bay between 2.0 rails, two zip ties through deck 1"),
    ("RX XR2, ESC cap, light switch", "on deck 1, each on a zip tie through its slot pair"),
    ("deck 0 (the stack's base)", "the core's four pads: 4 x M3 x 8 from above into Ruthex M3 inserts in the pads"),
    ("deck 1", "the four standoffs' tops, 4 x M2.5 x 6 from above"),
]
ELSEWHERE = [
    ("camera left / right / rear", "cage nodes CML / CMR / CMB (their Ø12 x 8 insert bosses)", "coupon 03"),
    ("Unitree L2", "the head mount at the nose (Ø16 bosses, M3 from behind)", "coupon 04"),
    ("LED strips", "taped on the B0-T1 / B6-T6 rods; only their switch is in the stack", "none (tape)"),
    ("motors", "motor plates on the pods", "coupon 07"),
    ("pack and its XT60W-M", "two rods with a front and a rear stop (round 9c), not the core and not the stack: the drone-side XT60W-M "
     "goes with the pack's front stop", "none yet (round 9c)"),
    ("frame tubes and the core's hubs", "the core (its own structure; the stack only meets its four pads)", "coupon 09 (sockets)"),
]


def rel(p):
    return os.path.relpath(p, ROOT)


def to_mf(t):
    if isinstance(t, mf.Manifold):
        return t
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def to_tm(m):
    if isinstance(m, trimesh.Trimesh):
        return m
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=True)


def bbox(m):
    b = m.bounding_box()
    try:
        return np.array(b, float).reshape(2, 3)
    except Exception:
        return np.array([list(b.min), list(b.max)], float)


def inter(a, b):
    """intersection volume of two manifolds (bbox prefilter)"""
    ba, bb = bbox(a), bbox(b)
    if np.any(ba[1] < bb[0] - 0.05) or np.any(bb[1] < ba[0] - 0.05):
        return 0.0
    return float(mf.Manifold.batch_boolean([a, b], mf.OpType.Intersect).volume())


def mcyl(a, b, r, seg=28):
    return G.cyl(np.asarray(a, float), np.asarray(b, float), r, seg=seg)


def mbox(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return mf.Manifold.cube((hi - lo).tolist()).translate(lo.tolist())


def union(ms):
    return ms[0] if len(ms) == 1 else mf.Manifold.batch_boolean(list(ms), mf.OpType.Add)


# ---------------------------------------------------------------------------------------------------- the bought parts in pose
class Capture:
    """a stand-in for the design that records what core_v2 / elec_v2 draw (the bought parts as the assembly has them)"""

    def __init__(self, D):
        self._D = D
        self.members, self.stops, self.nodes = D.members, D.stops, D.nodes
        self.extra = copy.deepcopy({k: v for k, v in D.extra.items() if k in ("tips",)})
        self.parts, self.solids = [], {}

    def __getattr__(self, k):
        return getattr(self._D, k)

    def part(self, name, solid=None, **kw):
        r = dict(name=name, group=kw.get("group"), role=kw.get("role"), material=kw.get("material"))
        self.parts.append(r)
        if solid is not None:
            self.solids[name] = solid if isinstance(solid, trimesh.Trimesh) else G.to_trimesh(solid)
        return r

    def bought_box(self, name, lo, hi, mass_g, group="bought", **kw):
        return self.part(name, G.box(lo, hi), role="bought", group=group)

    def bought_cyl(self, name, p_, q, r, mass_g, group="bought", **kw):
        return self.part(name, G.cyl(p_, q, r), role="bought", group=group)


def design_state():
    """the design's parameters (the pack's x as the committed build balanced it) and its frame"""
    p = copy.deepcopy(DS.P)
    if os.path.exists(ASM):
        dp = json.load(open(ASM)).get("design_params", {})
        if dp.get("XP") is not None:
            p["XP"] = dp["XP"]
    D, props, p = DS.build(p, outdir=tempfile.mkdtemp(prefix="core_bench_"))
    return D, p


def bought(D, p):
    """V1's models on V2's mounts; deck 1's parts raised ST.DZ_UP (the standoffs put deck 1 1.6 over the old shelf)"""
    c = Capture(D)
    V2.core_v2(c, p)
    V2.elec_v2(c, p)
    for nm in UPPER:
        if nm in c.solids:
            c.solids[nm] = c.solids[nm].copy(); c.solids[nm].apply_translation([0, 0, ST.DZ_UP])
    for nm in FLOW_PARTS:                                   # his clip and the sensor, 33 back off the floor hubs CH+- (elec_stack)
        if nm in c.solids:
            c.solids[nm] = c.solids[nm].copy(); c.solids[nm].apply_translation([ST.FLOW_DX, 0, 0])
    for sc in c.extra.get("screws", []):
        if sc.get("group") == "flow":
            sc["seat"] = (np.asarray(sc["seat"], float) + [ST.FLOW_DX, 0, 0]).tolist()
    return c


def check_meshes(c):
    """each held part against the committed assembly's mesh (bounds and volume): the bench uses the assembly's models"""
    if not os.path.exists(ASM):
        return dict(note="no assembly")
    A = json.load(open(ASM)); rows = {}
    for nm in HELD:
        r = next((x for x in A["parts"] if x["name"] == nm and x.get("mesh")), None)
        if r is None or nm not in c.solids:
            rows[nm] = "not in the assembly"; continue
        f = os.path.join(ROOT, r["mesh"])
        if not os.path.exists(f):
            rows[nm] = f"mesh missing ({r['mesh']})"; continue
        t = trimesh.load(f, force="mesh")
        if nm in UPPER:
            t.apply_translation([0, 0, ST.DZ_UP])
        if nm in FLOW_PARTS:
            t.apply_translation([ST.FLOW_DX, 0, 0])
        m = c.solids[nm]
        db = float(np.abs(t.bounds - m.bounds).max()); dv = abs(abs(t.volume) - abs(m.volume)) / max(abs(t.volume), 1.0)
        rows[nm] = ("same" + (" (1.6 up)" if nm in UPPER else "") + (f" ({-ST.FLOW_DX:g} back)" if nm in FLOW_PARTS else "")) \
            if db < 0.05 and dv < 0.002 else \
            f"differs (bounds {db:.2f}, volume {100 * dv:.1f} %)"
    return rows


# ---------------------------------------------------------------------------------------------------- the bench
def bench_base():
    """the core's pad interface: four Ø12 columns up to the pads' top faces (z -69) with Ruthex M3 inserts, on 6 x 4 bars on the
    bed: rear bar, two side bars, a cross bar at x 0 and an X between them; nothing inside the stack's envelope or the flow's"""
    z0, z1 = FOOT_Z, FOOT_Z + BAR[1]
    P = [np.array([q["xy"][0], q["xy"][1]]) for q in ST.PADS]
    rp, rm, fp, fm = P

    def bar(a, b):
        a, b = np.asarray(a, float), np.asarray(b, float)
        return G.hull([G.cyl([a[0], a[1], z0], [a[0], a[1], z1], BAR[0] / 2, seg=24),
                       G.cyl([b[0], b[1], z0], [b[0], b[1], z1], BAR[0] / 2, seg=24)])

    def side_y(x, s):
        return s * (rp[1] + (fp[1] - rp[1]) * (x - rp[0]) / (fp[0] - rp[0]))
    xc = 0.0                                                   # the cross bar 6 behind the flow clip (x 9 to 37 under deck 0)
    sol = [bar(rp, rm), bar(rp, fp), bar(rm, fm), bar([xc, side_y(xc, 1)], [xc, side_y(xc, -1)]),
           bar(rp, [xc, side_y(xc, -1)]), bar(rm, [xc, side_y(xc, 1)])]
    cut = []
    cones = [G.cyl([q["xy"][0], q["xy"][1], z1 - 0.5], [q["xy"][0], q["xy"][1], z1 + 4.0], 9.0, COL_D / 2, seg=48) for q in ST.PADS]
    sol += [G.hull(cones[:2])] + cones[2:]                     # the rear pair's cones as one (two crossing cones leave a crease)
    for q in ST.PADS:
        x, y = q["xy"]
        sol.append(G.cyl([x, y, z0], [x, y, ST.E0], COL_D / 2, seg=48))
        cut.append(G.cyl([x, y, ST.E0 - ST.INS3[2]], [x, y, ST.E0 + 1.0], ST.INS3[0] / 2, seg=24))
    return G.diff(G.union(sol), cut)


def bench_style_table(bench_g):
    """three ways the bench could be, weighed (C / E)"""
    return [dict(style="A pads only (pick)", what="the four pads on Ø12 columns, bars on the bed under the stack, out of every room",
                 g=bench_g, truth="exact: the stack meets the core only at the pads"),
            dict(style="B pads + the old core's walls", what="A plus the old core's front and +y walls as bounding walls",
                 g=round(bench_g + 32.0, 0), truth="false: the core is being rebuilt round the pads (its walls are not known yet); "
                                                   "the stack's envelope in the interface is the bound instead"),
            dict(style="C one plate", what="the four pads on a 3.0 plate under the whole stack (120 x 60)",
                 g=round(bench_g + 14.0, 0), truth="exact at the pads, but the plate fills the room under deck 0 that the buck's "
                                                    "ties and the flow clip need")]


# ---------------------------------------------------------------------------------------------------- the install model
def sweep_hull(m, path):
    """conservative swept volume: the convex hull of the part over each leg of its way in"""
    h = mf.Manifold.hull(m); legs = []
    pts = [np.zeros(3)] + [np.asarray(q, float) for q in path]
    for a, b in zip(pts[:-1], pts[1:]):
        legs.append(mf.Manifold.batch_hull([h.translate(tuple(a)), h.translate(tuple(b))]))
    return union(legs)


def tool_solid(kind, seat, out):
    seat, o = np.asarray(seat, float), np.asarray(out, float) / np.linalg.norm(out)
    T = TOOLS[kind]
    s = mcyl(seat, seat + o * T["L"], T["d"] / 2)
    if "L2" in T:
        s = union([s, mcyl(seat + o * T["L"], seat + o * (T["L"] + T["L2"]), T["d2"] / 2)])
    return s


def standoff_solid(x, y):
    zb = EL.Z_PI + EL.PI_T
    return union([mcyl([x, y, zb], [x, y, ST.M0], 2.89, seg=6), mcyl([x, y, zb - 6.0], [x, y, zb + 0.5], 1.25, seg=16)])


def install_model(c):
    """every step of building the stack on the bench (= on the core's pads): kind part (a way in, as a removal path from the pose,
    tried in order), tool (a straight tool from outside), hw (a screw head that becomes an obstacle), tie (a zip tie's pass under
    its slots). Each step lists the steps it needs first."""
    S = {s["name"]: s for s in c.extra.get("screws", [])}
    steps, solids = [], {}

    def add(**kw):
        kw.setdefault("needs", []); steps.append(kw); return kw

    def head(sid, x, y, z, d, h):
        add(id=f"{sid} head", kind="hw", solid=mcyl([x, y, z], [x, y, z + h], d / 2 + 0.1), needs=[sid], what=f"{sid}'s head in place")
    up, down = [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]
    above = ("down from above", [[0, 0, 90.0]])
    for k, q in enumerate(ST.PADS):
        x, y = q["xy"]
        add(id=f"pad insert {k + 1}", kind="tool", tool="iron", seat=[x, y, ST.E0], out=up,
            what=f"Ruthex M3 x 5.7 into {q['name']} from above (iron; the core's step)")
    for k, (x, y) in enumerate(EL.PI_HOLES):
        add(id=f"post insert {k + 1}", kind="tool", tool="iron", seat=[x, y, EL.Z_PI], out=up,
            what=f"Ruthex M2.5 x 5.7 into deck 0's post {k + 1} from above (iron)")
    for k, (x, y) in enumerate(ST.FLOW_SCREWS):
        add(id=f"flow insert {k + 1}", kind="tool", tool="iron", seat=[x, y, ST.B0], out=down, off=True,
            what=f"Ruthex M3 x 5.7 into deck 0's flow boss {k + 1} from below (iron; deck 0 in hand, upside down)")
    solids["deck 0"] = ST.deck0()
    add(id="flow clip", kind="part", parts=["flow clip", "flow MTF-02P"], ways=[("up under deck 0's bosses", [[0, 0, -30.0]])], off=True,
        needs=["flow insert 1", "flow insert 2"], ignore=["deck 0"],          # deck 0 is all above the clip's flat top face (C)
        what="flow MTF-02P in his clip, the clip onto deck 0's bosses (deck 0 in hand)")
    heads = []
    for k in range(2):
        s = S[f"flow M3 x 10 {k + 1}"]; o = np.asarray(s["out"], float); hh = s["washer_t"] + s["head_h"]
        seat = np.asarray(s["seat"]) + o * (hh + 0.3)
        add(id=f"flow screw {k + 1}", kind="tool", tool="key", seat=seat.tolist(), out=s["out"], needs=["flow clip"], off=True,
            what=f"flow M3 x 10 {k + 1} up through the clip's flange into the insert (hex key from below; deck 0 in hand)")
        heads.append(mcyl(s["seat"], np.asarray(s["seat"]) + o * hh, s["head_d"] / 2 + 0.1))
    solids["flow heads"] = union(heads)
    add(id="deck 0", kind="part", parts=["deck 0", "flow clip", "flow MTF-02P", "flow heads"],
        ways=[above, ("in from -y over the pads", [[0, 0, 8.0], [0, -95.0, 8.0]])], needs=["flow screw 1", "flow screw 2"],
        ignore=["flow clip"], what="deck 0 with the flow clip on it down onto the four pads")
    for k, q in enumerate(ST.PADS):
        x, y = q["xy"]
        add(id=f"pad bolt {k + 1}", kind="tool", tool="key", seat=[x, y, ST.E1 + 3.3], out=up, needs=["deck 0", f"pad insert {k + 1}"],
            what=f"M3 x 8 ISO 4762 down through deck 0's ear into {q['name']} (2.5 hex key from above)")
        head(f"pad bolt {k + 1}", x, y, ST.E1, 5.5, 3.0)
    add(id="buck", kind="part", parts=["buck 12 V"], ways=[above, ("in from -y, over its rail", [[0, 0, 6.0], [0, -80.0, 6.0]])],
        needs=["deck 0"], what="buck 12 V into deck 0's pocket between the rails")
    for j, xa in enumerate(ST.BUCK_TIES):
        add(id=f"buck tie {j + 1}", kind="tie", lo=[xa, -11.5], hi=[xa + 1.6, 11.5], zp=ST.B0, needs=["buck"], ignore=["buck"],
            what=f"buck 12 V: zip tie {j + 1} down one slot, under deck 0, up the other")
    add(id="Pi", kind="part", parts=["Pi 5 + Active Cooler", "Pi 5 Active Cooler (fins and fan)"],
        ways=[above, ("in from -y over the posts", [[0, 0, 1.0], [0, -95.0, 1.0]])],
        needs=["deck 0"] + [f"post insert {k + 1}" for k in range(4)], what="Pi 5 with its Active Cooler onto deck 0's posts")
    for k, (x, y) in enumerate(EL.PI_HOLES):
        solids[f"standoff {k + 1}"] = standoff_solid(x, y)
        add(id=f"standoff {k + 1}", kind="part", parts=[f"standoff {k + 1}"], ways=[("down through the Pi's hole", [[0, 0, 40.0]])],
            needs=["Pi", f"post insert {k + 1}"], what=f"standoff {k + 1} (M2.5 x 20 + 6 M-F) through the Pi's hole into the post's insert")
        add(id=f"standoff {k + 1} turn", kind="tool", tool="socket", seat=[x, y, ST.M0 - 6.0], out=up, needs=[f"standoff {k + 1}"],
            ignore=[f"standoff {k + 1}"], what=f"standoff {k + 1} turned home (5 mm socket from above, or fingers)")
    for k, (x, y) in enumerate(EL.STUDS):
        add(id=f"deck 1 insert {k + 1}", kind="tool", tool="iron", seat=[x, y, ST.M1 + EL.STANDOFF], out=up,
            what=f"Ruthex M3 x 5.7 into deck 1's boss {k + 1} from above (iron)")
    solids["deck 1"] = ST.deck1()
    add(id="deck 1", kind="part", parts=["deck 1"], ways=[above, ("in from -y over the standoffs", [[0, 0, 1.0], [0, -95.0, 1.0]])],
        needs=[f"standoff {k + 1}" for k in range(4)], what="deck 1 down onto the standoffs")
    for k, (x, y) in enumerate(EL.PI_HOLES):
        add(id=f"deck 1 screw {k + 1}", kind="tool", tool="key", seat=[x, y, ST.M1 + 2.8], out=up, needs=["deck 1"],
            what=f"M2.5 x 6 down through deck 1 into standoff {k + 1} (2.0 hex key from above)")
        head(f"deck 1 screw {k + 1}", x, y, ST.M1, 4.5, 2.5)
    shelf_ways = [above, ("in from -y", [[0, 0, 1.0], [0, -80.0, 1.0]])]
    for nm in ("UBEC 5 V", "RX XR2", "light switch", "ESC cap"):
        add(id=nm, kind="part", parts=[nm], ways=shelf_ways, needs=["deck 1"], what=f"{nm} onto deck 1 (VHB)")
        if nm == "UBEC 5 V":
            (ulx, uly), (uhx, uhy) = EL.SHELF_ITEMS[nm][:2]; xc = (ulx + uhx) / 2
            pairs = [((xc - 0.8, yc - 6.0), (xc + 0.8, yc + 6.0)) for yc in (-12.0, 12.0)]
        else:
            sl = EL.tie_slots(nm); pairs = [(sl[0][0], sl[1][1])]
        for j, (lo, hi) in enumerate(pairs):
            add(id=f"{nm} tie {j + 1}", kind="tie", lo=[lo[0], lo[1]], hi=[hi[0], hi[1]], zp=ST.M0, needs=[nm], ignore=[nm],
                what=f"{nm}: zip tie {j + 1} down one slot, under deck 1, up the other")
    add(id="power board", kind="part", parts=["power board"], ways=[above, ("in from -y", [[0, 0, 1.0], [0, -95.0, 1.0]])],
        needs=["deck 1"] + [f"deck 1 insert {k + 1}" for k in range(4)],
        what="power board (V1's 55A 4-in-1 model with its 10 spacers) onto deck 1's insert bosses")
    add(id="FC", kind="part", parts=["FC MicoAir743-Lite"], ways=[above, ("in from -y", [[0, 0, 1.0], [0, -95.0, 1.0]])],
        needs=["power board"], what="FC MicoAir743-Lite on its soft rubber grommets over the spacers")
    for k, (x, y) in enumerate(EL.STUDS):
        add(id=f"FC screw {k + 1}", kind="tool", tool="key", seat=[x, y, ST.FC_SEAT + 3.3], out=up, needs=["FC"],
            what=f"FC stack M3 x 20 {k + 1} down through FC, grommets, spacer and power board into deck 1's insert (2.5 hex key from above)")
        head(f"FC screw {k + 1}", x, y, ST.FC_SEAT, 5.5, 3.0)
    return steps, solids


def part_solids(c, extra, names):
    return union([to_mf(extra[n]) if n in extra else to_mf(c.solids[n]) for n in names])


def path_points(path, step=STEP):
    pts = [np.zeros(3)] + [np.asarray(q, float) for q in path]
    out = [np.zeros(3)]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * (i / n) for i in range(1, n + 1)]
    return out


def _tilted(o, deg, az):
    o = np.asarray(o, float) / np.linalg.norm(o)
    e1 = np.cross(o, [0, 0, 1.0]) if abs(o[2]) < 0.9 else np.cross(o, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(o, e1)
    a, b = np.radians(deg), np.radians(az)
    return np.cos(a) * o + np.sin(a) * (np.cos(b) * e1 + np.sin(b) * e2)


def hits_of(reg, obst, base=None):
    out = {}
    for nm, m in obst:
        v = inter(reg, m)
        if v > EPS + (base or {}).get(nm, 0.0):
            out[nm] = round(v, 2)
    return out


def sweep_hits(m, path, obst, pose_overlap):
    """the part moved along its way in, 1 mm steps on the real meshes: {obstacle: (first mm, mm3)}"""
    sw = sweep_hull(m, path); out = {}
    cand = [(nm, o) for nm, o in obst if inter(sw, o) > EPS]
    if not cand:
        return out
    d = 0.0; prev = np.zeros(3)
    for t in path_points(path)[1:]:
        d += float(np.linalg.norm(t - prev)); prev = t
        mt = m.translate(tuple(float(c) for c in t))
        for nm, o in cand:
            if nm in out:
                continue
            v = inter(mt, o)
            if v > EPS + pose_overlap.get(nm, 0.0):
                out[nm] = (round(d, 1), round(v, 2))
    return out


def install_check(c, extra, steps, bench, log=print):
    """each step against the bench and against every other step's part or hardware in place; then an order that works"""
    t0 = time.time()
    S = {s["id"]: s for s in steps}
    placed = {}
    for s in steps:
        if s["kind"] == "part":
            placed[s["id"]] = part_solids(c, extra, s["parts"])
        elif s["kind"] == "hw":
            placed[s["id"]] = s["solid"]
    pose = {}
    for sid, m in placed.items():
        if S[sid]["kind"] == "part":
            pose[sid] = {nm: round(v, 2) for nm, v in [("bench", inter(m, bench))] + [(o, inter(m, placed[o])) for o in placed if o != sid]
                         if v > EPS}
    res = {}
    for s in steps:
        sid = s["id"]; skip = set(s.get("ignore", [])) | {sid}
        others = [(o, placed[o]) for o in placed if o not in skip]
        bn_ = [] if s.get("off") else [("bench", bench)]          # off: done in hand, before its part goes on the bench
        if s["kind"] == "part":
            m = placed[sid]; ways = []
            for w, pth in s["ways"]:
                ways.append(dict(way=w, path=pth, bench=sweep_hits(m, pth, bn_, pose[sid]) if bn_ else {},
                                 before=sweep_hits(m, pth, others, pose[sid])))
            res[sid] = dict(kind="part", ways=ways, pose_overlap=pose[sid])
        elif s["kind"] == "tool":
            tl = tool_solid(s["tool"], s["seat"], s["out"])
            hb = hits_of(tl, bn_) if bn_ else {}; ho = hits_of(tl, others)
            r = dict(kind="tool", tool=TOOLS[s["tool"]]["label"], bench=hb, before=ho, tilt=None, off=bool(s.get("off")))
            if hb and s["tool"] == "key":                           # a ball-end key turns a screw up to 25 deg off its axis
                for deg in (10.0, 15.0, 20.0, 25.0):
                    for az in range(0, 360, 30):
                        dv = _tilted(s["out"], deg, az)
                        if not hits_of(tool_solid("key", s["seat"], dv), [("bench", bench)]):
                            r["tilt"] = dict(deg=deg, dir=np.round(dv, 3).tolist()); break
                    if r["tilt"]:
                        break
            res[sid] = r
        elif s["kind"] == "tie":
            lo, hi = np.asarray(s["lo"], float), np.asarray(s["hi"], float)
            reg = mbox([lo[0], lo[1], s["zp"] - TIE["under"]], [hi[0], hi[1], s["zp"] - 0.05])
            res[sid] = dict(kind="tie", bench=hits_of(reg, [("bench", bench)]), before=hits_of(reg, others))
        else:
            res[sid] = dict(kind="hw", bench=hits_of(s["solid"], [("bench", bench)]), before={})
    log(f"  install: {len(steps)} steps probed ({time.time() - t0:.0f} s)")
    choice_sets = []
    for s in steps:
        if s["kind"] == "part":
            ok = [i for i, w in enumerate(res[s["id"]]["ways"]) if not w["bench"]]
            choice_sets.append(ok or [None])
        else:
            choice_sets.append([0])
    idx = {s["id"]: i for i, s in enumerate(steps)}
    best = None
    for combo in itertools.product(*choice_sets):
        edges, why = {s["id"]: set() for s in steps}, {}
        for s, ch in zip(steps, combo):
            sid = s["id"]
            for n in s.get("needs", []):
                edges[n].add(sid)
            r = res[sid]
            blk = (r["ways"][ch]["before"] if ch is not None else {}) if s["kind"] == "part" else r["before"]
            for o in blk:
                if o in s.get("needs", []):
                    continue
                edges[sid].add(o); why[(sid, o)] = blk[o]
        indeg = {k: 0 for k in edges}
        for a in edges:
            for b in edges[a]:
                indeg[b] += 1
        ready = sorted([k for k, v in indeg.items() if v == 0], key=lambda k: idx[k]); order = []
        while ready:
            k = ready.pop(0); order.append(k)
            for b in sorted(edges[k], key=lambda q: idx[q]):
                indeg[b] -= 1
                if indeg[b] == 0:
                    ready.append(b); ready.sort(key=lambda q: idx[q])
        if len(order) == len(steps):
            best = (combo, order, why, []); break
        if best is None or len(order) > len(best[1]):
            best = (combo, order, why, [k for k, v in indeg.items() if v > 0])
    combo, order, why, stuck = best
    ways = {s["id"]: (res[s["id"]]["ways"][ch]["way"] if ch is not None else None) for s, ch in zip(steps, combo) if s["kind"] == "part"}
    fixed = [dict(first=a, then=b, because=f"{b} in place blocks {a}" + (f" (at {v[0]} mm, {v[1]} mm3)" if isinstance(v, tuple)
                                                                         else f" ({v} mm3)"))
             for (a, b), v in why.items() if b not in S[a].get("needs", []) and not b.endswith(" head")]
    problems = []
    for s in steps:
        r = res[s["id"]]
        if s["kind"] == "part" and ways[s["id"]] is None:
            problems.append(dict(step=s["id"], what="no way in clear of the bench",
                                 ways=[dict(way=w["way"], blocked_by_bench=w["bench"]) for w in r["ways"]]))
        elif s["kind"] in ("tool", "tie", "hw") and r["bench"]:
            if s["kind"] == "tool" and r.get("tilt"):
                problems.append(dict(step=s["id"], what=f"straight tool blocked by the bench; a ball-end key at {r['tilt']['deg']:g} deg reaches",
                                     bench=r["bench"]))
            else:
                problems.append(dict(step=s["id"], what=f"{s['kind']} blocked by the bench", bench=r["bench"]))
    if stuck:
        problems.append(dict(step=", ".join(stuck), what="no order: these block each other"))
    need_of = {s["id"]: set(s.get("needs", [])) for s in steps}

    def after(sid):
        out, todo = set(), [sid]
        while todo:
            q = todo.pop()
            for k, v in need_of.items():
                if q in v and k not in out:
                    out.add(k); todo.append(k)
        return out
    service = {}
    for s in steps:
        if s["kind"] != "part":
            continue
        sid = s["id"]; skip = after(sid) | {sid} | set(s.get("ignore", []))
        others = [(o, placed[o]) for o in placed if o not in skip]
        r = []
        for w, pth in s["ways"]:
            r.append(dict(way=w, blocked_by=sweep_hits(placed[sid], pth, [("bench", bench)] + others, pose[sid])))
        clear = [q["way"] for q in r if not q["blocked_by"]]
        blk = sorted({o for q in r for o in q["blocked_by"]}) if not clear else []
        service[sid] = dict(out_first=sorted([q for q in after(sid) if S[q]["kind"] == "part"], key=lambda q: idx[q]),
                            way=clear[0] if clear else None, also_out=blk, ways=r if not clear else None)
    return dict(order=order, ways=ways, fixed_order=fixed, problems=problems, steps=res, service=service,
                rule=f"each part along its way in (1 mm steps, real meshes) and each tool along a straight line from outside, against the "
                     f"bench and the parts and hardware already in; contact in the pose (pose_overlap) is allowed; a cut over {EPS} mm3 "
                     f"blocks", seconds=round(time.time() - t0, 1))


# ---------------------------------------------------------------------------------------------------- the stack on the built core
def hub_check(D, p, c, extra, near=3.0, log=print):
    """the stack's pieces in pose against the core as built (6 Dec, the core owner): every core hub (DS.bn on this frame) and every
    tube that passes near the stack (its member's line, its own diameter), gaps by Manifold.min_gap (M); each must be >= ST.HUB_CLEAR"""
    t0 = time.time()
    used = {x for m in D.members for x in (m["a"], m["b"])}
    hubs = [(f"hub {n}", to_mf(DS.bn(D, n, p))) for n, v in D.nodes.items() if v["body"] == "core" and n in used]
    pieces = {"deck 0": extra["deck 0"], "deck 1": extra["deck 1"], "flow clip": c.solids["flow clip"],
              "flow MTF-02P": c.solids["flow MTF-02P"], "flow screw heads": extra["flow heads"]}
    for nm in HELD:
        if nm in c.solids and nm not in pieces:
            pieces[nm] = c.solids[nm]
    for k in range(4):
        pieces[f"standoff {k + 1}"] = extra[f"standoff {k + 1}"]
    pieces = {k: to_mf(v) for k, v in pieces.items()}
    lo = np.min([bbox(m)[0] for m in pieces.values()], axis=0) - 30.0; hi = np.max([bbox(m)[1] for m in pieces.values()], axis=0) + 30.0
    tubes = []
    for m in D.members:
        sec = DS.SECTIONS[m["section"]]
        if sec.get("printed"):
            continue
        a, b = np.asarray(D.nodes[m["a"]]["p"], float), np.asarray(D.nodes[m["b"]]["p"], float)
        if np.any(np.minimum(a, b) > hi) or np.any(np.maximum(a, b) < lo):
            continue
        tubes.append((f"tube {m['name']}", to_mf(mcyl(a, b, sec["d_out"] / 2, seg=24))))
    rows = []
    for pn, pm in pieces.items():
        for on, om in hubs + tubes:
            g = float(pm.min_gap(om, near + 0.5))
            if g < near:
                rows.append(dict(piece=pn, core=on, gap_mm=round(g, 2), overlap_mm3=round(inter(pm, om), 2) if g < 0.01 else 0.0))
    rows.sort(key=lambda r: r["gap_mm"])
    low = [r for r in rows if r["gap_mm"] < ST.HUB_CLEAR - 0.005]
    log(f"  core hubs: {len(hubs)} hubs, {len(tubes)} tubes near the stack; {len(rows)} pairs under {near:g}, {len(low)} under "
        f"{ST.HUB_CLEAR:g} ({time.time() - t0:.0f} s)")
    return dict(rule=f"every stack piece in pose >= {ST.HUB_CLEAR:g} mm off every core hub and tube as built on this frame (DS.bn, the "
                     f"members' lines at their tube diameters; M, Manifold.min_gap)", clear=not low, under_clearance=low,
                min_per_piece={pn: min([r["gap_mm"] for r in rows if r["piece"] == pn], default=f">= {near:g}") for pn in pieces},
                pairs_under_3mm=rows, hubs=len(hubs), tubes=len(tubes))


# ---------------------------------------------------------------------------------------------------- print files
def slice_light(t, walls, infill, line=0.42, layer=0.2, top_bottom=5):
    """mm3 at the print settings (E): walls x line inside every face, top and bottom skins, the rest at the infill share"""
    from solid_check import voxels
    from scipy import ndimage as ndi
    pitch = 0.4
    lo = t.bounds[0] - 2 * pitch; hi = t.bounds[1] + 2 * pitch
    shape = tuple(int(np.ceil((hi[k] - lo[k]) / pitch)) for k in range(3))
    V = voxels(t, pitch, lo, shape)
    d = ndi.distance_transform_edt(V) * pitch
    shell = min(walls * line, top_bottom * layer)
    solid_v = float(V.sum()) * pitch ** 3; inner = float((d > shell).sum()) * pitch ** 3
    return solid_v - inner + infill * inner


def print_file(name, m, material, walls, infill, down=(0.0, 0.0, -1.0)):
    """oriented as printed (its own -z face down), saved, solid-checked on the exact file; grams, support and time"""
    t = to_tm(m)
    o, n, area = OC.orient(t, down=list(down))
    T = trimesh.registration.procrustes(t.vertices, o.vertices, reflection=False, scale=False)[0]
    path = os.path.join(OUT, f"{name}.stl")
    o.export(path)
    res, line = OC.solid_check(path)
    nrm = o.face_normals; zc = o.triangles_center[:, 2]
    over = (nrm[:, 2] < -np.cos(np.radians(45))) & (zc > 0.05)
    sup_mm3 = float((o.area_faces[over] * np.abs(nrm[over, 2]) * zc[over]).sum()) * OC.SUPPORT_FILL
    bed = float(o.area_faces[(nrm[:, 2] < -0.999) & (zc < 0.05)].sum())
    rho = MATS.rho(material)
    return dict(file=rel(path), path=path, mesh=o, pose=T, material=material, solid=res, solid_line=line,
                g=round(abs(o.volume) * rho, 1), g_print=round(slice_light(o, walls, infill) * rho, 1), walls=walls, infill=infill,
                size=np.round(o.extents, 1).tolist(), bed_mm2=round(bed, 0), support_g=round(sup_mm3 * rho, 1),
                minutes=round(OC.print_time_min(o), 0), fits=bool(np.all(o.extents <= 180.0)))


def bench_assembly(c, F, out_path):
    """the bench and the stack (print files put back in pose) with the bought parts and every screw: for screws.py"""
    A = json.load(open(ASM)) if os.path.exists(ASM) else dict(parts=[])
    stage = {"core bench": 0, "stack deck 0": 1, "buck 12 V": 1, "flow clip": 1, "flow MTF-02P": 1, "Pi 5 + Active Cooler": 2,
             "Pi 5 Active Cooler (fins and fan)": 2, "stack deck 1": 3, "UBEC 5 V": 3, "RX XR2": 3, "light switch": 3, "ESC cap": 3,
             "power board": 4, "FC MicoAir743-Lite": 4}
    parts = []
    for nm, key in (("core bench", "core_bench"), ("stack deck 0", "stack_deck0"), ("stack deck 1", "stack_deck1")):
        parts.append(dict(name=nm, group="core", stage=stage[nm], mesh=F[key]["file"], pose=np.linalg.inv(F[key]["pose"]).round(6).tolist()))
    for nm in HELD:
        r = next((x for x in A.get("parts", []) if x["name"] == nm and x.get("mesh")), None)
        if r:
            q = dict(name=nm, group=r.get("group", "core"), stage=stage.get(nm, 2), mesh=r["mesh"])
            if nm in UPPER:
                T = np.eye(4); T[2, 3] = ST.DZ_UP; q["pose"] = T.tolist()
            if nm in FLOW_PARTS:
                T = np.eye(4); T[0, 3] = ST.FLOW_DX; q["pose"] = T.tolist()
            parts.append(q)

    def scr(name, group, stage_, seat, out, size, into, clamps):
        sp = DS.SCREWS[size.split(" x ")[0]]
        return dict(name=name, group=group, stage=stage_, seat=[round(float(v), 3) for v in seat], out=out, size=size,
                    head_d=sp["head_d"], head_h=sp["head_h"], washer_d=0.0, washer_t=0.0, into=into, bench=None, clamps=clamps, note="",
                    node=None)
    screws = []
    for k, q in enumerate(ST.PADS):
        screws.append(scr(f"pad bolt M3 x 8 {k + 1}", "stack pads", 1, [q["xy"][0], q["xy"][1], ST.E1], [0, 0, 1], "M3 x 8",
                          f"Ruthex M3 in {q['name']}", ["stack deck 0", "core bench"]))
    for k, (x, y) in enumerate(EL.PI_HOLES):
        screws.append(scr(f"deck 1 M2.5 x 6 {k + 1}", "stack deck 1", 3, [x, y, ST.M1], [0, 0, 1], "M2.5 x 6", f"standoff {k + 1}",
                          ["stack deck 1"]))
    for k, (x, y) in enumerate(EL.STUDS):
        screws.append(scr(f"FC stack M3 x 20 {k + 1}", "FC stack", 4, [x, y, ST.FC_SEAT], [0, 0, 1], "M3 x 20", "Ruthex M3 in deck 1",
                          ["FC MicoAir743-Lite", "power board"]))
    for s in c.extra.get("screws", []):
        if s["group"] == "flow":
            s = dict(s); s["stage"] = 1; s["clamps"] = ["flow clip", "stack deck 0"]
            s["bench"] = ["stack deck 0", "flow clip", "flow MTF-02P"]; s["note"] = "deck 0 in hand, before it goes on the pads"
            screws.append(s)
    J = dict(name="Overseer V2 core bench with the electronics stack (core_bench.py)",
             note="the bench (the core's four pads), the stack's two decks and the bought parts, in the drone's frame", parts=parts,
             screws=screws, slides=[])
    json.dump(J, open(out_path, "w"), indent=1)
    return J


# ---------------------------------------------------------------------------------------------------- pictures
def pic_print(t, out, title, lines, col):
    """a print file as printed: three views, from below, and two sections; red overhangs, blue bed"""
    from PIL import Image
    from duet.bumpers import v2pics as VP
    W, H = 1500, 900
    img = Image.new("RGB", (W, H), VP.BG)
    VP.text(img, (24, 14), [title], size=22)
    y = VP.text(img, (24, 48), lines, size=14) + 6
    cell = (W - 48) // 4
    views = [((1, -1.3, 0.9), "as printed"), ((-1, 1.3, 0.9), "as printed, far side"), ((0, -1, 0.0001), "side"),
             ((0.0001, -0.3, -1), "from below (bed face)")]
    sc = None
    for i, (v, nm) in enumerate(views):
        bx = (24 + i * cell, y + 24, 24 + (i + 1) * cell - 12, y + 24 + (H - y - 80) // 2)
        s_ = VP.draw_meshes(img, bx, [(t, col)], v, scale=sc, overhang=True)
        sc = sc or s_
        VP.text(img, (bx[0], y), [nm], size=14)
    y2 = y + 24 + (H - y - 80) // 2 + 10
    c = t.bounds.mean(0)
    for i, (nrm, nm) in enumerate((((0, 1, 0), f"section y = {c[1]:.0f} (print frame)"), ((1, 0, 0), f"section x = {c[0]:.0f}"))):
        bx = (24 + i * 2 * cell, y2 + 24, 24 + (i + 1) * 2 * cell - 12, H - 40)
        VP.draw_section(img, bx, [(t, col)], scale=sc, origin=c, normal=nrm, axis_line=False)
        VP.text(img, (bx[0], y2), [nm], size=14)
    VP.text(img, (24, H - 28), ["red: overhang past 45 deg (tree supports); blue: on the bed; 10 mm = %.0f px" % (10 * sc)], size=12,
            fill=(110, 110, 110))
    img.save(out)


def pic_parts(items, out, title, lines):
    """the stack on the bench in the drone's frame: from the -y side, from above, and a section through the Pi's front standoffs"""
    from PIL import Image
    from duet.bumpers import v2pics as VP
    W, H = 1500, 900
    img = Image.new("RGB", (W, H), VP.BG)
    VP.text(img, (24, 14), [title], size=22)
    y = VP.text(img, (24, 48), lines, size=14) + 6
    cell = (W - 48) // 3
    sc = None
    for i, (v, nm) in enumerate((((0.35, -1, 0.45), "from the -y side"), ((0.0001, -0.0001, 1), "from above"))):
        bx = (24 + i * cell, y + 24, 24 + (i + 1) * cell - 12, H - 40)
        s_ = VP.draw_meshes(img, bx, items, v, scale=sc)
        sc = sc or s_
        VP.text(img, (bx[0], y), [nm], size=14)
    bx = (24 + 2 * cell, y + 24, W - 24, H - 40)
    VP.draw_section(img, bx, items, scale=sc, origin=(16.5, 0, 0), normal=(1, 0, 0), axis_line=False)
    VP.text(img, (bx[0], y), ["section x = 16.5 (the Pi's front standoffs)"], size=14)
    img.save(out)


# ---------------------------------------------------------------------------------------------------- json, readme, main
def jsonable(o):
    if isinstance(o, dict):
        return {str(k): jsonable(v) for k, v in o.items() if not isinstance(v, (mf.Manifold, trimesh.Trimesh))}
    if isinstance(o, (list, tuple)):
        return [jsonable(v) for v in o]
    if isinstance(o, (np.floating, np.integer, np.bool_)):
        return o.item()
    if isinstance(o, np.ndarray):
        return jsonable(o.tolist())
    return o


def prompt_text(F):
    b, d0, d1 = F["core_bench"], F["stack_deck0"], F["stack_deck1"]
    tot_sup = round(b["support_g"] + d0["support_g"] + d1["support_g"], 1)
    return (
        "Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git fetch, check out "
        "claude/duet-version-u2vinb (the Duet branch).\n"
        "Parts: Overseer V2 core bench (the core's four pads) and the electronics stack's two decks (the real parts), folder "
        f"{rel(OUT)}:\n"
        f"  {os.path.basename(b['file'])}: PCTG (3D-Fuel Tough Pro), {b['size'][0]} x {b['size'][1]} x {b['size'][2]} mm, 4 walls, 15 % gyroid, "
        f"about {b['g_print']} g, support about {b['support_g']} g (E)\n"
        f"  {os.path.basename(d0['file'])}: PCTG-CF (RANKI CF PCTG), {d0['size'][0]} x {d0['size'][1]} x {d0['size'][2]} mm, 4 walls, 40 % gyroid, "
        f"about {d0['g_print']} g, support about {d0['support_g']} g (E)\n"
        f"  {os.path.basename(d1['file'])}: PCTG-CF, {d1['size'][0]} x {d1['size'][1]} x {d1['size'][2]} mm, 4 walls, 40 % gyroid, "
        f"about {d1['g_print']} g, support about {d1['support_g']} g (E)\n"
        "All three read solid_check PASS on these exact files.\n"
        "Bambu Studio, A1 mini, hardened 0.4 nozzle, 0.20 mm layers, 5 top and 5 bottom layers. Import each file as saved (flat side "
        "down, do not re-orient). Tree(auto) supports 30 deg global, kept out of every hole. Two plates: the bench in PCTG, the two "
        "decks together in PCTG-CF.\n"
        f"Ctrl+R slice each plate; report time, filament g and support g per plate (the estimate is about {tot_sup} g of support "
        "in all; if a plate's support is over 25 % of its parts' mass, stop and tell Spark). Check these holes stay free of "
        "support: the bench's four Ø4.0 insert holes; deck 0's four Ø3.6 post bores, two Ø4.0 flow-boss holes and four Ø3.4 ear "
        "holes; deck 1's four Ø4.0 boss holes, four Ø2.9 standoff holes and every zip-tie slot.\n"
        "Send to the A1 mini only after Spark says go.")


def readme(J):
    F = J["print"]; I = J["install"]; S = J["stack"]
    L = ["# Overseer V2 core bench: the electronics stack on the core's pads", "",
         "The core's side of the electronics interface (`duet/overseer/elec_stack_interface.json`): its four pads at their true places, "
         "on light columns and bars, with the stack's two real decks printed beside it. The real stack is built on it, so a fit here "
         "is a fit on the core (Spark 6 Dec: \"it should be just like the final core if it all fits then the final core should fit as "
         "well\"; \"parts stack ontop of eachother with adapters from one layer to another\"). Made by `duet/overseer/core_bench.py` "
         "from `duet/overseer/elec_stack.py`; nothing drawn by hand. It replaces the ten separate electronics coupons (`../README.md`).",
         "", f"Frame: {J['frame']}.", ""]
    for k in ("core_bench", "stack_deck0", "stack_deck1"):
        L += [f"![{k}]({k}.png)", ""]
    pads = ", ".join(f"{q['name']} ({q['centre'][0]:g}, {q['centre'][1]:g})" for q in J["pads"])
    loads = "; ".join(f"{k} tension {v['tension']:g} N, compression {v['compression']:g} N, shear {v['shear']:g} N"
                      for k, v in J["pad_loads"].items())
    L += ["![the stack on the bench](core_bench_parts.png)", "",
          "## The stack", "",
          f"{S['mass_g']} g in all (E/M; with the design's 80 g wire bundle), CG ({', '.join(f'{v:g}' for v in S['cg'])}) in the "
          f"drone frame. Pads: {pads}; top faces z {J['pads'][0]['top_face_z']:g}; M3 x 8 ISO 4762 down into Ruthex M3 x 5.7. Worst "
          f"pad loads (E): {loads}.", "",
          "The FC's -y slide-out is gone: in the stack the FC is the top layer and lifts straight up after its four M3 x 20; deck 1 "
          "lifts off with everything on it after its four M2.5 x 6.", "",
          "## What is on it", "", "| Part | Held by |", "|---|---|"]
    for a, b in HOW:
        L.append(f"| {a} | {b} |")
    L += ["", "Elsewhere (not in the stack):", "", "| Part | Held by | Its fit test |", "|---|---|---|"]
    for a, b, c_ in ELSEWHERE:
        L.append(f"| {a} | {b} | {c_} |")
    L += ["", "## Bench style (DEFAULT: A)", "", "| Style | What | g printed (E) | True to the core |", "|---|---|---|---|"]
    for r in J["styles"]:
        L.append(f"| {r['style']} | {r['what']} | {r['g']} | {r['truth']} |")
    L += ["", "## Install check", "",
          f"{I['rule']}. Tools (E): {'; '.join(v['label'] for v in TOOLS.values())}. Result: "
          f"{'every part, screw, standoff and insert has an order and a way in' if not I['problems'] else str(len(I['problems'])) + ' problem(s), below'}.",
          "", "Order:", ""]
    for k, sid in enumerate([q for q in I["order"] if not q.endswith(" head")], 1):
        way = I["ways"].get(sid)
        L.append(f"{k}. {I['what'][sid]}" + (f" ({way})" if way else ""))
    L += ["", "Must go in this order (the second blocks the first's way or tool):", ""]
    for f_ in I["fixed_order"]:
        L.append(f"- {f_['first']} before {f_['then']}: {f_['because']}")
    if I["problems"]:
        L += ["", "Problems:", ""] + [f"- {q['step']}: {q['what']}" for q in I["problems"]]
    if I.get("notes"):
        L += ["", "Notes:", ""] + [f"- {n}" for n in I["notes"]]
    L += ["", "Taking one part out of the finished stack (everything else stays in):", ""]
    for sid, v in I["service"].items():
        L.append(f"- {sid}: " + (f"out {v['way']}" if v["way"] else f"take out {', '.join(v['also_out'])} first")
                 + (f" (after {', '.join(v['out_first'])})" if v["out_first"] else ""))
    P = J["screw_probe"]
    L += ["", f"Repo screw probe (`duet/overseer/screws.py` on `bench_assembly.json`): {P.get('passed')} "
              f"({', '.join(f'{k} {v}' for k, v in (P.get('by_group') or {}).items())}). Full results: `bench_screws.json`.", "",
          "## Print", ""]
    for k, f_ in F.items():
        L.append(f"- `{os.path.basename(f_['file'])}`: {f_['material_label']}, {f_['g']} g solid (M), about {f_['g_print']} g at "
                 f"{f_['walls']} walls and {round(100 * f_['infill'])} % gyroid (E), {f_['size'][0]} x {f_['size'][1]} x {f_['size'][2]} mm, "
                 f"bed contact {f_['bed_mm2']:g} mm2, tree supports about {f_['support_g']} g (E), about {f_['minutes']:g} min (E), "
                 f"solid_check {f_['solid']}.")
    L += ["", "Each is saved flat side down (its own -z face, as it sits in the drone). Two plates: the bench in PCTG; the decks in "
              "PCTG-CF (hardened nozzle).", "",
          "Slicing prompt for the laptop:", "", "```", J["prompt"], "```", "",
          "## Regenerate", "", "```", "python3 duet/overseer/elec_stack.py     # the interface",
          "python3 duet/overseer/core_bench.py     # this folder, the install check and the screw probe", "```", "",
          "Tags: M mesh (this build), C drawn, E estimate, spec maker datasheet."]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-probe", action="store_true")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    t0 = time.time()

    def log(s):
        print(f"[{time.time() - t0:6.0f} s] {s}", flush=True)
    ST.main()
    IF = json.load(open(ST.OUT_JSON))
    D, p = design_state(); log("design built")
    c = bought(D, p); log(f"bought parts: {sorted(n for n in c.solids if n in HELD)}")
    same = check_meshes(c); log(f"meshes vs the assembly: {same}")
    bench = bench_base()
    steps, extra = install_model(c)
    I = install_check(c, extra, steps, bench, log=log)
    I["what"] = {s["id"]: s["what"] for s in steps}
    notes = []
    for sid, r in I["steps"].items():
        if sid.endswith(" turn") and r["before"]:
            notes.append(f"{sid}: the 5 mm socket (Ø8, E) reaches it straight from above while deck 1 is off; once they are in, "
                         f"{', '.join(r['before'])} block it (so the order turns it before deck 1 goes on)")
    I["notes"] = notes
    log(f"install: {len(I['order'])} of {len(steps)} in order, {len(I['problems'])} problems, {len(I['fixed_order'])} fixed pairs")
    H = hub_check(D, p, c, extra, log=log)
    for f in os.listdir(OUT):
        if f.endswith((".stl", ".png")) or f in ("core_bench.json", "bench_assembly.json", "bench_screws.json", "core_bench_FAILED.json"):
            os.remove(os.path.join(OUT, f))
    F = {}
    for key, m, mat, walls, infill, lab in (("core_bench", bench, "pctg", 4, 0.15, "PCTG (3D-Fuel Tough Pro)"),
                                           ("stack_deck0", extra["deck 0"], ST.MAT, 4, 0.40, "PCTG-CF (RANKI CF PCTG)"),
                                           ("stack_deck1", extra["deck 1"], ST.MAT, 4, 0.40, "PCTG-CF (RANKI CF PCTG)")):
        F[key] = print_file(key, m, mat, walls, infill); F[key]["material_label"] = lab
        log(f"{key}: solid_check {F[key]['solid']} ({F[key]['solid_line'][:160]}), {F[key]['g']} g, ~{F[key]['g_print']} g printed")
    bad = [k for k, v in F.items() if v["solid"] != "PASS"]
    if bad:
        json.dump(jsonable(dict(print=F, install=I)), open(os.path.join(OUT, "core_bench_FAILED.json"), "w"), indent=1)
        raise SystemExit(f"solid_check FAIL on {bad}: fix the design, nothing saved as ready")
    from duet.bumpers import v2pics as VP
    cf = (60, 60, 66)
    for key, col in (("core_bench", VP.COL["pctg"]), ("stack_deck0", cf), ("stack_deck1", cf)):
        f_ = F[key]
        pic_print(f_["mesh"], os.path.join(OUT, f"{key}.png"), f"{key}.stl as printed ({f_['material_label']})",
                  [f"{f_['size'][0]} x {f_['size'][1]} x {f_['size'][2]} mm, {f_['g']} g solid (M), ~{f_['g_print']} g at "
                   f"{f_['walls']} walls {round(100 * f_['infill'])} % (E), supports ~{f_['support_g']} g (E), ~{f_['minutes']:g} min (E)",
                   f"solid_check {f_['solid']} on the exact file"], col)
    cols = {"Pi 5 + Active Cooler": (60, 140, 80), "Pi 5 Active Cooler (fins and fan)": (90, 90, 96), "power board": (40, 90, 160),
            "FC MicoAir743-Lite": (200, 120, 40), "UBEC 5 V": (150, 80, 160), "ESC cap": (70, 70, 70), "RX XR2": (180, 60, 60),
            "light switch": (120, 120, 50), "buck 12 V": (60, 120, 140), "flow MTF-02P": (90, 90, 96), "flow clip": (220, 215, 205)}
    items = [(to_tm(bench), VP.COL["pctg"]), (to_tm(extra["deck 0"]), cf), (to_tm(extra["deck 1"]), cf)]
    items += [(to_tm(extra[f"standoff {k + 1}"]), (200, 170, 60)) for k in range(4)]
    items += [(c.solids[nm], cols[nm]) for nm in HELD if nm in c.solids]
    S = IF["stack"]
    pic_parts(items, os.path.join(OUT, "core_bench_parts.png"), "The electronics stack on the bench (the core's four pads), drone frame",
              [f"bench PCTG (light), decks PCTG-CF (dark), standoffs brass; stack {S['mass_g']} g, CG {S['cg']} (E/M)",
               f"install: {'every step has an order and a way in' if not I['problems'] else str(len(I['problems'])) + ' problem(s)'}; "
               f"{len(I['fixed_order'])} fixed pairs"])
    log("pictures")
    probe = {}
    if not a.no_probe:
        asm = os.path.join(OUT, "bench_assembly.json")
        bench_assembly(c, F, asm)
        R = SC.run(asm, log=lambda s_: log("  " + s_))
        json.dump(R, open(os.path.join(OUT, "bench_screws.json"), "w"), indent=1)
        probe = dict(passed=R.get("passed"), by_group=R.get("by_group"), ball_end=R.get("ball_end"),
                     fails=[dict(name=r["name"], head=r["head_blocked_by"], tool=r["tool_blocked_by"], final=r["final_blocked_by"])
                            for r in R["screws"] if not r["result"].startswith("pass")])
    for f_ in F.values():
        f_.pop("mesh", None); f_.pop("path", None); f_["pose"] = np.round(f_["pose"], 6).tolist()
    J = dict(name="Overseer V2 core bench (core_bench.py)", frame=f"claude/duet-version-u2vinb merged frame (front arm tube, KB lugs), "
             f"design XP {p.get('XP')}", interface=rel(ST.OUT_JSON), pads=IF["pads"], pad_loads=IF["loads"]["worst_per_pad"],
             stack=dict(mass_g=S["mass_g"], cg=S["cg"], by_layer=S["by_layer"]), meshes_vs_assembly=same,
             styles=bench_style_table(F["core_bench"]["g_print"]), print=F, prompt=prompt_text(F), install=I, screw_probe=probe,
             core_hubs=H,
             inventory=dict(on=[dict(part=a_, how=b_) for a_, b_ in HOW], elsewhere=ELSEWHERE), seconds=round(time.time() - t0, 0))
    json.dump(jsonable(J), open(os.path.join(OUT, "core_bench.json"), "w"), indent=1)
    open(os.path.join(OUT, "README.md"), "w").write(readme(jsonable(J)))
    log(f"done: {', '.join(k + ' ' + v['solid'] for k, v in F.items())}; written to {rel(OUT)}")


if __name__ == "__main__":
    main()
