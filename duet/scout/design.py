"""Scout Duet: the Scout rebuilt as ONE carbon space frame with a floating battery (Duet = two bodies in concert).

Parts on hand only (dimensions.md A, H; parts-list): EMAX ECO II 2004 x4, Gemfan 5125 x4, 4S 1500 (70 x 33 x 32, 165 g + lead),
MicoAir743 AIO, Radxa Zero 3W, 5 V UBEC, XR2, MTF-02P, Arducam 12MP USB (45 g) on an SG90, Clearhill COB strips, 3.0 carbon
rod, 6 x 4 carbon tube, PCTG and TPU 95A on the A1 mini.

The idea, three parts:
  1. Truss arms. Each motor pod is a printed node held by three 3 mm rods in three directions (two up to the core, one down to
     the keel), so the pod is a node of a truss, not the end of a cantilever: no bending at a root, nothing for a motor to snap
     off with (Overseer arm, 9 Nov), and the arm's first mode is far over blade-pass.
  2. One frame. The cage is triangulated straight into the core and the keel: the roof hangs on four ties to the core through
     the free cross between the props, the floor's four keel nodes are the feet and the basket round the pack. Every node has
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
from duet.lib.design import Design, SECTIONS, PCTG_RHO, TPU_RHO   # noqa: E402

P = dict(
    A=72.0,             # motor offset on x and y (wheelbase 203.6; prop tips 14.6 apart)
    R=64.7, HALF_T=4.0, # Gemfan 5125 swept radius, band half-thickness (dimensions.md A)
    CLR=12.0,           # rod surface to swept band (the repo's 12 mm rule)
    MOTOR_H=19.2, MOTOR_R=12.3, PAD_T=6.0, PAD_R=13.5,
    FLAT=150.5, DIAG=180.0, ZT=18.0, ZB=-18.0,   # cage octagon flats, corner line, top and bottom ring heights
    RD=62.0, RD_REAR=76.0,  # roof diamond nodes on the axes (over the free cross between the props); the rear one further aft
    TIE_Z=10.0,         # roof ties land on bosses on the core's top, above the swept bands (so they never cross a band)
    CORE=dict(x1=30.0, y=15.0, z0=-16.0, z1=5.0), # printed core; its rear face x0 follows the pack (set in build)
    KEEL=dict(y=27.0, z=-64.0, gap=9.0),          # keel / feet nodes round the pack (front and rear gap to the pack's ends)
    PACK=dict(x=-36.0, L=70.0, W=33.0, H=32.0, m=175.0, ztop=-21.0),   # x is solved for balance in main()
    PRELOAD_G=12.0, STROKE=7.0, K_AFTER=6.0,      # floating seat (E): rigid below 12 g, then 6 N/mm for 7 mm, then the stop
    CAM=dict(x1=147.5, L=19.5, W=36.0, H=36.0, zc=-8.0),   # Arducam case (v5's numbers): its nose 3 mm behind the cage's front face
    HEAD=dict(xr=98.0, zb=-16.0, zl=-28.0, yl=12.0, tilt_x=120.0),  # head frame rear face, boom and truss-rod sockets, tilt axis
    BOOM_Z0=-12.0,                                # the boom's core end (inside the core, under the deck)
    CAP=dict(k=120.0, stroke=3.5, k_lat=60.0, stroke_lat=2.5, out=11.0, mass=0.7),   # TPU 95A crush caps on every hull node (E):
                                                  # 5 mm crown of 30 % gyroid TPU over a node boss, ~120 N/mm, 3.5 mm stroke
    FLOOR_TUBES=(("B0", "K0"), ("B6", "K3"), ("K1", "CB1"), ("K2", "CB2")),   # 6 x 4 tube where the frame model needs it: the two long
                                                  # front floor diagonals (nose-down corner crash), the two rear keel ties (rear-foot hit)
)
QUADS = ((1, 1), (-1, 1), (-1, -1), (1, -1))     # pod k sits at (sx A, sy A): 0 front left, 1 rear left, 2 rear right, 3 front right


def octagon(flat, diag):
    a = diag * np.sqrt(2) - flat
    v = [(flat, a), (a, flat), (-a, flat), (-flat, a), (-flat, -a), (-a, -flat), (a, -flat), (flat, -a)]
    return np.array(v)


def cap_dir(n, q):
    """outward axis of a hull node's crush cap: the top ring up and out, the bottom ring down and out, the keel straight down"""
    r = np.hypot(q[0], q[1])
    if n[0] == "T":
        u = np.array([q[0] / r, q[1] / r, 0.7])
    elif n[0] == "B":
        u = np.array([q[0] / r, q[1] / r, -0.5])
    else:
        u = np.array([0.0, 0.0, -1.0])
    return u / np.linalg.norm(u)


def capped(n):
    return n[0] in "TBK" and n[1:].isdigit()


def core_x0(p):
    """the core's rear face: far enough aft to carry the floating seat under the pack's centre"""
    return min(-30.0, p["PACK"]["x"] - 14.0)


def build(p=P, outdir=HERE):
    D = Design("scout_duet", "scout", outdir)
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A, sy * A, 0.0]) for sx, sy in QUADS]
    C, K, PK = p["CORE"], p["KEEL"], p["PACK"]
    x0, x1 = core_x0(p), C["x1"]

    # ---- cage nodes
    oc = octagon(p["FLAT"], p["DIAG"])
    for k, (x, y) in enumerate(oc):
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    for k, (x, y) in enumerate(mids):
        D.node(f"B{k}", [x, y, p["ZB"]], "cage")
    rd = p["RD"]
    xr2 = min(-p["RD_REAR"], x0 - 33.0)          # the rear diamond node rides back with the core so its tie stays >= 33 mm of carbon
    for k, (x, y) in enumerate([(rd, 0), (0, rd), (xr2, 0), (0, -rd)]):
        D.node(f"R{k}", [x, y, p["ZT"]], "cage")
    kf, kr = PK["x"] + PK["L"] / 2 + K["gap"], PK["x"] - PK["L"] / 2 - K["gap"]
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"K{k}", [kf if sx > 0 else kr, sy * K["y"], K["z"]], "cage")

    # ---- core attachment points (slaved to the core body) and pods
    cy, z0, z1 = C["y"], C["z0"], C["z1"]
    zu = z0 + 8.0
    for k, (sx, sy) in enumerate(QUADS):
        xf = x1 if sx > 0 else x0
        D.node(f"CA{k}", [xf, sy * 6.0, zu], "core", body="core")                          # arm socket, end face
        D.node(f"CS{k}", [(x1 - 20.0) if sx > 0 else (x0 + 20.0), sy * cy, zu], "core", body="core")   # arm socket, side face
        D.node(f"CB{k}", [xf, sy * cy, z0 - 2.0], "core", body="core")                      # keel tie, under the bottom corner
    for k, (x, y, z) in enumerate([(x1 - 2.0, 0.0, p["TIE_Z"]), (0.0, cy + 6.0, p["TIE_Z"]), (x0 + 2.0, 0.0, p["TIE_Z"] + 3.0),
                                   (0.0, -cy - 6.0, p["TIE_Z"])]):
        D.node(f"CR{k}", [x, y, z], "core", body="core")      # roof tie bosses on the core's top (the side ones on lugs past the FC)
    D.node("CM", [x1, 0.0, z0 - 2.0], "core", body="core")   # front V brace: both front keel nodes to the core's bottom centre
    zpod = -p["MOTOR_H"] - p["PAD_T"] - 4.0
    for k, (sx, sy) in enumerate(QUADS):
        D.node(f"P{k}", [sx * A, sy * A, zpod], "pod")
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
            D.member(a_, b_, "rod3", role)
            D.member(mirror[a_], mirror[b_], "rod3", role)
    roof = [f"T{k}" for k in range(8)] + [f"R{k}" for k in range(4)]
    add_sym(half_mirror(roof))
    for k in range(8):
        D.member(f"T{k}", f"T{(k + 1) % 8}", "rod3", "cage")
    # side band (antiprism): T_k - B_k - T_k+1, B_k - B_k+1
    for k in range(8):
        D.member(f"T{k}", f"B{k}", "rod3", "cage")
        D.member(f"B{k}", f"T{(k + 1) % 8}", "rod3", "cage")
        D.member(f"B{k}", f"B{(k + 1) % 8}", "rod3", "cage")
    # floor: the band between the bottom ring and the keel rectangle (the keel ring stays open for the pack's swap)
    kx = sorted({float(D.nodes[f"K{k}"]["p"][0]) for k in range(4)})
    ky = abs(float(D.nodes["K0"]["p"][1]))
    outside_keel = lambda q: not (kx[0] < q[0] < kx[1] and -ky < q[1] < ky)
    add_sym(half_mirror([f"B{k}" for k in range(8)] + [f"K{k}" for k in range(4)], keep=outside_keel))
    for k in range(4):
        D.member(f"K{k}", f"K{(k + 1) % 4}", "rod3", "cage")
    # ties: each roof diamond node straight down to the core in its own axis plane (the free cross: clear of every prop),
    # each keel node up to the core's bottom corner
    for k in range(4):
        D.member(f"R{k}", f"CR{k}", "rod3", "tie")
        D.member(f"K{k}", f"CB{k}", "rod3", "tie")
    # front V brace (the keel's side racking into axial load; ahead of the pack, so the swap opening stays clear)
    D.member("K0", "CM", "rod3", "tie")
    D.member("K3", "CM", "rod3", "tie")
    D.member("CH", "HB", "tube64", "boom")
    D.member("CB0", "HL", "rod3", "head")
    D.member("CB3", "HR", "rod3", "head")
    for n in ("HB", "HL", "HR"):
        D.set_stop(n, 0.0)
    for m in D.members:                         # capacity where the nose-down corner crash puts it
        if tuple(sorted((m["a"], m["b"]))) in {tuple(sorted(t)) for t in p["FLOOR_TUBES"]}:
            m["section"] = "tube64"
    # crush caps: a bumper node outside each hull node, joined to it by the cap's spring (contact happens on the caps)
    for n in [n for n, v in D.nodes.items() if v["kind"] == "cage" and capped(n)]:
        q = D.nodes[n]["p"]
        D.node(f"U{n}", q + cap_dir(n, q) * p["CAP"]["out"], "bumper")
    # truss arms: each pod on three rods
    for k in range(4):
        D.member(f"P{k}", f"CA{k}", "rod3", "arm")
        D.member(f"P{k}", f"CS{k}", "rod3", "arm")
        D.member(f"P{k}", f"K{k}", "rod3", "arm")

    # ---- clearance of every cage / tie rod to the swept bands
    clear = []
    for m in D.members:
        if m["role"] in ("arm", "boom"):
            if m["role"] == "boom":
                pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
                D.extra["boom_clearance_mm"] = round(min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - 3.0, 2)
            continue
        pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
        d = min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - 1.5
        clear.append((d, m["name"]))
    clear.sort()
    D.extra["rod_clearance_min"] = dict(mm=round(clear[0][0], 2), rod=clear[0][1], worst5=[(round(d, 2), n) for d, n in clear[:5]])
    lens = sorted((float(np.linalg.norm(D.nodes[m["a"]]["p"] - D.nodes[m["b"]]["p"])), m["name"]) for m in D.members)
    D.extra["shortest_members"] = [(round(L, 1), n) for L, n in lens[:4]]
    return D, props, p


def make_parts(D, props, p):
    """printed solids, bought envelopes, masses, rigid bodies, springs"""
    C, K, PK = p["CORE"], p["KEEL"], p["PACK"]
    A = p["A"]
    x0, x1 = core_x0(p), C["x1"]
    # ---- printed cage nodes; every hull node carries a boss for its TPU crush cap
    caps, CP = [], p["CAP"]
    for n, v in D.nodes.items():
        if v["kind"] == "cage":
            extra = []
            if capped(n):
                c = v["p"]; u = cap_dir(n, c)
                extra.append(G.cyl(c + u * 2.0, c + u * 7.0, 5.0))
                caps.append(G.diff(G.cyl(c + u * 3.0, c + u * CP["out"], 7.0), [G.cyl(c + u * 2.5, c + u * 7.2, 5.2)]))
            s = D.build_node(n, extra=extra, neck_r=3.0, gap=2.5)
            D.part(f"node {n}", s, role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da")
    D.part(f"TPU crush caps ({len(caps)})", G.union(caps), role="cage", material="tpu", printed=True, group="cage nodes",
           color="#3a7bd5", mass_g=len(caps) * CP["mass"],
           note="TPU 95A cups on every hull node, crown printed as 30 % gyroid: the first thing to touch a wall or the floor, "
                "they crush ~3.5 mm and spring back (reusable energy absorber, E: drop-test a coupon)")
    # ---- pods: solid motor pad + three sockets under it
    for k in range(4):
        n = f"P{k}"; c = D.nodes[n]["p"]
        pad_top = -p["MOTOR_H"]
        pad = G.cyl([c[0], c[1], pad_top - p["PAD_T"]], [c[0], c[1], pad_top], p["PAD_R"])
        web = G.cyl(c, [c[0], c[1], pad_top - p["PAD_T"] + 0.5], 6.0)
        s = D.build_node(n, extra=[pad, web])
        cuts = [G.cyl([c[0], c[1], pad_top - 3.0], [c[0], c[1], pad_top + 1], 3.6)]
        for a in range(4):
            ang = np.pi / 4 + a * np.pi / 2
            q = [c[0] + 8.5 * np.cos(ang), c[1] + 8.5 * np.sin(ang)]
            cuts.append(G.cyl([q[0], q[1], pad_top - p["PAD_T"] - 1], [q[0], q[1], pad_top + 1], 1.1))
        s = G.diff(s, cuts)
        D.part(f"motor pod {k + 1}", s, role="structure", material="pctg", printed=True, group="pods", color="#e8e4da",
               note="motor pad on three rods (truss arm): M2 x 4 on the 16 mm diagonal, shaft relief")
    # ---- core: corner columns, FC deck, a floor that runs aft to the floating seat, rails, the arm / tie sockets
    cy, z0, z1 = C["y"], C["z0"], C["z1"]
    sol = []
    for xa, xb in ((x1 - 4, x1), (x0, x0 + 4)):
        for ya, yb in ((cy - 4, cy), (-cy, -cy + 4)):
            sol.append(G.rbox([xa, ya, z0], [xb, yb, z1], 1.5))
    xd0 = -22.0
    deck = G.diff(G.rbox([xd0, -cy, z1 - 2.0], [x1, cy, z1], 1.0), [G.rbox([xd0 + 6, -cy + 5, z1 - 3], [x1 - 6, cy - 5, z1 + 1], 3)])
    deck_tie = G.rbox([x0, -cy, z1 - 2.0], [xd0 + 1, -cy + 4, z1], 1.0)
    deck_tie2 = G.rbox([x0, cy - 4, z1 - 2.0], [xd0 + 1, cy, z1], 1.0)
    floor = G.diff(G.rbox([x0, -cy, z0], [x1, cy, z0 + 2.0], 1.0),
                   [G.rbox([x0 + 7, -cy + 6, z0 - 1], [PK["x"] - 15, cy - 6, z0 + 3], 3),
                    G.rbox([PK["x"] + 15, -cy + 6, z0 - 1], [x1 - 7, cy - 6, z0 + 3], 3)])
    rails = [G.box([x0, sy * cy - (2.0 if sy > 0 else 0), z0], [x1, sy * cy + (0 if sy > 0 else 2.0), z0 + 8]) for sy in (1, -1)]
    fc_posts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 2], [sx * 12.75, sy * 12.75, z1 + 4], 3.0) for sx in (1, -1) for sy in (1, -1)]
    xs = PK["x"]
    cone = G.diff(G.cyl([xs, 0, z0 - 6.0], [xs, 0, z0 + 0.5], 13.0, 7.0), [G.cyl([xs, 0, z0 - 6.5], [xs, 0, z0 - 0.5], 10.0, 5.0)])
    flow_land = G.union([G.rbox([x1 - 4, -9, z0 - 3.5], [x1 + 23, 9, z0 - 1.5], 1.0),
                         G.rbox([x1 - 4, -9, z0 - 3.5], [x1, 9, z0 + 2], 1.0)])            # the flow sensor's shelf off the floor
    sol += [deck, deck_tie, deck_tie2, floor, cone, flow_land] + rails + fc_posts
    for n, v in D.nodes.items():
        if v["body"] == "core":
            sol.append(D.build_node(n))
    core = G.union(sol)
    cuts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 3], [sx * 12.75, sy * 12.75, z1 + 5], 1.6) for sx in (1, -1) for sy in (1, -1)]
    core = G.diff(core, cuts)
    rebore = []
    for k, m in enumerate(D.members):
        for end in ("a", "b"):
            n = m[end]
            if D.nodes[n]["body"] == "core":
                other = m["b" if end == "a" else "a"]
                pa, pb = D.nodes[n]["p"], D.nodes[other]["p"]
                u = (pb - pa) / np.linalg.norm(pb - pa)
                st = D.stops.get((k, n), 4.0)
                rebore.append(G.cyl(pa + u * st, pa + u * (st + SECTIONS[m["section"]]["depth"] + 6), SECTIONS[m["section"]]["bore"] / 2))
    core = G.diff(core, rebore)
    D.part("core", core, role="structure", material="pctg", printed=True, group="core", color="#e8e4da",
           note="FC deck, electronics floor, the floating seat's cone, 16 sockets, boom socket")
    # ---- floating pack: cartridge (cone boss, end walls, soles) + TPU bands
    L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zb = zt - H
    cart = G.union([
        G.diff(G.rbox([xs - L / 2 - 2, -W / 2 - 2, zt - 1.0], [xs + L / 2 + 2, W / 2 + 2, zt + 2.0], 1.0),
               [G.rbox([xs - L / 2 + 6, -W / 2 + 6, zt - 2], [xs + L / 2 - 6, W / 2 - 6, zt + 3], 3)]),
        G.cyl([xs, 0, zt + 1.5], [xs, 0, z0 - 1.0], 9.5, 4.5),                       # cone boss into the seat
        G.box([xs - L / 2 - 2, -W / 2 - 2, zb - 2.0], [xs - L / 2 + 8, W / 2 + 2, zb]),
        G.box([xs + L / 2 - 8, -W / 2 - 2, zb - 2.0], [xs + L / 2 + 2, W / 2 + 2, zb]),
    ] + [G.box([xs + sx * L / 2 + (0 if sx > 0 else -2.0), -W / 2 - 2, zb - 2], [xs + sx * L / 2 + (2.0 if sx > 0 else 0), W / 2 + 2, zt + 2])
         for sx in (1, -1)])
    D.part("pack cartridge", cart, role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
           note="the pack's sled: cone boss, two end walls, soles; one hook-and-loop strap round it")
    bands = G.union([G.rbox([xs + sx * (L / 2 + 2) - 2.5, -W / 2 + 2, z0], [xs + sx * (L / 2 + 2) + 0.5, W / 2 - 2, zt + 2], 0.8)
                     for sx in (1, -1)])
    D.part("TPU bands (floating seat)", bands, role="structure", material="tpu", printed=True, group="pack", color="#3a7bd5",
           note="two TPU 95A bands, preloaded: pull the cartridge's cone into the seat")
    D.bought_box("battery 4S 1500", [xs - L / 2, -W / 2, zb], [xs + L / 2, W / 2, zt], PK["m"], color="#2d6a4f", group="pack",
                 note="70 x 33 x 32, 165 g + lead 10 (dimensions.md A)")
    D.parts[-1]["swap"] = True
    D.bought_box("hook-and-loop strap (E)", [xs - 4, -W / 2 - 2.5, zb - 2.5], [xs + 4, W / 2 + 2.5, zt + 2.5], 5.0, color="#555555",
                 group="pack", protect=False, note="one strap round the pack and its sled (as v5: 5 g)")
    # ---- electronics: FC over the thrust centre, the rest aft (they balance the camera head)
    D.bought_box("FC MicoAir743 AIO", [-18, -18, z1 + 4], [18, 18, z1 + 9], 10.0, color="#1b4332")
    D.bought_box("Radxa Zero 3W", [-34, -13, z0 + 3], [18, 13, z0 + 8], 10.0, color="#264653")
    D.bought_box("UBEC 5 V", [x0 + 4, -13, z0 + 9], [x0 + 26, 1, z0 + 15], 15.0, color="#6c757d")
    D.bought_box("XR2 receiver", [x0 + 4, 3, z0 + 9], [x0 + 22, 13, z0 + 12], 1.0, color="#6c757d")
    D.bought_box("XT60 plug", [x0 - 10, -4, z0 + 2], [x0, 4, z0 + 10], 4.0, color="#f4a261")
    # the same allowances v5's manifest carries (its mass_extras), so the two masses compare like for like
    D.bought_box("screws, inserts, tape (E)", [x0 + 2, -10, z0 + 2], [x1 - 2, 10, z1 - 2], 9.0, color="#6c757d", protect=False,
                 note="M2 / M3 screws and inserts, tape (as v5: 9 g)")
    D.bought_box("camera USB lead and plug (E)", [-8, -3, z0 - 0.5], [p["CAM"]["x1"] - 19.5, 3, z0 + 1.5], 8.5, color="#6c757d",
                 protect=False, note="along the boom to the Radxa (as v5: 8.5 g)")
    D.bought_box("SG90 lead (E)", [x1, 4, z0 - 1], [p["HEAD"]["xr"], 6, z0 + 1], 1.5, color="#6c757d", protect=False)
    # ---- head (v5's layout: the servo behind the camera, the camera in a cradle that tilts on the servo's shaft): the head
    # frame carries the boom's and the two truss rods' sockets, the servo's saddle and the cradle's right-hand pivot
    H, CAM = p["HEAD"], p["CAM"]
    cx0, cx1, zc = CAM["x1"] - CAM["L"], CAM["x1"], CAM["zc"]
    tx = H["tilt_x"]
    def collar(n, other, sec):
        c = D.nodes[n]["p"]; o = D.nodes[other]["p"]; u = (o - c) / np.linalg.norm(o - c); S = SECTIONS[sec]
        return (G.cyl(c - u * 1.5, c + u * S["depth"], S["bore"] / 2 + S["wall"]), G.cyl(c, c + u * (S["depth"] + 1.0), S["bore"] / 2))
    cols = [collar("HB", "CH", "tube64"), collar("HL", "CB0", "rod3"), collar("HR", "CB3", "rod3")]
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
    cradle = G.diff(cradle, [G.cyl([tx, -21.0, zc], [tx, -18.0, zc], 1.1)])
    D.part("camera cradle", cradle, role="structure", material="pctg", printed=True, group="head", color="#d9d2c3",
           note="tilts on the servo's horn (left) and an M2 pin in the head frame (right)")
    D.bought_box("camera Arducam 12MP (metal case)", [cx0, -CAM["W"] / 2, zc - CAM["H"] / 2], [cx1, CAM["W"] / 2, zc + CAM["H"] / 2],
                 45.0, color="#111111", group="head")
    D.bought_box("tilt servo SG90", [tx - 14.0, -11.4, zc - 22.0], [tx + 4.0, 11.4, zc + 12.5], 10.0, color="#264653", group="head",
                 note="behind the camera, centred: its shaft on the tilt axis")
    D.bought_box("flow MTF-02P", [x1 + 1, -8, z0 - 10.0], [x1 + 22, 8, z0 - 3.5], 1.5, color="#6c757d",
                 note="under the boom root, ahead of the keel: its 20 deg cone clears every floor rod")
    # ---- motors and props
    for k, c in enumerate(props):
        D.bought_cyl(f"motor {k + 1} (ECO II 2004)", c + [0, 0, -p["MOTOR_H"]], c + [0, 0, -1.0], p["MOTOR_R"], 18.0, color="#444444",
                     group="motors")
        D.bought_cyl(f"prop {k + 1} (Gemfan 5125 swept)", c + [0, 0, -p["HALF_T"]], c + [0, 0, p["HALF_T"]], p["R"], 2.8,
                     color="#9aa5b1", group="props")
        D.props.append(dict(centre=c.tolist(), axis=[0, 0, 1], r_mm=p["R"], half_t_mm=p["HALF_T"], motor=f"motor {k + 1} (ECO II 2004)"))
    # ---- lights (as v5: two COB strips on the front rods, on a 3-5 V switch)
    for side, sgn in (("left", 1), ("right", -1)):
        a = D.nodes["T0" if sgn > 0 else "T7"]["p"]; b = D.nodes["B0" if sgn > 0 else "B7"]["p"]
        mid = (a + b) / 2
        D.bought_box(f"light strip {side}", mid - [1, 4, 4], mid + [1, 4, 4], 0.9 + 1.5, color="#ffd166", group="lights",
                     protect=False, note="Clearhill COB 75 x 8 on its rod, clipped; lead 1.5 g")
    D.bought_box("light switch", [x0 + 4, -13, z0 + 16], [x0 + 14, -5, z0 + 19], 2.0, color="#6c757d")
    # ---- carbon (rods trimmed to their socket bottoms)
    rows = D.carbon()
    for role in ("cage", "tie", "arm", "boom", "head"):
        segs = [r["ends"] for r in rows if r["role"] == role]
        mass = sum(r["mass_g"] for r in rows if r["role"] == role)
        if role == "boom" and segs:
            D.part("head boom (6 x 4 carbon tube)", G.carbon_mesh(segs, 3.0), role="structure", material="carbon", mass_g=mass,
                   group="head", color="#222222", note=f"6 x 4 tube, {rows[-1]['cut_mm'] if False else sum(r['cut_mm'] for r in rows if r['role'] == 'boom'):.0f} mm")
            continue
        if role == "head" and segs:
            D.part(f"head truss rods ({len(segs)})", G.carbon_mesh(segs, 1.5), role="structure", material="carbon", mass_g=mass,
                   group="head", color="#222222", note=f"{len(segs)} rods 3.0, {sum(r['cut_mm'] for r in rows if r['role'] == role):.0f} mm")
            continue
        if segs:
            D.part(f"carbon rods: {role} ({len(segs)})", G.carbon_mesh(segs, 1.5), role="cage" if role == "cage" else "structure",
                   material="carbon", mass_g=mass, group="carbon", color="#222222",
                   note=f"{len(segs)} rods 3.0, {sum(r['cut_mm'] for r in rows if r['role'] == role):.0f} mm")
    n_joints = 2 * len(D.members) + 2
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
        if r["name"].startswith("motor pod"):
            D.nodes[f"P{int(r['name'].split()[-1]) - 1}"]["mass_g"] += r["mass_g"]
    for k in range(4):
        D.nodes[f"P{k}"]["mass_g"] += 18.0 + 2.8
    for k, m in enumerate(D.members):
        for e in ("a", "b"):
            if D.nodes[m[e]]["body"] is None:
                D.nodes[m[e]]["mass_g"] += rods[k]["mass_g"] / 2
    for n, v in D.nodes.items():
        if v["kind"] == "bumper":
            v["mass_g"] = p["CAP"]["mass"]
            CP = p["CAP"]
            D.springs.append(dict(i=n[1:], j=n, role="bumper", k_axial=CP["k"], k_lateral=CP["k_lat"], k_rot=1.0e8, preload_N=0.0,
                                  stroke_mm=CP["stroke"], stroke_lateral_mm=CP["stroke_lat"],
                                  note="TPU 95A crush cap (E): linear to its stroke, then the node's boss bottoms on it"))
    head_parts = lambda r: r["group"] == "head" and not r["name"].startswith(("head boom", "head truss"))
    head_m, head_cg = mass_of(head_parts)
    head_m += sum(rods[k]["mass_g"] / 2 for k, m in enumerate(D.members) for e in ("a", "b") if D.nodes[m[e]]["body"] == "head")
    D.bodies["head"] = dict(mass_g=head_m, cg=head_cg.tolist(), nodes=["HB", "HL", "HR"])
    core_parts = lambda r: (r["group"] in ("core", "lights") or r["name"] in (
        "FC MicoAir743 AIO", "Radxa Zero 3W", "UBEC 5 V", "XR2 receiver", "XT60 plug", "light switch", "screws, inserts, tape (E)",
        "camera USB lead and plug (E)", "SG90 lead (E)")
        or r["name"].startswith("epoxy"))
    core_m, core_cg = mass_of(core_parts)
    core_m += sum(rods[k]["mass_g"] / 2 for k, m in enumerate(D.members) for e in ("a", "b") if D.nodes[m[e]]["body"] == "core")
    D.bodies["core"] = dict(mass_g=core_m, cg=core_cg.tolist(), nodes=[n for n, v in D.nodes.items() if v["body"] == "core"])
    D.node("PACK", pack_cg, "pack", body="pack")
    D.node("SEAT", pack_cg, "core", body="core")
    D.bodies["core"]["nodes"].append("SEAT")
    D.bodies["pack"] = dict(mass_g=pack_m, cg=pack_cg.tolist(), nodes=["PACK"])
    F0 = p["PRELOAD_G"] * pack_m * 9.81e-3
    D.springs.append(dict(i="SEAT", j="PACK", role="seat", isotropic=True, k_axial=1e5, k_lateral=1e5, k_rot=1e9,
                          preload_N=round(F0, 2), k_after=p["K_AFTER"], stroke_mm=p["STROKE"],
                          note="floating pack: cone seat preloaded by two TPU 95A bands (E)"))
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
    frame_extra = dict(
        landing_nodes=[f"UK{k}" for k in range(4)],
        contact_nodes=[n for n, v in D.nodes.items() if v["kind"] == "bumper"] +
                      [n for n, v in D.nodes.items() if v["kind"] == "cage" and not capped(n)],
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
                      cage_open=[dict(ring=[f"K{k}" for k in range(4)])], openings=openings, frame_extra=frame_extra)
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
