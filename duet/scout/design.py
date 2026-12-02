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
    RD=62.0,            # roof diamond nodes on the axes (over the free cross between the props)
    CORE=dict(x=30.0, y=15.0, z0=-16.0, z1=5.0), # printed core: FC on top, Radxa under it
    KEEL=dict(x=46.0, y=27.0, z=-64.0),          # keel / feet nodes (the basket round the pack)
    PACK=dict(L=70.0, W=33.0, H=32.0, m=175.0, ztop=-21.0),
    PRELOAD_G=12.0, STROKE=7.0, K_AFTER=6.0,      # floating seat (E): rigid below 12 g, then 6 N/mm for 7 mm, then the stop
    HEAD_X=118.0, HEAD_Z=-2.0,                    # camera tilt axis
)


def octagon(flat, diag):
    a = diag * np.sqrt(2) - flat
    v = [(flat, a), (a, flat), (-a, flat), (-flat, a), (-flat, -a), (-a, -flat), (a, -flat), (flat, -a)]
    return np.array(v)


def build(p=P, outdir=HERE):
    D = Design("scout_duet", "scout", outdir)
    A, R, HT = p["A"], p["R"], p["HALF_T"]
    props = [np.array([sx * A, sy * A, 0.0]) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    C, K, PK = p["CORE"], p["KEEL"], p["PACK"]

    # ---- cage nodes
    oc = octagon(p["FLAT"], p["DIAG"])
    for k, (x, y) in enumerate(oc):
        D.node(f"T{k}", [x, y, p["ZT"]], "cage")
    mids = (oc + np.roll(oc, -1, axis=0)) / 2
    for k, (x, y) in enumerate(mids):
        D.node(f"B{k}", [x, y, p["ZB"]], "cage")
    rd = p["RD"]
    for k, (x, y) in enumerate([(rd, 0), (0, rd), (-rd, 0), (0, -rd)]):
        D.node(f"R{k}", [x, y, p["ZT"]], "cage")
    D.node("RC", [0, 0, p["ZT"]], "cage")
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        D.node(f"K{k}", [sx * K["x"], sy * K["y"], K["z"]], "cage")

    # ---- core attachment points (slaved to the core body) and pods
    cx, cy = C["x"], C["y"]
    zu, zl = C["z0"] + 8.0, C["z0"]
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        D.node(f"CF{k}", [sx * cx, sy * 6.0, zu], "core", body="core")      # front / rear face, upper
        D.node(f"CS{k}", [sx * 10.0, sy * cy, zu], "core", body="core")     # side face, upper
        D.node(f"CB{k}", [sx * cx, sy * cy, zl], "core", body="core")       # bottom corner
    D.node("CT", [0, 0, C["z1"]], "core", body="core")                     # top centre (roof centre tie)
    zpod = -p["MOTOR_H"] - p["PAD_T"] - 4.0
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        D.node(f"P{k}", [sx * A, sy * A, zpod], "pod")

    # ---- members
    # roof: Delaunay of the top ring, the diamond and the centre
    roof = [f"T{k}" for k in range(8)] + [f"R{k}" for k in range(4)] + ["RC"]
    xy = np.array([D.nodes[n]["p"][:2] for n in roof])
    tri = Delaunay(xy)
    for s in tri.simplices:
        for i in range(3):
            D.member(roof[s[i]], roof[s[(i + 1) % 3]], "rod3", "cage")
    # side band (antiprism): T_k - B_k - T_k+1, B_k - B_k+1
    for k in range(8):
        D.member(f"T{k}", f"B{k}", "rod3", "cage")
        D.member(f"B{k}", f"T{(k + 1) % 8}", "rod3", "cage")
        D.member(f"B{k}", f"B{(k + 1) % 8}", "rod3", "cage")
    # floor: hull of the bottom ring and the keel nodes (the keel square stays open for the pack)
    fl = [f"B{k}" for k in range(8)] + [f"K{k}" for k in range(4)]
    pts = np.array([D.nodes[n]["p"] for n in fl])
    hull = ConvexHull(np.vstack([pts, pts[:8] + [0, 0, 50.0]]))
    for s in hull.simplices:
        if np.any(s >= len(fl)):
            continue
        names = [fl[i] for i in s]
        if all(n.startswith("B") for n in names):
            continue
        for i in range(3):
            a, b = names[i], names[(i + 1) % 3]
            if a.startswith("B") and b.startswith("B"):
                continue
            D.member(a, b, "rod3", "cage")
    for k in range(4):
        D.member(f"K{k}", f"K{(k + 1) % 4}", "rod3", "cage")
    # ties: roof to core through the free cross, keel up to the core's bottom corners
    for k, (a, b) in enumerate((("CF0", "CF3"), ("CS0", "CS1"), ("CF1", "CF2"), ("CS2", "CS3"))):
        D.member(f"R{k}", a, "rod3", "tie"); D.member(f"R{k}", b, "rod3", "tie")
    D.member("RC", "CT", "rod3", "tie")
    for k in range(4):
        D.member(f"K{k}", f"CB{k}", "rod3", "tie")
    # truss arms: each pod on three rods
    for k in range(4):
        D.member(f"P{k}", f"CF{k}", "rod3", "arm")
        D.member(f"P{k}", f"CS{k}", "rod3", "arm")
        D.member(f"P{k}", f"K{k}", "rod3", "arm")

    # ---- clearance of every cage / tie rod to the swept bands
    clear = []
    for m in D.members:
        if m["role"] == "arm":
            continue
        pa, pb = D.nodes[m["a"]]["p"], D.nodes[m["b"]]["p"]
        d = min(G.seg_to_disc(pa, pb, c, R, HT) for c in props) - 1.5
        clear.append((d, m["name"]))
    clear.sort()
    D.extra["rod_clearance_min"] = dict(mm=round(clear[0][0], 2), rod=clear[0][1], worst5=[(round(d, 2), n) for d, n in clear[:5]])
    return D, props, p


def make_parts(D, props, p):
    """printed solids, bought envelopes, masses, rigid bodies, springs"""
    C, K, PK = p["CORE"], p["KEEL"], p["PACK"]
    A = p["A"]
    # ---- printed cage nodes
    for n, v in D.nodes.items():
        if v["kind"] == "cage":
            extra = []
            if n.startswith("K"):                      # foot: a 2.5 thick sole under the node, flat on the floor
                c = v["p"]
                extra.append(G.cyl(c + [0, 0, -7.5], c + [0, 0, -2.0], 6.5))
            s = D.build_node(n, extra=extra)
            D.part(f"node {n}", s, role="cage", material="pctg", printed=True, group="cage nodes", color="#e8e4da")
    # ---- pods: solid motor pad + three sockets under it
    for k in range(4):
        n = f"P{k}"; c = D.nodes[n]["p"]
        pad_top = -p["MOTOR_H"]
        pad = G.cyl([c[0], c[1], pad_top - p["PAD_T"]], [c[0], c[1], pad_top], p["PAD_R"])
        web = G.cyl(c, [c[0], c[1], pad_top - p["PAD_T"] + 0.5], 6.0)
        s = D.build_node(n, extra=[pad, web])
        # motor screws (M2, 16 x 16 diagonal of the 2004's 12 x 12 pattern E) and the shaft-clip relief
        cuts = [G.cyl([c[0], c[1], pad_top - 3.0], [c[0], c[1], pad_top + 1], 3.6)]
        for a in range(4):
            ang = np.pi / 4 + a * np.pi / 2
            q = [c[0] + 8.5 * np.cos(ang), c[1] + 8.5 * np.sin(ang)]
            cuts.append(G.cyl([q[0], q[1], pad_top - p["PAD_T"] - 1], [q[0], q[1], pad_top + 1], 1.1))
        s = G.diff(s, cuts)
        D.part(f"motor pod {k + 1}", s, role="structure", material="pctg", printed=True, group="pods", color="#e8e4da")
    # ---- core: four corner columns, an FC deck, a floor that carries the Radxa and the cone seat, the arm / tie sockets
    cx, cy, z0, z1 = C["x"], C["y"], C["z0"], C["z1"]
    sol = []
    for sx in (1, -1):
        for sy in (1, -1):
            sol.append(G.rbox([sx * cx - 4 if sx > 0 else -cx, sy * cy - 4 if sy > 0 else -cy, z0],
                              [sx * cx if sx > 0 else -cx + 4, sy * cy if sy > 0 else -cy + 4, z1], 1.5))
    deck = G.diff(G.rbox([-cx, -cy, z1 - 2.0], [cx, cy, z1], 1.0), [G.rbox([-cx + 7, -cy + 5, z1 - 3], [cx - 7, cy - 5, z1 + 1], 3)])
    floor = G.diff(G.rbox([-cx, -cy, z0], [cx, cy, z0 + 2.0], 1.0), [G.rbox([-cx + 8, -cy + 6, z0 - 1], [cx - 8, cy - 6, z0 + 3], 3)])
    rails = [G.box([-cx, sy * cy - (2.0 if sy > 0 else 0), z0], [cx, sy * cy + (0 if sy > 0 else 2.0), z0 + 8]) for sy in (1, -1)]
    fc_posts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 2], [sx * 12.75, sy * 12.75, z1 + 4], 3.0) for sx in (1, -1) for sy in (1, -1)]
    cone = G.diff(G.cyl([0, 0, z0 - 6.0], [0, 0, z0 + 0.5], 13.0, 7.0), [G.cyl([0, 0, z0 - 6.5], [0, 0, z0 - 0.5], 10.0, 5.0)])
    nose = G.rbox([cx - 2, -9, z0 + 4], [cx + 6, 9, z0 + 16], 2.0)                 # boom socket block
    sol += [deck, floor, cone, nose] + rails + fc_posts
    for n, v in D.nodes.items():
        if v["body"] == "core":
            sol.append(D.build_node(n))
    core = G.union(sol)
    cuts = [G.cyl([sx * 12.75, sy * 12.75, z1 - 3], [sx * 12.75, sy * 12.75, z1 + 5], 1.6) for sx in (1, -1) for sy in (1, -1)]
    cuts.append(G.cyl([cx - 4, 0, z0 + 10], [cx + 7, 0, z0 + 10], 3.1))               # boom bore 6.2
    core = G.diff(core, cuts)
    # the socket bores of the core's own nodes stay cut (build_node cut them; union may refill: cut again)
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
           note="FC deck, Radxa floor, cone seat, 13 sockets, boom socket")
    # ---- floating pack: cartridge (cone boss, strap rails) + TPU bands
    L, W, H, zt = PK["L"], PK["W"], PK["H"], PK["ztop"]
    zb = zt - H
    cart = G.union([
        G.diff(G.rbox([-L / 2 - 2, -W / 2 - 2, zt - 1.0], [L / 2 + 2, W / 2 + 2, zt + 2.0], 1.0),
               [G.rbox([-L / 2 + 6, -W / 2 + 6, zt - 2], [L / 2 - 6, W / 2 - 6, zt + 3], 3)]),
        G.cyl([0, 0, zt + 1.5], [0, 0, p["CORE"]["z0"] - 1.0], 9.5, 4.5),            # cone boss into the seat
        G.box([-L / 2 - 2, -W / 2 - 2, zb - 2.0], [-L / 2 + 8, W / 2 + 2, zb]),     # tail sole
        G.box([L / 2 - 8, -W / 2 - 2, zb - 2.0], [L / 2 + 2, W / 2 + 2, zb]),       # nose sole
    ] + [G.box([sx * L / 2 + (0 if sx > 0 else -2.0), -W / 2 - 2, zb - 2], [sx * L / 2 + (2.0 if sx > 0 else 0), W / 2 + 2, zt + 2])
         for sx in (1, -1)])
    D.part("pack cartridge", cart, role="structure", material="pctg", printed=True, group="pack", color="#d9d2c3", swap=True,
           note="the pack's sled: cone boss, two end walls, soles; one hook-and-loop strap round it")
    bands = G.union([G.rbox([sx * (L / 2 + 2) - 2.5, -W / 2 + 2, p["CORE"]["z0"]], [sx * (L / 2 + 2) + 0.5, W / 2 - 2, zt + 2], 0.8)
                     for sx in (1, -1)])
    D.part("TPU bands (floating seat)", bands, role="structure", material="tpu", printed=True, group="pack", color="#3a7bd5",
           note="two TPU 95A bands, preloaded: pull the cartridge's cone into the seat")
    D.bought_box("battery 4S 1500", [-L / 2, -W / 2, zb], [L / 2, W / 2, zt], PK["m"], color="#2d6a4f", group="pack",
                 note="70 x 33 x 32, 165 g + lead 10 (dimensions.md A)")
    D.parts[-1]["swap"] = True
    # ---- electronics
    D.bought_box("FC MicoAir743 AIO", [-18, -18, z1 + 4], [18, 18, z1 + 9], 10.0, color="#1b4332")
    D.bought_box("Radxa Zero 3W", [-26, -13, z0 + 3], [26, 13, z0 + 8], 10.0, color="#264653")
    D.bought_box("UBEC 5 V", [-cx + 4, -13, z0 + 9], [-cx + 26, 1, z0 + 15], 15.0, color="#6c757d")
    D.bought_box("XR2 receiver", [-cx + 4, 3, z0 + 9], [-cx + 22, 13, z0 + 12], 1.0, color="#6c757d")
    D.bought_box("XT60 plug", [cx - 14, 4, z0 + 9], [cx - 2, 12, z0 + 17], 4.0, color="#f4a261")
    # ---- head: boom, frame, servo, camera, flow sensor
    hx, hz = p["HEAD_X"], p["HEAD_Z"]
    boom_a = np.array([cx - 3, 0, z0 + 10]); boom_b = np.array([hx - 22, 0, hz])
    D.part("head boom (6 x 4 carbon tube)", G.cyl(boom_a, boom_b, 3.0), role="structure", material="carbon",
           mass_g=float(np.linalg.norm(boom_b - boom_a)) * SECTIONS["tube64"]["g_per_mm"], group="head", color="#222222")
    head = G.union([
        G.cyl(boom_b + [-4, 0, 0], boom_b + [14, 0, 0], 5.6),
        G.rbox([hx - 10, -21, hz - 13], [hx - 6, 21, hz + 13], 1.5),                   # yoke back
        G.rbox([hx - 10, 17, hz - 6], [hx + 4, 21, hz + 6], 1.5),
        G.rbox([hx - 10, -21, hz - 6], [hx + 4, -17, hz + 6], 1.5),
        G.rbox([hx - 18, -6, hz - 22], [hx - 6, 6, hz - 13], 1.5),                     # flow sensor land
    ])
    head = G.diff(head, [G.cyl(boom_b + [-5, 0, 0], boom_b + [10, 0, 0], 3.1),
                         G.cyl([hx, 22, hz], [hx, -22, hz], 1.2)])
    D.part("head frame", head, role="structure", material="pctg", printed=True, group="head", color="#e8e4da")
    D.bought_box("camera Arducam 12MP (metal case)", [hx - 5, -16, hz - 14], [hx + 20, 16, hz + 14], 45.0, color="#111111", group="head")
    D.bought_box("tilt servo SG90", [hx - 6, 21, hz - 6], [hx + 6, 33, hz + 17], 10.0, color="#264653", group="head")
    D.bought_box("flow MTF-02P", [hx - 23, -8, hz - 29], [hx - 2, 8, hz - 22.5], 1.5, color="#6c757d", group="head")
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
    D.bought_box("light switch", [-cx + 4, -13, z0 + 16], [-cx + 14, -5, z0 + 19], 2.0, color="#6c757d")
    # ---- carbon (rods trimmed to their socket bottoms)
    rows = D.carbon()
    for role in ("cage", "tie", "arm"):
        segs = [r["ends"] for r in rows if r["role"] == role]
        mass = sum(r["mass_g"] for r in rows if r["role"] == role)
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
    core_parts = lambda r: (r["group"] in ("core", "head", "lights") or r["name"] in (
        "FC MicoAir743 AIO", "Radxa Zero 3W", "UBEC 5 V", "XR2 receiver", "XT60 plug", "light switch") or r["name"].startswith("epoxy"))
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


def main():
    D, props, p = build()
    make_parts(D, props, p)
    pack_m, core_m = bodies(D, p)
    m, cg = D.mass_cg()
    tc = [0.0, 0.0, 0.0]
    frame_extra = dict(
        landing_nodes=[f"K{k}" for k in range(4)],
        protected=[dict(name=f"prop {k + 1}", node=f"P{k}", clearance_mm=p["CLR"]) for k in range(4)],
        sensors=[dict(name="FC", body="core", min_hz=100), dict(name="camera", body="core", min_hz=100)],
    )
    openings = [dict(part="battery 4S 1500", axis=[0, 0, -1], half_angle_deg=35.0, skip_probes=True),
                dict(part="flow MTF-02P", axis=[0, 0, -1], half_angle_deg=20.0, skip_probes=True),
                dict(part="camera Arducam 12MP (metal case)", axis=[1, 0, 0], half_angle_deg=30.0, field=True)]
    man, fr = D.write(tc, dict(motor="EMAX ECO II 2004", kv=None, prop="Gemfan Hurricane SL 5125", cells=4, pack_mAh=1500, pack_Wh=22.2),
                      [dict(name="FC", part="core", min_hz=100), dict(name="camera", part="head frame", min_hz=100)],
                      cage_open=[dict(ring=[f"K{k}" for k in range(4)])], openings=openings, frame_extra=frame_extra)
    printed = sum(r["mass_g"] for r in D.parts if r.get("printed"))
    carbon = sum(r["mass_g"] for r in D.parts if r["material"] == "carbon")
    print(f"all-up {m:.1f} g  CG {np.round(cg, 2)}  printed {printed:.1f} g  carbon {carbon:.1f} g  pack {pack_m:.0f}  core {core_m:.0f}")
    print("rods", len(D.members), "cage nodes", sum(1 for v in D.nodes.values() if v['kind'] == 'cage'),
          "clearance", D.extra["rod_clearance_min"])
    big = sorted(D.parts, key=lambda r: -r["mass_g"])[:12]
    for r in big:
        print(f"  {r['mass_g']:7.1f}  {r['name']}")


if __name__ == "__main__":
    main()
