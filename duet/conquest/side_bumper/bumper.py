"""The Conquest side bumper: one curved carbon-rod shell (the left; the right is its mirror) floating on mini RC oil shocks.

Brief (coordinator, 5 Dec): two large side shells, left and right, mirrored, covering almost the whole drone. Each must
compress properly for a hit or a press anywhere on its outer face: straight in, off centre (the face corners), glancing (30 and
60 deg to the face, sliding along it), steep (15 deg to the face) and on the top and bottom edges, the shell tilting and
shearing as it needs, the RC oil shocks taking the motion, nothing binding, no side load on a shock. The suspension platform
is the curved shell itself (no flat plate). Light, clear of the duct airflow. Front and back hits and bottom landing are not
this part's job.

What this file does (tags: P published, M measured, C calculated, E estimate, F model):
  1. a placeholder Conquest core (four ducts packed close, lidar front, electronics back, pack under) until core_b exists
  2. the shell: an elliptic-cylinder section wrapping the left side top to bottom, 6 mm carbon stringers along x, 3 mm ribs
     and diagonals mirrored front to back, printed PETG nodes; its mass, inertia and the duct area it shades
  3. five mounts on the same shell: A car double A-arm with pushrod (1 free direction), B planar shock fans with x rods (3),
     C a hexapod of six shocks (6, but singular when preloaded), D the pick: a wrap-around self-preloaded octopod of
     eight shocks in four mirrored pairs (6), E rubber grommets (6, tiny stroke)
  4. a nonlinear static press (150 N) on every case for every mount: stroke along the press, tilt, shock use against its
     stroke, the share a rigid link takes (binding)
  5. a 3-D two-body impact model (core and shell, every member a two-force spring and oil damper with stops, a 120 mm post
     hit at 1.5 m/s with friction 0.5) on the same cases: g at the electronics, shock strokes, hard-point loads, rod to core gap
  6. the RC shock pick (duet/conquest/rc_shocks.py catalog), press_model.json for the page widget, hardpoints_needed.json for
     the core, meshes (printed nodes, nox/solid_check.py) and pictures

    nice -n 15 python3 duet/conquest/side_bumper/bumper.py           # design, outputs, meshes, pictures
    nice -n 15 python3 duet/conquest/side_bumper/bumper.py --check   # solid check every node print file, into bumper.json
    BUMPER_REUSE=1 nice -n 15 python3 duet/conquest/side_bumper/bumper.py   # keep the pick, redo the rest after rods.py
"""
import json, math, os, subprocess, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CQ = os.path.dirname(HERE)
ROOT = os.path.dirname(os.path.dirname(CQ))
sys.path.insert(0, CQ)
import rc_shocks as RS

G0 = 9.81
# ---------------------------------------------------------------- numbers
M_DRONE = 2.347            # kg, the Overseer V1 assembly total as the Conquest's stand-in (M there, E here)
CG_DRONE = (0.0, 0.0, 10.0)  # mm, drone CG (E, placeholder core)
V_HIT = 1.5                # m/s free-flight side hit (coordinator's brief), every case
V_FALL = 2.43              # m/s, a 30 cm fall onto the side (check, straight in only)
F_PRESS = 150.0            # N, the static press test (E: about a 1.5 m/s hit's peak)
R_IMP = 60.0               # mm, the impactor: a 120 mm post or trunk (E). Bigger than a shell cell's inscribed circle (C)
K_IMP = 3.0e5              # N/m, rod or node on the post (E)
MU = 0.5                   # friction, shell on the obstacle (E)
K_RIGID = 2.0e6            # N/m, a carbon link with ball ends (E; armor_split.K_ARM)
GROM_K = dict(n=60.0, s=15.0, travel=4.0)   # N/mm normal and shear, mm: a rubber grommet mount (E)
ROD3_G, TUBE6_G = 0.0084823, 0.0251327      # g/mm (M: frame.json rod3, tube64)
M3_FAIL = 4.8              # N m, 3 mm rod bending failure (E, rod3 in frame.json)
M6_ALLOW = 0.6 * 1810.0 * (math.pi * (6.0 ** 4 - 4.0 ** 4) / (32 * 6.0)) / 1000   # N m, 6 x 4 tube at 60 % of 1810 MPa (C)
PETG = 1.27e-3             # g/mm3 (P, typical)
RIM_POST = 12.0           # mm, rim anchors stand on short posts off the duct rims (C, clears the lip)
BAR_KB = (20.0, 40.0)     # N/mm, anti-tilt bar rates tried: the force per mm of difference between its upper and lower drop links
WIRE_D = (2.5, 3.0, 3.2, 4.0, 4.8)   # mm, music wire sizes for the bar (C, stock sizes incl. 1/8 and 5/32 inch)
G_STEEL, RHO_STEEL = 79000.0, 7.85e-3  # MPa, g/mm3, spring steel (P, S13)
TAU_BAR = 600.0           # MPa, allowed peak shear in the bar (E, about 0.3 of music wire's tensile strength, S13)
BAR_ARM_RANGE = (15.0, 60.0)  # mm, arm lengths that fit beside the duct ring (E)
LINK_G, BLOCK_G = 3.0, 2.5    # g: a 3 mm carbon drop link with two rod ends; a PETG bearing block with its insert (E)
POST_G_MM = 0.13          # g per mm of anchor post or bracket (E, a 10 x 10 PETG section)
BOSS_G = 2.0              # g, a ball stud boss on a shell node (C, the node drawing's boss)
RIM_POSTS = (12.0, 28.0)  # post heights searched: a taller post spreads the upper and lower anchors for roll stiffness
WALL_POST = 15.0          # mm, wall anchors stand on short radial brackets off the duct walls (C, clears the wall)
EXT_PRE = 4.0              # mm a leg may extend before its spring unseats: preload = rate x this (DEFAULT: a stiff, rattle-free
                           # rest; more preload softens the shell sideways, as a compressed strut does, and past about 8 mm buckles it)
BALL_OFF = 24.0            # mm from a shell node's centre to the ball stud on its boss (C, node drawing below)
LIM = RS.LIMITER           # mm, the shock's internal limiter
SPRING_G = 3.0             # g extra per shock for a stiffer spring than stock (E)
TUNE_K = (4.0, 6.0, 8.0, 11.0)      # N/mm per shock, the springs tried
TUNE_C = (20.0, 30.0, 45.0)              # N s2/m2 per shock at the shaft, orifice dampers tried
OUT = os.path.join(HERE, "bumper.json")
MESH = os.path.join(HERE, "meshes")
PICS = os.path.join(HERE, "pics")

# ---------------------------------------------------------------- 1. placeholder core (E), drone frame mm, x nose, y left, z up
DUCT_C = [(139.0, 139.0), (-139.0, 139.0), (139.0, -139.0), (-139.0, -139.0)]
DUCT_RI, DUCT_RO, DUCT_Z = 130.0, 136.0, (-20.0, 50.0)     # 10 inch props (V1 props, r 127) in 6 mm wall ducts (E)
BOXES = dict(pack=((0, 0, -47.5), (180, 110, 45)), spine=((0, 0, 15), (120, 120, 70)),
             electronics=((-300, 0, 15), (60, 110, 60)), lidar=((305, 0, 30), (50, 70, 60)))


def core_points(step=12.0):
    """points on the core's outer surface (left half and centre): the post or the shell's rods must never reach them"""
    pts = []
    for (cx, cy) in DUCT_C:
        if cy < 0:
            continue
        for ang in np.arange(0, 2 * math.pi, step / DUCT_RO):
            for z in np.linspace(DUCT_Z[0], DUCT_Z[1], 7):
                pts.append((cx + DUCT_RO * math.cos(ang), cy + DUCT_RO * math.sin(ang), z))
    for (c, s) in BOXES.values():
        c, s = np.array(c, float), np.array(s, float)
        for ax in range(3):
            o = [a for a in range(3) if a != ax]
            for sg in (-0.5, 0.5):
                for u in np.linspace(-0.5, 0.5, 6):
                    for v in np.linspace(-0.5, 0.5, 6):
                        p = c.copy(); p[ax] += sg * s[ax]; p[o[0]] += u * s[o[0]]; p[o[1]] += v * s[o[1]]
                        pts.append(tuple(p))
    return np.array(pts)


def core_model(m_shell_kg):
    """the core is the drone less the left shell (the right bumper rides with the core): mass, CG, inertia (E)"""
    Mc = M_DRONE - m_shell_kg
    cg = np.array(CG_DRONE) + (np.array(CG_DRONE) - np.array([0.0, 230.0, 15.0])) * m_shell_kg / Mc
    a, b, c = 0.62, 0.62, 0.14
    I = Mc / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])
    return dict(m=Mc, cg=cg, I=I, pts=core_points(), fc=np.array(BOXES["electronics"][0], float))


# ---------------------------------------------------------------- 2. the shell
Y0, Z0, EA, EB = 145.0, 15.0, 185.0, 115.0     # section ellipse (rod centre lines): centre over the left ducts, semi-axes (E)
THETA = [-70.0, -35.0, 0.0, 35.0, 70.0]        # stringers, degrees round the section (bottom to top)
XF = [-290.0, -145.0, 0.0, 145.0, 290.0]       # frames along x (covers the ducts' x +-275), mirrored front to back


def sec(th_deg):
    t = math.radians(th_deg)
    return np.array([Y0 + EA * math.cos(t), Z0 + EB * math.sin(t)])


def normal(th_deg):
    """outward unit normal of the section at theta (y, z)"""
    t = math.radians(th_deg)
    n = np.array([math.cos(t) / EA, math.sin(t) / EB]); return n / np.linalg.norm(n)


def surface_point(x, th):
    y, z = sec(th); return np.array([float(x), y, z])


def surface_normal(x, th):
    n = normal(th); return np.array([0.0, n[0], n[1]])


def surface_tangent_arc(th):
    """unit tangent along the section, toward larger theta (up the face)"""
    t = math.radians(th); v = np.array([0.0, -EA * math.sin(t), EB * math.cos(t)]); return v / np.linalg.norm(v)


def shell_fixes():
    """the rod and node check's fixes (rods.py writes them to rods.json): {(member, end): (socket depth, wall)} and the members
    that became 6 x 4 tubes. None until the check has run"""
    p = os.path.join(HERE, "rods.json")
    if not os.path.exists(p) or os.environ.get("BUMPER_NO_FIX"):
        return {}, []
    f = json.load(open(p)).get("shell_fixes") or {}
    return {(int(a), int(e)): (float(dd), float(w)) for a, e, dd, w in f.get("sockets", [])}, [int(i) for i in f.get("tubes", [])]


def shell_geometry():
    nodes = {}
    for i, x in enumerate(XF):
        for j, th in enumerate(THETA):
            nodes[(i, j)] = surface_point(x, th)
    nf, ns = len(XF) - 1, len(THETA) - 1
    mem = []
    for j in range(len(THETA)):
        for i in range(nf):
            mem.append(dict(a=(i, j), b=(i + 1, j), d=6.0, role="stringer"))
    for i in range(len(XF)):
        for j in range(ns):
            mem.append(dict(a=(i, j), b=(i, j + 1), d=3.0, role="rib"))
    for b in range(nf):                                   # one diagonal a cell, the rear half mirrors the front half
        for j in range(ns):
            if b < nf / 2:
                mem.append(dict(a=(b, j), b=(b + 1, j + 1), d=3.0, role="diagonal"))
            else:
                mem.append(dict(a=(b + 1, j), b=(b, j + 1), d=3.0, role="diagonal"))
    sf, tubes = shell_fixes()
    for i, m in enumerate(mem):
        m["p"], m["q"] = nodes[m["a"]], nodes[m["b"]]
        m["L"] = float(np.linalg.norm(m["q"] - m["p"]))
        if i in tubes:
            m["d"] = 6.0; m["fixed"] = "6 x 4 tube (rod check)"
        m["sock"] = [sf.get((i, e)) for e in (0, 1)]
    return nodes, mem


def shell_mass(nodes, mem, node_g):
    """rods (cut to length between the socket bottoms) and nodes (their meshes' volume), g; CG mm; inertia kg m2"""
    pts, ms = [], []
    for m in mem:
        cut = m["L"] - 2 * (SOCK[m["d"]][0])
        m["cut"] = cut; m["g"] = cut * (TUBE6_G if m["d"] == 6.0 else ROD3_G)
        pts.append((m["p"] + m["q"]) / 2); ms.append(m["g"])
    for k, p in nodes.items():
        pts.append(p); ms.append(node_g[k])
    pts, ms = np.array(pts), np.array(ms)
    M = ms.sum(); cg = (ms[:, None] * pts).sum(0) / M
    I = np.zeros((3, 3))
    for p, m in zip(pts, ms):
        r = (p - cg) / 1000.0
        I += m / 1000.0 * (r @ r * np.eye(3) - np.outer(r, r))
    return M, cg, I + np.eye(3) * 2e-6


def shell_samples(mem, step=8.0):
    P, D = [], []
    for m in mem:
        n = max(2, int(m["L"] / step) + 1)
        for u in np.linspace(0, 1, n):
            P.append(m["p"] + u * (m["q"] - m["p"])); D.append(m["d"])
    return np.array(P), np.array(D)


def airflow_blockage(mem, nodes, legs, pitch=2.0):
    """share of the left ducts' discs shaded, seen from above and from below, by rods, nodes and shocks (C)"""
    xs = np.arange(-290, 290, pitch); ys = np.arange(0, 290, pitch)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    disc = np.zeros_like(X, bool)
    for (cx, cy) in DUCT_C:
        if cy > 0:
            disc |= (X - cx) ** 2 + (Y - cy) ** 2 < DUCT_RI ** 2
    res = {}
    segs = [(m["p"], m["q"], m["d"]) for m in mem] + [(l["a"], l["b"], 16.0) for l in legs if l["kind"] == "shock"]
    for side, zsel in (("top", lambda z: z > DUCT_Z[1]), ("bottom", lambda z: z < DUCT_Z[0])):
        cov = np.zeros_like(disc)
        for p, q, d in segs:
            for u in np.linspace(0, 1, int(np.linalg.norm(q - p) / pitch) + 2):
                c = p + u * (q - p)
                if zsel(c[2]):
                    cov |= (X - c[0]) ** 2 + (Y - c[1]) ** 2 < (d / 2) ** 2
        for p in nodes.values():
            if zsel(p[2]):
                cov |= (X - p[0]) ** 2 + (Y - p[1]) ** 2 < 9.0 ** 2
        res[side] = round(float((cov & disc).sum() / disc.sum()), 4)
    return res


# ---------------------------------------------------------------- 3. mounts
DRX = [c for c in RS.CATALOG if c["pn"] == "BZ-05BS"]            # INJORA DRX family: 80 to 120 mm, same body, stroke 18 to 38


def mid(s):
    return (s["ext"] + s["comp"]) / 2.0


def shock_for(L, top=False):
    """the DRX length whose mid stroke (or full extension, top=True) is at or up to 12 mm under L; the longest stroke wins"""
    best = None
    for s in DRX:
        m = s["ext"] if top else mid(s)
        if m <= L + 1e-6 and L - m <= 12.0 and (best is None or s["stroke"] > best["stroke"]):
            best = s
    return best


def ring_point(front, psi_deg, z, post=0.0):
    """a point on a left duct ring's outer face (post: that far out on a radial bracket), psi from the outboard x end (nose
    for the front duct, tail for the rear) round toward +y; front and rear points mirror in x"""
    cx = 139.0 if front else -139.0
    p = math.radians(psi_deg); sx = 1 if front else -1; r = DUCT_RO + post
    return np.array([cx + sx * r * math.cos(p), 139.0 + r * math.sin(p), z])


def leg(a, b, kind="shock", name="", node=None):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return dict(a=a, b=b, kind=kind, name=name, L=float(np.linalg.norm(b - a)), node=node)


def ball_end(l):
    """the shock's shell end is the ball stud on the node's boss, BALL_OFF toward the core"""
    if l["kind"] != "shock":
        return l
    u = (l["b"] - l["a"]) / l["L"]
    l["nodept"] = l["b"].copy(); l["b"] = l["b"] - BALL_OFF * u; l["L"] = float(np.linalg.norm(l["b"] - l["a"]))
    return l


def _fr(front):
    return "front" if front else "rear"


def anchor_point(spec, front, lower):
    """spec ('rim', psi): on a post on the top rim (upper leg) or the bottom rim (lower leg); spec ('wall', psi, h): on a
    bracket off the outer wall, h below mid height for the upper leg and h above it for the lower leg (the legs cross)"""
    if spec[0] == "rim":
        h = spec[2] if len(spec) > 2 else RIM_POST
        return ring_point(front, spec[1], DUCT_Z[0] - h if lower else DUCT_Z[1] + h)
    return ring_point(front, spec[1], Z0 + spec[2] if lower else Z0 - spec[2], post=WALL_POST)


def spec_where(spec, lower):
    if spec[0] == "rim":
        return ("bottom" if lower else "top") + f" rim, on a {(spec[2] if len(spec) > 2 else RIM_POST):.0f} mm post"
    h = spec[2]
    return (f"outer wall, {h:.0f} mm " + ("above" if lower else "below") + " mid height" if h else "outer wall at mid height") + \
        f", on a {WALL_POST:.0f} mm bracket"


def pair_legs(spec, i, th, nodes, tag):
    """one shock pair type in four: upper front, upper rear (x mirror), lower front, lower rear (mirror about mid height)"""
    nf = len(XF) - 1
    ju, jl = THETA.index(th), THETA.index(-th)
    L = []
    for lower in (False, True):
        for front in (True, False):
            it = i if front else nf - i
            n = (it, jl if lower else ju)
            l = leg(anchor_point(spec, front, lower), nodes[n], name=f"{tag} {'lower' if lower else 'upper'} {_fr(front)}", node=n)
            l["where"] = ("left front" if front else "left rear") + " duct ring, " + spec_where(spec, lower)
            L.append(l)
    return [ball_end(l) for l in L]


def upper_options(nodes):
    """every single upper leg type (anchor spec, node frame, node theta) that fits a DRX and, with its three mirrors, clears
    the ducts"""
    out = []
    specs = [("rim", float(p), h) for p in range(0, 181, 15) for h in RIM_POSTS] + [("wall", float(p), h) for p in range(0, 181, 15) for h in (0.0, 15.0, 30.0, 45.0)]
    for sp in specs:
        for i in (2, 3, 4):
            for th in (0.0, 35.0, 70.0):
                if sp[0] == "rim" and th == 0.0:
                    continue
                if sp[0] == "wall" and sp[2] == 0.0 and th == 0.0:
                    continue                                      # in the mid plane: its mirror is itself
                L = pair_legs(sp, i, th, nodes, "x")
                if any(shock_for(l["L"]) is None for l in L) or not leg_clear(L)[0]:
                    continue
                u = (L[0]["b"] - L[0]["a"]) / L[0]["L"]
                out.append(dict(spec=sp, i=i, th=th, push_in=bool(u[1] < 0)))
    return out


def wrap(o1, o2, nodes):
    """the pick, a wrap-around octopod: two shock pair types, each four legs (upper and lower, front and rear), one pushing the
    shell inward (its anchors outboard of its nodes) and one pushing it outward. Front and rear legs mirror in x, upper and
    lower mirror about mid height. The eight springs hold each other at mid stroke, so every shock can stroke both ways and the
    shell is free to move and tilt in all six directions with a positive stiffness in each. Six legs cannot do this: a six-leg
    platform holds a preload only where it is singular (hexapod6)"""
    a = pair_legs(o1["spec"], o1["i"], o1["th"], nodes, "inner" if o1["push_in"] else "outer")
    b = pair_legs(o2["spec"], o2["i"], o2["th"], nodes, "inner" if o2["push_in"] else "outer")
    return a + b


def hexapod6(o_in, psi_s, i_s, nodes):
    """the six-shock comparison: the pick's inward pair and one outward side pair at mid height. With x and z mirror symmetry
    it balances a preload only because it is singular: a vertical shift with a roll about x changes no leg length"""
    L = pair_legs(o_in["spec"], o_in["i"], o_in["th"], nodes, "inner")
    nf = len(XF) - 1; js = THETA.index(0.0)
    for front, it in ((True, i_s), (False, nf - i_s)):
        l = leg(ring_point(front, psi_s, Z0, post=WALL_POST), nodes[(it, js)], name="side " + _fr(front), node=(it, js))
        l["where"] = ("left front" if front else "left rear") + " duct ring, " + spec_where(("wall", psi_s, 0.0), False)
        L.append(ball_end(l))
    return L


def add_bars(legs, pair, kb):
    """anti-tilt bars: the car's anti-roll bar turned on its side. A torsion bar stands on the duct ring beside the pair's
    upper and lower anchors (one front, one rear); its two arms drive drop links that run beside the upper and the lower
    shock to the same nodes. When the shell moves straight in, both links push the same way and the bar turns freely in its
    bearings; when it tilts or moves up or down, the links push opposite ways and the bar twists. So it stiffens up and down
    and both tilts without stiffening straight in. Modelled as energy kb (dL_upper - dL_lower)^2 / 2 along the shock lines"""
    idx = {l["name"]: i for i, l in enumerate(legs)}
    out = list(legs)
    for fr in ("front", "rear"):
        iu, il = idx[f"{pair} upper {fr}"], idx[f"{pair} lower {fr}"]
        n0 = len(out)
        for i_, j_ in ((iu, n0 + 1), (il, n0)):
            sl = legs[i_]
            out.append(dict(a=sl["a"].copy(), b=sl["b"].copy(), L=sl["L"], kind="bar", kb=kb, partner=j_, name=f"bar {sl['name']}",
                            node=sl["node"], shock_of=i_, where=sl.get("where", "")))
    return out


def bar_span(legs, pair):
    """the bar's length: it stands up the duct ring's outer wall between its pair's upper and lower anchors (mm)"""
    u = [l for l in legs if l["name"] == f"{pair} upper front"][0]; lo = [l for l in legs if l["name"] == f"{pair} lower front"][0]
    return float(abs(u["a"][2] - lo["a"][2]))


def bar_design(kb, f_peak, span):
    """size one anti-tilt bar: music wire of a stock size, bent into two arms. Its rate at the link is kb = kt / arm^2 with
    kt = G pi d^4 / (32 span), so each wire size sets its arm; the peak link force sets the torque and the shear. The lightest
    wire whose arm fits and whose shear stays under TAU_BAR wins (C, E)"""
    best = None
    for d in WIRE_D:
        kt = G_STEEL * math.pi * d ** 4 / (32.0 * span)
        arm = math.sqrt(kt / kb)
        if not BAR_ARM_RANGE[0] <= arm <= BAR_ARM_RANGE[1]:
            continue
        tau = 16.0 * f_peak * arm / (math.pi * d ** 3)
        g = RHO_STEEL * math.pi * d * d / 4.0 * (span + 2 * arm) + 2 * LINK_G + 2 * BLOCK_G
        r = dict(wire_d=d, arm=round(arm, 1), span=round(span, 1), kt_Nmm_rad=round(kt, 0), f_peak=round(f_peak, 1),
                 tau=round(tau, 0), twist_deg=round(math.degrees(f_peak / kb / arm), 1), mass_g=round(g, 1))
        if tau <= TAU_BAR and (best is None or g < best["mass_g"]):
            best = r
    return best


def mount_mass(legs, bars=()):
    """the mount's mass beyond the bare shell (g, E where noted): the shocks (M, catalog), ball studs and clevis, the stiffer
    spring, a boss on the node for each shock, the anchor posts or brackets on the core, the bars"""
    sh = [l for l in legs if l["kind"] == "shock"]
    post = 0.0
    for l in sh:
        w = l.get("where", "")
        if "post" in w:
            post += float(w.split(" mm post")[0].split()[-1]) * POST_G_MM
        elif "bracket" in w:
            post += WALL_POST * POST_G_MM
    m = dict(shocks=round(sum(l["shock"]["mass"] for l in sh), 1), studs_springs_bosses=round(len(sh) * (RS.MOUNT_G + SPRING_G + BOSS_G), 1),
             posts=round(post, 1), bars=round(sum(b["mass_g"] for b in bars), 1))
    m["total"] = round(sum(m.values()), 1)
    return m


TOP_L = 110.0 + BALL_OFF    # car and fan shocks sit topped out, eye to eye a DRX 110 (C)


def car(nodes):
    """car double A-arm and pushrod, as its kinematic equivalent: five rigid links leave the shell one free direction (along
    y, in and out), two shocks along y, topped out at rest like a car's (the bottom-panel pick, plate_mount.json PR)"""
    js, jt = THETA.index(0.0), THETA.index(35.0); jb = THETA.index(-35.0)
    L = []
    for i in (1, 3):
        b = nodes[(i, js)]
        L.append(ball_end(leg(b - np.array([0, TOP_L, 0]), b, name=f"shock {'rear' if i == 1 else 'front'}", node=(i, js))))
    for (i, j) in ((3, jt), (3, jb), (1, js)):
        b = nodes[(i, j)]
        L.append(leg(b - np.array([120.0, 0, 0]), b, kind="rigid", name="A-arm link along x", node=(i, j)))
    for (i, j) in ((1, js), (3, jt)):
        b = nodes[(i, j)]
        L.append(leg(b - np.array([0, 0, 120.0]), b, kind="rigid", name="A-arm link along z", node=(i, j)))
    return L


def fan(nodes):
    """planar shock fans (three shocks along the shell normal at its top, side and bottom) at two frames, and two x rods.
    Anchors are notional (inside the ducts): it is the kinematic comparison, not a buildable layout"""
    L = []
    for i in (1, 3):
        for th in (70.0, 0.0, -70.0):
            j = THETA.index(th); b = nodes[(i, j)]
            L.append(ball_end(leg(b - TOP_L * surface_normal(0, th), b, name=f"fan {th:+.0f}", node=(i, j))))
    for th in (35.0, -35.0):
        b = nodes[(3, THETA.index(th))]
        L.append(leg(b - np.array([150.0, 0, 0]), b, kind="rigid", name="x rod", node=(3, THETA.index(th))))
    return L


def grommets(nodes):
    L = []
    for i in (1, 3):
        for th in (35.0, -35.0):
            b = nodes[(i, THETA.index(th))]
            L.append(dict(a=b.copy(), b=b.copy(), kind="rubber", name="grommet", L=0.0, node=(i, THETA.index(th))))
    return L


def fit_shocks(legs, top=False):
    """each shock leg gets the DRX length whose mid stroke (top: full extension) is at or just under its length; a standoff
    on the core bracket takes the difference (the anchor moves out along the leg)"""
    for l in legs:
        if l["kind"] != "shock":
            continue
        s = shock_for(l["L"], top)
        if s is None:
            return False
        u = (l["b"] - l["a"]) / l["L"]
        m = s["ext"] if top else mid(s)
        l["standoff"] = round(l["L"] - m, 1); l["a"] = l["a"] + u * (l["L"] - m); l["L"] = m
        l["shock"] = s
        l["sc"] = (s["stroke"] - LIM) if top else s["stroke"] / 2 - LIM
        l["se"] = 0.0 if top else s["stroke"] / 2 - LIM
        l["topped"] = top
    return True


def leg_clear(legs):
    """no leg passes within 10 mm of a duct wall or through its bore, legs keep 18 mm apart (shock and spring 16 mm across); also the leg
    length lying over the duct discs (airflow)"""
    over = 0.0; P = []
    for l in legs:
        u = np.linspace(0, 1, 41); pts = l["a"][None] + u[:, None] * (l["b"] - l["a"])[None]
        P.append(pts)
        for (cx, cy) in DUCT_C:
            r = np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)
            inz = (pts[:, 2] > DUCT_Z[0] - 10) & (pts[:, 2] < DUCT_Z[1] + 10)
            wall = (r > DUCT_RI - 10) & (r < DUCT_RO + 10) & inz & (u > 0.12)
            bore = (r <= DUCT_RI - 10) & (pts[:, 2] > DUCT_Z[0]) & (pts[:, 2] < DUCT_Z[1])
            if wall.any() or bore.any():
                return False, 0.0
            over += float(((r < DUCT_RI) & ~inz).mean()) * l["L"]
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            d = np.linalg.norm(P[i][4:33, None] - P[j][None, 4:33], axis=2).min()
            if d < 18.0:
                return False, 0.0
    return True, over


# ---------------------------------------------------------------- 4. stiffness, preload, static press
def jac(lg, ref):
    """d(length)/dq for q = (tx, ty, tz, rx, ry, rz) of the shell about ref (mm, rad): [u, r x u]"""
    u = (lg["b"] - lg["a"]) / max(lg["L"], 1e-9); r = lg["b"] - ref
    return np.concatenate([u, np.cross(r, u)])


def preloads(legs, ref, k):
    """compression preloads that hold the shell at rest: the positive solution of sum F_i J_i = 0, mirrored legs sharing one
    value, the smallest group at k x EXT_PRE so no spring goes slack while its leg extends that far (C)"""
    sh = [i for i, l in enumerate(legs) if l["kind"] == "shock"]
    F = np.zeros(len(legs))
    if not sh or all(legs[i].get("topped") for i in sh):
        return F
    Jm = np.array([jac(legs[i], ref) for i in sh]).T
    groups = sorted(set(legs[i]["name"].split()[0] for i in sh))
    G = np.array([[1.0 if legs[i]["name"].split()[0] == g else 0.0 for g in groups] for i in sh])
    A = Jm @ G
    Fmin = k * EXT_PRE; best = None
    for gi in range(len(groups)):
        others = [g for g in range(len(groups)) if g != gi]
        x, *_ = np.linalg.lstsq(A[:, others], -A[:, gi] * Fmin, rcond=None)
        f = np.zeros(len(groups)); f[gi] = Fmin; f[others] = x
        r = np.linalg.norm(A @ f)
        if (f >= Fmin - 1e-6).all() and r < 1e-4 * Fmin:
            if best is None or f.sum() < best.sum():
                best = f
    if best is None:
        return None
    for i, gi in zip(sh, G.argmax(1)):
        F[i] = best[gi]
    return F


def stiffness(legs, ref, k):
    """6 x 6 at rest from the leg rates alone (N/mm, N mm/rad): the search's measure"""
    K = np.zeros((6, 6))
    for l in legs:
        if l["kind"] == "rubber":
            r = l["b"] - ref
            for ax, kk in ((0, GROM_K["s"]), (1, GROM_K["n"]), (2, GROM_K["s"])):
                e = np.zeros(3); e[ax] = 1; Jr = np.concatenate([e, np.cross(r, e)]); K += kk * np.outer(Jr, Jr)
            continue
        if l["kind"] == "bar":
            d_ = jac(l, ref) - jac(legs[l["partner"]], ref); K += 0.5 * l["kb"] * np.outer(d_, d_)
            continue
        J = jac(l, ref); K += (k if l["kind"] == "shock" else K_RIGID / 1000.0) * np.outer(J, J)
    return K


def rotmat(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th; Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx


def member_force(l, F0i, k, bq):
    """force on the shell end (N vector), the member's compression force (N, + = compression), its length change (mm, + =
    shorter)"""
    if l["kind"] == "rubber":
        dd = bq - l["b"]; f = -np.array([GROM_K["s"], GROM_K["n"], GROM_K["s"]]) * dd
        n = np.linalg.norm(dd)
        if n > GROM_K["travel"]:
            f -= 400.0 * (n - GROM_K["travel"]) * dd / n
        return f, float(np.linalg.norm(f)), float(n)
    L = np.linalg.norm(bq - l["a"]); u = (bq - l["a"]) / L; dL = l["L"] - L
    if l["kind"] == "shock":
        fc = max(0.0, F0i + k * dL)
        if dL > l.get("sc", 99.0):
            fc += 400.0 * (dL - l["sc"])
        if -dL > l.get("se", 99.0):
            fc -= 400.0 * (-dL - l["se"])
    else:
        fc = K_RIGID / 1000.0 * dL
    return fc * u, float(fc), float(dL)


def wrench(legs, ref, k, F0, q, p=None, d=None, F=0.0):
    Rm = rotmat(q[3:]); c = ref + q[:3]
    W = np.zeros(6)
    if F:
        pq = ref + Rm @ (p - ref) + q[:3]
        W += np.concatenate([F * d, np.cross(pq - c, F * d)])
    dlb = {}
    for i, l in enumerate(legs):
        bq = ref + Rm @ (l["b"] - ref) + q[:3]
        if l["kind"] == "bar":
            Lq = np.linalg.norm(bq - l["a"]); dlb[i] = (l["L"] - Lq, (bq - l["a"]) / Lq, bq)
            continue
        f, _, _ = member_force(l, F0[i], k, bq)
        W += np.concatenate([f, np.cross(bq - c, f)])
    for i, (dl, u, bq) in dlb.items():
        f = legs[i]["kb"] * (dl - dlb[legs[i]["partner"]][0]) * u
        W += np.concatenate([f, np.cross(bq - c, f)])
    return W


def tangent(legs, ref, k, F0, q, p=None, d=None, F=0.0):
    """K = -dW/dq by central differences (N/mm, N, N mm/rad)"""
    Kt = np.zeros((6, 6)); h = np.array([1e-3] * 3 + [1e-5] * 3)
    for c in range(6):
        dq = np.zeros(6); dq[c] = h[c]
        Kt[:, c] = -(wrench(legs, ref, k, F0, q + dq, p, d, F) - wrench(legs, ref, k, F0, q - dq, p, d, F)) / (2 * h[c])
    return Kt


def press(legs, ref, k, F0, p, d, F, iters=80):
    """nonlinear static press: force F (N) along d at shell point p; Newton on the six shell coordinates (mm, rad)"""
    q = np.zeros(6)
    for _ in range(iters):
        r = wrench(legs, ref, k, F0, q, p, d, F)
        if np.linalg.norm(r) < 1e-3:
            break
        step = np.linalg.lstsq(tangent(legs, ref, k, F0, q, p, d, F), r, rcond=None)[0]
        s = np.max(np.abs(step) / np.array([4.0] * 3 + [0.04] * 3))
        q = q + (step / s if s > 1 else step)
    return q


def moved(pt, ref, q):
    return ref + rotmat(q[3:]) @ (np.asarray(pt) - ref) + q[:3]


# ---------------------------------------------------------------- 5. cases (point on the face, direction into the shell)
def cases():
    C = []

    def add(name, short, x, th, alpha=0.0, tang="x", sign=1.0, pic=True, check=False):
        p = surface_point(x, th); n = surface_normal(x, th)
        t = np.array([1.0, 0, 0]) if tang == "x" else surface_tangent_arc(th)
        d = -math.cos(math.radians(alpha)) * n + sign * math.sin(math.radians(alpha)) * t
        C.append(dict(name=name, short=short, x=x, th=th, alpha=alpha, p=p, n=n, d=d / np.linalg.norm(d), pic=pic, check=check))

    add("straight in, centre", "centre", 0, 0, check=True)
    add("off centre, front top corner", "front top corner", 250, 55)
    add("off centre, front bottom corner", "front bottom corner", 250, -55)
    add("off centre, rear top corner", "rear top corner", -250, 55, pic=False)
    add("off centre, rear bottom corner", "rear bottom corner", -250, -55, pic=False)
    add("glancing, 60 deg to the face, sliding aft", "glancing 60 deg", 0, 0, 30, "x", -1.0, pic=False)
    add("glancing, 30 deg to the face, sliding aft", "glancing 30 deg aft", 0, 0, 60, "x", -1.0, check=True)
    add("glancing, 60 deg to the face, sliding down", "glancing 60 deg down", 0, 0, 30, "arc", -1.0, pic=False)
    add("glancing, 30 deg to the face, sliding down", "glancing 30 deg down", 0, 0, 60, "arc", -1.0)
    add("steep, 15 deg to the face, sliding aft", "steep 15 deg aft", 100, 20, 75, "x", -1.0)
    add("15 deg to the face at the front top, sliding aft", "steep 15 deg corner", 200, 35, 75, "x", -1.0, pic=False)
    add("top edge", "top edge", 0, 70, check=True)
    add("bottom edge", "bottom edge", 0, -70)
    add("top edge, 30 deg to the face, sliding down", "top edge glancing", 100, 70, 60, "arc", -1.0, pic=False)
    return C


# ---------------------------------------------------------------- 6. impact model (3-D, two bodies, vectorised over cases)
def impact(insts, t_end=0.05, dt=2.0e-5, snap=False):
    """each inst: legs (a, b in mm at rest), rate k, damper c, preloads F0, core and shell mass, CG and inertia, the post's
    centre (fixed) and the drone's velocity. Every member is a two-force spring and orifice damper with stops (shocks), a stiff
    bar (rigid links) or a 3-axis rubber spring (grommets). Returns peaks: g at the electronics, shock compression and
    extension, member forces, contact force, shell tilt and shift against the core, and the closest rod to core gap"""
    B = len(insts); nm = max(len(s["legs"]) for s in insts)
    PI = np.tile(np.arange(nm), (B, 1))
    A = np.zeros((B, nm, 3)); Bp = np.zeros((B, nm, 3)); L0 = np.ones((B, nm)); kind = np.zeros((B, nm), int)
    kk = np.zeros((B, nm)); cc = np.zeros((B, nm)); F0 = np.zeros((B, nm)); sc = np.full((B, nm), 99.0); se = np.full((B, nm), 99.0)
    for b, s in enumerate(insts):
        for j, l in enumerate(s["legs"]):
            A[b, j] = (l["a"] - s["core_cg"]) / 1000; Bp[b, j] = (l["b"] - s["shell_cg"]) / 1000; L0[b, j] = max(l["L"], 1e-6) / 1000
            kind[b, j] = dict(shock=1, rigid=2, rubber=3, bar=4)[l["kind"]]
            kk[b, j] = (l["kb"] if l["kind"] == "bar" else s["k"]) * 1000; cc[b, j] = s["c"]; F0[b, j] = s["F0"][j]
            PI[b, j] = l.get("partner", j)
            sc[b, j] = l.get("sc", 99.0) / 1000; se[b, j] = l.get("se", 99.0) / 1000
    Mc = np.array([s["Mc"] for s in insts]); ms = np.array([s["ms"] for s in insts])
    Ic = np.array([s["Ic"] for s in insts]); Is = np.array([s["Is"] for s in insts])
    Ici, Isi = np.linalg.inv(Ic), np.linalg.inv(Is)
    xc0 = np.array([s["core_cg"] for s in insts]) / 1000; xs0 = np.array([s["shell_cg"] for s in insts]) / 1000
    xc, xs = xc0.copy(), xs0.copy()
    Rc = np.tile(np.eye(3), (B, 1, 1)); Rs = Rc.copy()
    vc = np.array([s["v"] for s in insts], float); vs = vc.copy(); wc = np.zeros((B, 3)); ws = np.zeros((B, 3))
    ball = np.array([s["ball"] for s in insts]) / 1000
    SP = np.array([s["samples"] for s in insts]) / 1000 - xs0[:, None, :]
    SR = np.array([s["sample_d"] for s in insts]) / 1000
    LOC = all("sample_kl" in s for s in insts)     # rods.py: the shell's own give at each sample (N/m), shared by the samples of one
    if LOC:                                        # rod in contact at once, in series with the contact; the design runs keep it rigid
        KL = np.array([s["sample_kl"] for s in insts]); GRP = np.array([s["sample_grp"] for s in insts])
    CP = np.array([s["core_pts"] for s in insts]) / 1000 - xc0[:, None, :]
    fcg = np.array([s["fc"] - s["core_cg"] for s in insts]) / 1000
    out = dict(g=np.zeros(B), comp=np.zeros((B, nm)), ext=np.zeros((B, nm)), f=np.zeros((B, nm)), fmin=np.zeros((B, nm)),
               contact=np.zeros(B), tilt=np.zeros(B), touch=np.zeros(B, bool), disp=np.zeros(B), core_F=np.zeros(B),
               gap=np.full(B, 1e9), deep=np.full(B, -1e9), R_pk=np.tile(np.eye(3), (B, 1, 1)), x_pk=np.zeros((B, 3)))
    pp = np.array([s["press_p"] - s["shell_cg"] for s in insts]) / 1000; pn = np.array([s["press_n"] for s in insts])
    if snap:                                   # the shell's loads at the peak contact force, in its own frame (for the rod check)
        out.update(S_Fc=np.zeros((B, SP.shape[1], 3)), S_Fl=np.zeros((B, nm, 3)), S_a=np.zeros((B, 3)), S_al=np.zeros((B, 3)),
                   S_w=np.zeros((B, 3)), pen=np.zeros(B))
    is_sh, is_rg, is_rb, is_bar = kind == 1, kind == 2, kind == 3, kind == 4
    Rimp = R_IMP / 1000
    krb = np.array([GROM_K["s"], GROM_K["n"], GROM_K["s"]]) * 1000
    off0 = xs0 - xc0
    for it in range(int(t_end / dt)):
        pa = xc[:, None, :] + np.einsum("bij,bmj->bmi", Rc, A)
        rb = np.einsum("bij,bmj->bmi", Rs, Bp); pb = xs[:, None, :] + rb
        va = vc[:, None, :] + np.cross(wc[:, None, :], pa - xc[:, None, :]); vb = vs[:, None, :] + np.cross(ws[:, None, :], rb)
        dvec = pb - pa; L = np.linalg.norm(dvec, axis=2) + 1e-12; u = dvec / L[..., None]
        Ldot = np.einsum("bmi,bmi->bm", vb - va, u)
        dL = L0 - L
        fs = np.maximum(0.0, F0 + kk * dL) + cc * (-Ldot) * np.abs(Ldot)
        fs = fs + np.where(dL > sc, 4e5 * (dL - sc) + 4e6 * np.maximum(0, dL - sc - 0.004), 0.0)
        fs = fs - np.where(-dL > se, 4e5 * (-dL - se) + 4e6 * np.maximum(0, -dL - se - 0.002) + 200.0 * np.maximum(0, -Ldot), 0.0)
        fr = K_RIGID * dL - 300.0 * Ldot
        fbar = kk * (dL - np.take_along_axis(dL, PI, axis=1))
        f = np.where(is_sh, fs, np.where(is_rg, fr, np.where(is_bar, fbar, 0.0)))
        Fb = f[..., None] * u
        rel = pb - pa
        Frb = -(krb * rel) - 30.0 * (vb - va)
        nr = np.linalg.norm(rel, axis=2, keepdims=True)
        Frb = Frb - np.where(nr > GROM_K["travel"] / 1000, 4e6 * (nr - GROM_K["travel"] / 1000) * rel / (nr + 1e-12), 0.0)
        Fb = np.where(is_rb[..., None], Frb, Fb)
        rsp = np.einsum("bij,bkj->bki", Rs, SP); sp = xs[:, None, :] + rsp
        dv = sp - ball[:, None, :]; dist = np.linalg.norm(dv, axis=2) + 1e-12; nrm = dv / dist[..., None]
        pen = Rimp + SR / 2 - dist
        vsp = vs[:, None, :] + np.cross(ws[:, None, :], rsp)
        vn = np.einsum("bki,bki->bk", vsp, nrm)
        if LOC:
            Kc = 1.0 / (1.0 / K_IMP + np.maximum(1.0, np.einsum("bk,bkl->bl", (pen > 0).astype(float), GRP)) / KL)
        else:
            Kc = K_IMP
        Fn = np.where(pen > 0, np.maximum(0.0, Kc * pen - 60.0 * vn), 0.0)
        vt = vsp - vn[..., None] * nrm; vtn = np.linalg.norm(vt, axis=2) + 1e-9
        ncon = np.maximum(1, (pen > 0).sum(1))[:, None]                  # regularised Coulomb, clamped so one step never reverses the slip
        Ft = -np.minimum(MU * Fn * np.minimum(1.0, vtn / 0.05), 0.2 * ms[:, None] * vtn / dt / ncon)[..., None] * vt / vtn[..., None]
        Fcon = Fn[..., None] * nrm + Ft
        Fs_tot = Fb.sum(1) + Fcon.sum(1); Ts = np.cross(rb, Fb).sum(1) + np.cross(rsp, Fcon).sum(1)
        Fc_on = -Fb; Fc_tot = Fc_on.sum(1); Tc = np.cross(pa - xc[:, None, :], Fc_on).sum(1)
        ac = Fc_tot / Mc[:, None]
        vc = vc + ac * dt; xc = xc + vc * dt
        vs = vs + Fs_tot / ms[:, None] * dt; xs = xs + vs * dt
        alc = None
        for which in (0, 1):
            R, w, Ib, Ibi, T = (Rc, wc, Ic, Ici, Tc) if which == 0 else (Rs, ws, Is, Isi, Ts)
            Iw = np.einsum("bij,bjk,blk->bil", R, Ib, R); Iwi = np.einsum("bij,bjk,blk->bil", R, Ibi, R)
            al = np.einsum("bij,bj->bi", Iwi, T - np.cross(w, np.einsum("bij,bj->bi", Iw, w)))
            w2 = w + al * dt; th = np.linalg.norm(w2, axis=1) * dt
            k_ = w2 / (np.linalg.norm(w2, axis=1, keepdims=True) + 1e-15)
            Kx = np.zeros((B, 3, 3)); Kx[:, 0, 1] = -k_[:, 2]; Kx[:, 0, 2] = k_[:, 1]; Kx[:, 1, 0] = k_[:, 2]
            Kx[:, 1, 2] = -k_[:, 0]; Kx[:, 2, 0] = -k_[:, 1]; Kx[:, 2, 1] = k_[:, 0]
            Rd = np.eye(3) + np.sin(th)[:, None, None] * Kx + (1 - np.cos(th))[:, None, None] * Kx @ Kx
            if which == 0:
                wc = w2; Rc = Rd @ Rc; alc = al
            else:
                ws = w2; Rs = Rd @ Rs; als = al
        rf = np.einsum("bij,bj->bi", Rc, fcg)
        afc = ac + np.cross(alc, rf) + np.cross(wc, np.cross(wc, rf))
        out["g"] = np.maximum(out["g"], np.linalg.norm(afc, axis=1) / G0)
        out["comp"] = np.maximum(out["comp"], np.where(is_sh, dL, 0.0))
        out["ext"] = np.maximum(out["ext"], np.where(is_sh, -dL, 0.0))
        fm = np.where(is_rb, np.linalg.norm(Frb, axis=2), f)
        out["f"] = np.maximum(out["f"], fm); out["fmin"] = np.minimum(out["fmin"], fm)
        if snap:
            out["pen"] = np.maximum(out["pen"], pen.max(1))
            bt = np.linalg.norm(Fcon.sum(1), axis=1) > out["contact"]
            if bt.any():
                RT = Rs.transpose(0, 2, 1)
                out["S_Fc"][bt] = np.einsum("bij,bkj->bki", RT, Fcon)[bt]
                out["S_Fl"][bt] = np.einsum("bij,bkj->bki", RT, Fb)[bt]
                out["S_a"][bt] = np.einsum("bij,bj->bi", RT, Fs_tot / ms[:, None])[bt]
                out["S_al"][bt] = np.einsum("bij,bj->bi", RT, als)[bt]
                out["S_w"][bt] = np.einsum("bij,bj->bi", RT, ws)[bt]
        out["contact"] = np.maximum(out["contact"], np.linalg.norm(Fcon.sum(1), axis=1))
        out["core_F"] = np.maximum(out["core_F"], np.linalg.norm(Fc_tot, axis=1))
        if it % 10 == 0:
            Rrel = np.einsum("bji,bjk->bik", Rc, Rs)
            out["tilt"] = np.maximum(out["tilt"], np.degrees(np.arccos(np.clip((np.trace(Rrel, axis1=1, axis2=2) - 1) / 2, -1, 1))))
            rel_x = np.einsum("bji,bj->bi", Rc, xs - xc) - off0
            out["disp"] = np.maximum(out["disp"], np.linalg.norm(rel_x, axis=1))
            dpp = rel_x + np.einsum("bij,bj->bi", Rrel, pp) - pp           # the press point's move against the core
            inw = -(dpp * pn).sum(1)
            bt = inw > out["deep"]
            out["deep"] = np.where(bt, inw, out["deep"]); out["R_pk"][bt] = Rrel[bt]; out["x_pk"][bt] = rel_x[bt]
            cpw = xc[:, None, :] + np.einsum("bij,bkj->bki", Rc, CP)
            out["touch"] |= (np.linalg.norm(cpw - ball[:, None, :], axis=2) < Rimp).any(1)
            a2 = (sp ** 2).sum(2)[:, :, None] + (cpw ** 2).sum(2)[:, None, :] - 2 * np.einsum("bki,bli->bkl", sp, cpw)
            gp = (np.sqrt(np.maximum(a2.min(2), 0.0)) - SR / 2).min(1) * 1000
            out["gap"] = np.minimum(out["gap"], gp)
    return out


def make_inst(legs, k, c, F0, case, shell, core, v=V_HIT, Ns=140, Nc=240):
    """the post sits just off the shell where the case presses; the drone flies into it along -d"""
    d = case["d"]; SP, SD = shell["samples"], shell["sample_d"]

    def gap(c):
        return (np.linalg.norm(SP - c, axis=1) - SD / 2 - R_IMP).min()
    c0 = case["p"] + case["n"] * (R_IMP + 3.5) - d * 80.0          # outside the shell, back along the approach line
    while gap(c0) < 5.0:
        c0 = c0 - d * 20.0
    for _ in range(60):
        g = gap(c0)
        if g < 0.8:
            break
        c0 = c0 + d * (g - 0.5)
    i_s = np.argsort(np.linalg.norm(SP - c0, axis=1))[:Ns]
    cp = core["pts"]; i_c = np.argsort(np.linalg.norm(cp - c0, axis=1))[:Nc]
    return dict(legs=legs, k=k, c=c, F0=F0, core_cg=core["cg"], shell_cg=shell["cg"], Mc=core["m"], ms=shell["m"] / 1000.0,
                Ic=core["I"], Is=shell["I"], v=-v * d, ball=c0, samples=SP[i_s], sample_d=SD[i_s], core_pts=cp[i_c],
                fc=core["fc"], case=case["name"], sample_idx=i_s, press_p=np.asarray(case["p"], float), press_n=np.asarray(case["n"], float))


def judge(out, insts):
    rows = []
    for b, s in enumerate(insts):
        legs = s["legs"]; use = 0.0; legF = []
        for j, l in enumerate(legs):
            if l["kind"] == "shock":
                use = max(use, 1000 * out["comp"][b, j] / l["sc"], 0.0 if l.get("topped") else 1000 * out["ext"][b, j] / l["se"])
                legF.append(round(float(out["f"][b, j]), 1))
            elif l["kind"] == "rubber":
                legF.append(round(float(out["f"][b, j]), 1))
            else:
                legF.append(round(float(max(out["f"][b, j], -out["fmin"][b, j])), 1))
        if all(l["kind"] == "rubber" for l in legs):
            use = out["disp"][b] * 1000 / GROM_K["travel"]
        rig = [legF[j] for j, l in enumerate(legs) if l["kind"] == "rigid"]
        from scipy.spatial.transform import Rotation
        qpk = [round(float(x), 3) for x in out["x_pk"][b] * 1000] + [round(float(x), 5) for x in Rotation.from_matrix(out["R_pk"][b]).as_rotvec()]
        rows.append(dict(case=s["case"], g=round(float(out["g"][b]), 1), use=round(float(use), 2), stop=bool(use > 1.0),
                         touch=bool(out["touch"][b]), gap=round(float(out["gap"][b]), 1), tilt=round(float(out["tilt"][b]), 2),
                         shift=round(float(out["disp"][b] * 1000), 1), contact=round(float(out["contact"][b]), 1),
                         core_F=round(float(out["core_F"][b]), 1), leg_F=legF, stroke=round(float(out["deep"][b] * 1000), 1), q_peak=qpk,
                         bind=round(max(rig) / max(out["contact"][b], 1.0), 2) if rig else 0.0,
                         ok=bool(use <= 1.0 and not out["touch"][b] and out["gap"][b] > 2.0)))
    return rows


def static_cases(legs, ref, k, F0, CS, shell, core, F=F_PRESS):
    """150 N held on every case, along the contact force (the face normal tilted by friction at most MU against the slip: a
    held press can push no further off the normal than that): stroke along the press, tilt, shock use, binding, rod to core
    gap"""
    from scipy.spatial import cKDTree
    tree = cKDTree(core["pts"])
    rows = []
    for cs in CS:
        fd = contact_dir(cs)
        q = press(legs, ref, k, F0, cs["p"], fd, F)
        pq = moved(cs["p"], ref, q); dlt = pq - cs["p"]
        Rm = rotmat(q[3:]); use = 0.0; rigid = []; dls = []; dlb = {}
        for i, l in enumerate(legs):
            bq = ref + Rm @ (l["b"] - ref) + q[:3]
            if l["kind"] == "bar":
                dlb[i] = l["L"] - float(np.linalg.norm(bq - l["a"]))
                continue
            f, fc, dL = member_force(l, F0[i], k, bq)
            if l["kind"] == "shock":
                use = max(use, dL / l["sc"], 0.0 if l.get("topped") else -dL / l["se"]); dls.append(round(dL, 1))
            elif l["kind"] == "rigid":
                rigid.append(abs(fc))
            else:
                use = max(use, dL / GROM_K["travel"])
        sp = np.array([moved(x, ref, q) for x in shell["samples"][::2]])
        gap = float((tree.query(sp)[0] - shell["sample_d"][::2] / 2).min())
        rows.append(dict(case=cs["name"], stroke=round(float(dlt @ fd), 1), move=round(float(np.linalg.norm(dlt)), 1),
                         slide=round(float(np.linalg.norm(dlt - (dlt @ fd) * fd)), 1),
                         tilt=round(float(np.degrees(np.linalg.norm(q[3:]))), 2), use=round(use, 2),
                         bind=round(max(rigid) / F, 2) if rigid else 0.0, gap=round(gap, 1), dL=dls, q=[round(float(v), 5) for v in q],
                         bar_F=round(max([abs(legs[i]["kb"] * (v - dlb[legs[i]["partner"]])) for i, v in dlb.items()] or [0.0]), 1)))
    return rows


# ---------------------------------------------------------------- 7. design
def node_members(nodes, mem, legs):
    """for each node: the unit directions and diameters of its rods, and the directions to the anchors of the legs on it"""
    out = {k: dict(rods=[], legs=[]) for k in nodes}
    for m in mem:
        v = m["q"] - m["p"]; v = v / np.linalg.norm(v)
        sk = m.get("sock") or [None, None]
        out[m["a"]]["rods"].append((v, m["d"], sk[0])); out[m["b"]]["rods"].append((-v, m["d"], sk[1]))
    for l in legs:
        if l["kind"] == "shock" and l.get("nodept") is not None:
            v = l["a"] - l["nodept"]; out[l["node"]]["legs"].append(v / np.linalg.norm(v))
    return out


SOCK = {6.0: (8.0, 12.0, 6.2), 3.0: (9.0, 10.0, 3.2)}   # rod: (socket bottom from the node centre, socket depth, bore) mm (C)
HUB_R, BOSS_D, BOSS_L, INSERT_D = 7.0, 12.0, 14.0, 4.2  # hub sphere, ball stud boss (pad Ø12), its length, M3 heat-set insert hole


def node_mesh(info, sec=24):
    """a printed PETG node: hub sphere, a socket (wall 2.0) for every rod, a Ø12 boss for each shock's ball stud (M3 heat-set
    insert, wall 3.9), all one body (manifold booleans)"""
    import trimesh
    parts = [trimesh.creation.icosphere(subdivisions=3, radius=HUB_R)]
    cuts = []
    for v, d, fx in info["rods"]:
        s0, dep, bore = SOCK[d]
        wall = 2.0
        if fx:
            dep, wall = fx                                 # a socket the rod check deepened and thickened
        parts.append(trimesh.creation.cylinder(radius=bore / 2 + wall, segment=[v * 0.0, v * (s0 + dep)], sections=sec))
        cuts.append(trimesh.creation.cylinder(radius=bore / 2, segment=[v * s0, v * (s0 + dep + 2)], sections=sec))
    for v in info["legs"]:
        parts.append(trimesh.creation.cylinder(radius=BOSS_D / 2, segment=[v * 0.0, v * BOSS_L], sections=sec))
        cuts.append(trimesh.creation.cylinder(radius=INSERT_D / 2, segment=[v * (BOSS_L - 8.0), v * (BOSS_L + 2)], sections=sec))
    body = trimesh.boolean.union(parts, engine="manifold")
    if cuts:
        body = trimesh.boolean.difference([body] + cuts, engine="manifold")
    return body


def contact_dir(cs):
    """the contact force's direction for a case: the face normal plus friction against the slip, capped at MU (the press can
    only push as far off the normal as friction lets it)"""
    n = cs["n"]; t = cs["d"] - (cs["d"] @ n) * n
    tn = np.linalg.norm(t)
    if tn < 1e-9:
        return -n
    f = -n + min(MU, math.tan(math.radians(cs["alpha"]))) * t / tn
    return f / np.linalg.norm(f)


def gap_pairs(mem, core_pts, within=45.0):
    """the shell samples near the core, each with its closest core point: what the shell may close on when it moves"""
    from scipy.spatial import cKDTree
    SP, SD = shell_samples(mem)
    dist, idx = cKDTree(core_pts).query(SP)
    g = dist - SD / 2
    keep = g < within
    c = core_pts[idx[keep]]; s_ = SP[keep]
    return s_, (c - s_) / np.linalg.norm(c - s_, axis=1)[:, None], g[keep]


def capacity(legs, ref, Kt, CS, GP=None, margin=3.0):
    """per case, linear at rest with the springs at unit rate: the travel at the press point along the contact force before
    the first shock reaches a stop or the shell comes within margin of the core (mm), and the stiffness along the contact force
    (N/mm per N/mm of spring rate). Returns (travel, stiffness) lists"""
    Ki = np.linalg.inv(Kt); trav, kd = [], []
    Jm = np.array([jac(l, ref) for l in legs])
    for cs in CS:
        f = contact_dir(cs)
        w = np.concatenate([f, np.cross(cs["p"] - ref, f)])
        q = Ki @ w
        dl = Jm @ q                                                   # + = longer
        use = max(max(-dl[i] / l["sc"], dl[i] / l["se"]) for i, l in enumerate(legs))
        t1 = float((q[:3] + np.cross(q[3:], cs["p"] - ref)) @ f)
        T = t1 / max(use, 1e-12)
        if GP is not None:
            sp, nsc, g = GP
            close = (q[:3][None, :] + np.cross(q[3:][None, :], sp - ref)) * 1.0
            close = (close * nsc).sum(1)
            m_ = close > 1e-12
            if m_.any():
                T = min(T, float(((g[m_] - margin) / close[m_]).min()) * t1)
        trav.append(T); kd.append(1.0 / t1)
    return trav, kd


def energy_score(CS, trav, kd):
    """sqrt(min_j(kd_j T_j^2 / w_j) / max_i(w_i kd_i)), w = cos^2 of the hit's angle off the normal (the share of the hit's energy
    the shocks must take): with the rate set so the weakest case just takes its energy, the hardest case's peak force is
    2E / this. An effective travel in mm (E)"""
    w = [max(math.cos(math.radians(cs["alpha"])) ** 2, 0.05) for cs in CS]
    a = min(k_ * T * T / w_ for k_, T, w_ in zip(kd, trav, w))
    b = max(w_ * k_ for k_, w_ in zip(kd, w))
    return math.sqrt(max(a, 0.0) / b)


def held_quick(legs, ref, k, CS, cis=(1, 11)):
    """the screen for the held corner: 150 N along the contact force on the front top corner and the top edge, the worst shock
    use (the bottom corners are their mirrors about mid height)"""
    F0 = preloads(legs, ref, k)
    use = 0.0
    for ci in cis:
        cs = CS[ci]
        q = press(legs, ref, k, F0, cs["p"], contact_dir(cs), F_PRESS)
        Rm = rotmat(q[3:])
        for i, l in enumerate(legs):
            if l["kind"] != "shock":
                continue
            _, _, dL = member_force(l, F0[i], k, ref + Rm @ (l["b"] - ref) + q[:3])
            use = max(use, dL / l["sc"], -dL / l["se"])
    return use


def fly(L_, ref, sh0, co0, CS, batch=42):
    """a mount flown over the rate and damper grid on every hit, with the 150 N held presses at each rate. The tune it takes:
    the softest spring that clears every hit and every held press, then the lowest g; else the most hits cleared"""
    insts = []
    for kk in TUNE_K:
        F0 = preloads(L_, ref, kk)
        for cc in TUNE_C:
            for cs in CS:
                s_ = make_inst(L_, kk, cc, F0, cs, sh0, co0); s_["tune"] = (kk, cc); insts.append(s_)
    J = []
    for a_ in range(0, len(insts), batch):
        J += judge(impact(insts[a_:a_ + batch]), insts[a_:a_ + batch])
    held = {kk: static_cases(L_, ref, kk, preloads(L_, ref, kk), CS, sh0, co0) for kk in TUNE_K}
    tunes = []
    for kk in TUNE_K:
        hu = max(x["use"] for x in held[kk]); hg = min(x["gap"] for x in held[kk])
        for cc in TUNE_C:
            rr = [j for j, s_ in zip(J, insts) if s_["tune"] == (kk, cc)]
            tunes.append(dict(k=kk, c=cc, n_ok=sum(x["ok"] for x in rr), g_max=max(x["g"] for x in rr), use_max=max(x["use"] for x in rr),
                              gap_min=min(x["gap"] for x in rr), held_use_max=hu, held_gap_min=hg,
                              held_tilt_max=max(x["tilt"] for x in held[kk]), rows=rr))
    ok = [t for t in tunes if t["n_ok"] == len(CS) and t["held_use_max"] <= 1.0 and t["held_gap_min"] > 2.0]
    best = min(ok, key=lambda t: (t["k"], t["g_max"])) if ok else max(tunes, key=lambda t: (t["n_ok"], t["held_use_max"] <= 1.0, -t["g_max"]))
    return tunes, held, best, bool(ok)


def bar_peak(rows, legs):
    """the largest drop link force over a set of judged hits (N)"""
    ib = [j for j, l in enumerate(legs) if l["kind"] == "bar"]
    return max([r["leg_F"][j] for r in rows for j in ib] or [0.0])


def design(log=print):
    t0 = time.time()
    nodes, mem = shell_geometry()
    CS = cases()
    node_g = {k: 3.0 for k in nodes}                     # estimate until the nodes are drawn
    _, ref0, _ = shell_mass(nodes, mem, node_g)
    # ---- layout search: the eight-shock wrap, two pair types, one pushing in and one pushing out
    rho = 150.0; S = np.diag([1, 1, 1, 1 / rho, 1 / rho, 1 / rho])
    opts = upper_options(nodes)
    ins = [o for o in opts if o["push_in"]]; outs = [o for o in opts if not o["push_in"]]
    rows = []
    GP = gap_pairs(mem, core_points())
    for o1 in ins:
        for o2 in outs:
            legs = wrap(o1, o2, nodes)
            ok, over = leg_clear(legs)
            if not ok:
                continue
            F = preloads(legs, ref0, 1.0)
            if F is None:
                continue
            fit_shocks(legs)
            Kt = tangent(legs, ref0, 1.0, preloads(legs, ref0, 1.0), np.zeros(6))
            lam = np.linalg.eigvalsh(S @ Kt @ S)
            if lam[0] <= 0.05:
                continue
            cap, kd = capacity(legs, ref0, Kt, CS, GP)
            Fs = F[F > 0]; ratio = float(Fs.max() / Fs.min())
            score = energy_score(CS, cap, kd) * (1 - over / 400.0)
            rows.append(dict(inner=dict(spec=list(o1["spec"]), i=o1["i"], th=o1["th"]), outer=dict(spec=list(o2["spec"]), i=o2["i"], th=o2["th"]),
                             lam_min=round(float(lam[0]), 4), lam_max=round(float(lam[-1]), 3), over_mm=round(over, 1),
                             travel_min=round(min(cap), 1), travel_centre=round(cap[0], 1), preload_ratio=round(ratio, 2),
                             score=round(float(score), 2), L=[round(l["L"], 1) for l in legs[::2]],
                             shocks=[l["shock"]["ext"] for l in legs[::2]], _o=(o1, o2)))
    rows.sort(key=lambda r: -r["score"])
    log(f"layout search: {len(opts)} single pair types ({len(ins)} pushing in), {len(rows)} eight-shock layouts clear and balance")
    for r in rows[:4]:
        log("  " + str({k_: v for k_, v in r.items() if k_ != "_o"}))
    if not rows:
        raise SystemExit("no layout")
    # ---- the finalists flown: the top layouts by effective travel and the stiffest one, each over the rate and damper grid
    fin = rows[:5] + [max(rows, key=lambda r: r["lam_min"])]
    fin = [r for i_, r in enumerate(fin) if r not in fin[:i_]]
    ng0 = {k_: 4.5 for k_ in nodes}
    M0, cg0, I0 = shell_mass(nodes, mem, ng0)
    sh0 = dict(m=M0, cg=cg0, I=I0); sh0["samples"], sh0["sample_d"] = shell_samples(mem)
    co0 = core_model(M0 / 1000.0)
    t1 = time.time()
    for r in fin:
        L_ = wrap(*r["_o"], nodes); fit_shocks(L_)
        insts = []
        for kk in TUNE_K:
            F0 = preloads(L_, cg0, kk)
            for cc in TUNE_C:
                for cs in CS:
                    s_ = make_inst(L_, kk, cc, F0, cs, sh0, co0); s_["tune"] = (kk, cc); insts.append(s_)
        J = []
        for a_ in range(0, len(insts), 42):
            J += judge(impact(insts[a_:a_ + 42]), insts[a_:a_ + 42])
        best = None
        for kk in TUNE_K:
            for cc in TUNE_C:
                rr = [j for j, s_ in zip(J, insts) if s_["tune"] == (kk, cc)]
                key = (sum(x["ok"] for x in rr), -max(x["g"] for x in rr))
                if best is None or key > best[0]:
                    best = (key, kk, cc, max(x["use"] for x in rr), min(x["gap"] for x in rr))
        st_ = static_cases(L_, cg0, best[1], preloads(L_, cg0, best[1]), CS, sh0, co0)
        r["flown"] = dict(n_ok=best[0][0], g_max=round(-best[0][1], 1), k=best[1], c=best[2], use_max=best[3], gap_min=best[4],
                          held_use_max=max(x["use"] for x in st_), held_gap_min=min(x["gap"] for x in st_),
                          held_tilt_max=max(x["tilt"] for x in st_))
        log(f"  flown {r['inner']} {r['outer']}: {r['flown']}")
    log(f"finalists flown: {len(fin)} layouts x {len(TUNE_K) * len(TUNE_C)} tunes x {len(CS)} hits in {time.time() - t1:.0f} s")
    pk = max(fin, key=lambda r: (r["flown"]["n_ok"], r["flown"]["held_use_max"] <= 1.0, -r["flown"]["g_max"]))
    o_in, o_out = pk["_o"]
    # ---- the held corner (5 Dec): under a 150 N press held on a face corner the pick rolls about x and pitches about z (its two
    # soft modes) until its inner shocks bottom. Fixes, each flown over the rate and damper grid with the held presses at each
    # rate: a third shock pair; a stiffer roll geometry (the other layouts the held corner screen clears, the taller posts
    # spreading the upper and lower anchors); anti-tilt bars on the inner pair (a cross link that stiffens roll, pitch and
    # up and down, not straight in). The lightest that clears every hit and every held press wins, then the softest spring
    t1 = time.time()
    fixes = []

    def cand(key, label, L_, oo, kb=None, third=None):
        fixes.append(dict(key=key, label=label, legs=L_, _o=oo, bar_kb=kb, third=third))
    L_ = wrap(o_in, o_out, nodes); fit_shocks(L_)
    cand("pick", "the eight-shock pick above, as is", L_, (o_in, o_out))
    th3 = []
    for o3 in opts:
        L_ = wrap(o_in, o_out, nodes) + pair_legs(o3["spec"], o3["i"], o3["th"], nodes, "third")
        if not leg_clear(L_)[0] or preloads(L_, ref0, 1.0) is None or not fit_shocks(L_) or preloads(L_, ref0, 1.0) is None:
            continue
        if np.linalg.eigvalsh(S @ tangent(L_, ref0, 1.0, preloads(L_, ref0, 1.0), np.zeros(6)) @ S)[0] > 0.05:
            th3.append((held_quick(L_, ref0, 11.0, CS), o3, L_))
    log(f"fixes: {len(th3)} third pairs clear and balance")
    if th3:
        u3, o3, L_ = min(th3, key=lambda t: t[0])
        cand("third pair", f"a third shock pair ({'pushing in' if o3['push_in'] else 'pushing out'}): {spec_where(o3['spec'], False)}, "
                           f"node frame {o3['i']} at {o3['th']:.0f} deg", L_, (o_in, o_out),
             third=dict(spec=list(o3["spec"]), i=o3["i"], th=o3["th"], push_in=o3["push_in"]))
    geo = []
    for r in rows:
        if r["_o"] == (o_in, o_out):
            continue
        L_ = wrap(*r["_o"], nodes); fit_shocks(L_)
        geo.append((held_quick(L_, ref0, 11.0, CS), r, L_))
    log(f"fixes: held corner screen at 11 N/mm, {sum(g[0] <= 1.0 for g in geo)} of {len(geo)} other layouts clear it")
    geo = sorted([g for g in geo if g[0] <= 1.0], key=lambda g: g[0])[:3]
    for n_, (u_, r, L_) in enumerate(geo):
        cand(f"geometry {n_ + 1}", f"another eight-shock layout: inner {spec_where(tuple(r['inner']['spec']), False)}, node frame "
                                  f"{r['inner']['i']}; outer {spec_where(tuple(r['outer']['spec']), False)}, node frame {r['outer']['i']}",
             L_, r["_o"])
    for kb in BAR_KB:
        L_ = wrap(o_in, o_out, nodes); fit_shocks(L_)
        cand(f"bars {kb:.0f}", f"the pick with anti-tilt bars on its inner pair, {kb:.0f} N/mm at the link", add_bars(L_, "inner", kb),
             (o_in, o_out), kb)
    for f_ in fixes:
        tunes_, held_, best_, ok_ = fly(f_["legs"], cg0, sh0, co0, CS)
        bd = None
        if f_["bar_kb"]:
            fpk = max(bar_peak(best_["rows"], f_["legs"]), max(x["bar_F"] for x in held_[best_["k"]]))
            bd = bar_design(f_["bar_kb"], fpk, bar_span(f_["legs"], "inner"))
            ok_ = ok_ and bd is not None
        f_["bar"] = bd
        f_["mass"] = mount_mass(f_["legs"], [bd, bd] if bd else ())
        f_["shocks"] = sum(l["kind"] == "shock" for l in f_["legs"])
        f_["passes"] = ok_
        f_["flown"] = {k_: v for k_, v in best_.items() if k_ != "rows"}
        f_["tunes"] = [{k_: v for k_, v in t.items() if k_ != "rows"} for t in tunes_]
        f_["held"] = held_[best_["k"]]
        log(f"  fix {f_['key']}: {'PASS' if ok_ else 'fail'} mass {f_['mass']['total']} g, {f_['flown']}" + (f", bar {bd}" if bd else ""))
    log(f"fixes flown: {len(fixes)} x {len(TUNE_K) * len(TUNE_C)} tunes x {len(CS)} hits in {time.time() - t1:.0f} s")
    passing = [f_ for f_ in fixes if f_["passes"]]
    if passing:
        fx = min(passing, key=lambda f_: (f_["mass"]["total"], f_["flown"]["k"], f_["flown"]["g_max"]))
    else:
        fx = max(fixes, key=lambda f_: (f_["flown"]["n_ok"], -f_["flown"]["held_use_max"]))
    o_in, o_out = fx["_o"]
    pickl = fx["legs"]
    lay = [r for r in rows if r["_o"] == fx["_o"]]
    layout = dict({k_: v for k_, v in (lay[0] if lay else pk).items() if k_ != "_o"}, fix=fx["key"])
    if fx.get("third"):
        layout["third"] = fx["third"]
    log(f"fix pick: {fx['key']} ({fx['label']})")
    for f_ in fixes:
        f_.pop("_o", None); f_["legs_n"] = len(f_.pop("legs"))
    for r in rows:
        r.pop("_o", None)
    # the six-shock hexapod: the pick's inward pair and a side pair at mid height
    return _finish(dict(t0=t0, nodes=nodes, mem=mem, CS=CS, S=S, ref0=ref0, o_in=o_in, pickl=pickl, fx_key=fx["key"],
                        fx_kb=fx["bar_kb"], layout=layout, fixes=fixes, pk=pk, rows=rows, fin=fin, node_g=node_g), log)


def design_reuse(log=print):
    """BUMPER_REUSE=1: keep the pick in bumper.json (layout, fix, bars) and redo the rest (nodes drawn, the tune, the fall, the
    bars, the comparison) on today's shell, after the rod check (rods.py) changed its rods and sockets"""
    t0 = time.time()
    J = json.load(open(OUT))
    nodes, mem = shell_geometry()
    CS = cases()
    node_g = {k: 3.0 for k in nodes}
    _, ref0, _ = shell_mass(nodes, mem, node_g)
    rho = 150.0; S = np.diag([1, 1, 1, 1 / rho, 1 / rho, 1 / rho])
    lay = J["pick"]["layout"]
    o_in = dict(spec=tuple(lay["inner"]["spec"]), i=lay["inner"]["i"], th=lay["inner"]["th"], push_in=True)
    o_out = dict(spec=tuple(lay["outer"]["spec"]), i=lay["outer"]["i"], th=lay["outer"]["th"], push_in=False)
    pickl = wrap(o_in, o_out, nodes)
    if lay.get("third"):
        t3 = lay["third"]
        pickl = pickl + pair_legs(tuple(t3["spec"]), t3["i"], t3["th"], nodes, "third")
    fit_shocks(pickl)
    kb = (J["pick"].get("bars") or {}).get("kb")
    if kb:
        pickl = add_bars(pickl, "inner", kb)
    log(f"reuse: the pick in bumper.json ({J['pick']['fix']}) on today's shell")
    return _finish(dict(t0=t0, nodes=nodes, mem=mem, CS=CS, S=S, ref0=ref0, o_in=o_in, pickl=pickl, fx_key=J["pick"]["fix"], fx_kb=kb,
                        layout=lay, fixes=J["fixes"], pk=J["v2_pick"], rows=J["search_top"], fin=J["finalists"], node_g=node_g), log)


def _finish(X, log=print):
    """the rest of the design once the pick is fixed: the other mounts, the nodes drawn, the tune on the drawn shell, the fall,
    the bars, the comparison"""
    t0, nodes, mem, CS, S, ref0, o_in, pickl = (X[k_] for k_ in ("t0", "nodes", "mem", "CS", "S", "ref0", "o_in", "pickl"))
    layout, fixes, pk, rows, fin, node_g = (X[k_] for k_ in ("layout", "fixes", "pk", "rows", "fin", "node_g"))
    fx = dict(key=X["fx_key"], bar_kb=X["fx_kb"])
    hexl, h6 = None, None
    for psi_s in range(0, 181, 15):
        for i_s in (4, 3, 2):
            L6 = hexapod6(o_in, psi_s, i_s, nodes)
            if all(shock_for(l["L"]) for l in L6) and leg_clear(L6)[0] and preloads(L6, ref0, 1.0) is not None:
                hexl, h6 = L6, (psi_s, i_s)
                break
        if hexl:
            break
    if hexl:
        fit_shocks(hexl)
        log(f"six-shock hexapod: side pair psi {h6[0]}, frame {h6[1]}; lam_min "
            f"{np.linalg.eigvalsh(S @ stiffness(hexl, ref0, 1.0) @ S)[0]:.5f} (singular)")
    carl = car(nodes); fit_shocks(carl, top=True)
    fanl = fan(nodes); fit_shocks(fanl, top=True)
    groml = grommets(nodes)
    # ---- nodes drawn, shell mass
    info = node_members(nodes, mem, pickl)
    os.makedirs(os.path.join(MESH, "nodes"), exist_ok=True)
    node_files = {}
    for k_, inf in info.items():
        nm = node_mesh(inf)
        node_g[k_] = float(nm.volume * PETG)
        i, j = k_
        if i <= (len(XF) - 1) // 2:                     # the front half is the rear half mirrored: print files for one half
            fn = f"node_f{i}_s{j}.stl"
            nm.export(os.path.join(MESH, "nodes", fn)); node_files[f"{i},{j}"] = fn
    Msh, cg, Ish = shell_mass(nodes, mem, node_g)
    ref = cg
    shell = dict(m=Msh, cg=cg, I=Ish)
    shell["samples"], shell["sample_d"] = shell_samples(mem)
    core = core_model(Msh / 1000.0)
    log(f"shell {Msh:.1f} g, cg {np.round(cg, 1)}; core {core['m']:.3f} kg; legs {[round(l['L'], 1) for l in pickl]}")
    # ---- dynamic tune (the pick), on the drawn nodes' shell
    t1 = time.time()
    tunes, held, T, _ = fly(pickl, ref, shell, core, CS)
    log(f"tune grid: {len(tunes) * len(CS)} hits in {time.time() - t1:.0f} s")
    tunes.sort(key=lambda t: (-t["n_ok"], t["held_use_max"] > 1.0, t["k"], t["g_max"]))
    for t in tunes:
        log(f"  k {t['k']:.1f} c {t['c']:.0f}: ok {t['n_ok']}/{len(CS)} g max {t['g_max']:.1f} use max {t['use_max']:.2f} gap min {t['gap_min']:.1f}"
            f" held use {t['held_use_max']:.2f} held gap {t['held_gap_min']:.1f}")
    k_pk, c_pk = T["k"], T["c"]; F0_hex = preloads(pickl, ref, k_pk)
    fi = make_inst(pickl, k_pk, c_pk, F0_hex, CS[0], shell, core, v=V_FALL); fi["case"] = "30 cm fall onto the side, straight in"
    fall = judge(impact([fi]), [fi])[0]
    log(f"pick k {k_pk} c {c_pk}; 30 cm side fall: g {fall['g']} use {fall['use']} gap {fall['gap']}")
    st_hex = held[k_pk]
    bars = None
    if fx["bar_kb"]:
        fpk = max(bar_peak(T["rows"] + [fall], pickl), max(x["bar_F"] for x in st_hex))
        bars = dict(kb=fx["bar_kb"], n=2, design=bar_design(fx["bar_kb"], fpk, bar_span(pickl, "inner")))
        log(f"bars: {bars}")
    # ---- the other mounts at the same straight-in stiffness
    cands = [("A", "car double A-arm and pushrod (1 free direction)", carl), ("B", "planar shock fans and x rods (3)", fanl)]
    if hexl:
        cands.append(("C", "hexapod, six shocks (singular when preloaded)", hexl))
    n_pk = sum(l["kind"] == "shock" for l in pickl)
    d_label = f"wrap-around, {n_pk} shocks" + (" and two anti-tilt bars" if bars else "") + " (6, the pick)"
    cands += [("D", d_label, pickl), ("E", "rubber grommets only (6, tiny stroke)", groml)]
    d_hex = st_hex[0]["stroke"]
    comp, cinsts, owner = [], [], []
    for key, label, L in cands:
        if key == "D":
            kk, ccx, F0 = k_pk, c_pk, F0_hex
            st = st_hex
        else:
            if any(l["kind"] == "shock" for l in L):
                r1 = static_cases(L, ref, k_pk, preloads(L, ref, k_pk), CS[:1], shell, core)[0]["stroke"]
                scale = max(0.2, r1 / d_hex)
            else:
                scale = 1.0
            kk, ccx = k_pk * scale, c_pk * scale
            F0 = preloads(L, ref, kk)
            st = static_cases(L, ref, kk, F0, CS, shell, core)
        n_sh = sum(l["kind"] == "shock" for l in L); n_rg = sum(l["kind"] == "rigid" for l in L)
        mount_g = n_sh * (DRX[-1]["mass"] + RS.MOUNT_G + SPRING_G) + n_rg * 6.0 + (len(L) * 3.0 if key == "E" else 0.0)
        if key == "D":
            mount_g = mount_mass(pickl, [bars["design"]] * 2 if bars else ())["total"]
        comp.append(dict(key=key, label=label, k=round(kk, 2), c=round(ccx, 1), shocks=n_sh, rigid=n_rg, mount_g=round(mount_g, 1),
                         static=st, F0=[round(float(f), 1) for f in F0]))
        for cs in CS:
            cinsts.append(make_inst(L, kk, ccx, F0, cs, shell, core)); owner.append(key)
    t1 = time.time()
    cout = judge(impact(cinsts), cinsts)
    log(f"comparison: {len(cinsts)} hits in {time.time() - t1:.0f} s")
    for c_ in comp:
        dyn = [r for r, o in zip(cout, owner) if o == c_["key"]]
        st = c_["static"]
        c_["dynamic"] = dyn
        c_["n_ok"] = sum(r["ok"] and r["bind"] <= 0.3 for r in dyn)
        c_["g_max"] = max(r["g"] for r in dyn)
        c_["use_max"] = max(r["use"] for r in dyn)
        c_["bind_max"] = max(max(r["bind"] for r in dyn), max(s["bind"] for s in st))
        c_["stroke_ratio_min"] = round(min(s["stroke"] for s in st) / max(st[0]["stroke"], 1e-6), 2)
        c_["tilt_max"] = max(s["tilt"] for s in st)
        log(f"  {c_['key']} {c_['label']}: ok {c_['n_ok']}/{len(CS)}  g max {c_['g_max']:.1f}  use max {c_['use_max']:.2f}  "
            f"bind {c_['bind_max']:.2f}  min stroke ratio {c_['stroke_ratio_min']:.2f}  tilt {c_['tilt_max']:.1f}  mount {c_['mount_g']} g")
    dyn_hex = [r for r, o in zip(cout, owner) if o == "D"]
    hp_load = np.zeros(len(pickl))
    for r in dyn_hex + [fall]:
        hp_load = np.maximum(hp_load, r["leg_F"])
    mm_ = mount_mass(pickl, [bars["design"]] * 2 if bars else ())
    mass = dict(shell_rods=round(sum(m["g"] for m in mem), 1), shell_nodes=round(sum(node_g.values()), 1),
                shocks=mm_["shocks"], springs_extra=n_pk * SPRING_G, ball_studs_and_clevis=n_pk * RS.MOUNT_G, posts=mm_["posts"],
                bars=mm_["bars"])
    mass["total"] = round(sum(mass.values()), 1)
    return dict(nodes=nodes, mem=mem, pickl=pickl, hexl=hexl, layout=layout, carl=carl, fanl=fanl, groml=groml, shell=shell, core=core, ref=ref,
                fixes=fixes, fix=fx["key"], bars=bars, v2_pick=pk,
                CS=CS, k=k_pk, c=c_pk, F0=F0_hex, tunes=tunes, fall=fall, st_hex=st_hex, dyn_hex=dyn_hex, comp=comp, search=rows[:8], finalists=fin,
                hp_load=hp_load, mass=mass, node_g=node_g, node_files=node_files, info=info,
                hex_side=h6, blockage=airflow_blockage(mem, nodes, pickl), t=time.time() - t0)


# ---------------------------------------------------------------- 8. outputs
def _np(o):
    """numpy scalars and arrays to plain JSON"""
    if hasattr(o, "tolist"):
        return o.tolist()
    raise TypeError(type(o).__name__)


def r3(v):
    return [round(float(x), 2) for x in v]


def holes_for(c):
    """piston holes (1.2 mm) for an orifice damper of c N s2/m2 on the 11 mm DRX bore, silicone oil (C)"""
    A = math.pi / 4 * (11e-3) ** 2
    Ah = A * math.sqrt(RS.RHO * A / (2 * c * RS.CD ** 2))
    return round(Ah * 1e6, 2), max(1, round(Ah * 1e6 / (math.pi / 4 * 1.2 ** 2)))


def rest_gap(R):
    from scipy.spatial import cKDTree
    t = cKDTree(R["core"]["pts"])
    return float((t.query(R["shell"]["samples"])[0] - R["shell"]["sample_d"] / 2).min())


def shell_mesh_lists(nodes, mem, q=None, ref=None, sec=8, sub=1, surface=False):
    import trimesh
    T = (lambda p: moved(p, ref, q)) if q is not None else (lambda p: np.asarray(p, float))
    rods, nds = [], []
    for m in mem:
        rods.append(trimesh.creation.cylinder(radius=m["d"] / 2, segment=[T(m["p"]), T(m["q"])], sections=sec))
    for p in nodes.values():
        b = trimesh.creation.icosphere(subdivisions=sub, radius=7.0); b.apply_translation(T(p)); nds.append(b)
    surf = None
    if surface:
        xs = np.linspace(XF[0] - 4, XF[-1] + 4, 30); ts = np.linspace(THETA[0] - 3, THETA[-1] + 3, 16)
        V = np.array([T(surface_point(x, t) + 3.0 * surface_normal(x, t)) for x in xs for t in ts])
        F = []
        for a in range(len(xs) - 1):
            for b in range(len(ts) - 1):
                i0 = a * len(ts) + b; i1 = i0 + len(ts)
                F += [[i0, i1, i1 + 1], [i0, i1 + 1, i0 + 1]]
        surf = trimesh.Trimesh(V, np.array(F), process=False)
        tc = surf.triangles_center; w = tc - np.c_[tc[:, 0], np.full(len(tc), Y0), np.full(len(tc), Z0)]
        if (surf.face_normals * w).sum(1).mean() < 0:
            surf.invert()
    return rods, nds, surf


def shock_mesh(a, b, s, q=None, ref=None):
    """an RC coilover between the core anchor a (body end) and the ball b on the shell (shaft end), drawn at its length now"""
    import trimesh
    if q is not None:
        b = moved(b, ref, q)
    v = b - a; L = np.linalg.norm(v); u = v / L
    body_L = s["comp"] - 22.0
    parts = [trimesh.creation.cylinder(radius=7.0, segment=[a + 6 * u, a + (6 + body_L) * u], sections=12),
             trimesh.creation.cylinder(radius=1.6, segment=[a + (6 + body_L) * u, b - 5 * u], sections=8)]
    for p in (a, b):
        e = trimesh.creation.icosphere(subdivisions=1, radius=4.2); e.apply_translation(p); parts.append(e)
    e1 = np.cross(u, [0, 0, 1.0])
    if np.linalg.norm(e1) < 0.1:
        e1 = np.cross(u, [1.0, 0, 0])
    e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    s0, s1 = a + 10 * u, b - 9 * u; n = 9 * 12
    pts = [s0 + (s1 - s0) * (i / n) + 9.0 * (math.cos(2 * math.pi * i / 12) * e1 + math.sin(2 * math.pi * i / 12) * e2) for i in range(n + 1)]
    for p0, p1 in zip(pts[:-1], pts[1:]):
        parts.append(trimesh.creation.cylinder(radius=0.9, segment=[p0, p1], sections=5))
    return trimesh.util.concatenate(parts)


def bar_meshes(legs, bd, q=None, ref=None):
    """the anti-tilt bars drawn: the music wire up the duct ring's outer wall beside the pair's anchors, an arm at each end and
    the two drop links running beside the shocks to the shell nodes (shell ends moved by q)"""
    import trimesh
    out = []
    for l in legs:
        if l["kind"] != "bar" or " upper " not in l["name"]:
            continue
        lo = legs[l["partner"]]
        cx = 139.0 if l["a"][0] > 0 else -139.0
        rad = np.array([l["a"][0] - cx, l["a"][1] - 139.0, 0.0]); rad /= np.linalg.norm(rad)
        off = 16.0 * np.cross([0, 0, 1.0], rad) * (1 if l["a"][0] > 0 else -1)
        top, bot = l["a"] + off, lo["a"] + off
        out.append(trimesh.creation.cylinder(radius=max(bd["wire_d"] / 2, 2.2), segment=[top, bot], sections=8))
        for m_, e0 in ((l, top), (lo, bot)):
            b_ = moved(m_["b"], ref, q) if q is not None else m_["b"]
            h = b_ - e0; h[2] = 0.0; h /= max(np.linalg.norm(h), 1e-9)
            e1 = e0 + bd["arm"] * h
            out.append(trimesh.creation.cylinder(radius=max(bd["wire_d"] / 2, 2.2), segment=[e0, e1], sections=8))
            out.append(trimesh.creation.cylinder(radius=1.8, segment=[e1, b_], sections=8))
            for pt in (e1, b_):
                ba = trimesh.creation.icosphere(subdivisions=1, radius=3.2); ba.apply_translation(pt); out.append(ba)
    return out


def core_mesh(press=False):
    import trimesh
    parts, props = [], []
    for (cx, cy) in DUCT_C:
        m = trimesh.creation.annulus(r_min=DUCT_RI, r_max=DUCT_RO, height=DUCT_Z[1] - DUCT_Z[0], sections=40 if press else 64)
        m.apply_translation([cx, cy, (DUCT_Z[0] + DUCT_Z[1]) / 2]); parts.append(m)
        if not press:
            p = trimesh.creation.cylinder(radius=127.0, height=1.5, sections=48); p.apply_translation([cx, cy, 20.0]); props.append(p)
    for (c, s) in BOXES.values():
        m = trimesh.creation.box(extents=s); m.apply_translation(c); parts.append(m)
    return trimesh.util.concatenate(parts), (trimesh.util.concatenate(props) if props else None)


def write_outputs(R, log=print):
    import trimesh
    nodes, mem, pl, ref, k, c, F0 = R["nodes"], R["mem"], R["pickl"], R["ref"], R["k"], R["c"], R["F0"]
    CS = R["CS"]
    # ---- press model
    rods, nds, surf = shell_mesh_lists(nodes, mem, sec=6, sub=0, surface=True)
    sm = trimesh.util.concatenate([surf] + rods + nds)
    cm, _ = core_mesh(press=True)
    K0 = tangent(pl, ref, k, F0, np.zeros(6))
    shocks, bar_links = [], []
    for i, l in enumerate(pl):
        if l["kind"] == "bar":
            bar_links.append(dict(name=l["name"], a=r3(l["a"]), b=r3(l["b"]), J=[round(float(x), 4) for x in jac(l, ref)],
                                  partner=pl[l["partner"]]["name"], kb=l["kb"]))
            continue
        shocks.append(dict(name=l["name"], a=r3(l["a"]), b=r3(l["b"]), J=[round(float(x), 4) for x in jac(l, ref)],
                           stroke=round(l["shock"]["stroke"], 1), each_way=round(l["sc"], 1), rate=k, preload=round(float(F0[i]), 1),
                           length=round(l["L"], 1), shock=f"INJORA DRX {l['shock']['ext']} mm (BZ-05BS)"))
    checks = []
    for cs in [x for x in CS if x["check"]]:
        q = press(pl, ref, k, F0, cs["p"], cs["d"], F_PRESS)
        checks.append(dict(case=cs["name"], p=r3(cs["p"]), d=[round(float(x), 4) for x in cs["d"]], F=F_PRESS,
                           q=[round(float(x), 5) for x in q]))
    ks = []
    cs0 = CS[0]
    for frac in (0.5, 1.0):
        lo, hi = 1.0, 3000.0
        for _ in range(30):
            Fm = (lo + hi) / 2; q = press(pl, ref, k, F0, cs0["p"], cs0["d"], Fm)
            Rm = rotmat(q[3:]); use = 0.0
            for i, l in enumerate(pl):
                if l["kind"] != "shock":
                    continue
                _, _, dL = member_force(l, F0[i], k, ref + Rm @ (l["b"] - ref) + q[:3])
                use = max(use, dL / l["sc"], -dL / l["se"])
            if use < frac:
                lo = Fm
            else:
                hi = Fm
        q = press(pl, ref, k, F0, cs0["p"], cs0["d"], lo)
        ks.append(dict(stroke_frac=frac, case=cs0["name"], F=round(lo, 1), q=[round(float(x), 5) for x in q],
                       K=[[round(float(x), 2) for x in row] for row in tangent(pl, ref, k, F0, q)]))
    n_sh = sum(l["kind"] == "shock" for l in pl); has_bars = any(l["kind"] == "bar" for l in pl)
    PM = dict(note=(f"Conquest left side bumper on {n_sh} RC oil shocks (a self-preloaded wrap-around)"
                    + (" with two anti-tilt bars on the inner pair" if has_bars else "") + ". Drone frame, mm, x nose, y left, z up. "
                    "q = (tx, ty, tz, rx, ry, rz) of the shell about ref, mm and rad; rotations act about ref. K is the tangent "
                    "stiffness at rest of the full model (spring rates plus the preloads' geometric terms), N/mm, N/rad, N mm/rad. "
                    "Shock length change = J . q (negative = compresses). Springs only: the oil dampers add force with speed, "
                    "not with stroke. Placeholder core (E) until core_b exists."),
              shell=dict(v=[r3(v) for v in sm.vertices], f=sm.faces.tolist()), core=dict(v=[r3(v) for v in cm.vertices], f=cm.faces.tolist()),
              ref=r3(ref), K=[[round(float(x), 2) for x in row] for row in K0], shocks=shocks,
              links=(dict(note=("anti-tilt bars: each bar couples two drop links (bars, in pairs: a link and its partner) that run along "
                                "the upper and lower shock lines of the inner pair to the same nodes. Bar energy = kb (dL - dL_partner)^2 / 2 "
                                "with dL = -(J . q) the link's shortening (mm), so each link pushes the shell along its line with "
                                "kb (dL - dL_partner) and straight-in motion (both links shorten alike) costs nothing. K above includes them."),
                          bars=bar_links) if bar_links else
                     dict(note="none: every member is an RC shock with a ball at each end (a two-force leg), so J above is the whole "
                               "linkage at small motion; the shell's large-stroke stiffness is in K_samples")),
              check=checks, K_samples=ks)
    json.dump(PM, open(os.path.join(HERE, "press_model.json"), "w"), default=_np)
    log(f"press_model.json: shell {len(sm.faces)} tris, core {len(cm.faces)} tris")
    # ---- hard points
    pts = []
    bd = (R.get("bars") or {}).get("design")
    for i, l in enumerate(pl):
        u = (l["b"] - l["a"]) / l["L"]
        nm = l["name"]
        where = l.get("where", "")
        if l["kind"] == "bar":
            pts.append(dict(name=nm, at=r3(l["a"]), on=where + ", beside the shock's ball stud (E: the bar's bearing block sits "
                                                                 "on the same pad, the drop link alongside the shock)",
                            toward_shell=[round(float(x), 3) for x in u], load_peak_N=round(float(R["hp_load"][i]), 1), load_static_N=0.0,
                            load_dir_on_core="either way along toward_shell",
                            interface=(f"anti-tilt bar bearing block: a {bd['wire_d']} mm music wire bar standing {bd['span']:.0f} mm up "
                                       f"the ring's outer wall between the upper and lower anchors, {bd['arm']:.0f} mm arms; PETG block, "
                                       "pad Ø12, M3 heat-set insert, wall >= 3") if bd else "anti-tilt bar bearing block"))
            continue
        pts.append(dict(name=nm, at=r3(l["a"]), on=where, standoff_mm=l["standoff"], toward_shell=[round(float(x), 3) for x in u],
                        load_peak_N=round(float(R["hp_load"][i]), 1), load_static_N=round(float(F0[i]), 1),
                        load_dir_on_core=[round(float(x), 3) for x in -u],
                        interface="M3 ball stud (RC shock end) in a PETG boss on the ring: pad Ø12, wall >= 3 round an M3 heat-set "
                                  "insert, gusset into the ring; the shock's body end snaps on the ball"))
    hp = dict(note=("Hard points the Conquest core (duet/conquest/core_b) must give the LEFT side bumper; the right bumper's are the "
                    "mirror (y -> -y). Drone frame, mm, x nose, y left, z up. load_static_N is the spring preload, always on; "
                    "load_peak_N the largest shock force (spring, oil and stop) over every side hit at 1.5 m/s and a 30 cm side fall "
                    "(F, bumper.py impact model on the placeholder core, E). The force on the core acts along load_dir_on_core (the "
                    "shock pushes the core away from the shell)."),
              points=pts, keep_clear=dict(note="shell rods to the core's left outer surface (ducts, boxes), mm",
                                          gap_rest_mm=round(rest_gap(R), 1), gap_min_in_hits_mm=round(min(r["gap"] for r in R["dyn_hex"]), 1)),
              placeholder_core=dict(ducts=dict(centres=DUCT_C, r_in=DUCT_RI, r_out=DUCT_RO, z=DUCT_Z), boxes=BOXES))
    json.dump(hp, open(os.path.join(HERE, "hardpoints_needed.json"), "w"), indent=1, default=_np)
    # ---- meshes: assembly (view), core placeholder
    rods, nds, _ = shell_mesh_lists(nodes, mem, sec=10, sub=1)
    shs = [shock_mesh(l["a"], l["b"], l["shock"]) for l in pl if l["kind"] == "shock"]
    shs += bar_meshes(pl, bd) if bd else []
    trimesh.util.concatenate(rods + nds + shs).export(os.path.join(MESH, "left_bumper_assembly_view.stl"))
    core_mesh()[0].export(os.path.join(MESH, "core_placeholder.stl"))

    def legd(l, F0i=None):
        d = dict(name=l["name"], kind=l["kind"], a=r3(l["a"]), b=r3(l["b"]), L=round(l["L"], 1), node=list(l["node"]) if l.get("node") else None)
        if l["kind"] == "shock":
            d.update(shock=f"INJORA DRX {l['shock']['ext']} mm", stroke=l["shock"]["stroke"], each_way=l["sc"], standoff=l.get("standoff"))
        if l["kind"] == "bar":
            d.update(kb=l["kb"], partner=pl[l["partner"]]["name"])
        if F0i is not None:
            d["preload"] = round(float(F0i), 1)
        return d
    hm2, nh = holes_for(c)
    Sn = np.diag([1, 1, 1, 1 / 150, 1 / 150, 1 / 150])
    J = dict(title="Conquest side bumper, left (5 Dec)", tags="P published, M measured, C calculated, E estimate, F model",
             numbers=dict(drone_kg=M_DRONE, v_hit=V_HIT, v_fall=V_FALL, F_press=F_PRESS, post_mm=2 * R_IMP, mu=MU, ext_pre=EXT_PRE),
             shell=dict(section=dict(y0=Y0, z0=Z0, a=EA, b=EB), theta=THETA, frames=XF, mass_g=round(R["shell"]["m"], 1),
                        cg=r3(R["shell"]["cg"]), members=[dict(a=list(m["a"]), b=list(m["b"]), d=m["d"], role=m["role"], L=round(m["L"], 1),
                                                                 cut=round(m["cut"], 1), g=round(m["g"], 2)) for m in mem],
                        node_g={f"{k_[0]},{k_[1]}": round(v, 2) for k_, v in R["node_g"].items()}, blockage=R["blockage"],
                        gap_rest_mm=round(rest_gap(R), 1)),
             pick=dict(mount=("D wrap-around: " + str(sum(l["kind"] == "shock" for l in pl)) + " RC shocks in mirrored pairs"
                              + (", anti-tilt bars on the inner pair" if bd else "")), layout=R["layout"], fix=R["fix"], bars=R.get("bars"), legs=[legd(l, F0[i]) for i, l in enumerate(pl)], k=k, c=c,
                       piston=dict(hole_area_mm2=hm2, holes_1p2mm=nh), mass=R["mass"],
                       K_rest=[[round(float(x), 2) for x in row] for row in K0],
                       eig_K_scaled=[round(float(x), 3) for x in np.linalg.eigvalsh(Sn @ K0 @ Sn)],
                       hard_point_peak_N=[round(float(x), 1) for x in R["hp_load"]]),
             search_top=R["search"], finalists=R["finalists"], v2_pick=R["v2_pick"], fixes=R["fixes"], tunes=[{k_: v for k_, v in t.items() if k_ != "rows"} for t in R["tunes"]],
             static_150N=R["st_hex"], hits=R["dyn_hex"], side_fall=R["fall"],
             compare=[{k_: v for k_, v in c_.items()} for c_ in R["comp"]],
             hexapod6_side=R["hex_side"], node_files=R["node_files"], run_s=round(R["t"], 1))
    json.dump(J, open(OUT, "w"), indent=1, default=_np)
    log(f"bumper.json written ({os.path.getsize(OUT) // 1024} kB)")
    return J


# ---------------------------------------------------------------- 9. pictures
def pictures(R, log=print):
    import trimesh
    from PIL import Image, ImageDraw, ImageFont
    import render3d as R3
    os.makedirs(PICS, exist_ok=True)
    nodes, mem, pl, ref, k, F0 = R["nodes"], R["mem"], R["pickl"], R["ref"], R["k"], R["F0"]
    core_m, props = core_mesh()
    n_sh = sum(l["kind"] == "shock" for l in pl); has_bars = any(l["kind"] == "bar" for l in pl)
    C_CORE, C_PROP, C_ROD, C_NODE, C_GHOST, C_SHOCK = (170, 174, 182), (226, 230, 238), (52, 52, 60), (232, 140, 40), (214, 214, 220), (205, 45, 45)
    C_BAR = (40, 110, 190)
    f17 = ImageFont.truetype(R3.FONT, 17)

    def scene(q=None, ghost=False, legs=pl, right=False):
        rods, nds, _ = shell_mesh_lists(nodes, mem, q=q, ref=ref, sec=8, sub=1)
        col_r, col_n = (C_GHOST, C_GHOST) if ghost else (C_ROD, C_NODE)
        items = [(m, col_r) for m in rods] + [(m, col_n) for m in nds]
        if not ghost:
            bd_ = (R.get("bars") or {}).get("design")
            if bd_ and any(l["kind"] == "bar" for l in legs):
                items += [(m, C_BAR) for m in bar_meshes(legs, bd_, q, ref)]
            for l in legs:
                if l["kind"] == "bar":
                    continue
                if l["kind"] == "shock":
                    items.append((shock_mesh(l["a"], l["b"], l["shock"], q, ref), C_SHOCK))
                elif l["kind"] == "rigid":
                    bq = moved(l["b"], ref, q) if q is not None else l["b"]
                    items.append((trimesh.creation.cylinder(radius=2.5, segment=[l["a"], bq], sections=8), (60, 120, 200)))
                else:
                    b_ = trimesh.creation.cylinder(radius=8, height=10, sections=16); b_.apply_translation(l["b"] - np.array([0, 8, 0]))
                    items.append((b_, (40, 40, 40)))
        if right:
            M = np.diag([1.0, -1.0, 1.0, 1.0])
            for m, col in list(items):
                mm = m.copy(); mm.apply_transform(M); mm.invert(); items.append((mm, (222, 222, 228)))
        return items

    def proj(Rv, frame, W, H, p):
        s, c = frame; v = np.asarray(p) @ Rv.T
        return ((v[0] - c[0]) * s + W / 2, -(v[1] - c[1]) * s + H / 2)

    def arrow(dr, a, b, col, w=4, head=12):
        dr.line([a, b], fill=col, width=w)
        v = np.array(b) - np.array(a); n = np.linalg.norm(v)
        if n < 1:
            return
        v /= n; pr = np.array([-v[1], v[0]])
        p1 = np.array(b) - head * v + 0.5 * head * pr; p2 = np.array(b) - head * v - 0.5 * head * pr
        dr.polygon([tuple(b), tuple(p1), tuple(p2)], fill=col)

    base = [(core_m, C_CORE), (props, C_PROP)]
    img, _ = R3.render(base + scene(right=True), size=(1300, 820), az=148, el=26,
                       labels=[(pl[4]["a"] * 0.5 + pl[4]["b"] * 0.5, f"RC oil shock ({n_sh} a side)", (60, -110)),
                               (nodes[(1, 4)], "carbon rod shell", (-40, -70)),
                               (nodes[(4, 2)], "printed node", (60, 40)),
                               (np.array([139.0, 139.0, 50.0]), "ducted prop", (90, -60)),
                               (np.array([305.0, 0, 60.0]), "lidar", (40, -30)),
                               (np.array([-300.0, 0, 45.0]), "electronics", (-40, -40))])
    R3.title(img, f"Conquest left side bumper on {n_sh} RC oil shocks" + (" and two anti-tilt bars" if has_bars else ""),
             "placeholder core; the right bumper (its mirror) in grey" + ("; bars in blue" if has_bars else ""))
    img.save(os.path.join(PICS, "bumper_iso.png"), optimize=True)
    img, _ = R3.render(base + scene(), size=(1100, 760), az=210, el=-24,
                       labels=[(pl[0]["a"], "anchor, pair pushing in", (-60, -60)), (pl[2]["a"], "its lower mirror", (-40, 60)),
                               (pl[4]["a"], "anchor, pair pushing out", (60, 60))])
    R3.title(img, f"The {n_sh} shocks seen from below" + (", bars in blue" if has_bars else ""),
             "pairs pushing in and pushing out, each upper and lower: two-force legs on balls at both ends"
             + ("; each bar ties an upper and a lower inner shock line" if has_bars else ""))
    img.save(os.path.join(PICS, "bumper_legs.png"), optimize=True)
    bd_ = (R.get("bars") or {}).get("design")
    if has_bars and bd_:                                  # one anti-tilt bar close up, from outside and in front
        bl = [l for l in pl if l["kind"] == "bar" and l["name"].endswith("upper front")][0]
        lo = pl[bl["partner"]]
        mid = (bl["a"] + lo["a"]) / 2
        az, el = 50, 12
        Rv = R3.view_matrix(az, el)
        items = base + scene(ghost=True) + [(m, C_BAR) for m in bar_meshes(pl, bd_)]
        items += [(shock_mesh(l["a"], l["b"], l["shock"]), C_SHOCK) for l in pl if l["kind"] == "shock" and l["name"].startswith("inner")]
        img, _ = R3.render(items, size=(1100, 700), az=az, el=el, scale=2.6, center=(mid @ Rv.T)[:2] + np.array([40.0, 0.0]),
                           labels=[(mid, f"torsion bar, {bd_['wire_d']:.1f} mm wire", (-60, 20)),
                                   (bl["b"], "drop link to the upper node", (70, -40)), (lo["b"], "drop link to the lower node", (90, 50)),
                                   ((bl["a"] + bl["b"]) / 2, "upper inner shock", (-120, -70)), ((lo["a"] + lo["b"]) / 2, "lower inner shock", (-110, 60))])
        sheet = Image.new("RGB", (1100, 790), (255, 255, 255)); sheet.paste(img, (0, 90))
        R3.title(sheet, "Anti-tilt bar, close up (one at the front, one at the rear; shell in light grey)",
                 f"{bd_['wire_d']:.1f} mm music wire {bd_['span']:.0f} mm long, {bd_['arm']:.0f} mm arms, {R['bars']['kb']:.0f} N/mm at the link. "
                 f"Straight in, both links push the same way and it turns freely;")
        ImageDraw.Draw(sheet).text((18, 62), "a tilt or a move up or down pushes them apart and twists it", fill=(90, 90, 90),
                                   font=ImageFont.truetype(R3.FONT, 16))
        sheet.save(os.path.join(PICS, "bars.png"), optimize=True)
    views = [("rear", 180, 6, (820, 560)), ("top", 180, 88, (560, 560))]
    frames = {}
    rest = base + scene()
    for nm, az, el, sz in views:
        _, frames[nm] = R3.render(rest, size=sz, az=az, el=el)
    dyn = {r["case"]: r for r in R["dyn_hex"]}
    pics = []
    for cs in R["CS"]:
        if not cs["pic"]:
            continue
        hr = dyn[cs["name"]]
        q = np.array(hr["q_peak"], float)                  # the shell's pose against the core at its deepest in the hit
        pq = moved(cs["p"], ref, q)
        items = base + scene(ghost=True) + scene(q=q)
        canvas = Image.new("RGB", (1400, 640), (255, 255, 255))
        x0 = 0
        for nm, az, el, sz in views:
            im, fr = R3.render(items, size=sz, az=az, el=el, frame=frames[nm])
            dr = ImageDraw.Draw(im); Rv = R3.view_matrix(az, el)
            a0 = proj(Rv, fr, *sz, cs["p"] - 110 * cs["d"]); a1 = proj(Rv, fr, *sz, cs["p"] - 8 * cs["d"])
            arrow(dr, a0, a1, (30, 90, 210), 5, 16)
            dr.text((a0[0] + 6, a0[1] - 22), "press", fill=(30, 90, 210), font=f17)
            s0 = proj(Rv, fr, *sz, cs["p"]); s1 = proj(Rv, fr, *sz, pq)
            if np.hypot(s1[0] - s0[0], s1[1] - s0[1]) > 3:
                arrow(dr, s0, s1, (215, 30, 30), 4, 10)
            dr.text((s1[0] + 8, s1[1] + 6), "stroke", fill=(215, 30, 30), font=f17)
            dr.text((12, sz[1] - 28), "from behind" if nm == "rear" else "from above", fill=(110, 110, 110), font=f17)
            canvas.paste(im, (x0, 70)); x0 += sz[0] + 10
        R3.title(canvas, f"Hit: {cs['name']}, 1.5 m/s into a 120 mm post",
                 f"grey: shell at rest; dark: shell at its deepest on its shocks; red: stroke {hr['stroke']:.0f} mm at the hit, "
                 f"tilt {hr['tilt']:.1f} deg, shock stroke used {100 * hr['use']:.0f} %, {hr['g']:.0f} g at the electronics, "
                 f"{hr['gap']:.0f} mm to the core")
        fn = "hit_" + cs["short"].replace(" ", "_") + ".png"
        canvas.save(os.path.join(PICS, fn), optimize=True)
        pics.append(fn)
    # the held corner (5 Dec): 150 N held where the eight-shock pick was worst, the pick as it was against the fix
    fxs = {f_["key"]: f_ for f_ in R.get("fixes") or []}
    pv = R.get("v2_pick")
    if pv and "pick" in fxs and fxs["pick"].get("held"):
        o1 = dict(spec=tuple(pv["inner"]["spec"]), i=pv["inner"]["i"], th=pv["inner"]["th"], push_in=True)
        o2 = dict(spec=tuple(pv["outer"]["spec"]), i=pv["outer"]["i"], th=pv["outer"]["th"], push_in=False)
        Lv = wrap(o1, o2, nodes); fit_shocks(Lv)
        hv = max(fxs["pick"]["held"], key=lambda x: x["use"])
        hf = next(x for x in R["st_hex"] if x["case"] == hv["case"])
        cs = next(c_ for c_ in R["CS"] if c_["name"] == hv["case"])
        canvas = Image.new("RGB", (1660, 680), (255, 255, 255))
        sz = (820, 560)
        for x0, L_, h_, t in ((0, Lv, hv, f"before (v2): eight shocks, {fxs['pick']['flown']['k']:.0f} N/mm"),
                              (840, pl, hf, f"after (v3): {R['fix'].replace('bars', 'anti-tilt bars')} N/mm at the link, springs {k:.0f} N/mm")):
            q = np.array(h_["q"], float)
            im, fr = R3.render(base + scene(ghost=True, legs=L_) + scene(q=q, legs=L_), size=sz, az=180, el=6, frame=frames["rear"])
            dr = ImageDraw.Draw(im); Rv = R3.view_matrix(180, 6)
            a0 = proj(Rv, fr, *sz, cs["p"] - 110 * cs["d"]); a1 = proj(Rv, fr, *sz, cs["p"] - 8 * cs["d"])
            arrow(dr, a0, a1, (30, 90, 210), 5, 16)
            dr.text((a0[0] + 6, a0[1] - 22), "150 N held", fill=(30, 90, 210), font=f17)
            ImageDraw.Draw(canvas).text((x0 + 12, 66), t, fill=(20, 20, 20), font=f17)
            dr.text((12, sz[1] - 28), f"shock stroke used {100 * h_['use']:.0f} %, {h_['gap']:.0f} mm to the core, tilt {h_['tilt']:.1f} deg",
                    fill=(215, 30, 30) if h_["use"] > 1.0 else (40, 120, 60), font=f17)
            canvas.paste(im, (x0, 100))
        R3.title(canvas, f"Held corner: 150 N pressed and held on the {hv['case'].replace('off centre, ', '')}, seen from behind",
                 "grey: shell at rest; dark: shell held; over 100 % a shock sits on its stop")
        canvas.save(os.path.join(PICS, "held_corner.png"), optimize=True)
        pics.append("held_corner.png")
    labs = {c_["key"]: c_["label"] for c_ in R["comp"]}
    Lmap = dict(A=R["carl"], B=R["fanl"], C=R["hexl"], D=pl, E=R["groml"])
    s_r, c_r = frames["rear"]; fr_t = (s_r * 560 / 820, c_r)
    tiles = []
    for key in "ABCDE":
        if Lmap.get(key) is None:
            continue
        im, _ = R3.render(base + scene(legs=Lmap[key]), size=(560, 400), az=180, el=6, frame=fr_t)
        ImageDraw.Draw(im).text((10, 8), key + ": " + labs[key], fill=(20, 20, 20), font=f17)
        tiles.append(im)
    sheet = Image.new("RGB", (3 * 570 + 10, 2 * 405 + 85), (255, 255, 255))
    for n, im in enumerate(tiles):
        sheet.paste(im, (10 + (n % 3) * 570, 80 + (n // 3) * 405))
    R3.title(sheet, "Five ways to hang the shell, seen from behind", "car layouts allow one direction; six shocks leave a free motion; eight let the shell move and tilt every way")
    sheet.save(os.path.join(PICS, "mounts.png"), optimize=True)
    log(f"pictures: {len(pics) + 3} in {PICS}")
    return pics


# ---------------------------------------------------------------- 10. solid check of the node print files
def solid_checks(log=print):
    J = json.load(open(OUT))
    res = {}
    for k_, fn in J["node_files"].items():
        p = os.path.join(MESH, "nodes", fn)
        r = subprocess.run([sys.executable, os.path.join(ROOT, "nox/solid_check.py"), p], capture_output=True, text=True)
        line = (r.stdout.strip().splitlines() or ["?"])[-1]
        res[fn] = dict(passed=r.returncode == 0, out=line[:200])
        log(f"{fn}: {'PASS' if r.returncode == 0 else 'FAIL'}  {line[:120]}")
    J["solid_check"] = res
    json.dump(J, open(OUT, "w"), indent=1, default=_np)


if __name__ == "__main__":
    if "--check" in sys.argv:
        solid_checks()
    else:
        import pickle
        if os.environ.get("BUMPER_R"):                    # redraw the pictures only, from a run's saved state
            R = pickle.load(open(os.environ["BUMPER_R"], "rb"))
        else:
            R = design_reuse() if os.environ.get("BUMPER_REUSE") else design()
            write_outputs(R)
            if os.environ.get("BUMPER_SAVE_R"):
                pickle.dump(R, open(os.environ["BUMPER_SAVE_R"], "wb"))
        pictures(R)
