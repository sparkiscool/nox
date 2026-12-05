"""Duet Scout: topology setups for every printed rigid part, system first (Spark's v2 engine, duet/topo, run by duet/scout/topo_run.py).

One build of the Scout (design.balanced, the same numbers as the manifest) and one T3 solve of its frame model give, per part:
  drawn  interfaces only: socket collars (bore + wall + a 2 mm floor), the dome seat, the motor pad with its screw holes, the
         head's collars / saddle / pivot boss, the cradle's back plate, horn and pivot pads, the core's contact skins (every
         core face within SKIN of a bought part, a screw hole or a rod bore). The engine's organic finish opens everything else.
  room   the convex hull of the part's interfaces (nodes, pods), or the drawn part's box grown by ROOM_GROW (core, head, cradle);
         never into a keep-out.
  cuts   bores and rods, the mouth of every socket (nothing grows along a rod past its mouth), every other part of the drone
         (printed and bought), each prop's swept band + CLR (12) and its disc sweep, the camera field (30 deg) and the flow
         cone (20 deg), the pack's swap path (straight down), the dome's slide-on path, a straight tool path per screw.
  loads  from the frame model (duet/tests/frame.py t3, every case of the "full" set): per case and part, each socket's member-end
         force (on the collar) and end moment (a couple across the collar's mouth and floor thirds), the dome or contact
         reaction (equilibrium residual of the node), the carried masses at their CG (pods: the motor; core: pack on its
         tray, FC, Radxa, UBEC; head: servo, camera through the pivot and horn). Flight: max thrust and yaw torque (pods).
         The worst CASES_PER_PART cases by interface load are kept. One support per part (the interface with the largest
         load): the applied loads are in equilibrium to the part's own inertia, so the support takes its own reaction.
Pass 1 (Spark 3 Dec, the coordinator's last word): small rods are 3.0 x 1.5 carbon tube in 3.2 bores (frame sections and bores
overridden here); the 6 x 4 tube sockets stay as drawn. Every geometry is written in the PRINT frame (the build axis is +z), with
R (drone -> print) saved, so the engine's layer-aware material is right; topo_swap.py takes results back with R^T.
Run: python3 -m duet.scout.topo_prep [--pass pass1] (from the repo root) -> duet/scout/topo/<pass>/<part>/
"""
import os, sys, json, time, argparse, copy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import manifold3d as mf                                         # noqa: E402
import trimesh                                                  # noqa: E402

SKIN = 2.5                 # contact skin kept drawn (the engine's skin_mm)
ROOM_GROW = 3.0
CLR = 12.0
CASES_PER_PART = 8
SMALL_BORE = 3.2           # pass 1: 3.0 x 1.5 tube in a 3.2 bore
PASS_BUMPER = False      # pass 2 sets it (--bumper): the node seats from duet/lib/bumper.py
# pass 4 (--v4, Spark 3 Dec: "I am not printing geometrical shapes, topology needs to be better"). Passes 2 and 3 drew a bumper node
# as design.py builds it (hub, collars and seat, one body): every cell of it lies within the 2.5 mm skin of a bore or the dome, so
# the organic finish opened none of it (B1: 0.00 cm3) and topology could only add material on top of the drawn node: heavier by
# construction, its index the drawn one's plus build noise. Pass 4 draws the interfaces only (collars, the seat, the pad) and the
# engine grows the hub; the mass target is the drawn part's own (equal mass, topo_run.py); walls and the mirror below.
V4 = False
STAR_GROW_V5 = 5.0       # pass 5: a node's room round each collar (was 3.0: the bumper nodes read 30 to 35 % room, under the 35 % rule)
STAR_BALL_V5 = 0.65      # pass 5: the node's hub ball, x its longest socket reach (was 0.55)
V6 = False               # pass 6 (step 23): v5 + socket floors at WALL_MIN, the cradle held at the horn (the idler's share a load),
                         # every core interface with room round it, a drawn body's room contact read into setup.json
LAND_H_CM = None         # pass 8 (--landing [cm], landing v2): the landing cases' loads at this drop height join the crash cases
LAND_SHARE = 4           # pass 8: of each part's CASES_PER_PART, up to this many are landings (the rest the crash and flight set)
V7 = False               # pass 7 (4 Dec, Spark: the core from topology, no drawn fallback): v6 + the core mirrored about y = 0 and every
                         # drawn wall under the gate's thin rule after its cuts grown by WALL_MIN into the room (symmetrise_core, repair_walls)
V5 = False               # pass 5 (3 Dec): v4 + the head and cradle from mounts.head, the core held to the bed, the print pose
WALL_MIN = 2.6           # DEFAULT pass 4: every drawn collar / ring wall at least this (the 2.0 wall rule, read by solid_check at
#                          erode 1.0, plus 0.6: a 2.4 wall keeps a 0.4 core there, 1.6 voxels, and parts of it split off)
RING_MIN = 2.6           # ... and the bumper seat's foot ring under the dome
CENTRE = ("B3", "B7", "M3", "M7", "R0", "W3")   # centre-line parts: symmetrised about y = 0, printed with that plane a grid plane (pass 4)
PAIRS = ("T0", "T2", "M1", "B0", "B1", "B2", "pod1", "pod2", "LEDL1", "LEDL2", "W0", "W1", "W2")   # one of a left / right pair: the twin is its mirror
SEAT_SUPPORT_T = 2.0    # the dome's crush reaction is held on the seat cells within this of the dome (DEFAULT 3 Dec, seat_face)
SEAT_EXACT = False       # --seat-exact (pass 8 seats, 4 Dec): the washer ring out of the dome's room cut, the land held flat
SMALL_TUBE = (3.0, 1.5)
MAX_THRUST_N = 9.6         # 975 g per motor (duet/results/scout_duet.json T2, E)
YAW_NM = 0.12              # E: 5" prop at full thrust
PART_KEYS = dict(T0="node T0", T2="node T2", M1="node M1", M3="node M3", M7="node M7", B0="node B0", B1="node B1",
                 B2="node B2", B3="node B3", B7="node B7", pod1="motor pod 1", pod2="motor pod 2", core="core",
                 head="head frame", cradle="camera cradle", R0="node R0")   # step 23: node R0 its own print, node B3 (no rear foot)
TWINS = {"node T6": "T0", "node T4": "T2", "node M5": "M1", "node B6": "B0", "node B5": "B1", "node B4": "B2",
         "motor pod 4": "pod1", "motor pod 3": "pod2",
         "node W6": "W0", "node W5": "W1", "node W4": "W2"}  # y-mirrored instances (the manifest's poses); W: the wall band (step 26)


# ------------------------------------------------------------------------------------------------ geometry helpers
def to_man(t):
    if isinstance(t, mf.Manifold):
        return t
    t = t if isinstance(t, trimesh.Trimesh) else trimesh.Trimesh(*t)
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def to_tm(m):
    """a manifold as the trimesh its STL will load as, checked the way topo_run loads it (float32 vertices merged, then
    manifold3d): where two of its vertices fall on one float32 point (a bumper seat's grazing collars, the rear foot's laps,
    3 Dec: drawn read NotManifold, i.e. empty), the manifold is simplified by 0.005, then 0.02, then 0.05 mm until it loads"""
    t = None
    for eps in (0.0, 0.005, 0.02, 0.05):
        mm = m if eps == 0.0 else m.simplify(eps)
        me = mm.to_mesh()
        v = np.asarray(me.vert_properties)[:, :3].astype(np.float32).astype(np.float64)
        t = trimesh.Trimesh(v, np.asarray(me.tri_verts), process=True)
        back = mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
        if back.status() == mf.Error.NoError and (m.is_empty() or back.volume() > 0.98 * m.volume()):
            if eps:
                print(f"  to_tm: simplified by {eps} mm to load ({m.volume():.0f} -> {back.volume():.0f} mm3)", flush=True)
            return t
    print(f"  to_tm: WARNING still not manifold after simplify ({m.volume():.0f} mm3)", flush=True)
    return t


def U(ms):
    ms = [m for m in ms if m is not None and not m.is_empty()]
    return mf.Manifold.batch_boolean(ms, mf.OpType.Add) if ms else mf.Manifold()


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return mf.Manifold.cube((hi - lo).tolist()).translate(lo.tolist())


def rot_to(a, b):
    """3x3 rotation taking unit a to unit b"""
    a = np.asarray(a, float) / np.linalg.norm(a); b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b); s = np.linalg.norm(v); c = float(a @ b)
    if s < 1e-9:
        if c > 0:
            return np.eye(3)
        p = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0, 1.0, 0])
        p = p - a * (p @ a); p /= np.linalg.norm(p)
        return 2 * np.outer(p, p) - np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * ((1 - c) / s ** 2)


def xf(m, R):
    M = np.zeros((3, 4)); M[:, :3] = R
    return m.transform(M)


def grow_box_mesh(t, g):
    """a bought box's trimesh grown by g (its bounds), or None if it is not a box"""
    if len(t.vertices) > 8 + 4:
        return None
    lo, hi = t.bounds
    return box(lo - g, hi + g)


def cone(apex, axis, half_deg, L):
    from duet.lib import geom as G
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    return G.cyl(np.asarray(apex, float), np.asarray(apex, float) + axis * L, 0.01, L * np.tan(np.radians(half_deg)), seg=48)


# --------------------------------------------------------------------------------------------------- the system
def build_system():
    os.environ.setdefault("DUET_SCOUT_OUT", os.path.join("/tmp", "duet_topo_prep_out"))
    import duet.scout.design as DS
    t0 = time.time()
    D, props, p = DS.balanced()
    print(f"system: Scout built in {time.time() - t0:.0f} s")
    return DS, D, props, p


def frame_loads(frame_path):
    """T3 on the frame model with pass 1's small tube; per case: d, g, node forces {node: {member end: (F, M on node)}}, residual"""
    import frame as F
    data = json.load(open(frame_path))
    data = copy.deepcopy(data)
    do, di = SMALL_TUBE
    for k in ("c_cage", "c_struct"):
        s = data["sections"][k]
        A = np.pi / 4 * (do ** 2 - di ** 2); I = np.pi / 64 * (do ** 4 - di ** 4)
        s.update(d_out=do, d_in=di, A=A, I=I, J=2 * I, g_per_mm=A * 1.6e-3)
    for m in data["members"]:
        for e in ("socket_i", "socket_j"):
            if m.get(e) and abs(m[e]["bore_mm"] - 3.38) < 0.05:
                m[e]["bore_mm"] = SMALL_BORE
    model = F.Model(data, layers=False)
    t0 = time.time()
    out = F.t3(model, case_set="full", keep=True)
    print(f"frame: {out['n_cases']} cases in {time.time() - t0:.0f} s, worst util {out['worst_util']['value']} ({out['worst_util']['check']})")
    names = model.node_names
    cases = []
    for r in out["_raw"]:
        c = r["case"]; f = r["f"]
        nodes = {}
        for k, m in enumerate(model.members):
            Rm = m["R"]
            for e, n in ((0, m["i"]), (1, m["j"])):
                Fl = f[k, 6 * e:6 * e + 3]; Ml = f[k, 6 * e + 3:6 * e + 6]
                Fg = -(Rm.T @ Fl); Mg = -(Rm.T @ Ml)
                other = m["j"] if e == 0 else m["i"]
                nodes.setdefault(names[n], {})[names[other]] = (Fg, Mg, m["name"])
        acc = model.G_ACC_ if hasattr(model, "G_ACC_") else F.G_ACC
        inertia = {names[i]: model.mass[i] * acc * c["g"] * np.asarray(c["d"], float) for i in range(model.n_nodes) if model.mass[i]}
        cases.append(dict(name=c["name"], kind=c["kind"], d=np.asarray(c["d"], float), g=float(c["g"]), nodes=nodes, inertia=inertia,
                          util=float(max(r_["util_max"] for r_ in out["cases"] if r_["name"] == c["name"]))))
    return model, cases, out


def landing_loads(frame_path, asm_path, h_cm, log=print):
    """pass 8 (landing v2, Spark 4 Dec: "all of the damage has come from hard landings"): every landing case of duet/tests/landing.py
    (flat, the eight 20 deg tilts, the one-node corner hits on the feet, one foot first at 30 deg) on the build's own frame, with
    its domes and the print-layer rule, taken to a drop of h_cm (DEFAULT the drawn build's own landing worst, so the drawn sockets
    are at their limit in the worst case and under it in the rest), in frame_loads' form: per case the member-end forces at the
    state that stores m v^2 / 2 and the deceleration there (g). The topology's landing cases are class crash (1.1), as the T3 hits."""
    import frame as F
    import impact as IM
    import landing_s as LD
    IM._utils_at = LD._utils_node_only
    M = F.Model(json.load(open(frame_path)), layers=True, assembly=asm_path)
    v = float(np.sqrt(2 * 9.81 * h_cm / 100.0))
    cs = [LD.case_for(M, d, nm) for nm, d in LD.landings()]
    lands = set(M.landing_nodes)
    cs += [dict(c, g=1.0) for c in F.build_cases(M, "full")
           if c["kind"] == "corner" and M.contact_nodes[c["touch"][0]] in lands and c["d"][2] <= -0.3]
    cs += LD.one_foot(M)
    names = M.node_names
    acc = M.G_ACC_ if hasattr(M, "G_ACC_") else F.G_ACC
    out = []
    t0 = time.time()
    for c in cs:
        r = IM.run_case(M, c, v_ref=v, keep_ref=True)
        ref = r.get("_ref")                              # (its after_failure flag marks the whole event step that holds the
        lf = r.get("lambda_fail_g")                       # failure; the state counts when it comes before the failure's own g)
        if ref is None or (lf is not None and float(ref["lam"]) > float(lf) + 1e-6):
            log(f"  landing {c['name'][:60]}: fails under {h_cm} cm ({r['v_survive_mps']} m/s), left out")
            continue
        f = ref["f"]; lam = float(ref["lam"])
        nodes = {}
        for k, m in enumerate(M.members):
            Rm = m["R"]
            for e, n in ((0, m["i"]), (1, m["j"])):
                Fl = f[k, 6 * e:6 * e + 3]; Ml = f[k, 6 * e + 3:6 * e + 6]
                other = m["j"] if e == 0 else m["i"]
                nodes.setdefault(names[n], {})[names[other]] = (-(Rm.T @ Fl), -(Rm.T @ Ml), m["name"])
        d = np.asarray(c["d"], float)
        inertia = {names[i]: M.mass[i] * acc * lam * d for i in range(M.n_nodes) if M.mass[i]}
        out.append(dict(name="landing " + c["name"], kind="landing", d=d, g=lam, nodes=nodes, inertia=inertia, util=None))
    log(f"landing: {len(out)} of {len(cs)} cases at {h_cm} cm ({v:.2f} m/s) in {time.time() - t0:.0f} s, "
        f"decel {min(x['g'] for x in out):.0f} to {max(x['g'] for x in out):.0f} g")
    return out


SLAP_H_CM = None         # landing model v2 (--slap [cm]): the tail-first slap's loads at this drop join every part's cases
SLAP_CASE = "tilt20 az180"


def slap_h_default():
    """0.5 under the drawn build's own landing model v2 worst (duet/results/landing_model_field_scout_confirm.json, F), as
    LAND_H_CM is 0.5 under its v1 worst: the slap's sockets at their limit"""
    j = json.load(open(os.path.join(ROOT, "duet", "results", "landing_model_field_scout_confirm.json")))
    return round(float(j["field"]["hw"]) - 0.5, 1)


def slap_loads(frame_path, asm_path, h_cm, log=print):
    """landing model v2 (duet/LANDING_MODEL.md, the coordinator 4 Dec: "Topology load cases for the Scout should include the
    slap case from here on"): the 20 deg tilt tail first (az 180), whose slap whips the head boom (socket CH-HB governs the
    Scout, 23.1 cm, F), dropped from h_cm in the dynamic solve with damping (landing_model.Dyn, the pick's settings) on the
    build's own frame. Its loads in frame_loads' form at the instant of the peak utilisation on the v2 capacities (CAP_V2):
    per node the member-end forces then. The solve does not keep accelerations, so a massed node's inertia is its own balance
    (minus the member ends on it, which also takes any spring or floor force on that node), and the part's own weight takes
    the drone's mean deceleration through the feet at that instant (g). Kind "slap": pick_cases keeps it in every part."""
    import frame as F
    import landing_model as LM
    t0 = time.time()
    M = F.Model(json.load(open(frame_path)), layers=True, assembly=asm_path)
    c = next(c for c in LM.case_set(M, corners=False, flat=False, foot_tilt=0) if c["name"].startswith(SLAP_CASE))
    caps = LM.Caps(M, LM.capset(**LM.CAP_V2))
    v = float(np.sqrt(2.0 * LM.G * h_cm / 100.0))
    H = LM.Dyn(M, dt=0.05).run(c["d"], v)
    U = LM.utils(M, caps, LM.raw_loads(M, H["f"]), H["buck"])
    S = U.shape[0]
    um = U.reshape(S, -1).max(1)
    q = int(np.argmax(um))
    mi, ck = divmod(int(np.argmax(U[q].reshape(-1))), U.shape[2])
    f = np.asarray(H["f"][q], float)
    names = M.node_names
    nodes = {}
    for k, m in enumerate(M.members):
        Rm = m["R"]
        for e, n in ((0, m["i"]), (1, m["j"])):
            Fl = f[k, 6 * e:6 * e + 3]; Ml = f[k, 6 * e + 3:6 * e + 6]
            other = m["j"] if e == 0 else m["i"]
            nodes.setdefault(names[n], {})[names[other]] = (-(Rm.T @ Fl), -(Rm.T @ Ml), m["name"])
    inertia = {names[i]: -sum((Fv for Fv, _, _ in nodes.get(names[i], {}).values()), np.zeros(3))
               for i in range(M.n_nodes) if M.mass[i]}
    g = float(H["Fb"][q] / (M.total_mass * LM.G_MM))
    t_ms = float(H["t"][q])
    out = dict(name=f"slap {c['name']} {h_cm:.1f} cm at {t_ms:.0f} ms", kind="slap", d=np.asarray(c["d"], float), g=g,
               nodes=nodes, inertia=inertia, util=float(um[q]), where=f"{LM.CHECKS[ck]} {M.members[mi]['name']}", t_ms=t_ms)
    log(f"slap: {c['name']} from {h_cm} cm ({v:.2f} m/s): peak {um[q]:.3f} at {t_ms:.0f} ms, {out['where']} (v2, F); "
        f"mean decel {g:.0f} g; {time.time() - t0:.0f} s")
    return out


# ------------------------------------------------------------------------------------------------- the parts
class Setup:
    """one part's setup in the drone frame (shapes as manifolds), written in the print frame"""
    def __init__(self, key, name, print_down, material="PCTG"):
        self.key, self.name, self.material = key, name, material
        self.print_down = np.asarray(print_down, float) / np.linalg.norm(print_down)
        self.R = rot_to(self.print_down, [0, 0, -1.0])
        self.drawn, self.bores, self.keep, self.env = [], [], [], None
        self.regions = {}              # name -> manifold (drone frame)
        self.support = None
        self.cases = []                # dict(name, cls, support, pieces=[(region, F)], accel)
        self.notes = []

    def region(self, nm, m):
        self.regions[nm] = m
        return nm

    def collar(self, nm, c, u, stop, depth, bore_draw, wall, bore_cut, floor=2.0):
        """a socket: the drawn collar (as drawn: bore_draw / 2 + wall outside), its 2 mm floor, the bore cut (bore_cut) out past the
        mouth, the mouth cut (nothing past the mouth plane round the rod), and its load regions (full, mouth third, floor third)"""
        from duet.lib import geom as G
        c = np.asarray(c, float); u = np.asarray(u, float) / np.linalg.norm(u)
        if V4:
            wall = max(wall, WALL_MIN)
        if V6:                                # pass 6 (B1 pass 5 weakest at the CW socket's 2.0 floor): a socket floor is a wall too
            floor = max(floor, WALL_MIN)
        ro = bore_draw / 2 + wall
        a = c + u * max(stop - floor, 0.0); m_ = c + u * (stop + depth)
        col = G.cyl(a, m_, ro, seg=40)
        self.drawn.append(col)
        self.bores.append(G.cyl(c + u * stop, c + u * (stop + depth + 60.0), bore_cut / 2, seg=32))
        L3 = depth / 3.0
        rl = bore_cut / 2 + 1.0               # the bore's lining: the rod bears here, the collar's wall behind it is rated
        self.region(nm, G.cyl(c + u * (stop - 0.6), m_, rl, seg=40))
        self.region(nm + ":mouth", G.cyl(c + u * (stop + depth - L3), m_, rl, seg=40))
        self.region(nm + ":floor", G.cyl(c + u * (stop - 0.6), c + u * (stop + L3), rl, seg=40))
        mouth = G.cyl(m_ - u * 0.01, m_ + u * 40.0, ro + 2.0, seg=40)
        return dict(nm=nm, c=c, u=u, stop=stop, depth=depth, ro=ro, mouth=mouth, mid=c + u * (stop + depth / 2), bore_cut=bore_cut)

    def socket_load(self, s, Fv, Mv):
        """a rod's end force on its collar and its end moment as a couple across the mouth and floor thirds"""
        u = s["u"]; pieces = [(s["nm"], Fv)]
        Mp = Mv - u * (Mv @ u)
        r = u * (s["depth"] * 2.0 / 3.0)
        if np.linalg.norm(Mp) > 1e-6:
            Fc = np.cross(Mp, r) / (r @ r)
            pieces += [(s["nm"] + ":mouth", Fc), (s["nm"] + ":floor", -Fc)]
        return pieces


def pick_cases(per_case, k=CASES_PER_PART):
    """per_case: [(case, pieces, score)] -> the k worst by score; with landing cases in the set (pass 8), up to LAND_SHARE of
    them and the rest from the crash and flight cases, so neither family crowds the other out (a landing's loads run larger)"""
    slap = [t for t in per_case if t[0].get("kind") == "slap"]        # landing model v2: the slap is kept in every part, beside
    if slap:                                                          # the k (DEFAULT; the other way: in place of the k-th)
        return sorted(pick_cases([t for t in per_case if t[0].get("kind") != "slap"], k) + slap, key=lambda t: -t[2])
    srt = sorted(per_case, key=lambda t: -t[2])
    land = [t for t in srt if t[0].get("kind") == "landing"]
    if not land:
        return srt[:k]
    rest = [t for t in srt if t[0].get("kind") != "landing"]
    nl = min(len(land), LAND_SHARE, k)
    pick = land[:nl] + rest[:k - nl]
    pick += [t for t in srt if t not in pick][:k - len(pick)]
    return sorted(pick, key=lambda t: -t[2])


def star_room(G, c, socks, drawn):
    """DEFAULT room of a node-like part (after Spark's node lib: a strut per member and a hub ball): per socket the hull of its
    collar grown 3 mm and the hub ball, the ball (0.55 x the longest socket reach, at least 9), and each other drawn body's hull
    with the ball (the seat, the pad)"""
    reach = max(q["stop"] + q["depth"] for q in socks.values())
    gr, bk = (STAR_GROW_V5, STAR_BALL_V5) if V5 else (3.0, 0.55)
    ball = G.sphere(c, max(9.0, bk * reach))
    parts = [ball]
    for q in socks.values():
        parts.append(G.hull([ball, G.cyl(q["c"] + q["u"] * max(q["stop"] - 2.0, 0.0), q["c"] + q["u"] * (q["stop"] + q["depth"]), q["ro"] + gr)]))
    return U(parts + [U([d, ball]).hull() for d in drawn])


def seat_face(G, seat, dome, t=None):
    """the seat cells within t of the dome: the seat intersected with the dome moved t along the 26 grid directions (an offset of
    the dome; pass 1 scaled the dome about its centre, which grows the pocket away from the cone boss and moves no foot plane, so
    the region held 11-12 design cells outside the seat and none of the seat: T2 read index 8.7 in its own corner hit, 3 Dec)"""
    t = SEAT_SUPPORT_T if t is None else t
    dirs = [np.array(v, float) for v in np.ndindex(3, 3, 3) if v != (1, 1, 1)]
    moved = [dome] + [dome.translate(((np.asarray(v) - 1) / np.linalg.norm(np.asarray(v) - 1) * t).tolist()) for v in dirs]
    face = seat ^ U(moved)
    return U([b for b in face.decompose() if b.volume() > 1.0])     # a boolean's slivers dropped: the region file stays one closed shell


BUMPER_R, BUMPER_RS, BUMPER_SCREW, BUMPER_SINK_FRAC = 18.0, 7.0, "M2", 0.5   # the bumper pick S2 (duet/bumpers/STUDY.md, 3 Dec)


def bumper_node(DS, D, p, n, socks):
    """(BU, nd, spec, from_design) of a capped node for duet/lib/bumper.py; None without the lib or without a dome.
    When design.py draws the S2 bumper itself (its bumper_dome: the dome record has 'stroke'), nd and spec are rebuilt exactly as
    it builds them (its socket stops, collars incl. printed bars, hub = the largest collar + its hub_extra, sink = DOME_SINK x the
    unsunk dome's stroke, the dome's R after its camera check), so the cuts and keep-outs here land on its node solid. Otherwise
    (the pre-swap geometry) as duet/bumpers/drones.py and the S2 rule build them from this setup's collars"""
    try:
        from duet.lib import bumper as BU
    except ImportError:
        return None
    if not DS.capped(n):
        return None
    c = np.asarray(D.nodes[n]["p"], float); g = D.extra["domes"][n]
    u = DS.cap_dir(n, c)
    if "stroke" in g and "rho" in g:                      # design.py's own bumper (step 20)
        kw = getattr(DS, "NODE_KW", {}) or {}
        stops = D.socket_stops(n, gap=kw.get("gap", 3.0))
        collars, sk, ro = [], [], []
        for k, w, sec in D.dirs_at(n):
            w = np.asarray(w, float)
            if sec.get("printed"):
                collars.append((w, max(4.0, float(np.hypot(sec["w"], sec["h"])) / 2), 15.0)); continue
            wall = kw.get("wall_override") or sec["wall"]
            collars.append((w, sec["bore"] / 2 + wall, stops[k] + sec["depth"]))
            sk.append((w, sec["bore"], wall, sec["depth"], stops[k])); ro.append(sec["bore"] / 2 + wall)
        nd = BU.local_node(c, u, collars, max(ro) + kw.get("hub_extra", 0.5))
        nd["sockets"] = [(nd["Rm"].T @ w, b, wl, dp, st) for w, b, wl, dp, st in sk]
        th, rs_, R = g["th"], g.get("rs", p["R_S"]), g["R"]
        if g.get("sink") is not None:                     # the record's own sink in mm (step 21: a larger dome on S2's seat, seat_R)
            sk_mm = float(g["sink"])
        else:
            Rs = min(R, float(g.get("seat_R", R)))
            sk_mm = float(p.get("DOME_SINK", 0.0)) * BU.stroke(nd, BU.dome(Rs, th, rs_, g["rho"]))
        sp = BU.dome(R, th, rs_, g["rho"], sink=sk_mm, screw=p.get("BUMPER_SCREW", "M2"))
        return BU, nd, sp, True
    collars = [(q["u"], q["ro"], q["stop"] + q["depth"]) for q in socks.values()]
    hub = max(r for _, r, _ in collars)
    nd = BU.local_node(c, u, collars, hub)
    nd.update(name=n, group=n[0], rec=g,
              sockets=[(nd["Rm"].T @ q["u"], q["bore_cut"], q["ro"] - q["bore_cut"] / 2, q["depth"], q["stop"]) for q in socks.values()])
    sp = BU.dome(BUMPER_R, g.get("th", g.get("theta")), BUMPER_RS, 0.25)
    sp["sink"] = BUMPER_SINK_FRAC * BU.stroke(nd, sp)
    sp["screw"] = BUMPER_SCREW
    return BU, nd, sp, False


def bumper_interface(S, G, BU, nd, sp, from_design=False, node_solid=None, ring_t=2.2):
    """pass 2: the node's bumper seat as bumper.interface(nd, spec) gives it, placed in the drone frame. Drawn (kept, the engine
    may add inside, never cut): the seat (cone boss, foot ring, flat face, insert boss), the hub clipped under the boss, a 2.0
    wall round each vent. Cut: each socket's bore (+0.1 teardrop where it lies within 30 deg of the bed), its 0.6 x 45 lead-in
    and its 1.0 vent, the insert's pilot, the counterbore (r 4.5 from the face up). Keep out: the dome's ball (R + 0.5) above
    the foot ring less 2.5, its slide-on path along the axis, the counterbore and each vent's way out. Support: the seat's cells
    within SEAT_SUPPORT_T of that keep-out (the cone, foot ring and face the dome and washer bear on)"""
    T4 = np.eye(4); T4[:3, :3] = nd["Rm"]; T4[:3, 3] = nd["p"]
    W = lambda m: m.transform(T4[:3, :])                                  # noqa: E731
    seat = BU.seat(nd, sp, t=ring_t)
    hub = G.sphere([0, 0, 0], nd["hub"], 48) ^ BU.under_boss(sp)
    cuts, info = BU.sockets(nd, sp) if not from_design else ([], [])     # design.py cuts its own (socket_finish): add_socket_cuts
    g = BU.screw_geo(sp); zf = g["z_face"] - sp["sink"]
    cb = G.cyl([0, 0, zf], [0, 0, zf + 60.0], g["r_cb"], seg=48)
    kc, kr, kz = BU.keep_out(nd, sp)
    cut_box = lambda z: G.cyl([0, 0, z], [0, 0, z + 200.0], 150.0, seg=8)  # noqa: E731  (half space above z, round the axis)
    ball = G.sphere(kc.tolist(), kr, 48) ^ cut_box(kz)
    slide = U([ball, ball.translate([0.0, 0.0, 40.0])]).hull() ^ cut_box(kz)
    vents_keep, vent_walls = [], []
    for (d, b, w, dp, st), q in zip(nd["sockets"], info):
        d = np.asarray(d, float); p0 = d * st + d * 0.5
        e = np.asarray(q["vent_exit"], float); v = e - p0; v /= np.linalg.norm(v)
        ro = b / 2 + w
        vents_keep.append(G.cyl(p0 + v * (ro + 0.2), p0 + v * (ro + 12.0), BU.VENT_D / 2 + 0.5, seg=12))
        vent_walls.append(G.cyl(p0 + v * (b / 2), p0 + v * ro, BU.VENT_D / 2 + 2.0, seg=16))
    if from_design and node_solid is not None:     # design.py's node already holds the seat, the clipped hub and its cuts:
        S.drawn.append(node_solid)                 # drawn as built (a second copy of the seat would leave coincident slivers)
        seat_w = W(seat) ^ node_solid
    else:
        S.drawn += [W(seat)] + ([] if V4 else [W(hub)]) + [W(m) for m in vent_walls]   # pass 4: the hub is the engine's
        seat_w = W(seat)
    S.bores += [W(m) for m in cuts] + [W(BU.pilot(sp)), W(cb), W(G.cyl([0, 0, zf + 0.3], [0, 0, zf + 20.3], g["r_cb"], g["r_cb"] + 20.0, seg=48))]
    keep = U([ball, slide, cb] + vents_keep)
    S.keep.append(W(keep) - U([W(seat), W(hub)]))
    S.region("seat", seat_face(G, seat_w, W(keep)))
    S.support = "seat"
    S.notes.append(f"bumper seat (bumper.interface, R {sp['R']:g} sunk {sp['sink']:.2f}, {sp['screw']} centre screw) held: the dome's "
                   f"crush and the washer's stop; sockets with lead-in, vent and teardrop")
    S.bumper = dict(R=sp["R"], sink=round(sp["sink"], 3), screw=sp["screw"], sockets=info)
    return S


def face_interface(S, G, DS, D, n):
    """pass 8 (step 25, landing v2): the node's raised face as design.py's face_node draws it (duet/scout/faces.py from
    duet/bumpers/interface.json v2). Drawn: the pedestal (the face edge, its side and its 45 deg cone in) and the insert's boss,
    less the dish and the pilot, with the PCTG washer ring on the floor. Cut: the dish and the dome's room (40 out along the
    axis, inside the dome's keep-out radius: its slide-on path too) and the insert's pilot. Held on the dish cells within
    SEAT_SUPPORT_T of the dome (the floor and the cone the dome's crush bears on)"""
    FC, sp = DS.FC, DS.FACE_SPEC
    c = np.asarray(D.nodes[n]["p"], float); u = DS.cap_dir(n, c)
    zf = float(D.extra["faces"][n]["z_f"]); keep_r = float(sp["nodes"][n]["dome_keep_out"]["r"])
    T4 = np.eye(4); T4[:3, :3] = G._rot_z_to(u); T4[:3, 3] = c
    W = lambda m: m.transform(T4[:3, :])                                  # noqa: E731
    ring = W(FC.washer_ring(sp, zf))
    cuts = [W(x) for x in FC.face_cuts(sp, zf, keep_r)]
    if SEAT_EXACT:
        # pass 8 seats (Spark 4 Dec 19:44 via the coordinator: "the TPU bumpers and their seats stay as the crush study drew
        # them"). The washer ring stands on the floor inside the dome's room, so as a cut the room took it out of every build
        # (the engine subtracts the cuts exactly): T0, T2, B3, B7's first pass 8 builds had no ring (75 mm3 each, M). The room
        # is cut less the ring now, and a guard holds the land's top and side flat (a cut face is exact; a free skin rim is
        # rounded by skin_round_mm: 39 mm3 of B3's land went, M): the space over the face out to the land + 2, and a 2 mm
        # ring round the land's side
        cuts[0] = cuts[0] - ring
        dd = FC.dims(sp); zb = zf + dd["RISE"]; ro = dd["R_FACE"] + FC.LAND
        guard = U([G.cyl([0, 0, zb], [0, 0, zb + FC.ROOM_H], ro + 2.0, seg=FC.SEG),
                   G.diff(G.cyl([0, 0, zb - 1.0], [0, 0, zb + 0.01], ro + 2.0, seg=FC.SEG),
                          [G.cyl([0, 0, zb - 2.0], [0, 0, zb + 1.0], ro, seg=FC.SEG)])])
        S.keep.append(W(guard))
    face = U([G.diff(W(FC.face_add(sp, zf, 3.0)), cuts), ring])
    S.drawn.append(face)
    S.bores += cuts
    dome = to_man(D.solids[f"dome {n}"])
    S.region("seat", seat_face(G, face, dome))
    S.support = "seat"
    S.notes.append(f"raised face (45 deg dish, floor z_f {zf:g}, M3 insert, washer ring) held: the dome's crush on the dish")
    if SEAT_EXACT:
        S.notes.append("seat exact (pass 8 seats): the washer ring kept out of the dome's room cut; the land's top and side held "
                       "flat by a guard (the space over the face to the land + 2, a 2 mm ring round its side)")
    return S


def add_socket_cuts(S, D):
    """design.py's finished sockets on this part (step 19 socket_finish, D.extra['sockets']['list']): each bore (a flat-topped
    teardrop at r + 0.1 where it lies 45 deg or more off the print's vertical), its lead-in and its vent hole as cuts, and the
    vent's way out (12 past its exit, 0.5 round it) kept out, so the engine never fills what the drawn part already has open"""
    from duet.lib import geom as G
    sk = D.extra.get("sockets") or {}
    lst = [r for r in sk.get("list") or () if r.get("part") == S.name]
    if not lst:
        return 0
    ch, vd = float(sk.get("chamfer", 0.6)), float(sk.get("vent_d", 1.0))
    pd = np.asarray(S.print_down, float); pd /= np.linalg.norm(pd); up = -pd
    for r in lst:
        a, u = np.asarray(r["at"], float), np.asarray(r["axis"], float)
        rr = r["bore"] / 2; m_ = a + u * r["depth"]
        cut = [G.cyl(a, m_ + u * 1.0, rr, seg=32), G.cyl(m_ - u * ch, m_ + u * 1.0, rr, rr + ch + 1.0, seg=32)]
        if r.get("teardrop"):
            v_ = up - u * float(np.dot(up, u)); v_ /= max(np.linalg.norm(v_), 1e-9); w_ = np.cross(u, v_)
            hw = max(rr * (np.sqrt(2.0) - 1.0) - 0.1, 0.15)
            Rm = np.column_stack([u, w_, v_])
            cut.append(G.hull([G.cyl(a, m_ + u * 1.0, rr, seg=32),
                               G.box([0.0, -hw, rr + 0.09], [r["depth"] + 1.0, hw, rr + 0.1]).transform(G._affine(Rm, a))]))
        vt = r.get("vent") or {}
        if vt.get("kind") == "hole":
            d_ = np.asarray(vt["dir"], float); p0 = a + u * 0.6; q1 = p0 + d_ * (vt["length"] + 1.0)
            cut.append(G.cyl(p0 - d_ * 0.2, q1, vd / 2, seg=12))
            S.keep.append(G.cyl(q1 - d_ * 1.0, q1 + d_ * 12.0, vd / 2 + 0.5, seg=12))
        S.bores.append(U(cut))
    S.notes.append(f"{len(lst)} finished sockets (design.py socket_finish) cut: bore, teardrop, lead-in, vent")
    return len(lst)


def add_screw_keep(S, D):
    """every screw design.py lists on this part (D.extra['screws']): its head's room (head + washer, 0.3 round) and its driver's
    straight path from the head's top (tool_d, tool_l) kept out"""
    from duet.lib import geom as G
    k = 0
    for sc in D.extra.get("screws") or ():
        if sc.get("part") != S.name:
            continue
        seat, ax = np.asarray(sc["seat"], float), np.asarray(sc["axis"], float)
        hh = float(sc.get("head_h", 2.0))
        S.keep.append(G.cyl(seat - ax * (hh + 0.3), seat + ax * 0.01, float(sc.get("head_d", 4.0)) / 2 + 0.3, seg=20))
        if sc.get("tool", True):
            S.keep.append(G.cyl(seat - ax * (hh + float(sc.get("tool_l", 22.0))), seat - ax * hh, float(sc.get("tool_d", 4.0)) / 2, seg=16))
        k += 1
    if k:
        S.notes.append(f"{k} screws: head room and driver path kept out (design.py's screw list)")
    return k


def blind_floor(S, D, orig, at, ax, L, rb):
    """pass 6 (core pass 6 smoke b: the FC posts' insert bores leave 1.5 floors, open below, that the 2.0 wall check fails and nothing
    loads, so the engine leaves them; the drawn core reads the same): a floor next to a post's or insert's hole brought to WALL_MIN. Along
    the bore's axis, the orig's material on each side of the hole's gap; a side thinner than WALL_MIN with air past it gets a disc of the
    boss's radius from its far face out to WALL_MIN in all, clear of every bought part (hull grown 0.3), of the part's keep-outs so far
    and of its screws' head room and driver paths. None when nothing is added"""
    from duet.lib import geom as G
    t = to_tm(orig)
    a = at - ax * (L + 30.0)
    loc, _, _ = t.ray.intersects_location([a], [ax], multiple_hits=True)
    if not len(loc):
        return None
    s_ = np.sort((loc - a) @ ax)
    s_ = s_[np.r_[True, np.diff(s_) > 1e-6]]
    iv = [(-1e9, -1e9)] + [(p, q) for p, q in zip(s_[0::2], s_[1::2])] + [(1e9, 1e9)]   # material along the axis (from a), open ends
    s_at = L + 30.0
    out = []
    for q in range(len(iv) - 1):
        g0, g1 = iv[q][1], iv[q + 1][0]                       # a gap: the hole, the one that holds at (the bore's mouth)
        if not (g1 - g0 > 0.5 and g0 - 0.5 <= s_at <= g1 + 0.5):
            continue
        for side, j in ((-1, q), (1, q + 1)):
            p0, p1 = iv[j]
            if abs(p0) >= 1e8 or p1 - p0 >= WALL_MIN - 1e-3:
                continue
            far = p0 if side < 0 else p1
            past = far + side * (WALL_MIN - (p1 - p0))
            k2 = j + side                                       # the next material past this floor must lie beyond the disc
            if 0 <= k2 < len(iv) and abs(iv[k2][0]) < 1e8 and ((iv[k2][1] > past - 0.05) if side < 0 else (iv[k2][0] < past + 0.05)):
                continue
            out.append(G.cyl(a + ax * (far - side * 0.05), a + ax * past, rb, seg=24))
    if not out:
        return None
    cap = U(out)
    bb = np.asarray(cap.bounding_box(), float); lo, hi = bb[:3] - 1.0, bb[3:] + 1.0
    clear, names = [], []
    for r in D.parts:
        nm = r["name"]
        if r.get("printed") or nm not in D.solids:
            continue
        b = to_man(D.solids[nm])
        bq = np.asarray(b.bounding_box(), float)
        if np.all(bq[:3] <= hi) and np.all(bq[3:] >= lo):
            gb = grow_box_mesh(D.solids[nm], 0.3)               # a box grown 0.3, else the part itself
            clear.append(gb if gb is not None else b); names.append(nm)
    for sc in D.extra.get("screws") or ():
        if sc.get("part") != S.name:
            continue
        seat, sax = np.asarray(sc["seat"], float), np.asarray(sc["axis"], float)
        hh = float(sc.get("head_h", 2.0))
        clear.append(G.cyl(seat - sax * (hh + 0.3), seat + sax * 0.01, float(sc.get("head_d", 4.0)) / 2 + 0.3, seg=20))
        if sc.get("tool", True):
            clear.append(G.cyl(seat - sax * (hh + float(sc.get("tool_l", 22.0))), seat - sax * hh, float(sc.get("tool_d", 4.0)) / 2, seg=16))
    v0 = cap.volume()
    for c_, nm in zip(clear + list(S.keep), names + ["screw room"] * (len(clear) - len(names)) + ["keep-out"] * len(S.keep)):
        cut = cap ^ c_
        if not cut.is_empty() and cut.volume() > 0.05:
            S.notes.append(f"blind floor at {np.round(at, 1).tolist()}: {cut.volume():.1f} of {v0:.1f} mm3 cleared by {nm}")
            cap = cap - c_
    return None if cap.is_empty() or cap.volume() < 0.5 else cap


def add_interfaces(S, D, orig):
    """design.py's own interfaces on this part (D.extra['interfaces']): a post or insert keeps the part's material within d/2 + 2.0
    of its axis over its depth + 2 each way (drawn) and its hole open (the empty part of its bore's cylinder cut); a pocket or
    channel box is kept out. Returns how many it read"""
    from duet.lib import geom as G
    k = n_cap = 0
    for it in D.extra.get("interfaces") or ():
        if it.get("part") != S.name:
            continue
        kind = it.get("kind")
        if kind in ("post", "insert") and it.get("axis") is not None and it.get("d"):
            at, ax = np.asarray(it["at"], float), np.asarray(it["axis"], float); L = float(it.get("depth") or 5.0) + 2.0
            rb = float(it["d"]) / 2 + (WALL_MIN if V6 else 2.0)
            boss = orig ^ G.cyl(at - ax * L, at + ax * L, rb, seg=24)
            if V6 and not boss.is_empty():
                cap = blind_floor(S, D, orig, at, ax / np.linalg.norm(ax), L, rb)
                if cap is not None:
                    boss = boss + cap
                    n_cap += 1
            if not boss.is_empty() and boss.volume() > 1.0:
                S.drawn.append(boss)
            S.bores.append(G.cyl(at - ax * L, at + ax * L, float(it["d"]) / 2, seg=20) - orig)
            k += 1
        elif kind in ("pocket", "channel") and it.get("lo") is not None:
            S.keep.append(box(np.asarray(it["lo"], float), np.asarray(it["hi"], float)))
            k += 1
    if k:
        S.notes.append(f"{k} interfaces from design.py (posts, inserts drawn and open; pockets, channels kept out)"
                       + (f"; bosses at d/2 + WALL_MIN, {n_cap} blind floor(s) brought to WALL_MIN" if V6 else ""))
    return k


def rear_setup(DS, D, p, cases, keepout):
    """step 17 (design.py rear_foot): the rear foot B3 and its two struts to CQ / CQr, one print. B3's node as every node (its
    collars, bumper seat held, its rods' end forces); each strut's lap tongue drawn (the part of the piece from 1 short of the lap
    to its end, with the two M3 clearance holes cut and each head's room and driver path kept out), loaded with the force the core
    puts on it (minus the strut member's end force on the tie node; its end moment left out, DEFAULT as the core's); the room is
    the node's star room and each strut's path from the node to its lap, grown ROOM_GROW"""
    from duet.lib import geom as G
    R_ = p["REAR_PRINTED"]; n = R_["node"]
    orig = to_man(D.solids["rear foot B3"])
    S = node_setup(DS, D, p, n, cases, keepout)
    S.key, S.name = "B3", "rear foot B3"
    b = np.asarray(D.nodes[n]["p"], float)
    from duet.lib.design import SECTIONS
    sec = SECTIONS[R_["bar"]]; half = float(np.hypot(sec["w"], sec["h"])) / 2
    laps = {}
    for j in D.extra["rear_foot"]["joints"] if isinstance(D.extra["rear_foot"], dict) else D.extra["rear_foot"]:
        t = j["tie"]; q = np.asarray(D.nodes[t]["p"], float); L = float(np.linalg.norm(q - b)); u = (q - b) / L
        n_in = np.asarray(j["n_in"], float); ez = np.cross(u, n_in); ez /= np.linalg.norm(ez)
        d0, d1 = j["lap"]
        Rm = np.column_stack([u, n_in, ez])
        slab = G.box([d0 - 1.0, -30.0, -30.0], [d1 + 0.5, 30.0, 30.0]).transform(G._affine(Rm, b))
        tongue = orig ^ slab
        S.drawn.append(tongue)
        laps[t] = S.region(f"lap {t}", tongue)
        S.env = U([S.env, G.cyl(b, b + u * (d1 + 0.5), half + ROOM_GROW, seg=24)])
    for itf in D.extra.get("interfaces") or ():
        if itf.get("part") == "rear foot B3" and itf.get("kind") == "hole":
            at, ax = np.asarray(itf["at"], float), np.asarray(itf["axis"], float)
            S.bores.append(G.cyl(at - ax * 1.0, at + ax * 20.0, itf["d"] / 2, seg=20))
    byname = {cs["name"][:90]: cs for cs in cases}
    for c_ in S.cases:
        cs = byname.get(c_["name"])
        if cs is None:
            continue
        for t, rg in laps.items():
            fm = (cs["nodes"].get(t) or {}).get(n)
            if fm is not None:
                c_["pieces"].append((rg, -np.asarray(fm[0], float)))
    S.notes.append(f"rear foot: node {n} with its bumper seat, struts to {', '.join(laps)} lapped (tongues drawn, the core's force on each)")
    return S


def node_setup(DS, D, p, n, cases, keepout):
    from duet.lib import geom as G
    from duet.scout import domes_geo as DG2
    v = D.nodes[n]; c = v["p"]
    names = [r["name"] for r in D.parts]
    row = f"node {n}" if f"node {n}" in names else next(r["name"] for r in D.parts if n in (r.get("nodes") or ()) and r.get("printed"))
    S = Setup(n, row, print_down=np.asarray(D.parts[names.index(row)]["print_down"]))
    socks = {}
    for k, u, sec in D.dirs_at(n, printed=False):
        m = D.members[k]; other = m["b"] if m["a"] == n else m["a"]
        small = sec["d_out"] < 3.3
        socks[other] = S.collar(f"sock {other}", c, u, D.stops[(k, n)], sec["depth"], sec["bore"], sec["wall"],
                                SMALL_BORE if small else sec["bore"])
    hub_pieces = []
    face_ = bool(getattr(DS, "FACE", False)) and n in (D.extra.get("faces") or {})
    bn = bumper_node(DS, D, p, n, socks) if PASS_BUMPER and not face_ else None
    if face_:                                                   # step 25: the raised face and its full dome (pass 8)
        face_interface(S, G, DS, D, n)
    elif bn:
        BU_, nd_, sp_, fd = bn
        rt = (D.extra.get("seat_ring_t") or {}).get(n)
        own = to_man(D.solids[S.name]) if S.name == f"node {n}" else to_man(D.node_solids[n])   # (the rear foot: its node only)
        rt_ = float(rt[0]) if rt and not isinstance(rt[0], str) else 2.2
        bumper_interface(S, G, BU_, nd_, sp_, from_design=fd, node_solid=own if fd and not V4 else None,
                         ring_t=max(rt_, RING_MIN) if V4 else rt_)
    elif DS.capped(n):
        g = D.extra["domes"][n]; u = DS.cap_dir(n, c); th = g["th"]; rs = p["R_S"]
        cd = c - u * g.get("sink", 0.0); Rm = G._rot_z_to(u)
        root, t_ = "cone", 2.2
        if n in (D.extra.get("seat_sphere_root") or []):
            root = "sphere"
        if n in (D.extra.get("seat_ring_t") or {}):
            root, t_ = D.extra["seat_ring_t"][n]
        T4 = np.eye(4); T4[:3, :3] = Rm; T4[:3, 3] = cd
        seat = DG2.seat(th, rs, t=t_, root=root).transform(T4[:3, :])
        S.drawn.append(seat)
        dome = to_man(D.solids[f"dome {n}"])
        S.region("seat", seat_face(G, seat, dome))                  # the seat's cells the dome bears on
        S.keep.append(dome)
        S.keep.append(U([dome, dome.translate((u * 40.0).tolist())]).hull() - G.sphere(c, 4.0))   # slide-on path (out along u)
        S.support = "seat"
        S.notes.append(f"dome seat ({root}, ring {t_}) held: the dome's crush reaction")
    else:
        hub = G.sphere(c, 4.0)
        S.drawn.append(hub)
        S.region("hub", hub)
        S.support = "hub"
        S.notes.append("no dome: the node's hub held (its contact reaction)")
    S.socks = socks
    S.env = star_room(G, c, socks, S.drawn)
    S.keep.append(keepout)
    for s in socks.values():
        S.keep.append(s["mouth"] - U([G.cyl(q["c"] + q["u"] * max(q["stop"] - 2.0, 0), q["c"] + q["u"] * (q["stop"] + q["depth"]), q["ro"] + 0.3)
                                      for q in socks.values() if q is not s]))
    per = []
    for cs in cases:
        nd = cs["nodes"].get(n, {})
        pieces = []; score = 0.0
        for other, (Fv, Mv, mname) in nd.items():
            if other in socks:
                pieces += S.socket_load(socks[other], Fv, Mv)
                score = max(score, np.linalg.norm(Fv) + np.linalg.norm(Mv) / max(socks[other]["depth"], 1.0))
        per.append((cs, pieces, score))
    for cs, pieces, score in pick_cases(per):
        S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner", "landing", "slap") else "misuse",
                            support="default", pieces=pieces, accel=(cs["d"] * cs["g"]).tolist(), score=round(score, 1)))
    return S


def pod_setup(DS, D, p, k, cases, keepout):
    from duet.lib import geom as G
    n = f"P{k}"; c = D.nodes[n]["p"]
    S = Setup(f"pod{k + 1}", f"motor pod {k + 1}", print_down=[0, 0, 1.0])     # the motor face on the bed
    pad_top = p["PROP_Z"] - p["MOTOR_H"]
    padT = p["PAD_T"]
    pad = G.cyl([c[0], c[1], pad_top - padT], [c[0], c[1], pad_top], p["PAD_R"])
    S.drawn.append(pad)
    S.region("pad", G.cyl([c[0], c[1], pad_top - min(1.5, padT)], [c[0], c[1], pad_top], p["PAD_R"]))
    S.bores.append(G.cyl([c[0], c[1], pad_top - 3.0], [c[0], c[1], pad_top + 1], 3.6))         # shaft relief
    for a in range(4):
        ang = np.pi / 4 + a * np.pi / 2
        q = [c[0] + 8.5 * np.cos(ang), c[1] + 8.5 * np.sin(ang)]
        S.bores.append(G.cyl([q[0], q[1], pad_top - padT - 1], [q[0], q[1], pad_top + 1], 1.1))   # M2
        S.keep.append(G.cyl([q[0], q[1], pad_top - padT - 40], [q[0], q[1], pad_top - padT + 0.01], 2.6))   # head + key, straight down
    socks = {}
    for kk, u, sec in D.dirs_at(n, printed=False):
        m = D.members[kk]; other = m["b"] if m["a"] == n else m["a"]
        socks[other] = S.collar(f"sock {other}", c, u, D.stops[(kk, n)], sec["depth"], sec["bore"], sec["wall"],
                                SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"])
    S.socks = socks
    S.env = star_room(G, c, socks, S.drawn)
    S.keep.append(keepout)
    for s in socks.values():
        S.keep.append(s["mouth"] - U([G.cyl(q["c"] + q["u"] * max(q["stop"] - 2.0, 0), q["c"] + q["u"] * (q["stop"] + q["depth"]), q["ro"] + 0.3)
                                      for q in socks.values() if q is not s] + [pad]))
    S.support = "pad"
    per = []
    for cs in cases:
        nd = cs["nodes"].get(n, {}); pieces = []; score = 0.0
        for other, (Fv, Mv, _) in nd.items():
            if other in socks:
                pieces += S.socket_load(socks[other], Fv, Mv); score += np.linalg.norm(Fv)
        per.append((cs, pieces, score))
    for cs, pieces, score in pick_cases(per, CASES_PER_PART - 2):
        S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner", "landing", "slap") else "misuse",
                            support="default", pieces=pieces, accel=(cs["d"] * cs["g"]).tolist(), score=round(score, 1)))
    # flight: held at its three sockets, max thrust and the yaw torque on the pad
    S.support_extra = {"sockets": [s["nm"] for s in socks.values()]}
    pr = p["PAD_R"] * 0.6
    sgn = 1.0 if k in (0, 2) else -1.0
    halfL = G.cyl([c[0] - 1, c[1] + pr - 3, pad_top - 1.5], [c[0] + 1, c[1] + pr + 3, pad_top], 3.0)
    S.region("pad +y", G.cyl([c[0], c[1] + pr, pad_top - 1.5], [c[0], c[1] + pr, pad_top], 3.0))
    S.region("pad -y", G.cyl([c[0], c[1] - pr, pad_top - 1.5], [c[0], c[1] - pr, pad_top], 3.0))
    Ft = YAW_NM * 1000.0 / (2 * pr)
    S.cases.append(dict(name=f"max thrust {MAX_THRUST_N} N + yaw {YAW_NM} Nm", cls="flight", support="sockets",
                        pieces=[("pad", [0, 0, MAX_THRUST_N]), ("pad +y", [sgn * Ft, 0, 0]), ("pad -y", [-sgn * Ft, 0, 0])], accel=None, score=0))
    S.cases.append(dict(name="motor vibration 30 g + hover thrust", cls="vibration", support="sockets",
                        pieces=[("pad", [0, 0, 1.7]), ("pad +y", [0, 0, 18.0 * 9.81e-3 * 30 / 2]), ("pad -y", [0, 0, 18.0 * 9.81e-3 * 30 / 2])],
                        accel=[0, 0, 30.0], score=0))
    return S


LED_KEYS = {"LEDL1": ("LED clip left 1", "T0", 0), "LEDL2": ("LED clip left 2", "T0", 1)}   # (the right clips are their mirrors)
LED_SNAG_N = 10.0        # DEFAULT pass 4: a hand or a lead snag pulls the LED 10 N (misuse), beside the 35 g crash on its 5 g


def led_setup(DS, D, p, key, keepout):
    """pass 4: an LED clip (design.py led_clip) as interfaces: the C-clip on the cage rod (bore rod + 0.1, its snap opening and the
    rod's way in kept out) and the ring round the LED (bore O11.3, 12 long), each wall WALL_MIN; the engine grows the stem between
    them in the hull of the two, grown ROOM_GROW. Held on the clip's bore; the LED's 5 g at 35 g in six directions on the ring's
    bore, and a 10 N pull on the LED along its axis (misuse)"""
    from duet.lib import geom as G
    from duet.scout import mounts as MT
    from duet.lib.design import SECTIONS
    name, k_top, j = LED_KEYS[key]
    LD = p["LED"]; s = LD["s"][j]
    rod_d = SECTIONS[p["CAGE_SECTION"]]["d_out"]
    a, b = np.asarray(D.nodes[k_top]["p"], float), np.asarray(D.nodes["B7"]["p"], float)
    r_ = (b - a) / np.linalg.norm(b - a)
    q = a + (b - a) * s
    e = np.cross([1.0, 0.0, 0.0], r_); e /= np.linalg.norm(e)
    if np.dot(e, [0.0, np.sign(a[1]), 0.0]) < 0:
        e = -e
    R_led = LD["d"] / 2
    rc = rod_d / 2 + 0.05
    off = rc + 2.0 + 0.6 + 2.0 + R_led + 0.15
    c = q + e * off
    ex = np.array([1.0, 0.0, 0.0])
    lens = c + ex * 1.0
    w_ = np.cross(r_, e); w_ /= np.linalg.norm(w_)
    row = next(r for r in D.parts if r["name"] == name)
    S = Setup(key, name, print_down=row.get("print_down") or [-1.0, 0.0, 0.0])
    wl = WALL_MIN
    clip = G.cyl(q - r_ * 4.0, q + r_ * 4.0, rc + wl, seg=40)
    ring = G.cyl(lens - ex * 13.0, lens - ex * 1.0, R_led + 0.15 + wl, seg=48)
    S.drawn += [clip, ring]
    rod = G.cyl(q - r_ * 60.0, q + r_ * 60.0, rc, seg=32)
    slot = MT.obox(q, r_, w_, e, [-6.0, -(rod_d - 0.8) / 2, -30.0], [6.0, (rod_d - 0.8) / 2, 0.0])     # the snap opening, out along -e
    way_in = MT.obox(q, r_, w_, e, [-6.0, -(rod_d + 0.4) / 2, -30.0], [6.0, (rod_d + 0.4) / 2, -rc - wl - 0.3])   # the rod comes in there
    led_bore = G.cyl(lens - ex * 14.0, lens + ex * 1.0, R_led + 0.15, seg=48)
    led_body = G.cyl(lens - ex * LD["L"], lens + ex * 40.0, R_led + 0.15, seg=48)        # the LED, its light and its lead's way out
    S.bores += [rod, slot, led_bore]
    S.keep += [led_body - ring, way_in, keepout]
    S.region("rod", G.cyl(q - r_ * 4.0, q + r_ * 4.0, rc + 1.0, seg=40))
    S.region("led", G.cyl(lens - ex * 13.0, lens - ex * 1.0, R_led + 0.15 + 1.0, seg=48))
    S.support = "rod"
    S.env = U([clip, ring]).hull().minkowski_sum(mf.Manifold.sphere(ROOM_GROW, 8)) if False else \
        G.hull([G.cyl(q - r_ * 4.0, q + r_ * 4.0, rc + wl + ROOM_GROW, seg=24), G.cyl(lens - ex * 13.0, lens - ex * 1.0, R_led + 0.15 + wl + ROOM_GROW, seg=24)])
    m = LD["g"] * 9.81e-3
    for d, nm in (([1, 0, 0], "+x"), ([-1, 0, 0], "-x"), ([0, 1, 0], "+y"), ([0, -1, 0], "-y"), ([0, 0, 1], "+z"), ([0, 0, -1], "-z")):
        d = np.asarray(d, float)
        S.cases.append(dict(name=f"crash 35 g {nm}: the LED on its clip", cls="crash", support="default", pieces=[("led", m * 35.0 * d)],
                            accel=(35.0 * d).tolist(), score=0))
    S.cases.append(dict(name=f"lead snag {LED_SNAG_N:g} N along -x", cls="misuse", support="default", pieces=[("led", [-LED_SNAG_N, 0, 0])],
                        accel=None, score=0))
    S.notes.append(f"LED clip on {k_top}-B7 at s {s}: the C-clip (bore {2 * rc:.2f}, wall {wl}) held on the rod, the ring (bore "
                   f"{2 * (R_led + 0.15):.1f}, wall {wl}) loaded by the LED (35 g, six directions) and a {LED_SNAG_N:g} N pull; the snap opening "
                   f"and the rod's way in kept out")
    return S


def symmetrise(S):
    """pass 4, a centre-line part: its print direction snapped into the drone's mirror plane (y = 0), so R (a turn about y) keeps the
    plane a grid plane and the engine's auto symmetry holds the design mirrored there; the room, the drawn interfaces and every cut
    are made exactly mirrored (each united with its y-mirror: the drawn's odd details, a teardrop or a vent drawn for one side,
    exist on both)"""
    d = np.asarray(S.print_down, float).copy(); d[1] = 0.0
    S.print_down = d / np.linalg.norm(d)
    S.R = rot_to(S.print_down, [0, 0, -1.0])
    mir = lambda m: m.mirror([0.0, 1.0, 0.0])                          # noqa: E731
    sym = lambda ms: [U([U(ms), mir(U(ms))])] if ms else []            # noqa: E731
    S.env = U([S.env, mir(S.env)])
    S.drawn, S.bores, S.keep = sym(S.drawn), sym(S.bores), sym(S.keep)
    S.notes.append(f"centre line: print direction {np.round(S.print_down, 4).tolist()} (snapped into y = 0), room, drawn and cuts "
                   f"mirrored about y = 0")
    S.sym = True
    return S


def symmetrise_core(S):
    """pass 7 (4 Dec, Spark: the core from topology, mirror within 0.5 mm): the core's print direction is already -z, so its frame
    keeps y = 0 a grid plane; the room, the drawn and every cut are united with their y-mirrors as symmetrise does, except that a
    mirrored interface landing in a real cut (a held part's body, a bore) is dropped, and so is its real twin, so no bought part is
    entered and the drawn stays exactly mirrored (step 23 v3: 207 mm3 of the receiver's patch and a 51 mm3 strip by the Radxa)"""
    mir = lambda m: m.mirror([0.0, 1.0, 0.0])                          # noqa: E731
    D = U(S.drawn)
    C = U(S.bores + [U(S.keep) - D])                                    # the real cuts, as write() will take them
    clash = (mir(D) - D) ^ C
    Ds = U([D, mir(D)]) - U([clash, mir(clash)])
    lost = float(D.volume() - (D ^ Ds).volume())
    S.env = U([S.env, mir(S.env)])
    S.drawn = [Ds]
    S.bores = [U([U(S.bores), mir(U(S.bores))])] if S.bores else []
    S.keep = [U([U(S.keep), mir(U(S.keep))])] if S.keep else []
    S.notes.append(f"mirrored about y = 0 (pass 7): drawn {D.volume():.0f} -> {Ds.volume():.0f} mm3, room and cuts united with their "
                   f"mirrors; {clash.volume():.0f} mm3 of mirrored interface in a real cut dropped, with {lost:.0f} mm3 of its real twin")
    S.sym = True
    return S


def clean_shells(m, min_mm3=1.0):
    """m less its closed surface shells under min_mm3 either way: a pocket is filled, a speck dropped. Pass 8's core (4 Dec): the 0.2
    marching-cubes additions met the drawn's faces in about 1,400 sliver pockets (3 mm3 in all, M), each a shell of its own, and the
    next round's decompose (an array the size of the part for every shell) ran past 12 GB. Shells by the mesh's own vertex graph, as
    the decompose sees them. Returns (m, filled_mm3, dropped_mm3, shells removed)"""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    me = m.to_mesh()
    if len(np.asarray(me.merge_from_vert)):
        return m, 0.0, 0.0, 0                                       # vertices split by properties: the graph would split shells
    VP = np.asarray(me.vert_properties); T = np.asarray(me.tri_verts, np.int64); P = VP[:, :3].astype(float)
    n = len(P); e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]]])
    k, lab = connected_components(coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(n, n)), directed=False)
    tl = lab[T[:, 0]]
    vol = np.bincount(tl, np.einsum("ij,ij->i", P[T[:, 0]], np.cross(P[T[:, 1]], P[T[:, 2]])) / 6.0, k)
    has = np.bincount(tl, minlength=k) > 0
    small = has & (np.abs(vol) < min_mm3)
    if not small.any():
        return m, 0.0, 0.0, 0
    keep = ~small[tl]; Tk = T[keep]
    used, inv = np.unique(Tk, return_inverse=True)
    out = mf.Manifold(mf.Mesh(vert_properties=np.ascontiguousarray(VP[used], np.float32),
                              tri_verts=np.ascontiguousarray(inv.reshape(-1, 3), np.uint32)))
    return out, float(-vol[small & (vol < 0)].sum()), float(vol[small & (vol > 0)].sum()), int(small.sum())


ACCESS_REACH = 25.0      # mm: how far a core pocket's way in runs out of it (only the drawn part's own void in that path is kept out)


def access_keep(S, D, orig):
    """pass 8 core strike 3 (4 Dec): each core pocket's way in kept out, not only the pocket (design.py's interfaces give the pocket
    boxes alone). The core g200 build roofed the XR2's open-top sleeve and sealed it (the build fills a sealed cut: 2,202 mm3, a
    15.5 mm lump on a 3.0 neck, the gate's FAIL), sealed the switch's pocket (181 mm3, the second neck), and put 30 to 470 mm3
    in the UBEC tray's open top, its leads' front end and tie loops, the 12 V step-down's open top and window, and the XR2's
    antenna window (M, sc_access). Each path is the part's own void (orig) in a box along the way the part goes in, as design.py
    draws it (core_mounts), united with its y-mirror on the mirrored core, less the drawn interfaces."""
    ex, R = D.extra, ACCESS_REACH
    paths = {}
    if ex.get("xr2_box"):                      # upright in a sleeve, open on top; the tower antenna out a window in its back wall
        lo, hi = np.asarray(ex["xr2_box"][0], float), np.asarray(ex["xr2_box"][1], float)
        xa, ya, za, xb, yb, zb = lo[0] - 0.15, lo[1] - 0.15, lo[2], hi[0] + 0.15, hi[1] + 0.15, hi[2] + 0.3
        paths["XR2 from above"] = ([xa, ya, zb], [xb, yb, zb + R])
        paths["XR2 antenna window"] = ([xa - 8.0, ya + 2.0, za + 3.0], [xa + 0.5, yb - 2.0, zb + 3.0])
    if ex.get("switch_box"):                   # pushed up from below; its lever out the back through a slot
        lo, hi = np.asarray(ex["switch_box"][0], float), np.asarray(ex["switch_box"][1], float)
        paths["switch from below"] = ([lo[0], lo[1] - 0.1, lo[2] - R], [hi[0] + 0.1, hi[1] + 0.1, lo[2]])
        paths["switch lever slot"] = ([lo[0] - 15.0, -1.5, lo[2] - 3.0], [lo[0] + 0.5, 1.5, lo[2] + 3.5])
    if ex.get("ubec_box"):                     # flat in an open tray: from above, its leads out its front end, two ties under the floor
        lo, hi = np.asarray(ex["ubec_box"][0], float), np.asarray(ex["ubec_box"][1], float)
        hw = hi[1] + 0.15
        paths["UBEC from above"] = ([lo[0], -hw, hi[2]], [hi[0] + 3.0, hw, hi[2] + R])
        paths["UBEC leads out its front"] = ([hi[0], -hw, lo[2]], [hi[0] + 6.0, hw, hi[2] + 6.0])
        for xt in (lo[0] + 4.0, lo[0] + 9.5):
            paths[f"UBEC tie at x {xt:.1f}"] = ([xt - 1.6, -(hw - 1.0), lo[2] - 7.0], [xt + 1.6, hw - 1.0, lo[2] - 2.9])
    if ex.get("buck_box"):                     # an open-top pocket on the front plate, a window in its front wall
        lo, hi = np.asarray(ex["buck_box"][0], float), np.asarray(ex["buck_box"][1], float)
        bx0, bx1 = lo[0] - 0.15, hi[0] + 0.15
        paths["12 V step-down from above"] = ([bx0, lo[1] - 0.15, hi[2]], [bx1, hi[1] + 0.15, hi[2] + R])
        paths["12 V step-down window"] = ([bx1 - 0.5, -3.0, lo[2] + 2.0], [bx1 + 9.0, 3.0, hi[2]])
    xw = ex.get("xt60w")
    if xw:                                     # the pack's plug mates from below
        lo, hi = np.asarray(xw["box"][0], float), np.asarray(xw["box"][1], float)
        paths["XT60 mating from below"] = ([lo[0] - 0.2, lo[1] - 0.2, xw["face_z"] - 40.0], [hi[0] + 0.2, hi[1] + 0.2, xw["face_z"]])
    fb = ex.get("flow_box")
    if fb:                                     # the flow sensor's drawer, slid in from the front
        paths["flow drawer from the front"] = ([fb[1][0], fb[0][1], fb[0][2]], [fb[1][0] + 10.0, fb[1][1], fb[1][2]])
    if not paths:
        return 0.0
    A = U([box(lo, hi) for lo, hi in paths.values()]) - orig
    if getattr(S, "sym", False):
        mo = orig.mirror([0.0, 1.0, 0.0])
        Ab = U([A - mo, A.mirror([0.0, 1.0, 0.0]) - orig])        # void on both sides: the drawn may not fill it
        A = U([A, A.mirror([0.0, 1.0, 0.0])])
    else:
        Ab = A
    # a held part's patch is the part's material near it grown 2.2 all round (topo_prep_big), so it grows over the pocket's mouth:
    # the XR2's sleeve was roofed by its own patch but a 1.9 mm slit (the drawn's 1.12 mm wall at its top, M). Where the drawn part is
    # void on both sides, the way in is cut from the drawn too
    D = U(S.drawn)
    cut = D ^ Ab
    S.drawn = [D - Ab]
    A = A - S.drawn[0]
    S.keep = [U([U(S.keep), A])]
    S.notes.append(f"access (pass 8 core strike 3): {len(paths)} pockets' ways in kept out ({', '.join(paths)}), {A.volume():.0f} mm3 of "
                   f"the part's own void, mirrored, less the drawn; {cut.volume():.0f} mm3 of held patches grown over them cut from the drawn")
    return float(A.volume())


def exact_mirror(S):
    """pass 8 core strike 3 (4 Dec): the setup exactly mirrored after the wall repair and the shell clean (drawn and cuts were off
    their mirrors by up to 0.49 / 0.21 mm, M, and the g200 build, from an exactly mirrored layout, came out 2.04 mm off its mirror,
    a 54 mm3 piece of the FC stack's drawn body kept on one side only): drawn, bores, room and keep-outs each made of their y >= 0
    half and its mirror (a union with the whole mirror meets the near-coincident faces: the first try ran past 6 GB and the box's OOM
    killer took it), the keep-outs less the drawn"""
    mir = lambda m: m.mirror([0.0, 1.0, 0.0])                          # noqa: E731
    H = box([-1e4, 0.0, -1e4], [1e4, 1e4, 1e4])

    def half(m):
        h = m ^ H
        return U([h, mir(h)])

    D = U(S.drawn)
    Ds, filled, dropped, nsh = clean_shells(half(D))
    add = float(Ds.volume() - D.volume())
    S.drawn = [Ds]
    if S.bores:
        S.bores = [half(U(S.bores))]
    S.keep = [half(U(S.keep)) - Ds]
    S.env = half(S.env)
    S.notes.append(f"exact mirror (pass 8 core strike 3): drawn, bores, room and keep-outs each its y >= 0 half and that half's mirror, "
                   f"the drawn {add:+.1f} mm3 ({nsh} shells under 1 mm3 cleaned)")
    return add


BRIDGE_REACH = dict(B3=8.0)   # B3 strike 3 (4 Dec): at reach 4 (142 mm3) its raised face still joined over 8.2 mm2, a neck (M)


def bridge_gaps(S, orig, gap_max=2.0, reach=4.0, pitch=0.2, min_mm3=20.0):
    """pass 8 (4 Dec, B3: its raised face and its socket body, two drawn bodies 0.97 mm apart (M), read as one body on the engine's
    2.0 grid, so its connectivity row held nothing and the result joined them over 0.1 mm2, a gate FAIL twice): two drawn bodies
    (less the cuts) closer than gap_max (DEFAULT 2.0, the node grid) are joined by the drawn print part's own material between them
    (orig less the cuts, within gap + reach of both), frozen into the drawn. reach DEFAULT 4.0, two node cells: the part joins them
    round the gap, not across it (B3, M: 0.2 mm3 at reach 1, 3.7 at 2, 141 at 4). Nothing outside the drawn part is added."""
    import itertools
    from scipy.ndimage import distance_transform_edt as edt
    from duet.topo.build import _solid_check_module
    SC = _solid_check_module()
    C = U(S.bores + S.keep)
    ps = [q for q in (U(S.drawn) - C).decompose() if q.volume() >= min_mm3]
    O = orig - C
    adds, rows = [], []
    bbs = [np.asarray(q.bounding_box(), float) for q in ps]
    for i, j in itertools.combinations(range(len(ps)), 2):
        a, b, ba, bb = ps[i], ps[j], bbs[i], bbs[j]
        if np.any(np.maximum(ba[:3], bb[:3]) - np.minimum(ba[3:], bb[3:]) >= gap_max):
            continue                                                    # boxes apart by gap_max: no gap under it
        g = float(a.min_gap(b, gap_max))
        if g >= gap_max:
            continue
        lo = np.maximum(ba[:3], bb[:3]) - g - reach - 1.0; hi = np.minimum(ba[3:], bb[3:]) + g + reach + 1.0
        if np.any(hi <= lo):
            continue
        shape = tuple(int(np.ceil((hi[k] - lo[k]) / pitch)) for k in range(3))
        bx = box(lo, hi)
        A = SC.voxels(to_tm(a ^ bx), pitch, lo, shape); B = SC.voxels(to_tm(b ^ bx), pitch, lo, shape)
        OV = SC.voxels(to_tm(O ^ bx), pitch, lo, shape)
        F = OV & ~A & ~B & (edt(~A) * pitch <= g + reach) & (edt(~B) * pitch <= g + reach)
        if F.sum() * pitch ** 3 < 0.5:
            rows.append(f"{g:.2f} mm gap, no part material between"); continue
        mc = trimesh.voxel.ops.matrix_to_marching_cubes(np.pad(F, 1), pitch=pitch)
        mc.apply_translation(lo - 0.5 * pitch)
        if mc.volume < 0:
            mc.invert()
        f = mf.Manifold(mf.Mesh(vert_properties=np.asarray(mc.vertices, np.float32), tri_verts=np.asarray(mc.faces, np.uint32))) ^ O
        adds.append(f); rows.append(f"{g:.2f} mm gap between {a.volume():.0f} and {b.volume():.0f} mm3 bodies: {f.volume():.0f} mm3 of the part")
    if adds:
        D = U(S.drawn); add = U(adds)
        if getattr(S, "sym", False):                                    # a mirrored part keeps its drawn mirrored
            add = U([add, add.mirror([0.0, 1.0, 0.0])])
        S.drawn = [clean_shells(U([D, add]))[0]]
        S.notes.append("drawn bodies closer than the engine's grid joined by the part's own material (Drawn added): " + "; ".join(rows))
    return S


def repair_walls(S, rounds=4, margin=12.0, pitch=0.2, erode=1.05, orig=None):
    """pass 7 (4 Dec, Spark: every socket, bore and boss keeps WALL_MIN of room or frozen solid round it after its cut; the v3 core
    read 0.7-1.0 mm drawn walls at the gate where the generated material left them bare): the engine's drawn_walls audit (the gate's
    thin rule on the drawn bodies less the cuts) finds each wall under the rule; its residue (the opening's leftover, at 0.2 mm) grown
    by WALL_MIN, inside the room (env less cuts), is frozen into the drawn (a mirrored part takes the mirror of each addition too).
    A wall with no room on either face cannot grow and is named in the notes. With orig (the drawn print part, pass 8): a wall left
    whose residue lies mostly outside orig (and its mirror) is drawn the part never had, and is cut from the drawn."""
    from duet.topo.audit import drawn_walls
    from duet.topo.build import _solid_check_module
    from scipy.ndimage import distance_transform_edt as edt
    SC = _solid_check_module()
    sym = getattr(S, "sym", False)
    mir = lambda m: m.mirror([0.0, 1.0, 0.0])                          # noqa: E731

    def residue(D, C, w):
        """the wall w on the local 0.2 grid: (lo, box, shape, the drawn less the cuts V, its thin list, the wall's residue M)"""
        at = np.asarray(w["at"], float); lo = at - margin; hi = at + margin
        bx = box(lo, hi)
        shape = tuple(int(np.ceil((hi[k] - lo[k]) / pitch)) for k in range(3))
        V = SC.voxels(to_tm((D - C) ^ bx), pitch, lo, shape)
        R, labr, thin, _ = SC.thin_walls(V, pitch, erode, lo)
        M = np.zeros(shape, bool)
        dd = [(float(np.linalg.norm(np.asarray(t["at"]) - at)), t) for t in thin if t["kind"] == "wall"]
        for d_, t in dd:                                         # the same wall on this finer local grid: its residue within 8 mm
            if d_ < 8.0 or d_ == min(x[0] for x in dd):
                M |= labr == t["label"]
        return lo, bx, shape, V, thin, M

    def solid(A, lo):
        mc = trimesh.voxel.ops.matrix_to_marching_cubes(np.pad(A, 1), pitch=pitch)
        mc.apply_translation(lo - 0.5 * pitch)
        if mc.volume < 0:
            mc.invert()
        return mf.Manifold(mf.Mesh(vert_properties=np.asarray(mc.vertices, np.float32), tri_verts=np.asarray(mc.faces, np.uint32)))
    total, left, filled, dropped, nsh = 0.0, [], 0.0, 0.0, 0
    for rnd in range(rounds):
        D = U(S.drawn); C = U(S.bores + S.keep)
        walls = drawn_walls(D, C, erode_mm=erode)               # (1.05: the 2.0 wall check's rule too, acceptance needs it)
        if not walls:
            left = []
            break
        room = S.env - C
        adds, left = [], []
        for w in walls:
            lo, bx, shape, V, thin, M = residue(D, C, w)
            if not M.any():
                left.append(dict(w, why="residue not found again")); continue
            Gm = edt(~M) * pitch <= WALL_MIN
            RV = SC.voxels(to_tm(room ^ bx), pitch, lo, shape)
            A = Gm & RV & ~V
            if A.sum() * pitch ** 3 < 1.0:
                left.append(dict(w, why="no room on either face")); continue
            # kept only where it helps (4 Dec, pass 8's core: 13.8 cm3 frozen over 4 rounds and 11 walls left, the rear 2.0 walls given
            # 190 mm3 a round to no effect, and a 2.6 growth into a tight room made new 2.0 slabs a round later): the box's thin-wall
            # cores with the addition must come to less than without it
            wcore = lambda th: sum(t["core_mm3"] for t in th if t["kind"] == "wall")      # noqa: E731
            gain = wcore(thin) - wcore(SC.thin_walls(V | A, pitch, erode, lo)[2])
            if gain < 1.0:
                left.append(dict(w, why=f"room too tight for WALL_MIN (the addition takes {gain:.1f} mm3 of thin core off)")); continue
            am = solid(A, lo)
            if am.is_empty():
                left.append(dict(w, why="addition not a closed solid")); continue
            adds.append(am ^ room)
        if not adds:
            break
        add = U(adds).simplify(0.02)                             # the 0.2 staircase's flat runs merged (0.02 mm, C): 1/3 fewer triangles
        if sym:
            add = U([add, mir(add)])
        total += float((add - D).volume())
        S.drawn, f_, d_, n_ = clean_shells(U([D, add]))
        S.drawn = [S.drawn]; filled += f_; dropped += d_; nsh += n_
    cut_mm3, ncut = 0.0, 0
    if orig is not None:
        # 4 Dec, pass 8's core: 5 of the 9 walls left (1.0 to 1.5, M) lay wholly outside the drawn print part (0.0 to 0.07 of their
        # residue in it): a held part's patch below the core's floor and mirrored drawn by the Radxa, thin between cuts. The part
        # never had that drawn, so the residue outside the part (and its mirror), a voxel round, is cut from the drawn
        from scipy.ndimage import binary_dilation
        Os = U([orig, mir(orig)]) if sym else orig
        for _ in range(2):
            D = U(S.drawn); C = U(S.bores + S.keep)
            cuts_ = []
            for w in drawn_walls(D, C, erode_mm=erode):
                lo, bx, shape, V, thin, M = residue(D, C, w)
                if not M.any():
                    continue
                OV = SC.voxels(to_tm(Os ^ bx), pitch, lo, shape)
                if (M & OV).sum() > 0.5 * M.sum():
                    continue
                X = binary_dilation(M & ~OV, iterations=1) & V & ~OV
                if X.sum() * pitch ** 3 >= 0.5:
                    cuts_.append(solid(X, lo)); ncut += 1
            if not cuts_:
                break
            X = U(cuts_)
            if sym:
                X = U([X, mir(X)])
            X = X - Os
            cut_mm3 += float((D ^ X).volume())
            S.drawn = [clean_shells(D - X)[0]]
    D = U(S.drawn); C = U(S.bores + S.keep)
    left = [dict(w, why="still thin") for w in drawn_walls(D, C, erode_mm=erode)]
    S.notes.append(f"thin drawn walls (pass 7): {total:.0f} mm3 frozen to bring them to WALL_MIN {WALL_MIN} into the room; "
                   + (f"{len(left)} left: " + "; ".join(f"{w.get('thick_mm')} mm at {w.get('at')} ({w.get('why', 'still thin')})" for w in left)
                      if left else "none left by the gate's thin rule")
                   + (f"; {nsh} shells under 1 mm3 cleaned from the drawn ({filled:.1f} mm3 of pockets filled, {dropped:.1f} mm3 of specks dropped)"
                      if nsh else "")
                   + (f"; {ncut} thin walls outside the drawn print part cut from the drawn ({cut_mm3:.0f} mm3)" if ncut else ""))
    return S


def wall_ref(od):
    """pass 4: the drawn part brought to the wall rule (its print file united with the WALL_MIN collars and rings, less every cut),
    ref.stl in the print frame: the drawn part's own walls (2.4 rod collars, 2.0-2.2 rings and rails) split at the 2.0 wall check (M,
    3 Dec: node B0's print file reads 3 eroded bodies along its rod linings), so the fair mass to hold a topology result to is this
    one's (MASS_TOL x it), and the equal-mass generated volume is this less the interfaces"""
    def ld(f):
        t = trimesh.load(os.path.join(od, f), force="mesh")
        return mf.Manifold(mf.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))
    ref = (ld("orig.stl") + ld("drawn.stl")) - ld("cuts.stl")
    to_tm(ref).export(os.path.join(od, "ref.stl"))
    return dict(ref_mm3=round(float(ref.volume()), 1))


def residual(cs, n, model_names_sock):
    nd = cs["nodes"].get(n, {})
    tot = sum((Fv for Fv, _, _ in nd.values()), np.zeros(3)) + cs["inertia"].get(n, np.zeros(3))
    return -tot


# --------------------------------------------------------------------------------------------------------- write
def room_contact(drawn, cuts, env, R):
    """pass 6: per drawn body (less its cuts), the room (env less drawn and cuts) within 1.5 mm of it, in the print frame"""
    room = (env + drawn) - drawn - cuts
    rows = []
    for b in (drawn - cuts).decompose():
        v = float(b.volume())
        if v < 1.0:
            continue
        bb = np.asarray(b.bounding_box(), float)
        near = room ^ box(bb[:3] - 1.5, bb[3:] + 1.5)
        rv = float((near ^ b.hull().minkowski_sum(_ball_pt(1.5))).volume()) if not near.is_empty() else 0.0   # (its hull: convex, fast)
        c = R @ (0.5 * (bb[:3] + bb[3:]))
        rows.append(dict(at=np.round(c, 1).tolist(), mm3=round(v, 1), room_mm3=round(rv, 1)))
    return sorted(rows, key=lambda r: r["room_mm3"])


def _ball_pt(r):
    return mf.Manifold.sphere(r, 12)


def write(S, outdir, mirror_note=""):
    os.makedirs(outdir, exist_ok=True)
    R = S.R
    drawn = U(S.drawn)
    cuts = U(S.bores + S.keep)
    env = S.env
    ex = lambda m: to_tm(xf(m, R))
    ex(drawn).export(os.path.join(outdir, "drawn.stl"))
    ex(cuts).export(os.path.join(outdir, "cuts.stl"))
    ex(env).export(os.path.join(outdir, "env.stl"))
    os.makedirs(os.path.join(outdir, "regions"), exist_ok=True)
    rmap = {}
    for i, (nm, m) in enumerate(S.regions.items()):
        fn = f"regions/r{i:02d}.stl"
        ex(m).export(os.path.join(outdir, fn)); rmap[nm] = fn
    cases = []
    for c in S.cases:
        cases.append(dict(name=c["name"], cls=c["cls"], support=c["support"], score=c.get("score"),
                          pieces=[[nm, (R @ np.asarray(F, float)).round(4).tolist()] for nm, F in c["pieces"] if nm in rmap and np.linalg.norm(F) > 1e-4],
                          accel=None if c.get("accel") is None else (R @ np.asarray(c["accel"], float)).round(4).tolist()))
    js = dict(key=S.key, name=S.name, material=S.material, R_drone_to_print=R.round(9).tolist(), print_down_drone=S.print_down.round(4).tolist(),
              build="+z", support=S.support, supports_extra=getattr(S, "support_extra", {}), regions=rmap, cases=cases, notes=S.notes, bumper=getattr(S, "bumper", None),
              drawn_mm3=round(float(drawn.volume()), 1), env_mm3=round(float(env.volume()), 1))
    if V4:                     # exact volumes: the interfaces as the part keeps them (drawn less every cut) and the engine's room
        js.update(v4=True, drawn_net_mm3=round(float((drawn - cuts).volume()), 1),
                  room_mm3=round(float(((env + drawn) - drawn - cuts).volume()), 1),
                  centre=S.key in CENTRE or getattr(S, "sym", False), pair=S.key in PAIRS, wall_min=WALL_MIN, ring_min=RING_MIN)
    if V5:                     # topo_run.py: the engine cleans and writes the print pose (bed; bed_mirror for one of a pair)
        js.update(v5=True)
    if V6:                     # each drawn body's room contact: the room within 1.5 mm of it (a body with none is left an island)
        js.update(v6=True, drawn_room=room_contact(drawn, cuts, env, R))
        lone = [b for b in js["drawn_room"] if b["room_mm3"] < 2.0]
        if lone:
            js["notes"] = js["notes"] + [f"WARNING {len(lone)} drawn bodies with no room round them: {[b['at'] for b in lone][:6]}"]
    json.dump(js, open(os.path.join(outdir, "setup.json"), "w"), indent=1)
    return js


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--only", default="")
    ap.add_argument("--bumper", action="store_true", help="node seats from duet/lib/bumper.py (pass 2)")
    ap.add_argument("--pass3", action="store_true", help="pass 3 (structure review, 3 Dec): --bumper, the core's socket end moments "
                    "and the straight-down hit kept as a core case (the domes' R 21 keep-out comes from the design's dome record)")
    ap.add_argument("--v4", action="store_true", help="pass 4 (3 Dec): --pass3, interfaces only (no drawn hub or node), walls WALL_MIN, "
                    "centre-line parts mirrored in a mirror-plane print frame, the four LED clips")
    ap.add_argument("--v6", action="store_true", help="pass 6 (3 Dec, step 23): --v5, socket floors at WALL_MIN, the cradle held at "
                    "the horn with the idler's share as a load, every core interface with room round it, drawn bodies' room contact read")
    ap.add_argument("--landing", nargs="?", const=-1.0, type=float, default=None,
                    help="pass 8 (landing v2): the landing cases at this drop (cm); bare: 0.5 under the drawn build's landing worst "
                         "(duet/results/landing_scout.json, F)")
    ap.add_argument("--v7", action="store_true", help="pass 7 (4 Dec, the core from topology): --v6, the core mirrored about y = 0 "
                    "(a mirrored interface that lands in a real cut is dropped on both sides) and its thin drawn walls grown into the room")
    ap.add_argument("--seat-exact", action="store_true", help="pass 8 seats (4 Dec, the coordinator: the TPU bumpers and their "
                    "seats stay as the crush study drew them): the washer ring kept out of the dome's room cut, the land held flat")
    ap.add_argument("--v5", action="store_true", help="pass 5 (3 Dec): --v4, the head and cradle as mounts.head draws them, the core's "
                    "drawn and room held inside its own x extent (the 180 bed), the engine's print-pose export")
    ap.add_argument("--slap", nargs="?", const=-1.0, type=float, default=None,
                    help="landing model v2 (4 Dec): the tail-first slap at this drop (cm) joins every part's cases (kept beside "
                         "the pick); bare: 0.5 under the drawn build's v2 worst (landing_model_field_scout_confirm.json, F)")
    a = ap.parse_args()
    global PASS_BUMPER, V4, V5, V6, V7, SEAT_EXACT
    V7 = a.v7
    SEAT_EXACT = a.seat_exact
    a.v6 = a.v6 or a.v7
    V6 = a.v6
    a.v5 = a.v5 or a.v6
    V5 = a.v5
    a.v4 = a.v4 or a.v5
    V4 = a.v4
    PASS_BUMPER = a.bumper or a.pass3 or a.v4
    # pass 5 fix (3 Dec): run as a script this module is __main__, and topo_prep_big's `import duet.scout.topo_prep as TP` loaded
    # a second copy with V4 = V5 = False, so passes 4 and 5 set the core, head and cradle up without their v4 / v5 changes (the
    # core's 2.0 patches and full node solids, the old head). One module from here on, its flags on any copy already loaded.
    me = sys.modules[__name__]
    other = sys.modules.setdefault("duet.scout.topo_prep", me)
    if other is not me:
        other.V4, other.V5, other.V6, other.V7, other.PASS_BUMPER = V4, V5, V6, V7, PASS_BUMPER
        other.SEAT_EXACT = SEAT_EXACT
    if a.v4:
        a.pass3 = True
    if a.pass3:
        from duet.scout import topo_prep_big as TB
        TB.SOCKET_MOMENTS = TB.FORCE_DOWN = True
    only = [s for s in a.only.split(",") if s]
    DS, D, props, p = build_system()
    from duet.lib import geom as G
    model, cases, t3 = frame_loads(os.path.join(HERE, "scout_duet.frame.json"))
    land_note = None
    if a.landing is not None:
        global LAND_H_CM
        if a.landing < 0:
            lj = json.load(open(os.path.join(ROOT, "duet", "results", "landing_scout.json")))
            LAND_H_CM = round(float(lj["summary"]["worst_cm"]) - 0.5, 1)   # 0.5 under it, so the worst case is in, at its limit
        else:
            LAND_H_CM = float(a.landing)
        other_ = sys.modules.get("duet.scout.topo_prep")
        if other_ is not None and other_ is not me:
            other_.LAND_H_CM = LAND_H_CM
        lc = landing_loads(os.path.join(HERE, "scout_duet.frame.json"), os.path.join(HERE, "scout_duet.assembly.json"), LAND_H_CM)
        cases = cases + lc
        land_note = dict(h_cm=LAND_H_CM, cases=len(lc), share=LAND_SHARE, decel_g=[round(min(x["g"] for x in lc), 1), round(max(x["g"] for x in lc), 1)],
                         source="duet/tests/landing.py cases, impact.run_case at sqrt(2 g h) (F)")
    if a.slap is not None:
        global SLAP_H_CM
        SLAP_H_CM = slap_h_default() if a.slap < 0 else float(a.slap)
        sl = slap_loads(os.path.join(HERE, "scout_duet.frame.json"), os.path.join(HERE, "scout_duet.assembly.json"), SLAP_H_CM)
        cases = cases + [sl]
        land_note = dict(land_note or {}, slap=dict(h_cm=SLAP_H_CM, case=sl["name"], peak=round(sl["util"], 3), where=sl["where"],
                                                    decel_g=round(sl["g"], 1), source="duet/tests/landing_model.py Dyn, CAP_V2 (F)"))
    out0 = os.path.join(HERE, "topo", a.pas)
    os.makedirs(out0, exist_ok=True)
    # keep-outs shared by every part: props (band + CLR), sensor fields, the pack's swap path
    keep = []
    for k, pc in enumerate(props):
        pc = np.asarray(pc, float)
        keep.append(G.cyl(pc + [0, 0, -p["HALF_T"] - CLR], pc + [0, 0, p["HALF_T"] + CLR], p["R"] + CLR, seg=96))
    CAM = p["CAM"]
    keep.append(cone([CAM["x1"] - CAM["L"] / 2, 0, CAM["zc"]], [1, 0, 0], 30.0, 300.0))
    x1, z0 = p["CORE"]["x1"], p["CORE"]["z0"]
    keep.append(cone([x1 + 17.5, 0, z0 - 10.0], [0, 0, -1], 20.0, 200.0))
    bat = to_man(D.solids["battery 4S 1500"]); keep.append(U([bat, bat.translate([0, 0, -150.0])]).hull())
    keep_all = U(keep)
    solids = {nm: to_man(t) for nm, t in D.solids.items()}
    rods = []
    for r in D.carbon():
        sec = __import__("duet.lib.design", fromlist=["SECTIONS"]).SECTIONS[r["section"]]
        rods.append(G.cyl(np.asarray(r["ends"][0]), np.asarray(r["ends"][1]), (SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"]) / 2, seg=20))
    rods_all = U(rods)

    def others(name, near):
        bb = np.asarray(near.bounding_box(), float); lo, hi = bb[:3] - 30, bb[3:] + 30
        clip = box(lo, hi)
        ms = [m ^ clip for nm, m in solids.items() if nm != name and not nm.startswith("carbon") and not nm.startswith("head boom")
              and not nm.startswith("head truss")]
        return U(ms + [rods_all ^ clip, keep_all ^ clip])

    summary = {}
    keys = dict(PART_KEYS)
    if "rear foot B3" in solids:                      # step 17: B3 is printed with its struts (design.py rear_foot)
        keys["B3"] = "rear foot B3"
    if V4:                                            # pass 4: the LED clips too (left ones; the right ones are their mirrors)
        keys.update({k: v[0] for k, v in LED_KEYS.items() if v[0] in solids})
    keys.update({k: f"node {k}" for k in ("W0", "W1", "W2", "W3") if f"node {k}" in solids})   # step 26: the wall band's nodes
    todo = [(k, v) for k, v in keys.items() if not only or k in only]
    for key, name in todo:
        t0 = time.time()
        orig = solids[name]
        ko = others(name, orig)
        if name == "rear foot B3":
            S = rear_setup(DS, D, p, cases, ko)
        elif name.startswith("node "):
            S = node_setup(DS, D, p, key, cases, ko)
        elif name.startswith("motor pod"):
            S = pod_setup(DS, D, p, int(name[-1]) - 1, cases, ko)
        elif name.startswith("LED clip"):
            S = led_setup(DS, D, p, key, ko)
        else:
            import duet.scout.topo_prep_big as BIG
            S = BIG.setup(key, name, DS, D, p, cases, ko, Setup)
        add_socket_cuts(S, D)
        add_screw_keep(S, D)
        if V4 and key in CENTRE:
            symmetrise(S)
        elif V7 and key == "core":
            symmetrise_core(S)
        # nothing of the keep-outs may eat a drawn interface: keep-outs less the drawn (bores stay)
        S.keep = [U(S.keep) - U([d for d in S.drawn])]
        if V7 and key != "core":                          # not the core: bridged at 2.5 its drawn took 4.3 cm3 more and the wall
            bridge_gaps(S, orig, reach=BRIDGE_REACH.get(key, 4.0))   # repair 15.6 (4.5 before), drawn 76.1 cm3 over the part's 65.5 (4 Dec)
        if V7 and key == "core":
            import resource
            pk = lambda: resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6      # noqa: E731  GB, peak so far
            print(f"core: access {access_keep(S, D, orig):.0f} mm3, peak {pk():.2f} GB", flush=True)   # strike 3 (4 Dec): the
            repair_walls(S, orig=orig)                                                  # pockets' ways in, before the repair
            print(f"core: wall repair done, peak {pk():.2f} GB", flush=True)
            print(f"core: exact mirror {exact_mirror(S):+.1f} mm3, peak {pk():.2f} GB", flush=True)
        od = os.path.join(out0, key)
        js = write(S, od)
        to_tm(xf(orig, S.R)).export(os.path.join(od, "orig.stl"))
        js["orig_mm3"] = round(float(orig.volume()), 1)
        if V4:
            js.update(wall_ref(od))
        json.dump(js, open(os.path.join(od, "setup.json"), "w"), indent=1)
        summary[key] = dict(name=name, cases=len(js["cases"]), drawn_mm3=js["drawn_mm3"], env_mm3=js["env_mm3"], orig_mm3=js["orig_mm3"],
                            s=round(time.time() - t0, 1))
        print(key, summary[key], flush=True)
    pj = os.path.join(out0, "prep.json")                   # --only: the other parts' rows stay
    if only and os.path.exists(pj):
        summary = dict(json.load(open(pj)).get("parts", {}), **summary)
    json.dump(dict(frame_worst=t3["worst_util"], n_cases=t3["n_cases"], landing=land_note, parts=summary, twins=TWINS,
                   rods=dict(small=f"{SMALL_TUBE[0]} x {SMALL_TUBE[1]} tube, bore {SMALL_BORE}", tube64="as drawn")),
              open(os.path.join(out0, "prep.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
