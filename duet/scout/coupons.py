"""Fit-test coupons for every mounting interface on the Duet Scout (Spark, 3 Dec: "Let's do a coupon for all parts on the scout
to make sure our mounting is correct"; "If you don't have certain parts dimensions say so").

Each coupon is only the mounting feature, with the least material that keeps its true shape, in the material the real part is
planned in, oriented flat for the Bambu A1 mini (largest flat face it can stand on down, then turned to the smallest footprint).
Most are cut straight out of the printed part's own mesh (the file in duet/scout/meshes/ that the assembly lists) with a box
round the feature, so the coupon is exactly the drawn geometry; a fresh piece is built only where a cut cannot hold the
feature (the rod socket block). Every feature is located from the build itself: the in-memory model from design.balanced()
(node positions, socket axes, the swap's own parameters and functions) and the bought parts' envelopes in the assembly, never
from coordinates typed in here, so the script reruns unchanged after the cage is reshaped.

Every coupon must read PASS on `python3 nox/solid_check.py <stl>` on the exact file written; a FAIL is fixed in the cut or the
geometry here, never on the mesh. Each one lists every bought-part dimension its fit depends on, where that number comes from
and its tag (P measured, spec maker datasheet or drawing, listing store page, E estimated); `confirmed` is true only when every
one is P or spec.

Run (repo root): python3 -m duet.scout.coupons  -> duet/scout/coupons/<nn>_<name>.stl, coupons.json, README.md
Coupons are numbered in build order; a text names another coupon as {#key}, filled with its number when written. Files left in
coupons/ from an earlier set (a coupon that went with its part) are removed.

The strap build (step 14, Spark 3 Dec: the pack on a velcro strap, slid in from below) has no cartridge: the six latch, cone and
XT60 coupons go and one strap-tray coupon takes their place (the tray's front end with the strap's channel, and the XT60
panel plate).
"""
import json, os, subprocess, sys
import numpy as np
import trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.lib import geom as G                                  # noqa: E402
from duet.lib import materials as MATS                         # noqa: E402
from duet.lib import domegeo as DGL                            # noqa: E402
from duet.lib.design import SECTIONS, _drop_null_shells        # noqa: E402
from duet.scout import design as S                              # noqa: E402
from duet.scout import domes_geo as DG2                         # noqa: E402

OUT = os.path.join(HERE, "coupons")
ASSEMBLY = os.path.join(HERE, "scout_duet.assembly.json")
RATE_MM3_S, PLATE_MIN, SUPPORT_FILL = 4.0, 6.0, 0.15            # print time (E), as duet/tests/printability.py
HEAD_PROBE = dict(r=2.0, depth=2.2)                             # an M2 screw head's room under the motor pad (E: measure yours)
CONFIRMED_TAGS = ("P", "spec")

# ---------------------------------------------------------------- where each bought-part number comes from (the citations)
SRC = dict(
    dimM="nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research)",
    dimA="nox/dimensions.md A (bought hardware, Scout)",
    dimH="nox/dimensions.md H (FC, Radxa, flow sensor)",
    tube="DragonPlate 0.125 x 0.072 in pultruded tube page, duet/research/carbon_tubes.json picks.scout (maker's nominal; not bought yet)",
    tube64="CLAUDE.md hard rules (Spark 27 Oct, the socket coupons: bore 6.2 fits the 6 mm tube, OD + 0.3 was loose)",
    v5cam="duet/baseline/scout_v5.assembly.json camera row ('36 square, 18 deep (E)'); design.py CAM",
    sg90="design.py tilt servo envelope; the SG90 datasheet is linked in duet/research/propulsion_and_parts.md ref 39, its numbers are not in the repo",
)


def dim(part, dimension, value_mm, source, tag, note=None):
    d = dict(part=part, dimension=dimension, value_mm=None if value_mm is None else round(float(value_mm), 2), source=source, tag=tag)
    if note:
        d["note"] = note
    return d


# ---------------------------------------------------------------- mesh helpers
def to_mf(t):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def intersect(a, region):
    return mf.Manifold.batch_boolean([a, region], mf.OpType.Intersect)


def part_mesh(rows, name):
    """the printed file the assembly lists for a part, in its pose (the file name resolved in this checkout's meshes/)"""
    r = rows[name]
    t = trimesh.load(os.path.join(HERE, "meshes", os.path.basename(r["mesh"])), force="mesh")
    if "pose" in r:
        t.apply_transform(np.asarray(r["pose"], float))
    return t


def bought_box(rows, name):
    """a bought part's envelope (its box in the assembly): lo, hi"""
    b = part_mesh(rows, name).bounds
    return b[0], b[1]


def section_holes(t, origin, normal):
    """the holes a plane section shows: [(centre xyz, diameter)] (diameter from the hole's area)"""
    s = t.section(plane_origin=origin, plane_normal=normal)
    if s is None:
        return []
    p2, T = s.to_2D()
    out = []
    for poly in p2.polygons_full:
        for ring in poly.interiors:
            from shapely.geometry import Polygon
            q = Polygon(ring)
            c = (T @ np.array([q.centroid.x, q.centroid.y, 0.0, 1.0]))[:3]
            out.append((c, 2.0 * np.sqrt(q.area / np.pi), q))
    return out


def rot_to_down(n):
    """rotation taking unit vector n onto -z (duet/tests/printability.py)"""
    n = np.asarray(n, float); n = n / np.linalg.norm(n); t = np.array([0.0, 0.0, -1.0])
    v = np.cross(n, t); c = float(np.dot(n, t))
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


def down_face(t, min_area=20.0):
    """the largest flat face the piece can stand on: coplanar faces grouped by plane (normal and offset), kept only where the
    plane is extreme (no vertex beyond it); returns (normal, area)"""
    groups = {}
    used = np.zeros(len(t.faces), bool)
    items = [(t.facets_normal[i], float(t.facets_area[i]), t.facets[i]) for i in range(len(t.facets))]
    for f in t.facets:
        used[f] = True
    items += [(t.face_normals[i], float(t.area_faces[i]), [i]) for i in np.nonzero(~used)[0]]
    for n, a, f in items:
        d = float(np.dot(n, t.triangles_center[f[0]]))
        key = (tuple(np.round(n, 3)), round(d, 1))
        g = groups.setdefault(key, [np.asarray(n, float), d, 0.0])
        g[2] += a
    best = None
    vmax = {}
    for (kn, kd), (n, d, a) in groups.items():
        if a < min_area:
            continue
        if kn not in vmax:
            vmax[kn] = float((t.vertices @ n).max())
        if d < vmax[kn] - 0.02:                        # some of the piece stands out past this plane
            continue
        if best is None or a > best[1]:
            best = (n, a)
    return best


def orient(t):
    """largest flat face it can stand on down, then turned about z to the smallest footprint; min corner on the bed at x y 0"""
    n, area = down_face(t)
    m = t.copy()
    R = np.eye(4); R[:3, :3] = rot_to_down(n)
    m.apply_transform(R)
    xy = m.vertices[:, :2]
    from scipy.spatial import ConvexHull
    H = xy[ConvexHull(xy).vertices]
    best = (None, 1e18)
    for i in range(len(H)):
        e = H[(i + 1) % len(H)] - H[i]
        a = -np.arctan2(e[1], e[0])
        c, s = np.cos(a), np.sin(a)
        q = H @ np.array([[c, s], [-s, c]])
        ar = np.prod(q.max(0) - q.min(0))
        if ar < best[1]:
            best = (a, ar)
    a = best[0]
    Z = np.eye(4); Z[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    m.apply_transform(Z)
    ext = m.extents
    if ext[1] > ext[0]:                                # long side along x
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
    m.apply_transform(trimesh.transformations.translation_matrix(-m.bounds[0]))
    return m, n, area


def print_time_min(m):
    """E, as duet/tests/printability.py: (volume + tree support) / 4 mm3/s + 6 min a plate"""
    n = m.face_normals; zc = m.triangles_center[:, 2]
    over = (n[:, 2] < -np.cos(np.radians(45))) & (zc > 0.05)
    plan = m.area_faces[over] * np.abs(n[over, 2])
    sup = float((plan * zc[over]).sum()) * SUPPORT_FILL
    return (abs(m.volume) + sup) / RATE_MM3_S / 60.0 + PLATE_MIN, sup


def solid_check(path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path], capture_output=True, text=True, cwd=ROOT)
    line = (r.stdout.strip().splitlines() or [""])[-1]
    ok = r.returncode == 0 and " PASS " in f" {line} "
    return ("PASS" if ok else "FAIL"), line[len(path):].strip()[:600]


# ---------------------------------------------------------------- the coupons
def build_coupons():
    D, props, p = S.balanced()
    a = json.load(open(ASSEMBLY))
    rows = {r["name"]: r for r in a["parts"]}
    stale = []
    for name in ("motor pod 1", "core", "pack cartridge", "head frame", "camera cradle", "node T0"):   # the files are this build
        if name not in rows:
            continue
        if abs(abs(part_mesh(rows, name).volume) - abs(D.solids[name].volume)) > 1e-3 * abs(D.solids[name].volume):
            stale.append(name)
    C = p["CORE"]
    x0, x1, cy, z0, z1 = S.core_x0(p), C["x1"], C["y"], C["z0"], C["z1"]
    xs, L, W, zt, zb, walls, SW = S.swap_geom(p)
    core = part_mesh(rows, "core"); core_m = to_mf(core)
    if not S.STRAP:
        cart = part_mesh(rows, "pack cartridge"); cart_m = to_mf(cart)
    out = []

    # 01 motor pad: pod 1's pad with every hole, what sits within the screw heads' depth under it, and one arm socket
    pod = part_mesh(rows, "motor pod 1")
    c = D.nodes["P0"]["p"]
    pad_top = p["PROP_Z"] - p["MOTOR_H"]; pad_bot = pad_top - p["PAD_T"]
    k_, u_, sec_ = min(D.dirs_at("P0", printed=False), key=lambda d: d[1][2])     # the steepest socket (stands up when printed)
    stop = D.stops[(k_, "P0")]
    ro = sec_["bore"] / 2 + p["SOCKET_WALL"]
    sock = G.cyl(c - u_ * 1.0, c + u_ * (stop + sec_["depth"] + 1.0), ro + 0.5)
    pod_m = to_mf(pod)
    # how much under the pad to keep: the first that passes the gate. A flat cut just under the pad grazes the near-flat
    # floor-rod collars and leaves feather wedges, so first the whole hub, trimmed round the pad's rim (that cut meets each
    # other collar across its axis), then flat cuts as fallbacks
    hub_bot = float(pod.bounds[0][2]) - 1.0
    variants = [("down to the hub's bottom, the other sockets trimmed at the pad's rim",
                 intersect(pod_m, G.union([G.cyl([c[0], c[1], hub_bot], [c[0], c[1], pad_top + 1.0], p["PAD_R"] + 0.5), sock])))]
    for under in (HEAD_PROBE["depth"] + 0.8, HEAD_PROBE["depth"] + 0.3, HEAD_PROBE["depth"] + 1.3, HEAD_PROBE["depth"] + 1.8, HEAD_PROBE["depth"]):
        region = G.union([G.cyl([c[0], c[1], pad_bot - under], [c[0], c[1], pad_top + 1.0], p["PAD_R"] + 0.5), sock])
        variants.append((f"{under:.1f} mm under the pad, cut flat", intersect(pod_m, region)))
    holes = [h for h in section_holes(pod, [c[0], c[1], pad_top - p["PAD_T"] / 2], [0, 0, 1]) if h[1] < 4.0]
    hc = np.array([h[0][:2] for h in holes])
    side = float(np.mean([np.linalg.norm(hc[i] - hc[j]) for i in range(len(hc)) for j in range(i + 1, len(hc))
                          if np.linalg.norm(hc[i] - hc[j]) < 14.0])) if len(hc) == 4 else None
    head = {}
    for pname in ("motor pod 1", "motor pod 2"):                 # pods 3 and 4 are their mirrors
        pm = part_mesh(rows, pname)
        pc = D.nodes["P0" if pname.endswith("1") else "P1"]["p"]
        hh = [h for h in section_holes(pm, [pc[0], pc[1], pad_top - p["PAD_T"] / 2], [0, 0, 1]) if h[1] < 4.0]
        res = []
        for h in hh:
            pts = np.array([[h[0][0] + r * np.cos(t), h[0][1] + r * np.sin(t), z]
                            for r in np.linspace(0.0, HEAD_PROBE["r"], 5) for t in np.linspace(0, 2 * np.pi, 16, endpoint=False)
                            for z in np.linspace(pad_bot - HEAD_PROBE["depth"], pad_bot - 0.1, 6)])
            res.append(round(100.0 * float(pm.contains(pts).mean()), 1))
        head[pname] = res
    out.append(dict(
        key="motor_pad", name="Motor pad (pod 1)", parent="motor pod 1", material="pctg_cf", variants=variants,
        checks="An ECO II 2004 bolts flat on the pad with four M2 screws (12 x 12), the shaft end clears the relief, every screw "
               "head has room under the pad, and a 3.175 tube slides into the arm socket for the epoxy fit in PCTG-CF.",
        mates="EMAX ECO II 2004 motor, 4 x M2 screws, 3.175 x 1.83 carbon tube",
        cut=f"the pad with its holes and shaft relief, what sits under it where the screw heads go ({{variant}}), and the steepest of the pod's "
            f"{len(D.dirs_at('P0', printed=False))} arm sockets",
        measured=dict(hole_pattern_mm=None if side is None else round(side, 2), hole_d_mm=[round(h[1], 2) for h in holes]),
        head_room_blocked_pct=head,
        dims=[dim("EMAX ECO II 2004", "base screw pattern, 4 x M2 on a square", 12.0, SRC["dimM"] + ", ECO II row ('spec / listing')", "spec",
                  f"drawn {side:.2f} on the mesh" if side else None),
              dim("EMAX ECO II 2004", "base screw size (M2)", 2.0, SRC["dimM"], "spec"),
              dim("EMAX ECO II 2004", "thread depth in the motor base (M2 x 5 through the pad leaves this much)", 5.0 - p["PAD_T"],
                  "design.py pod note ('M2 x 5'); no maker number in the repo", "E"),
              dim("EMAX ECO II 2004", "boss or clip under the base (the pad's shaft relief, diameter; 3.0 deep)", 7.2,
                  "design.py pod shaft relief; no maker drawing in the repo", "E"),
              dim("EMAX ECO II 2004", "bell diameter (the pad stays inside it)", 2 * p["MOTOR_R"],
                  "design.py MOTOR_R; " + SRC["dimM"] + " Q6 open (listings give 24.7 x 19.2 without saying which is the diameter)", "E"),
              dim("M2 screw", "head room under the pad (probe diameter; 2.2 deep)", 2 * HEAD_PROBE["r"], "a probe, not a screw: measure your M2 heads", "E"),
              dim("carbon tube 3.175 x 1.83", "outside diameter (socket bore %.2f)" % sec_["bore"], p["CARBON"]["struct"]["od"], SRC["tube"], "spec")]))

    # 02 FC mount: the deck under the FC's footprint, its four posts and holes, from the deck's underside to the board
    flo, fhi = bought_box(rows, "FC MicoAir743 AIO")
    region = G.box([flo[0] - 4.5, -cy - 0.5, z1 - 2.0], [fhi[0], cy + 0.5, flo[2]])
    piece = intersect(core_m, region)
    fc_holes = [h for h in section_holes(core, [0, 0, flo[2] - 1.0], [0, 0, 1])
                if h[1] < 4.0 and flo[0] <= h[0][0] <= fhi[0] and flo[1] <= h[0][1] <= fhi[1]]
    hx = sorted({round(h[0][0], 2) for h in fc_holes}); hy = sorted({round(h[0][1], 2) for h in fc_holes})
    rlo, rhi = bought_box(rows, "Radxa Zero 3W")
    under = [h for h in fc_holes if rlo[0] <= h[0][0] <= rhi[0] and rlo[1] <= h[0][1] <= rhi[1]]
    nut_room = round(float((z1 - 2.0) - rhi[2]), 2) if under else None
    out.append(dict(
        key="fc_mount", name="FC mount (core deck)", parent="core", material="pctg", solid=piece,
        checks="The MicoAir743 sits on the four posts at its 25.5 x 25.5 holes with M3 screws through them, at the drawn height, "
               "with nothing else of the deck touching its underside.",
        mates="MicoAir743 AIO flight controller, 4 x M3 screws (and grommets, if used)",
        cut="the core's deck under the FC's 36 x 36 footprint (its rear bar whole), the grid bars and the four posts",
        measured=dict(hole_pattern_mm=[round(hx[-1] - hx[0], 2) if len(hx) > 1 else None, round(hy[-1] - hy[0], 2) if len(hy) > 1 else None],
                      hole_d_mm=[round(h[1], 2) for h in fc_holes], post_top_over_deck_mm=round(float(flo[2] - z1), 2),
                      room_under_deck_over_radxa_mm=nut_room, holes_over_radxa=len(under)),
        dims=[dim("MicoAir743 AIO", "mounting hole pattern (square)", 25.5, SRC["dimM"] + " and H (MicoAir spec)", "spec",
                  f"drawn {hx[-1] - hx[0]:.2f} x {hy[-1] - hy[0]:.2f} on the mesh" if len(hx) > 1 else None),
              dim("MicoAir743 AIO", "mounting hole size (M3)", 3.0, SRC["dimM"], "spec"),
              dim("MicoAir743 AIO", "board size (square)", fhi[0] - flo[0], SRC["dimM"], "spec"),
              dim("MicoAir743 AIO", "grommet height under the board (the build sets the board straight on the posts)", 0.0,
                  SRC["dimM"] + " Q1 open: grommet size not published", "E"),
              dim("MicoAir743 AIO", "tallest part on the board's underside (room over the grid bars)",
                  float(flo[2] - (z1 + 1.8)), "not in the repo (design.py: grid top 0.2 under the post tops)", "E")]))

    # 03 flow sensor shelf: the shelf the MTF-02P is taped under and its root block into the core's floor
    lo, hi = bought_box(rows, "flow MTF-02P")
    region = G.union([G.box([x1 - 4.5, lo[1] - 1.5, hi[2]], [hi[0] + 1.5, hi[1] + 1.5, hi[2] + 2.0]),
                      G.box([x1 - 4.5, lo[1] - 1.5, hi[2]], [x1, hi[1] + 1.5, z0 + 2.0])])
    piece = intersect(core_m, region)
    pb = G.to_trimesh(piece).bounds
    out.append(dict(
        key="flow_shelf", name="Flow sensor shelf (core)", parent="core", material="pctg", solid=piece,
        checks="The MTF-02P board tapes flat under the shelf with its whole back on it, windows facing down, and its plug can "
               "still be reached and pulled with the board taped on.",
        mates="MicoAir MTF-02P flow sensor (tape)",
        cut="the shelf and its root block into the core's floor, cut flat at the shelf's underside (the keel tie node below is left off)",
        measured=dict(shelf_past_core_mm=[round(float(pb[1][0] - x1), 1), round(float(pb[1][1] - pb[0][1]), 1)],
                      build_envelope_mm=[round(float(v), 2) for v in (hi - lo)]),
        dims=[dim("MicoAir MTF-02P", "board length", 22.0, SRC["dimA"] + " ('board 22 x 16, 8 tall (P, spec 6.5 CHECK)'); spec 21.6 in M", "P",
                  "the build's envelope is %.1f x %.1f x %.1f, neither the P nor the spec size; the shelf fits both" % tuple(hi - lo)),
              dim("MicoAir MTF-02P", "board width", 16.0, SRC["dimA"] + "; spec 16 in M", "P"),
              dim("MicoAir MTF-02P", "mounting (no holes: tape)", None, SRC["dimM"], "spec"),
              dim("MicoAir MTF-02P", "plug position and side (a plug on the board's back would stop it taping flat)", None,
                  "not in the repo", "E")]))

    # 04 camera cradle and 05 head frame: both are all mounting feature, so each is the whole part
    cam = p["CAM"]
    cradle = part_mesh(rows, "camera cradle")
    clo, chi = bought_box(rows, "camera Arducam 12MP (metal case)")
    arms = cradle.vertices[cradle.vertices[:, 0] > clo[0] + 0.5]          # the arms, ahead of the back plate
    arm_gap = 2.0 * float(np.abs(arms[:, 1]).min()) if len(arms) else None
    slo, shi = bought_box(rows, "tilt servo SG90")
    out.append(dict(
        key="camera_cradle", name="Camera cradle (whole part)", parent="camera cradle", material="pctg",
        solid=to_mf(cradle), measured=dict(arm_gap_mm=None if arm_gap is None else round(arm_gap, 2),
                                           case_width_mm=round(float(chi[1] - clo[1]), 2)),
        checks="The Arducam's metal case drops between the arms (0.6 a side) against the back plate, and an M2 pin through the "
               "right arm turns it in the head frame's cheek.",
        mates="Arducam 12MP USB camera (metal case), M2 pivot pin, SG90 horn (not drawn)",
        cut="the whole part (it is all mounting feature)",
        dims=[dim("Arducam 12MP USB (metal case)", "case width (the arms are %.2f apart)" % (arm_gap or 0.0), cam["W"], SRC["v5cam"], "E"),
              dim("Arducam 12MP USB (metal case)", "case height", cam["H"], SRC["v5cam"], "E"),
              dim("Arducam 12MP USB (metal case)", "case depth (v5 said 18)", cam["L"], SRC["v5cam"], "E"),
              dim("Arducam 12MP USB (metal case)", "case screw holes (the cradle has none: the case is not fixed)", None, "not in the repo", "E"),
              dim("SG90 servo", "horn and its screw on the cradle's left arm (not drawn)", None, SRC["sg90"], "E"),
              dim("M2 pin", "pin diameter (holes 2.2)", 2.0, "M2 nominal", "spec")]))
    out.append(dict(
        key="head_frame", name="Head frame (whole part)", parent="head frame", material="pctg",
        solid=to_mf(part_mesh(rows, "head frame")),
        checks="The SG90 sits on the saddle with its shaft on the cradle's pivot line, the M2 pin fits the cheek, and the 6 x 4 "
               "boom and the two 3.175 truss tubes slide into their sockets for the epoxy fit.",
        mates="SG90 servo, M2 pivot pin, 6 x 4 carbon tube (boom), 3.175 x 1.83 carbon tube (truss rods), camera cradle (coupon {#camera_cradle})",
        cut="the whole part (it is all mounting feature)",
        dims=[dim("SG90 servo", "body as placed, along x (the build's envelope is %.1f x %.1f x %.1f)" % tuple(shi - slo), shi[0] - slo[0], SRC["sg90"], "E"),
              dim("SG90 servo", "output shaft on the tilt axis (height over the saddle)", cam["zc"] - slo[2], SRC["sg90"], "E"),
              dim("SG90 servo", "ear screws (the saddle is flat, none drawn)", None, SRC["sg90"], "E"),
              dim("6 x 4 carbon tube", "outside diameter (socket bore 6.2)", 6.0, SRC["tube64"], "P"),
              dim("carbon tube 3.175 x 1.83", "outside diameter (socket bore %.2f)" % SECTIONS["c_struct"]["bore"], p["CARBON"]["struct"]["od"], SRC["tube"], "spec"),
              dim("M2 pin", "pin diameter (hole 2.2)", 2.0, "M2 nominal", "spec")]))

    if S.STRAP:
        # the strap tray's front end (step 14): the front corner guides the pack slides up between, the front ceiling bar, the two
        # ribs with the strap's channel between them, the floor they hang from, and the XT60's panel plate with its cutout and
        # screw holes
        PM, ST = D.extra["pack_mount"], p["STRAP"]
        X1 = PM["pack_box"]["max"][0]; zt_ = PM["pack_box"]["max"][2]; xt = ST["xt"]
        zg = zt_ - ST["guide"]
        lo, hi = bought_box(rows, "XT60E1-M (drone side)")
        variants = []
        for top in (3.0, 2.0, 4.0, 5.0):
            region = G.box([X1 - ST["end_bar"] - 2.0, -cy - 3.0, zg - 0.5], [hi[0] + 3.0, cy + 3.0, z0 + top])
            variants.append((f"cut {top:g} mm over the floor's underside", intersect(core_m, region)))
        xt_holes = [h for h in section_holes(core, [0, 0, z0 - 1.0], [0, 0, 1]) if 1.8 < h[1] < 2.6 and lo[0] - 2 <= h[0][0] <= hi[0] + 2]   # the two M2 holes (2.2)
        xt_sp = round(float(np.linalg.norm(xt_holes[0][0] - xt_holes[1][0])), 2) if len(xt_holes) == 2 else None
        cut_ = [h for h in section_holes(core, [0, 0, z0 - 1.0], [0, 0, 1]) if h[1] >= 4.0 and lo[0] - 2 <= h[0][0] <= hi[0] + 2]
        cb = cut_[0][2].bounds if cut_ else None
        SW = p["SWAP"]; fx, fy, fz = SW["xt_flange"]; px, py, pz = SW["plug"]
        out.append(dict(
            key="strap_tray_xt60", name="Strap tray front end and XT60 panel plate", parent="core", material="pctg", variants=variants,
            checks="The pack's front end slides up between the two front corner guides (%.2f clear a side for the measured 32 wide "
                   "pack, 1.0 for the listing's 35.5) onto the ceiling bar with "
                   "the 1 mm anti-slip strip on it; the 20 mm strap threads through the channel between the ribs (%.0f wide) over the "
                   "bar; the XT60E1-M screws up under the panel plate with its body through the cutout, and the pack's XT60 plugs "
                   "into it from below." % (ST.get("c_y", ST["c"]), 2 * ST["rib_y"][0]),
            mates="4S 1500 pack end, 20 mm hook-and-loop strap, 1 mm anti-slip strip, XT60E1-M panel plug and its 2 screws, the pack's XT60",
            cut="the core's underside from behind the front ceiling bar to past the XT60 plate: the front corner guides, the bar, the "
                "ribs and the channel, the floor and rails over them, the panel plate ({variant})",
            measured=dict(screw_spacing_mm=xt_sp, screw_hole_d_mm=[round(h[1], 2) for h in xt_holes],
                          xt60_cutout_mm=None if cb is None else [round(float(cb[2] - cb[0]), 2), round(float(cb[3] - cb[1]), 2)],
                          guide_gap_mm=ST.get("c_y", ST["c"]), guides_apart_mm=round(2 * (PM["pack_box"]["max"][1] + ST.get("c_y", ST["c"])), 2),
                          channel_mm=2 * ST["rib_y"][0]),
            dims=[dim("4S 1500 pack", "width (between the guides)", PM["pack_box"]["max"][1] * 2, SRC["dimA"] + " gives 70 x 32 x 33 (P) without saying which side is the height; the Zeee listing (Amazon B07Y68JX7H, 70 x 35.5 x 36.5 L x W x H) puts the taller side as the height, so the build takes it 32 wide, and the guides stand 37.5 apart (the listing's 35.5 + 1 a side)", "E"),
                  dim("4S 1500 pack", "height (strip to the strap under it)", p["PACK"]["H"], SRC["dimA"] + " (as above; the build takes it 33 tall; a taller pack takes more strap)", "E"),
                  dim("hook-and-loop strap", "width", ST["w"], "design.py STRAP; parts list: to buy, no listing picked yet", "E"),
                  dim("hook-and-loop strap", "thickness (the channel's depth over the bar)", ST["s_t"], "design.py STRAP; not measured", "E"),
                  dim("XT60E1-M", "flange length", fy, SRC["dimM"] + " XT60 row ('flange 27.1 x 12.1 x 3.0')", "spec"),
                  dim("XT60E1-M", "flange width", fx, SRC["dimM"], "spec"),
                  dim("XT60E1-M", "flange screw spacing", SW["xt_screws"], SRC["dimM"], "spec", f"drawn {xt_sp} on the mesh" if xt_sp else None),
                  dim("XT60E1-M", "flange screw size (holes drawn 2.2)", 2.0, SRC["dimM"] + " Q19 open: screw size not in the Amass sheet", "E"),
                  dim("XT60E1-M", "body behind the flange (cutout drawn %.1f x %.1f)" % (px + 0.6, py + 0.6), py, SRC["dimM"] + " Q19 open: panel cutout not in the Amass sheet", "E"),
                  dim("XT60 (pack lead)", "mating face", py, SRC["dimM"] + " XT60 row ('F face 15.5 x 8.1')", "spec")]))
    else:
        # 06 / 07 front latch: the cartridge's front end wall with its snap arm, barb and tab; the core's front keeper bar
        g, t_, b_, kh, zc = SW["gap"], SW["arm_t"], SW["barb"], SW["keep_h"], SW["z_catch"]
        pack = [dim("4S 1500 pack", "length", L, SRC["dimA"], "P"),
                dim("4S 1500 pack", "height (top plate to sole)", p["PACK"]["H"], SRC["dimA"] + " gives 70 x 32 x 33 (P) without saying which side is the height; the build takes it 32 tall", "E"),
                dim("4S 1500 pack", "width (between the end wall's sides)", W, SRC["dimA"] + " (as above; the build takes it 33 wide)", "E")]
        xw = walls[1]
        region = G.box([xs + L / 2 - 7.5, -W, zb - 10.0], [xw + 20.0, W, zt + 20.0])
        out.append(dict(
            key="cartridge_front_latch", name="Cartridge front end: snap arm", parent="pack cartridge", material="pctg",
            solid=intersect(cart_m, region),
            checks="The snap arm's barb rides over the core's front keeper (coupon {#core_front_keeper}) and clicks, holds when pulled, and lets go when "
                   "the thumb tab is pushed in; the pack's end slides in between the top plate and the sole.",
            mates="core front keeper (coupon {#core_front_keeper}), 4S 1500 pack end",
            cut="the front end wall, its snap arm, barb and thumb tab, and 7.5 mm of the top plate and the sole",
            dims=pack))
        xb = xw + g + t_                                               # the arm's outer face; the keeper starts 0.5 beyond it
        region = G.box([xb, -cy - 0.5, zc - kh - 0.5], [xb + b_ + 4.5, cy + 0.5, z0 + 6.0])
        out.append(dict(
            key="core_front_keeper", name="Core front keeper", parent="core", material="pctg", solid=intersect(core_m, region),
            checks="The keeper bar is where the front snap arm (coupon {#cartridge_front_latch}) catches: the barb clicks over it and its catch face sits flat on top.",
            mates="cartridge front end (coupon {#cartridge_front_latch})",
            cut="the front keeper bar, its two posts, and the rails and floor they hang from",
            dims=[]))

        # 08 / 09 cone seat and guide fins: the cartridge's top plate with the female cone hub; the core's male cone and front fins
        fin_x1 = xs + 25.0                                             # the front guide fins' front end (design.py swap_drone_side)
        region = G.box([xs - 12.5, -W, zt - 0.5], [fin_x1 + 1.0, W, zt + 5.5])
        out.append(dict(
            key="cartridge_cone_hub", name="Cartridge cone hub plate", parent="pack cartridge", material="pctg",
            solid=intersect(cart_m, region),
            checks="The female cone hub drops onto the core's cone (coupon {#core_cone_fins}) and centres, and the top plate's edges slide between the "
                   "guide fins (0.2 a side) past their lead-ins.",
            mates="core cone and fins (coupon {#core_cone_fins})",
            cut="the top plate from the hub to past the front guide fins, with the hub",
            dims=[]))
        yg = W / 2 + 2.0 + 0.2 + 2.0                                   # the fins' outer faces (design.py: 0.2 clear of the plate, 2.0 thick)
        region = G.union([G.box([xs - 12.5, -cy - 0.5, zt - 3.5], [fin_x1 + 1.0, cy + 0.5, z0 + 6.0]),   # floor, rails, seat bar, cone
                          G.box([xs - 12.5, -yg - 0.5, zt - 3.5], [fin_x1 + 1.0, yg + 0.5, z0 + 3.0])])  # the fins up to their tie into the
                                                                       # rails (above that, outboard, is a keel tie's collar: left off)
        out.append(dict(
            key="core_cone_fins", name="Core cone and guide fins", parent="core", material="pctg", solid=intersect(core_m, region),
            checks="The male cone under the floor seats in the cartridge's hub (coupon {#cartridge_cone_hub}) and the front guide fins take the top plate in.",
            mates="cartridge cone hub plate (coupon {#cartridge_cone_hub})",
            cut="the core's floor, rails and seat bar round the cone, the cone, and the front pair of guide fins",
            dims=[]))

        # 10 / 11 rear latch and power plug: the cartridge's rear end with its snap arm and the pack XT60's pocket; the core's rear
        # holder with the panel XT60E1-M's flange bosses and cutout and the rear keeper
        xp, (px, py, pz) = S.swap_plug_x(p), SW["plug"]
        xw = walls[-1]
        region = G.box([xw - 20.0, -W, zb - 10.0], [xp + px / 2 + 2.75, W, zt + 20.0])
        out.append(dict(
            key="cartridge_rear_latch_xt60", name="Cartridge rear end: snap arm and XT60 pocket", parent="pack cartridge", material="pctg",
            solid=intersect(cart_m, region),
            checks="The pack's XT60 clamps upright in the pocket, its leads pass down through the plate, and with the rear snap arm "
                   "clicked onto the holder's keeper (coupon {#core_rear_holder_xt60e1}) the two XT60s are pushed fully together.",
            mates="pack XT60 (female), core rear holder (coupon {#core_rear_holder_xt60e1}), 4S 1500 pack end",
            cut="the rear end wall, its snap arm, barb and tab, the XT60 pocket, and the top plate and sole under it",
            dims=pack + [dim("XT60 (pack lead)", "mating face, long side", py, SRC["dimM"] + " XT60 row ('F face 15.5 x 8.1')", "spec"),
                         dim("XT60 (pack lead)", "mating face, short side", px, SRC["dimM"] + " XT60 row", "spec"),
                         dim("XT60 (pack lead)", "body height from the plate to the face", pz, "design.py SWAP plug; no maker number in the repo", "E"),
                         dim("XT60 (pack lead)", "solder cups and lead exit under the plug (the plate's lead cut)", None, "design.py; not in the repo", "E")]))
        lo, hi = bought_box(rows, "XT60E1-M (drone side)")
        ra = xw - g - t_ - b_ - 3.5                                    # the rear keeper's outer edge (design.py swap_drone_side)
        region = G.box([ra - 1.0, -cy + 0.5, zc - kh - 0.5], [x0 + 2.0, cy - 0.5, hi[2] + 4.5])
        piece = intersect(core_m, region)
        xt_holes = [h for h in section_holes(core, [0, 0, hi[2] + 2.0], [0, 0, 1]) if h[1] < 4.0 and lo[0] - 2 <= h[0][0] <= hi[0] + 2]
        xt_sp = round(float(np.linalg.norm(xt_holes[0][0] - xt_holes[1][0])), 2) if len(xt_holes) == 2 else None
        fx, fy, fz = SW["xt_flange"]
        out.append(dict(
            key="core_rear_holder_xt60e1", name="Core rear holder: XT60E1-M and rear keeper", parent="core", material="pctg", solid=piece,
            checks="The panel XT60E1-M screws up under the holder plate on its two bosses with its body through the cutout, and the "
                   "rear keeper catches the cartridge's rear snap arm (coupon {#cartridge_rear_latch_xt60}) with the plugs mated.",
            mates="XT60E1-M panel plug and its 2 screws, cartridge rear end (coupon {#cartridge_rear_latch_xt60})",
            cut="the rear holder (plate, bosses, webs), the rear keeper on its posts, and the core's rear plate they hang from",
            measured=dict(screw_spacing_mm=xt_sp, screw_hole_d_mm=[round(h[1], 2) for h in xt_holes]),
            dims=[dim("XT60E1-M", "flange length", fy, SRC["dimM"] + " XT60 row ('flange 27.1 x 12.1 x 3.0')", "spec"),
                  dim("XT60E1-M", "flange width", fx, SRC["dimM"], "spec"),
                  dim("XT60E1-M", "flange thickness", fz, SRC["dimM"], "spec"),
                  dim("XT60E1-M", "flange screw spacing", SW["xt_screws"], SRC["dimM"], "spec", f"drawn {xt_sp} on the mesh" if xt_sp else None),
                  dim("XT60E1-M", "flange screw size (holes drawn 2.2)", 2.0, SRC["dimM"] + " Q19 open: screw size not in the Amass sheet", "E"),
                  dim("XT60E1-M", "body behind the flange (cutout drawn %.1f x %.1f)" % (px + 0.6, py + 0.6), py, SRC["dimM"] + " Q19 open: panel cutout not in the Amass sheet", "E"),
                  dim("XT60 pair", "engaged depth when the barbs click", SW["engaged"], "design.py SWAP engaged; not in the repo", "E")]))

    # 12 rod sockets: one block with every socket kind the build uses, each standing up and lying down (fresh: no single part
    # carries them all, and a cut socket would not stand)
    kinds = sorted({m["section"] for m in D.members if not SECTIONS[m["section"]].get("printed")})
    rows_k = []
    for k in kinds:
        s = SECTIONS[k]
        wall = s["wall"]
        rows_k.append((k, s["bore"], s["depth"], wall, s["d_out"], s["d_in"]))
    base_t, gap = 2.0, 3.0
    parts, x = [], 0.0
    stand, lie = [], []
    for k, bore, depth, wall, od, di in rows_k:                     # front row: collars standing on the plate, bore up
        R = bore / 2 + wall
        cx = x + R
        stand.append((G.cyl([cx, R, 0.0], [cx, R, base_t + depth], R, seg=48), G.cyl([cx, R, base_t], [cx, R, base_t + depth + 1.0], bore / 2, seg=48)))
        x = cx + R + gap
    w_front = x - gap
    y_back = 2 * max(r[1] / 2 + r[3] for r in rows_k) + gap
    x = 0.0
    for k, bore, depth, wall, od, di in rows_k:                     # back row: square bars lying on the bed, bore along +y, open at the back
        w = bore + 2 * wall
        Lb = depth + base_t
        lie.append((G.box([x, y_back, 0.0], [x + w, y_back + Lb, w]),
                    G.cyl([x + w / 2, y_back + base_t, w / 2], [x + w / 2, y_back + Lb + 1.0, w / 2], bore / 2, seg=48)))
        x += w + gap
    w_back = x - gap
    plate = G.box([0.0, 0.0, 0.0], [max(w_front, w_back), y_back + 0.5, base_t])
    block = G.diff(G.union([plate] + [s for s, _ in stand] + [s for s, _ in lie]), [h for _, h in stand] + [h for _, h in lie])
    tube_dims = []
    for k, bore, depth, wall, od, di in rows_k:
        if di > 0 and abs(od - 6.0) > 0.5:
            tube_dims.append(dim("carbon tube %.4g x %.3g" % (od, di), f"outside diameter ({k}: bore {bore:.2f}, depth {depth:g})", od, SRC["tube"], "spec"))
        elif abs(od - 6.0) <= 0.5:
            tube_dims.append(dim("6 x 4 carbon tube", f"outside diameter ({k}: bore {bore:.2f}, depth {depth:g})", od, SRC["tube64"], "P"))
        else:
            tube_dims.append(dim("carbon rod %.3g" % od, f"outside diameter ({k}: bore {bore:.2f}, depth {depth:g})", od, "SECTIONS (duet/lib/design.py)", "spec"))
    out.append(dict(
        key="rod_sockets", name="Rod socket block", parent=None, material="pctg", solid=block,
        checks="Each carbon tube slides into its socket with room for epoxy, in a bore printed standing up and one printed lying "
               "down (the two ways the cage nodes print them), at the depth and wall the build uses.",
        mates="3.175 x 1.83 carbon tube, 6 x 4 carbon tube",
        cut="built fresh from the build's socket sections (no one part has every kind, and a cut socket would not stand)",
        layout="front row standing, back row lying, open ends at the back edge; left to right: " +
               ", ".join(f"{k} (bore {b:.2f}, depth {d:g}, wall {w:g})" for k, b, d, w, _, _ in rows_k),
        dims=tube_dims))

    # 13 / 14 dome seat and dome: the seat cut from the node whose dome print file is used most (with one of its domes)
    dome_rows = [r for r in a["parts"] if r["name"].startswith("dome ")]
    count = {}
    for r in dome_rows:
        count.setdefault(os.path.basename(r["mesh"]), []).append(r["name"][5:])
    fname, nodes_ = max(count.items(), key=lambda kv: len(kv[1]))
    n = nodes_[0]
    cn = D.nodes[n]["p"]; u = S.cap_dir(n, cn); th = D.extra["dome_half_angle_deg"][n]; rs = p["R_S"]
    sh = DGL.shape(1.0e3, th, rs)
    xf = sh["xb"] + DG2.FOOT
    zr = max(sh["zb"] - 2.2, 0.5)                                  # the seat ring's underside (domes_geo.seat, t 2.2)
    T4 = np.eye(4); T4[:3, :3] = G._rot_z_to(u); T4[:3, 3] = cn - u * D.extra["domes"][n].get("sink", 0.0)   # (a sunk seat, step 13)
    node_m = to_mf(part_mesh(rows, f"node {n}"))
    top = G.cyl([0, 0, zr], [0, 0, sh["apex"] + 1.0], xf, seg=96)           # the ring and the cone boss, whole
    variants = []
    for below in (2.0, 1.5, 2.5):                                  # under the ring: the root inside the boss's own radius
        local = G.union([top, G.cyl([0, 0, zr - below], [0, 0, zr + 0.1], sh["xb"] + 0.3, seg=96)])
        variants.append((f"cut {below:g} mm under the ring inside r {sh['xb'] + 0.3:.2f}", intersect(node_m, local.transform(T4[:3, :]))))
    base = G.cyl([0, 0, zr - 4.0], [0, 0, zr - 1.9], xf, seg=96)    # last resort: the cut on a fresh 2.1 base disc
    variants.append(("cut 2 mm under the ring on a fresh 2.1 base disc",
                     G.union([intersect(node_m, G.union([top, G.cyl([0, 0, zr - 2.0], [0, 0, zr + 0.1], xf, seg=96)]).transform(T4[:3, :])),
                              base.transform(T4[:3, :])])))
    g_ = D.extra["domes"][n]
    out.append(dict(
        key="dome_seat", name=f"Dome seat (node {n})", parent=f"node {n}", material="pctg", variants=variants,
        checks=f"The crush dome's pocket (coupon {{#dome}}) sits down on the cone boss with its foot flat on the ring, for a dry fit and "
               f"then the 770 primer and 401 CA bond (this seat's half-angle {th:g} deg is used by {sum(1 for v in D.extra['dome_half_angle_deg'].values() if abs(v - th) < 0.1)} of the "
               f"{len(D.extra['dome_half_angle_deg'])} domes).",
        mates="crush dome (coupon {#dome})",
        cut=f"node {n}'s seat: the ring (r {xf:.2f}) and the cone boss whole, and the root under them ({{variant}})",
        dims=[]))
    out.append(dict(
        key="dome", name=f"Crush dome R {g_['R']:g}, {th:g} deg (as node {n})", parent=f"dome {n}", material=p.get("DOME_MAT", "tpu"),
        solid=to_mf(part_mesh(rows, f"dome {n}")), mass_printed_g=g_["mass"],
        checks="The dome prints crown up on its foot ring with no supports, and its pocket seats on the cone boss of coupon {#dome_seat}.",
        mates="dome seat (coupon {#dome_seat})",
        cut=f"the print file itself ({fname}, used by {len(nodes_)} nodes: {', '.join(nodes_)})",
        print_note=f"{g_['rho'] * 100:.0f} % gyroid, {g_['walls']} wall, foaming TPU printed unfoamed (about 190 C): "
                   f"{g_['mass']:.2f} g as printed (the design's dome model)",
        dims=[]))
    return out, D, p, rows, stale


NOT_MADE = [
    ("Radxa Zero 3W", "nothing holds it: no standoffs, holes or clip are drawn (it floats in the core's bay, 0.3 under the deck); "
     "its own 4 x M2.5 holes on 57.85 x 22.85 (dimensions.md M, spec) are unused"),
    ("5 V UBEC", "taped to the core's floor (design.py), no drawn seat; its body size is open (dimensions.md M Q4, makers 43-50 x 17-25 x 7-10)"),
    ("XR2 receiver", "no drawn seat (tape or heat-shrink); the build's envelope is smaller than the maker's 16 x 12 x 6 (dimensions.md M, spec)"),
    ("SG90 horn and ears", "not drawn: the cradle's left arm has no horn screw or pocket and the saddle has no ear screws (coupons 04 and 05 show the gap)"),
    ("Light strips and switch", "no drawn clip or seat (clipped on the rods, design.py)"),
]


def readme(coupons, findings, not_made, num):
    L = ["# Duet Scout fit-test coupons", "",
         "Small prints that check each bought part, tube and dome fits its drawn mount before the full parts are printed (Spark, "
         "3 Dec). Built by `python3 -m duet.scout.coupons` from the current build (design.py, the assembly and its meshes): rerun it "
         "after the cage changes and every coupon follows. Most are cut straight out of the part's own print file, so they are "
         "exactly the drawn geometry. Every file reads PASS on `python3 nox/solid_check.py` as written. Masses are mesh volume x "
         "the material's density (duet/lib/materials.py); print times are E (duet/tests/printability.py's rate).", "",
         "## Not confirmed: measure these", "",
         "Each row is a bought-part number a coupon depends on that nobody has measured and no maker datasheet gives (tag E). "
         "Measure the part, then the coupon tells you whether the mount is right.", "",
         "| Part | Dimension | Value we used (mm) | Why it is unconfirmed | Coupons |", "|---|---|---|---|---|"]
    seen = {}
    for i, c in enumerate(coupons):
        for d in c["dims"]:
            if d["tag"] in CONFIRMED_TAGS:
                continue
            k = (d["part"], d["dimension"])
            seen.setdefault(k, [d, []])[1].append(f"{i + 1:02d}")
    for (part, dimension), (d, cs) in seen.items():
        v = "none drawn" if d["value_mm"] is None else f"{d['value_mm']:g}"
        L.append(f"| {part} | {dimension} | {v} | {d['source']} ({d['tag']}) | {', '.join(cs)} |")
    L += ["", "## Coupons", "",
          "| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for i, c in enumerate(coupons):
        L.append(f"| {i + 1:02d} | `{c['file']}` | {c['name']} | {c['checks']} | {c['mates_with']} | {c['material_label']} | "
                 f"{' x '.join(f'{v:.1f}' for v in c['print_size_mm'])} | {c['mass_g']:.1f}"
                 f"{' (' + format(c['mass_printed_g'], '.1f') + ' printed)' if c.get('mass_printed_g') else ''} | {c['solid_check']} | "
                 f"{'yes' if c['confirmed'] else 'no'} |")
    L += ["", "Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec); "
          "printed-to-printed coupons depend on none. Every number with its source is in `coupons.json` (`dims`).", "",
          "## Print order (fastest first)", "",
          "| Order | # | Coupon | Material | Time min (E) | Down on the bed |", "|---|---|---|---|---|---|"]
    for j, (i, c) in enumerate(sorted(enumerate(coupons), key=lambda ic: ic[1]["print_time_min_E"])):
        L.append(f"| {j + 1} | {i + 1:02d} | {c['name']} | {c['material_label']} | {c['print_time_min_E']:.0f} | {c['orientation']} |")
    pairs = [(a, b, w) for a, b, w in (("cartridge_front_latch", "core_front_keeper", "front latch"),
                                       ("cartridge_cone_hub", "core_cone_fins", "cone and fins"),
                                       ("cartridge_rear_latch_xt60", "core_rear_holder_xt60e1", "rear latch and XT60s"),
                                       ("dome_seat", "dome", "dome")) if a in num and b in num]
    L += ["", "Pairs to print together: " + ", ".join(f"{num[a]} + {num[b]} ({w})" for a, b, w in pairs) + ". "
          f"PCTG-CF ({num['motor_pad']}) needs the hardened nozzle; the dome ({num['dome']}) is foaming TPU printed unfoamed "
          "(about 190 C). Each pair checks its own fit; where the real core sets a datum the coupon lacks, the row says so in "
          "`coupons.json` (`cut`)." + (f" The strap tray ({num['strap_tray_xt60']}) checks the pack, the strap and both XT60s "
                                       "on its own." if "strap_tray_xt60" in num else ""), "",
          "## Found while making these", ""]
    L += [f"- {f}" for f in findings]
    L += ["", "## Not made", ""]
    L += [f"- **{w}:** {why}." for w, why in not_made]
    L += ["", "## Layout notes (no picture)", ""]
    for i, c in enumerate(coupons):
        L.append(f"- **{i + 1:02d} {c['name']}:** {c['cut']}." + (f" {c['layout']}." if c.get("layout") else "")
                 + (f" {c['print_note']}." if c.get("print_note") else ""))
    return "\n".join(L) + "\n"


def main():
    os.makedirs(OUT, exist_ok=True)
    coupons, D, p, rows, stale = build_coupons()
    num = {c["key"]: f"{i + 1:02d}" for i, c in enumerate(coupons)}
    fill = lambda t: t if not isinstance(t, str) else __import__("re").sub(r"\{#(\w+)\}", lambda mo: num.get(mo.group(1), "?"), t)
    for c in coupons:
        for k in ("name", "checks", "mates", "cut"):
            c[k] = fill(c[k])
    keep = {f"{i + 1:02d}_{c['key']}.stl" for i, c in enumerate(coupons)}
    for f_ in os.listdir(OUT):
        if f_.endswith(".stl") and f_ not in keep:
            os.remove(os.path.join(OUT, f_))
    parent_down = {}
    res = []
    for i, c in enumerate(coupons):
        fn = f"{i + 1:02d}_{c['key']}.stl"
        path = os.path.join(OUT, fn)
        tried = []
        for label, solid in c.get("variants") or [(None, c["solid"])]:   # the first cut that passes the gate is kept
            t = _drop_null_shells(G.to_trimesh(solid))
            m, n_down, area = orient(t)
            m.export(path)
            verdict, info = solid_check(path)
            tried.append(dict(variant=label, solid_check=verdict, info=info) if label else None)
            if verdict == "PASS":
                break
        if c.get("variants"):
            c["cut"] = c["cut"].replace("{variant}", label)
        same = None
        if c["parent"]:
            if c["parent"] not in parent_down:
                parent_down[c["parent"]] = down_face(part_mesh(rows, c["parent"]))[0]
            same = bool(np.dot(parent_down[c["parent"]], n_down) > 0.999)
        tmin, sup = print_time_min(m)
        mat = c["material"]
        if "mass_printed_g" in c:                     # infilled print (the dome): time from what is laid down, no support
            tmin = c["mass_printed_g"] / MATS.rho(mat) / RATE_MM3_S / 60.0 + PLATE_MIN
        dims = c["dims"]
        row = dict(file=fn, name=c["name"], checks=c["checks"], mates_with=c["mates"], material=mat,
                   material_label=MATS.MAT.get(mat, {}).get("label", mat), print_size_mm=[round(float(v), 1) for v in m.extents],
                   mass_g=round(abs(float(m.volume)) * MATS.rho(mat), 2), print_time_min_E=round(tmin, 1),
                   solid_check=verdict, solid_check_info=info, cut_from=c["parent"] or "built fresh", cut=c["cut"],
                   down_face_normal_assembly=[round(float(v), 3) for v in n_down], down_face_mm2=round(area, 1),
                   same_down_face_as_full_part=same, dims=dims,
                   confirmed=all(d["tag"] in CONFIRMED_TAGS for d in dims))
        for k in ("measured", "head_room_blocked_pct", "mass_printed_g", "layout", "print_note"):
            if k in c:
                row[k] = c[k]
        if c.get("variants") and len(tried) > 1:
            row["cuts_tried"] = tried
        row["orientation"] = ("as the full part prints" if same else "differs from the full part's own pick" if same is False
                              else "fresh piece") + f" ({area:.0f} mm2 face)"
        res.append(row)
        print(f"{fn:40s} {verdict}  {row['mass_g']:6.2f} g  {row['print_size_mm']}  {row['print_time_min_E']:.0f} min  confirmed {row['confirmed']}")
    # findings the coupons will show (computed from the build)
    findings = []
    hr = next(r for r in res if r["file"].endswith("motor_pad.stl"))
    blocked = {k: [v for v in vs if v > 1.0] for k, vs in hr["head_room_blocked_pct"].items()}
    if any(blocked.values()):
        findings.append("Motor pads: arm socket collars sit under some of the M2 holes, so a screw head has no room there "
                        "(share of a %.1f x %.1f probe under each hole that is solid: %s). Coupon 01 shows it."
                        % (2 * HEAD_PROBE["r"], HEAD_PROBE["depth"], "; ".join(f"{k} {v}" for k, v in hr["head_room_blocked_pct"].items())))
    fc = next(r for r in res if r["file"].endswith("fc_mount.stl"))
    if fc["measured"].get("holes_over_radxa"):
        findings.append(f"FC mount: the four M3 holes go through the posts and the deck, and the Radxa sits "
                        f"{fc['measured']['room_under_deck_over_radxa_mm']} mm under the deck below {fc['measured']['holes_over_radxa']} of them: "
                        "no room for a nut or a screw head under the deck. Coupon 02 shows the posts; the fastening needs a decision "
                        "(self-tapping into a smaller bore, or inserts).")
    xr = bought_box(rows, "XR2 receiver")
    findings.append("XR2 receiver: the build's envelope is %.1f x %.1f x %.1f against the maker's 16 x 12 x 6 (dimensions.md M)." % tuple(np.sort(xr[1] - xr[0])[::-1]))
    findings.append("Camera: the cradle holds the case between two arms 0.6 clear a side with no screws or clamp, and the SG90's "
                    "horn is not drawn on the left arm; the servo sits on a flat saddle with no ear screws (coupons 04 and 05).")
    fl = next(r for r in res if r["file"].endswith("flow_shelf.stl"))["measured"]
    findings.append("Flow sensor: the build's MTF-02P envelope is %.1f x %.1f x %.1f, neither the measured board (22 x 16, 8 tall, "
                    "dimensions.md A, P) nor the spec (21.6 x 16 x 6.5, M). The shelf runs %.0f past the core, so a 22 board still "
                    "fits under it, but if it is 8 tall it hangs 1.5 lower than the build has it, which the build's view and "
                    "ground clearance do not see." % (*fl["build_envelope_mm"], fl["shelf_past_core_mm"][0]))
    if S.STRAP:
        findings.append("Pack: dimensions.md A gives the 4S 1500 as 70 x 32 x 33 (P) but not which side is the height; the Zeee "
                        "listing (Amazon B07Y68JX7H) gives 70 x 35.5 x 36.5 L x W x H, the taller side as the height, so the strap tray "
                        "takes it 32 wide and 33 tall, its side guides 37.5 apart (the listing's width + 1 a side: 2.75 a side for "
                        "the measured pack, held by the strap's preload). Coupon %s takes the pack's front end: check it slides in, "
                        "how much it moves side to side once strapped, and that the 20 mm strap threads through the channel."
                        % num["strap_tray_xt60"])
    else:
        findings.append("Pack: dimensions.md A gives the 4S 1500 as 70 x 32 x 33 (P) but not which side is the height; the cartridge "
                        "takes it 33 wide and 32 tall. Coupons %s and %s take the pack's end: check it slides in."
                        % (num["cartridge_front_latch"], num["cartridge_rear_latch_xt60"]))
    if stale:
        findings.append("These parts' files do not match the in-memory build (rebuild with python3 -m duet.scout.design): " + ", ".join(stale))
    not_made = [(w, why) for w, why in NOT_MADE]
    xr_size = " x ".join(f"{v:.1f}" for v in np.sort(xr[1] - xr[0])[::-1])
    not_made = [(w, why + (f" ({xr_size})" if w == "XR2 receiver" else "")) for w, why in not_made]
    doc = dict(
        title="Duet Scout fit-test coupons",
        built_by="python3 -m duet.scout.coupons",
        from_build=dict(design="duet/scout/design.py", assembly="duet/scout/scout_duet.assembly.json", meshes="duet/scout/meshes/",
                        parts_match_build=not stale, mass_total_g=round(D.mass_cg()[0], 1)),
        tags=dict(P="measured", spec="maker datasheet, drawing or maker's own page", listing="store page", E="estimated or guessed",
                  confirmed="true only when every bought-part dimension the coupon depends on is P or spec"),
        coupons=res, findings=findings, not_made=[dict(what=w, why=why) for w, why in not_made])
    with open(os.path.join(OUT, "coupons.json"), "w") as f:
        json.dump(doc, f, indent=1)
    with open(os.path.join(OUT, "README.md"), "w") as f:
        f.write(readme(res, findings, not_made, num))
    bad = [r["file"] for r in res if r["solid_check"] != "PASS"]
    print("solid check:", "all PASS" if not bad else "FAIL " + ", ".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
