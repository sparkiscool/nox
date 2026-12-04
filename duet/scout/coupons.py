"""Fit-test coupons for every mounting interface on the Duet Scout (Spark, 3 Dec: "Let's do a coupon for all parts on the scout
to make sure our mounting is correct"; "If you don't have certain parts dimensions say so"; "i would like to print coupons for
the scout camera and body stack so i can check fitting first"; the socket clearance bars first: "make sure the nodes are made so
it's possible to slide in").

Each coupon is only the mounting feature, with the least material that keeps its true shape, in the material the real part is
planned in, oriented flat for the Bambu A1 mini (largest flat face it can stand on down, then turned to the smallest footprint).
Most are cut straight out of the printed part's own mesh (the file in duet/scout/meshes/ that the assembly lists) with a box
round the feature, so the coupon is exactly the drawn geometry; a fresh piece is built only where a cut cannot hold the
feature (the socket clearance bars). Every feature is located from the build's own record (duet/scout/scout_duet.assembly.json:
the mounts, the sockets, the parts' meshes in pose; scout_duet.frame.json: the nodes), never from coordinates typed in here, so
the script reruns unchanged after the cage is reshaped.

Every coupon must read PASS on `python3 nox/solid_check.py <stl>` on the exact file written; a FAIL is fixed in the cut or the
geometry here, never on the mesh. Each one lists every bought-part dimension its fit depends on, where that number comes from
and its tag (P measured, spec maker datasheet or drawing, listing store page, E estimated); `confirmed` is true only when every
one is P or spec. The bumper study's own node and dome coupons (duet/bumpers/coupons/) are listed, not rebuilt.

Run (repo root): python3 -m duet.scout.coupons  -> duet/scout/coupons/<nn>_<name>.stl, coupons.json, README.md
Coupons are numbered in print order (00 the socket clearance bars, first); a text names another coupon as {#key}, filled with
its number when written. Files left in coupons/ from an earlier set are removed.
"""
import json, os, re, subprocess, sys
import numpy as np
import trimesh
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.lib import geom as G                                  # noqa: E402
from duet.lib import materials as MATS                         # noqa: E402
from duet.scout import design as S                              # noqa: E402
from duet.scout import mounts as MT                             # noqa: E402

OUT = os.path.join(HERE, "coupons")
ASSEMBLY = os.path.join(HERE, "scout_duet.assembly.json")
FRAME = os.path.join(HERE, "scout_duet.frame.json")
SCREWS = os.path.join(ROOT, "duet", "results", "scout_screws.json")
BUMPER_COUPONS = os.path.join(ROOT, "duet", "bumpers", "coupons")
RATE_MM3_S, PLATE_MIN, SUPPORT_FILL = 4.0, 6.0, 0.15            # print time (E), as duet/tests/printability.py
CONFIRMED_TAGS = ("P", "spec")
STEP = 0.05                                                      # the clearance bars' step (Spark 3 Dec)
BARS = {3.0: 3.10, 6.0: 6.10}                                    # tube OD: the first bar's bore; 7 bars each (to 3.40 / 6.40)

# ---------------------------------------------------------------- where each bought-part number comes from (the citations)
SRC = dict(
    dimM="nox/dimensions.md M (mounting interfaces of bought parts)",
    dimA="nox/dimensions.md A (bought hardware, Scout)",
    dimH="nox/dimensions.md H (FC, Radxa, flow sensor)",
    maker="maker check, research 54e36d3e (3 Dec)",
    tube3="the 3.0 x 1.5 x 300 pultruded tube (Spark 3 Dec: resized to 3 mm; maker's nominal OD)",
    tube64="CLAUDE.md hard rules (Spark 27 Oct, the socket coupons: bore 6.2 fits the 6 mm tube, OD + 0.3 was loose)",
    head="Spark's head library (noxen parts/scout_v5_head_lib.py): the DORHEA SG90 listing (Amazon B0DFKPVRC2) and the typical drawing",
    hw="duet/scout/mounts.py HW (head d, head h: ISO 4762 / 7380 / 7089 nominal, E for the bag screws)",
)


def dim(part, dimension, value_mm, source, tag, note=None):
    d = dict(part=part, dimension=dimension, value_mm=None if value_mm is None else round(float(value_mm), 2), source=source, tag=tag)
    if note:
        d["note"] = note
    return d


# ---------------------------------------------------------------- mesh helpers
def to_mf(t):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def to_tm(solid):
    """the coupon's trimesh, zero-volume slivers a cut can leave dropped as manifold components (dropped from the trimesh, a
    mesh can come out open)"""
    comps = solid.decompose()
    keep = [q for q in comps if abs(q.volume()) >= 0.01]
    if keep and len(keep) < len(comps):
        solid = mf.Manifold.compose(keep)
    return G.to_trimesh(solid)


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


def orient(t, down=None):
    """`down` (a direction in the piece's frame) or the largest flat face it can stand on down, then turned about z to the
    smallest footprint; min corner on the bed at x y 0"""
    if down is None:
        n, area = down_face(t)
    else:
        n, area = np.asarray(down, float) / np.linalg.norm(down), 0.0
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
    if down is not None:                               # the face it stands on, as printed (the given direction's own face)
        on_bed = (m.face_normals[:, 2] < -0.999) & (m.triangles_center[:, 2] < 0.02)
        area = float(m.area_faces[on_bed].sum())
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


def obox(o, ex, ey, ez, lo, hi):
    return MT.obox(o, ex, ey, ez, lo, hi)


# ---------------------------------------------------------------- 00: the socket clearance bars
def clearance_block(sockets):
    """one plate, four rows (front to back): the 3 mm bores lying (mouths out of the front edge), the 3 mm bores standing, the
    6 mm bores standing, the 6 mm bores lying (mouths out of the back edge); 7 bores a row, BORE = 3.10 .. 3.40 and 6.10 .. 6.40
    in 0.05 steps, left (1 dot) to right (7 dots). A standing bore is cut as the build cuts a socket whose axis is near the
    print's vertical (BORE, the 0.6 x 45 lead-in, a 1.0 vent through its floor); a lying one as the build cuts one 45 deg or more
    off it (BORE + 0.1 with a flat-topped teardrop, its flat 0.1 over the circle, up; the lead-in; a 1.0 vent through the
    blind end). Raised dots (1.4 across, 0.5 high) on the plate beside each bore count it."""
    depth = {}
    for od in BARS:                                              # landing v2 (step 24, Spark 4 Dec): the deepest socket of each tube
        ds = sorted(s["depth"] for s in sockets if abs(s["tube_od"] - od) < 0.1)   # (the landing path's, the hardest slide)
        depth[od] = round(float(max(ds)), 1) if ds else (12.0 if od < 4 else 18.0)
    # plate, walls, between bores, the dots' strip. The plate is 3.5: on a 2.0 plate each lying bar's foot (plate + the 2.0 wall
    # under its bore) splits off at the gate's 2.4 neck depth and hangs on 78 mm2 of plate (81 needed); at 3.5 the plate holds
    # at every neck depth and the bars stand on it whole
    base_t, wall, gap, mark = 3.5, float(getattr(S, "LAND_WALL", 2.0) if getattr(S, "DEEP", False) else 2.0), 3.0, 9.0   # the landing
    # path's 3.0 wall round its deeper sockets (step 24), as the deepest sockets are built
    pitch = {od: 2 * ((BARS[od] + 6 * STEP + S.BORE_FLAT) / 2 + wall + 0.25) + gap for od in BARS}
    width = max(7 * pitch[od] for od in BARS) + 2.0
    solids, cuts, dots, rows_ = [], [], [], []

    def dots_at(x, y, n):                                        # n dots in two columns, 1.8 apart
        for k in range(n):
            cx, cy = x + (k % 2 - 0.5) * 1.8, y + (k // 2 - 1.5) * 1.8
            dots.append(G.cyl([cx, cy, base_t - 0.01], [cx, cy, base_t + 0.5], 0.7, seg=16))

    y = 0.0
    for od, lying, out_ in ((3.0, True, -1), (3.0, False, 0), (6.0, False, 0), (6.0, True, 1)):
        bores = [round(BARS[od] + STEP * k, 2) for k in range(7)]
        L = depth[od]
        if lying:
            rmax = (bores[-1] + S.BORE_FLAT) / 2
            hb = 2 * rmax + 2 * wall + 0.35                       # the bar's height: wall under the bore, 2.25 over its flat
            Lb = L + 2.0                                          # 2.0 blind end
            if out_ < 0:                                          # the front row: mouths at y 0, dots behind the blind end
                y0, y1, ym = 0.0, Lb, y + Lb + mark / 2
            else:
                y0, y1, ym = y + mark, y + mark + Lb, y + mark / 2
            for k, b in enumerate(bores):
                x = 1.0 + pitch[od] * (k + 0.5)
                r = (b + S.BORE_FLAT) / 2
                zc = base_t + wall + rmax
                solids.append(G.box([x - rmax - wall, y0, base_t - 0.01], [x + rmax + wall, y1, base_t + hb]))
                ya, yb = (y0 - 1.0, y0 + L) if out_ < 0 else (y1 - L, y1 + 1.0)       # the bore, from its floor out the mouth
                ym_ = y0 if out_ < 0 else y1                                           # the mouth's plane
                hw = max(r * (np.sqrt(2.0) - 1.0) - 0.1, 0.15)
                cuts.append(G.hull([G.cyl([x, ya, zc], [x, yb, zc], r, seg=32),
                                    G.box([x - hw, min(ya, yb), zc + r + 0.09], [x + hw, max(ya, yb), zc + r + 0.1])]))
                cuts.append(G.cyl([x, ym_ - out_ * S.CHAMFER, zc], [x, ym_ + out_ * 1.0, zc], r, r + S.CHAMFER + 1.0, seg=32))
                blind = (y0 + L, y1 + 1.0) if out_ < 0 else (y0 - 1.0, y0 + 2.0)        # the vent through the blind end
                cuts.append(G.cyl([x, blind[0], zc], [x, blind[1], zc], S.VENT_D / 2, seg=12))
                dots_at(x, ym, k + 1)
            y = max(y1, ym + mark / 2)
            rows_.append(dict(row=f"{od:g} mm, lying", bores=bores, cut_d=[round(b + S.BORE_FLAT, 2) for b in bores], depth=L,
                              note="cut as the build cuts a lying socket: BORE + 0.1, flat-topped teardrop up, lead-in, vent"))
        else:
            rmax = bores[-1] / 2 + wall
            yc = y + mark + rmax
            for k, b in enumerate(bores):
                x = 1.0 + pitch[od] * (k + 0.5)
                r = b / 2
                top = base_t + L
                solids.append(G.cyl([x, yc, base_t - 0.01], [x, yc, top], r + wall, seg=48))
                cuts.append(G.cyl([x, yc, base_t], [x, yc, top + 1.0], r, seg=48))
                cuts.append(G.cyl([x, yc, top - S.CHAMFER], [x, yc, top + 1.0], r, r + S.CHAMFER + 1.0, seg=48))
                cuts.append(G.cyl([x, yc, -1.0], [x, yc, base_t + 0.5], S.VENT_D / 2, seg=12))
                dots_at(x, y + mark / 2, k + 1)
            y = yc + rmax
            rows_.append(dict(row=f"{od:g} mm, standing", bores=bores, cut_d=bores, depth=L,
                              note="cut as the build cuts a standing socket: BORE, lead-in, vent through the floor"))
    plate = G.box([0.0, 0.0, 0.0], [width, y + 1.0, base_t])
    block = G.diff(G.union([plate] + solids + dots), cuts)
    return block, rows_, depth


# ---------------------------------------------------------------- the coupons
def build_coupons():
    a = json.load(open(ASSEMBLY)); F = json.load(open(FRAME))
    rows = {r["name"]: r for r in a["parts"]}
    nodes = {n: np.asarray(x, float) for n, x in zip(F["node_names"], F["nodes"])}
    p = S.P
    M = a["mounts"]
    socks = a["sockets"]["list"]
    sc = json.load(open(SCREWS)) if os.path.exists(SCREWS) else None
    C = p["CORE"]; cy, z0, z1 = C["y"], C["z0"], C["z1"]
    core = part_mesh(rows, "core"); core_m = to_mf(core)
    cb = core.bounds
    out = []

    # 00 socket clearance bars (fresh): first in the print list
    block, brows, depth = clearance_block(socks)
    out.append(dict(
        key="socket_clearance", name="Socket clearance bars (print first)", parent=None, material="pctg", solid=block, first=True,
        checks="Print it in the cage's own filament (plain PCTG) and settings. Scuff the tube ends as for gluing, then find, in "
               "each row, the smallest bore the tube slides into by hand to the bottom: that is BORE (design.py BORE: the "
               "standing rows set it; the lying rows show the +0.1 teardrop is enough). The dots count the bar: n dots = "
               "3.05 + 0.05 n (3 mm rows) or 6.05 + 0.05 n (6 mm rows).",
        mates="3.0 x 1.5 carbon tube (scuffed), 6 x 4 carbon tube (scuffed)",
        cut="built fresh: four rows of 7 bores, " + "; ".join(f"{r['row']} {r['bores'][0]:.2f} .. {r['bores'][-1]:.2f}, {r['depth']:g} deep"
                                                       for r in brows),
        layout="front to back: 3 mm lying (mouths at the front edge), 3 mm standing, 6 mm standing, 6 mm lying (mouths at the "
               "back edge); left to right 1 to 7 dots",
        measured=dict(rows=brows, socket_depth_mm=depth, build_bore=dict((f"{k:g}", v) for k, v in S.BORE.items()),
                      lying_plus=S.BORE_FLAT, chamfer=S.CHAMFER, vent_d=S.VENT_D),
        dims=[dim("carbon tube 3.0 x 1.5", "outside diameter", 3.0, SRC["tube3"], "spec", "scuffed it may come out 0.02 under"),
              dim("carbon tube 6 x 4", "outside diameter", 6.0, SRC["tube64"], "P")]))

    # 01 motor pad: pod 1's pad with every hole, the washer recesses and the tool paths under it (all of the pod inside the
    # pad's rim, down to the hub's bottom), and its steepest arm socket
    pod = part_mesh(rows, "motor pod 1"); pod_m = to_mf(pod)
    c = nodes["P0"]
    mlo, mhi = bought_box(rows, "motor 1 (ECO II 2004)")
    mc = (mlo + mhi) / 2
    pad_top = p["PROP_Z"] - p["MOTOR_H"]; pad_bot = pad_top - p["PAD_T"]
    ps = [s for s in socks if s["part"] == "motor pod 1"]
    s_ = min(ps, key=lambda s: s["axis"][2])
    u_ = np.asarray(s_["axis"], float); at = np.asarray(s_["at"], float)
    ro = s_["bore"] / 2 + 2.25
    sock = G.cyl(c - u_ * 1.0, at + u_ * (s_["depth"] + 1.0), ro + 0.5)
    hub_bot = float(pod.bounds[0][2]) - 1.0
    variants = [("down to the hub's bottom, the other sockets trimmed at the pad's rim",
                 intersect(pod_m, G.union([G.cyl([mc[0], mc[1], hub_bot], [mc[0], mc[1], pad_top + 1.0], p["PAD_R"] + 0.5), sock])))]
    for extra in (1.0, 2.0):
        variants.append((f"as above, the rim {p['PAD_R'] + 0.5 + extra:g}",
                         intersect(pod_m, G.union([G.cyl([mc[0], mc[1], hub_bot], [mc[0], mc[1], pad_top + 1.0], p["PAD_R"] + 0.5 + extra), sock]))))
    holes = []
    if sc:
        holes = [r for r in sc["motor_holes"]["table"] if r["hole"].startswith("motor 1 ")]
    pads = a.get("motor_pads", {}).get("pod 1", {})
    out.append(dict(
        key="motor_pad", name="Motor pad (pod 1)", parent="motor pod 1", material=p.get("POD_MAT", "pctg_cf"), variants=variants,
        checks="An ECO II 2004 sits flat on the pad; each of the four M2 x 6 SHCS goes up from below through its washer "
               "(6 x 0.5) and the pad into the motor's base. Check: the washer drops into its recess (6.6 across, 2.8 deep) "
               "flat on the pad's underside, the head clears the recess wall, and a 1.5 hex key reaches each head straight "
               "from below past the hub and its sockets (the build checks 4 across and 60 long). The shaft end clears the "
               "relief, and the 3.0 tube slides into the arm socket.",
        mates="EMAX ECO II 2004 motor, 4 x M2 x 6 SHCS, 4 x M2 washer 6 x 0.5, 1.5 hex key, 3.0 x 1.5 carbon tube",
        cut="the pad with its holes, recesses and shaft relief, everything of the pod inside the pad's rim down to the hub's "
            f"bottom ({{variant}}), and the steepest of the pod's {len(ps)} arm sockets ({s_['member']})",
        measured=dict(pattern_turned_deg=pads.get("pattern_deg"), plan_margin_mm=pads.get("plan_margin_mm"),
                      holes=[dict(hole=h["hole"], head_room_clear=h["head_room_clear"], path_clear_mm=h["path_clear_mm"],
                                  path_need_mm=h["path_need_mm"], pass_=h["pass_"]) for h in holes],
                      all_16_pass=None if not sc else sc["motor_holes"]["pass_"]),
        dims=[dim("EMAX ECO II 2004", "base screw pattern, 4 x M2 on a 12 x 12 square (16.97 diagonal)", 12.0, SRC["dimM"] + ", ECO II row", "spec"),
              dim("EMAX ECO II 2004", "base screw size (M2)", 2.0, SRC["dimM"], "spec"),
              dim("EMAX ECO II 2004", "thread depth in the motor base (M2 x 6 through 2.5 of pad and 0.5 of washer leaves 3.0)", 3.0,
                  "not published (maker check): measure the base's threads", "E"),
              dim("EMAX ECO II 2004", "boss or clip under the base (the pad's shaft relief O6.0)", 6.0, "not published: measure", "E"),
              dim("M2 x 6 SHCS", "head O3.8 x 2.0 (ISO 4762)", 3.8, SRC["hw"], "spec"),
              dim("M2 washer 6 x 0.5", "outside diameter (recess O6.6)", 6.0, SRC["hw"] + "; not bought yet", "E"),
              dim("carbon tube 3.0 x 1.5", f"outside diameter (socket bore {s_['bore']:.2f})", 3.0, SRC["tube3"], "spec")]))

    # 02 BODY STACK: the core's middle, floor to the FC's post tops, over the Radxa's length: its four 6 x 6 posts with their
    # pilots and webs, the heatsink's air, the FC's four O10 posts with the insert bores, the deck's windows over the Radxa's screws
    rbox = np.asarray(M["radxa"]["box"], float)
    flo, fhi = bought_box(rows, "FC MicoAir743 AIO")
    # Cut flat at the floor's underside, 4 (or 6) behind the Radxa and 6.5 (or more) ahead of it: 4 either side cut through a cross wall
    # in front (a 1.5 slice) and the posts' joint. The cut floor alone (2.0) splits from the posts and rails at the gate's 3.0
    # neck depth (in the core the tray's ribs and bars under it join them), so the coupon stands on a 2.0 base under the floor,
    # coupon only: nothing of the fit is below the floor.
    variants = []
    # (step 27: the pack 15.5 forward and the core giving way to it left a 2.0 slab on 1.5 necks at both ends; more ends tried.
    # The rear one: 6 behind the Radxa the cut leaves the cross wall at x -44.4 a 1 mm slab on necks (123 mm3 eroded apart, 4 Dec);
    # 4 behind it stops short of that wall)
    for xa_, xb_ in [(rbox[0][0] - b, rbox[1][0] + e) for b in (4.0, 6.0) for e in (6.5, 9.5, 3.5, 12.5, 15.5, 18.5)]:
        region = G.box([xa_, -cy - 1.0, z0], [xb_, cy + 1.0, flo[2] + 0.5])
        base = G.box([xa_, -cy, z0 - 2.0], [xb_, cy, z0 + 0.01])
        variants.append((f"x {xa_:g} to {xb_:g}, on a 2.0 base under the floor", G.union([intersect(core_m, region), base])))
    rad = M["radxa"]; fcm = M["fc"]
    out.append(dict(
        key="body_stack", name="Body stack: Radxa and FC (core)", parent="core", material="pctg", variants=variants, marked="body stack",
        checks="The Radxa Zero 3W (component side up, ports out of the -y side) sits on its four 6 x 6 posts and takes four "
               "M2.5 x 6 pan heads down through its holes into the 2.2 pilots, driven through the deck's windows; the "
               "Heatsink 5519A on it leaves %.1f of air under the FC's posts; the MicoAir743 sits on the four O10 posts at 25.5 "
               "x 25.5, an M3 heat-set insert in each (set with the iron first), four M3 x 8 from above. Check the ports clear "
               "the rail and the USB-C and microSD can be reached. The 2.0 base under the floor is the coupon's own (in the core "
               "the pack's tray hangs there)." % rad["air_over_heatsink_mm"],
        mates="Radxa Zero 3W + Heatsink 5519A, 4 x M2.5 x 6 pan head; MicoAir743 AIO, 4 x M3 x 8 SHCS, 4 x M3 heat-set insert (Ruthex)",
        cut="the core over the Radxa's length and a little more, rail to rail, from the floor to the FC's post tops ({variant})",
        measured=dict(radxa_holes=rad["holes"], radxa_board_underside_z=rad["board_underside_z"], radxa_posts=rad["posts"],
                      heatsink_air_mm=rad["air_over_heatsink_mm"], fc_posts=fcm["posts"], fc_pattern=fcm["pattern"]),
        dims=[dim("Radxa Zero 3W", "board 65 x 30, PCB 1.6", 65.0, SRC["dimH"] + " (Radxa STEP)", "spec"),
              dim("Radxa Zero 3W", "holes O2.82 (M2.5) on 57.85 x 22.85", 57.85, SRC["dimH"], "spec"),
              dim("Heatsink 5519A", "plate 55 x 19 x 2 and its pad (top 4.66 over the PCB as drawn)", 4.66,
                  "retailer listing (maker check: 5519A); thickness with the pad not published: measure", "E"),
              dim("MicoAir743 AIO", "mounting holes 25.5 x 25.5, O3 (M3)", 25.5, SRC["dimM"] + " and H (MicoAir spec)", "spec"),
              dim("MicoAir743 AIO", "board 36 x 36", 36.0, SRC["dimM"], "spec"),
              dim("MicoAir743 AIO", "grommets (none drawn: their height is not published)", None, SRC["dimM"] + " Q1", "E"),
              dim("M3 heat-set insert (Ruthex)", "O4.0 bore, 5.7 long", 4.0, "nox/parts-list.md (Ruthex, on hand)", "spec"),
              dim("M2.5 x 6 pan head", "head O4.5 x 1.6", 4.5, SRC["hw"], "E")]))

    # 03 flow drawer: the MTF-02P's drawer under the front of the floor (walls, lips, rear stop with the plug's slot, the tie's
    # slots) and the front plate's skin it hangs from
    fl = M["flow"]; fb = np.asarray(fl["box"], float)
    variants = []
    for zt in (z0 + 2.0, z0 + 3.0, z0 + 1.5):
        region = G.box([C["x1"] - 2.0, fb[0][1] - 3.5, fb[0][2] - 2.5], [fb[1][0] + 1.5, fb[1][1] + 3.5, zt])
        variants.append((f"cut at the front plate's outer 2.0 and {zt - z0:g} over the floor's underside", intersect(core_m, region)))
    out.append(dict(
        key="flow_drawer", name="Flow sensor drawer (core)", parent="core", material="pctg", variants=variants,
        checks="The MTF-02P slides in from the front, windows down, on the two 1.0 lips, until its SH1.0 plug end meets the rear "
               "stop with the plug's lead up through the stop's slot; one 2.5 mm zip tie through the two slots at the front end "
               "holds it. Check the windows are fully clear of the lips.",
        mates="MicoAir MTF-02P, its SH1.0-4P lead, one 2.5 mm zip tie",
        cut="the drawer, its stop and the floor and front plate it hangs from ({variant})",
        measured=dict(box=fl["box"], plug=fl["plug"]),
        dims=[dim("MicoAir MTF-02P", "board 21.6 x 16 x 6.5", 21.6, SRC["maker"] + " (MicoAir drawing)", "spec"),
              dim("MicoAir MTF-02P", "SH1.0-4P plug on the rear short edge, 1.0 overhang", 1.0,
                  "repo reading of the maker drawing (an image): measure", "E")]))

    # 04 strap tray front end and the XT60W pocket
    PM, ST = a["pack_mount"], p["STRAP"]
    X1 = PM["pack_box"]["max"][0]; zt_ = PM["pack_box"]["max"][2]
    zg = zt_ - ST["guide"]
    xw = a["xt60w"]; xlo, xhi = np.asarray(xw["box"][0], float), np.asarray(xw["box"][1], float)
    variants = []
    # 8 (or 12) over the floor's underside: lower, the side walls go and each corner guide hangs on the 2.0 floor alone (a neck
    # at the gate); 2.6 ahead of the pocket the cut falls in the gap before the next cross wall (3.5 sliced it to 1.0)
    # (4 Dec: with the pack 15.5 forward the rear cut 2.0 behind the front bar left a 1.1 wall at each side, y +-18.5; 3.0
    # behind it, or 1.0, cuts clear)
    for top, fr, rb in ((8.0, 2.6, 3.0), (8.0, 2.6, 1.0), (8.0, 2.6, 4.0), (12.0, 2.6, 3.0), (8.0, 2.6, 2.0)):
        region = G.box([X1 - ST["end_bar"] - rb, -cy - 3.0, min(zg, xlo[2]) - 2.5], [xhi[0] + fr, cy + 3.0, z0 + top])
        variants.append((f"cut {top:g} mm over the floor's underside and {rb:g} behind the front bar", intersect(core_m, region)))
    XW = p["XT60W"]
    out.append(dict(
        key="strap_tray_xt60w", name="Strap tray front end and XT60W pocket (core)", parent="core", material="pctg", variants=variants,
        checks="The pack's front end slides up between the two front corner guides (%.2f clear a side for the 32 wide pack, "
               "1.0 for the listing's 35.5) onto the ceiling bar with the 1 mm anti-slip strip on it; the 20 mm strap threads "
               "through the channel between the ribs (%.0f wide) over the bar; the XT60W (drone side) presses up into its "
               "pocket (0.2 a side) to the 2.0 lip, its leads up through the floor's slot, then is bonded (J-B Weld); the "
               "pack's XT60 plugs into it from below." % (ST.get("c_y", ST["c"]), 2 * ST["rib_y"][0]),
        mates="4S 1500 pack end, 20 mm hook-and-loop strap, 1 mm anti-slip strip, XT60W-M (drone side), the pack's XT60",
        cut="the core's underside from behind the front ceiling bar to past the XT60W pocket: the guides, the bar, the ribs and "
            "the channel, the pocket and its gussets, the floor over them and the side walls' foot ({variant})",
        measured=dict(xt60w_pocket=xw["box"], face_z=xw["face_z"], guide_gap_mm=ST.get("c_y", ST["c"]),
                      guides_apart_mm=round(2 * (PM["pack_box"]["max"][1] + ST.get("c_y", ST["c"])), 2), channel_mm=2 * ST["rib_y"][0]),
        dims=[dim("4S 1500 pack", "width (between the guides)", PM["pack_box"]["max"][1] * 2,
                  SRC["dimA"] + " 70 x 32 x 33 (P); the Zeee listing (Amazon B07Y68JX7H) 70 x 35.5 x 36.5, 176.7 g", "P",
                  "the listing's is 3.5 wider: the guides take both"),
              dim("4S 1500 pack", "height (strip to the strap under it)", p["PACK"]["H"], SRC["dimA"] + " (P); listing 36.5", "P"),
              dim("hook-and-loop strap", "width", ST["w"], "design.py STRAP; to buy, no listing picked yet", "E"),
              dim("hook-and-loop strap", "thickness (the channel's depth over the bar)", ST["s_t"], "design.py STRAP; not measured", "E"),
              dim("XT60W-F", "housing 20.2 x 15.5 x 8.1, pair 33.0", XW["L"], SRC["maker"] + " (Amass XT60W manual)", "spec"),
              dim("XT60W-M (drone side)", "housing (taken as the -F's 20.2 x 15.5 x 8.1)", XW["L"], "not published (maker check): measure", "E")]))

    # 05 core rear: the UBEC's tray, the light switch's pocket under it and the XR2's sleeve inside the rear plate
    ub = np.asarray(M["ubec"]["box"], float); sw = np.asarray(M["switch"]["box"], float); xr = np.asarray(M["xr2"]["cavity"], float)
    lo_ = np.minimum(np.minimum(ub[0], sw[0]), xr[0]); hi_ = np.maximum(np.maximum(ub[1], sw[1]), xr[1])
    variants = []
    for gx in (2.5, 3.0, 2.2):
        region = G.box([lo_[0] - gx, -16.5, lo_[2] - 3.5], [hi_[0] + gx, 16.5, max(hi_[2], ub[1][2] + 2.5) + 0.5])
        variants.append((f"{gx:g} round the three pockets", intersect(core_m, region)))
    out.append(dict(
        key="core_rear", name="Core rear: UBEC tray, switch and XR2 (core)", parent="core", material="pctg", variants=variants,
        checks="The UBEC lies flat in the open tray off the rear plate (0.15 a side, on a strip of foam tape) and two 2.5 mm zip "
               "ties go round its rear end through the floor's four slots; the light switch presses up into its pocket with its lever out "
               "the back slot; the XR2 Nano drops upright into its sleeve and snaps under the two 0.6 lips, its tower antenna "
               "standing free toward the rear plate's slot.",
        mates="ZTW UBEC 8A G2 (or the 5 V 5 A UBEC on hand), the light switch, RadioMaster XR2 Nano, 2 x 2.5 mm zip ties",
        cut="the rear plate and the tray, pocket and sleeve on it ({variant})",
        measured=dict(ubec=M["ubec"]["box"], switch=M["switch"]["box"], xr2=M["xr2"]["cavity"]),
        dims=[dim("UBEC 5 V", "48 x 22 x 7, 14 g", 48.0, M["ubec"]["src"] + "; the parts list's on-hand UBEC is not named: measure", "E"),
              dim("light switch", "body 4 x 8 x 4.5", 4.0, "not named (E)", "E"),
              dim("RadioMaster XR2 Nano", "16 x 12 x 6 with the tower antenna", 16.0, SRC["maker"] + " (RadioMaster)", "spec")]))

    # 06 12 V step-down pocket on the front plate
    bb = np.asarray(M["buck"]["box"], float)
    variants = []
    for gx in (2.0, 3.0):
        region = G.box([C["x1"] - gx, bb[0][1] - 3.0, bb[0][2] - 2.5], [bb[1][0] + 3.0, bb[1][1] + 3.0, bb[1][2] + 0.5])
        variants.append((f"the front plate's outer {gx:g}", intersect(core_m, region)))
    out.append(dict(
        key="buck_pocket", name="12 V step-down pocket (core)", parent="core", material="pctg", variants=variants,
        checks="The 12 V step-down drops into its open-top pocket on the front plate (0.15 a side), one zip tie over it. Only "
               "needed if the FC has no 12 V pad.",
        mates="Mini-360 class 12 V step-down (to buy), one 2.5 mm zip tie",
        cut="the pocket and the front plate's skin under it ({variant})",
        measured=dict(box=M["buck"]["box"]),
        dims=[dim("12 V step-down", "17 x 11 x 4 (Mini-360 class)", 17.0, "not bought: E", "E")]))

    # 07 / 08 rear joint: one strut's lap (the rear foot's outer tongue, the core's inner tongue with its two insert bores). Step 23
    # (rods back where lighter) put 6 x 4 tubes in node B3's and the core's CQ sockets in place of the lapped struts: no rear foot, so
    # no lap coupons (DEFAULT, 3 Dec: the tube's 6.2 socket bore is coupon 00's 6 mm row, as every 6 mm socket); the numbers after close up
    if "rear foot B3" in rows and a.get("rear_foot"):
        R = p["REAR_PRINTED"]; jt = a["rear_foot"]["joints"][0]
        b = nodes[R["node"]]; q = nodes[jt["tie"]]
        L = float(np.linalg.norm(q - b)); u = (q - b) / L
        ez = np.array([0.0, 0.0, 1.0]) - u * u[2]; ez /= np.linalg.norm(ez)
        n_in = np.asarray(jt["n_in"], float)
        d0, d1 = jt["lap"]; ts, tc, hw = jt["strut_tongue_mm"], jt["core_tongue_mm"], jt["width_mm"] / 2
        foot_m = to_mf(part_mesh(rows, "rear foot B3"))
        variants = []
        # inward (+n_in) only to 0.5 past the bar's face: the other strut (B3-CQr) leaves the same foot, its axis 0.345 x the
        # distance along inward of this one's, so a wider box or a start more than 12 behind the lap takes a sliver of it (a neck)
        for back in (12.0, 10.0, 9.0):
            region = obox(b, u, n_in, ez, [d0 - back, -(ts + tc) / 2 - 6.0, -hw - 6.0], [d1 + 1.0, 5.5, hw + 6.0])
            variants.append((f"{back:g} of the strut behind the lap", intersect(foot_m, region)))
        out.append(dict(
            key="rear_joint_strut", name=f"Rear joint: strut tongue (rear foot, {jt['tie']} side)", parent="rear foot B3",
            material="pctg", variants=variants,
            checks="The strut's tongue lies on the core's tongue (coupon {#rear_joint_core}) with 0.1 between their faces, the "
                   "two 3.4 holes over the two inserts; two M3 x 10 SHCS from outside pull them together. Check the screws "
                   "bottom in the inserts before the heads, and the lap has no rock.",
            mates="core tongue (coupon {#rear_joint_core}), 2 x M3 x 10 SHCS",
            cut="the strut's tongue and its taper and the bar behind it ({variant})",
            measured=dict(joint=jt),
            dims=[dim("M3 x 10 SHCS", "head O5.5 x 3.0", 5.5, SRC["hw"], "spec")]))
        variants = []
        for fwd in (11.0, 12.0, 10.0):
            # inward only to 0.45 past the tongue's face: further in, the box takes a corner of the core's other tongue (a second body)
            region = obox(b, u, n_in, ez, [d0 - 1.0, -(ts + tc) / 2 - 1.0, -hw - 1.0], [L - fwd, 7.0, hw + 1.0])
            variants.append((f"the tongue to {fwd:g} short of {jt['tie']}", intersect(core_m, region)))
        out.append(dict(
            key="rear_joint_core", name=f"Rear joint: core tongue ({jt['tie']} side)", parent="core", material="pctg", variants=variants,
            checks="Two M3 heat-set inserts (Ruthex, O4.0 through pilots) set flush with the iron; the strut's tongue (coupon "
                   "{#rear_joint_strut}) bolts on with two M3 x 10. Pull the pair apart by hand: nothing moves.",
            mates="strut tongue (coupon {#rear_joint_strut}), 2 x M3 heat-set insert, 2 x M3 x 10 SHCS",
            cut="the core's tongue from the lap's start to short of the lug ({variant})",
            measured=dict(joint=jt),
            dims=[dim("M3 heat-set insert (Ruthex)", "O4.0 bore, 5.7 long", 4.0, "nox/parts-list.md (Ruthex, on hand)", "spec")]))

    # CAMERA: the head frame and the camera cradle, whole (both are all mounting feature): one coupon, two files on one plate
    hd = M["head"]
    cradle = part_mesh(rows, "camera cradle")
    clo, chi = bought_box(rows, "camera Arducam 12MP (metal case)")
    cam = p["CAM"]
    camdims = [dim("Arducam B030401 (metal case)", "case 36 x 36 x 19.5 (the rails 0.6 a side)", cam["W"], "not published (maker check): measure", "E"),
               dim("Arducam B030401 (metal case)", "the case's two side screws (rail slots at 5..12 from its back)", None, "not published: measure", "E"),
               dim("Arducam B030401", "board 32 x 32 x 1.6", 32.0, SRC["maker"] + " (Arducam)", "spec")]
    sgdims = [dim("DORHEA SG90 (B0DFKPVRC2)", "body 22.8 x 12.5, ears 27.7 apart (pilots slotted +-0.5)", hd["sg90"]["holes"], SRC["head"], "E"),
              dim("DORHEA SG90", "ear tabs at 6.0 .. 8.5 under the output face", 8.5, SRC["head"], "E"),
              dim("SG90 horn (single arm)", "hub O7, arm 6.6 x 1.5 to r 16, 4.2 off the output face", 16.0, SRC["head"], "E")]
    out.append(dict(
        key="head", name="Head: frame (saddle) + camera cradle, round the DORHEA SG90 and the Arducam", parent="head frame",
        material="pctg", marked="camera",
        pieces=[("frame", to_mf(part_mesh(rows, "head frame")), "head frame"), ("cradle", to_mf(cradle), "camera cradle")],
        checks="One coupon, two files on one plate, both whole parts (all mounting feature). The frame: the DORHEA SG90 "
               "(Amazon B0DFKPVRC2, the one Spark bought) sits against the two ear bosses with its shaft on the tilt axis and two "
               "of its bag's ear self-tappers go -y into the 1.6 pilots (slotted +-0.5 for clones 27.2 to 28 apart); the 6 x 4 "
               "boom and the two 3.0 truss tubes slide into their sockets. The cradle: with the horn on the spline (its own centre "
               "screw, on the bench) and its arm pointing down, the cradle goes down over the servo, the horn's arm into the +y "
               "arm's channel, two M1.6 x 6 self-tappers from +y into it; the M3 x 6 from -y through the idler boss into the "
               "frame's 3.3 journal. The Arducam case slides in between the rails (0.6 a side) under the bar until its back meets "
               "the arms' front ends, its two side screws through the rails' slots. Nod it by hand -20 (down) to +45 (up): nothing touches.",
        mates="DORHEA SG90 with its horn and bag screws (ears, horn centre, 2 x M1.6 x 6), Arducam B030401 in its metal case, "
              "M3 x 6 SHCS (idler), 6 x 4 tube (boom), 3.0 x 1.5 tube (truss)",
        cut="the whole frame and the whole cradle (both are all mounting feature)",
        measured=dict(tilt_axis=hd["tilt_axis"], ear_holes_z=hd["ear_holes_z"], horn_screws_z=hd.get("horn_screws_z"),
                      horn_arm=hd.get("horn_arm", "up"), nod_deg=hd["nod_deg"], nod_sweep_mm3=hd.get("nod_sweep_mm3"),
                      rails_apart_mm=round(2 * (MT.SO - 2.0), 2), case_width_mm=round(float(chi[1] - clo[1]), 2),
                      servo="DORHEA SG90, Amazon B0DFKPVRC2 (2 pack), Spark 3 Dec; his v5 note and the parts list name a Miuzei "
                            "B0FGQ432JP (CHECK)"),
        dims=sgdims + camdims + [dim("M1.6 x 6 self-tapping", "the horn's screws (bag)", 1.6, "the SG90's bag (E)", "E"),
                                 dim("carbon tube 6 x 4", "outside diameter (socket bore 6.2)", 6.0, SRC["tube64"], "P"),
                                 dim("carbon tube 3.0 x 1.5", "outside diameter (socket bore 3.2)", 3.0, SRC["tube3"], "spec")]))

    # 11 LED clip (all four are this file or its mirror's twin); step 27's LED strips are taped on (NOT_MADE)
    out.append(dict(
        key="led_clip", name="LED clip (whole part)", parent="LED clip left 1", material="pctg",
        solid=to_mf(part_mesh(rows, "LED clip left 1")) if "LED clip left 1" in rows else None,
        checks="The C-clip snaps onto a 3.0 tube (bore %.2f) and the usmile LED (O11 x 26) pushes into its ring (O11.3, 2.0 "
               "wall), lens forward; a drop of CA holds it if it turns." % ((M.get("leds") or {}).get("at") or [{}])[0].get("clip_bore", 0.0),
        mates="usmile 12 V 1.5 W LED (O11 x 26), 3.0 x 1.5 carbon tube",
        cut="the whole part",
        dims=[dim("usmile LED head light", "O11 x 26, 5 g", 11.0, SRC["maker"] + " (usmile listing)", "E"),
              dim("carbon tube 3.0 x 1.5", "outside diameter", 3.0, SRC["tube3"], "spec")]))
    out = [c for c in out if not ("solid" in c and c["solid"] is None)]   # only a coupon whose part is gone (the LED clips, step 27)

    # 12 / 13 a bumper node and its dome from this build: the node that the most domes' file is used by
    dome_rows = [r for r in a["parts"] if r["name"].startswith("dome ")]
    count = {}
    for r in dome_rows:
        count.setdefault(os.path.basename(r["mesh"]), []).append(r["name"][5:])
    fname, nodes_ = max(count.items(), key=lambda kv: len(kv[1]))
    n = nodes_[0]
    g_ = a["domes"][n]
    if "raised PCTG face" in str(g_.get("kind", "")):          # step 25 (landing v2): the raised face and its full dome
        from duet.scout import faces as FC
        fd = FC.dims(FC.spec())
        out.append(dict(
            key="bumper_node", name=f"Bumper node {n} (whole part)", parent=f"node {n}", material="pctg",
            solid=to_mf(part_mesh(rows, f"node {n}")),
            checks=("Set the Ruthex M3 x 5.7 insert in the %.1f x %g pilot under the dish floor with the iron, flush with the floor. "
                    "Slide the tubes in dry (by hand) to the bottom of each socket. Set the dome (coupon {#bumper_dome}) in the dish, "
                    "its hole round the PCTG ring; the 12 x 1 washer and the M3 x 8 button head down the counterbore with a 2.0 key "
                    "until the washer lands on the ring. No glue." % (fd["PILOT_D"], fd["PILOT_L"])),
            mates="dome (coupon {#bumper_dome}), M3 x 8 button (ISO 7380), M3 washer 12 x 1, Ruthex M3 x 5.7 insert, 3.0 x 1.5 tubes",
            cut="the whole part",
            measured=dict(screw=g_.get("screw"), z_f_mm=g_.get("z_f"), crown_mm=g_.get("crown"), stroke_mm=g_.get("stroke")),
            dims=[dim("Ruthex M3 x 5.7 heat-set insert", "in a %.1f x %g pilot" % (fd["PILOT_D"], fd["PILOT_L"]), 5.7,
                      "duet/bumpers/interface.json (on hand, nox/parts-list.md)", "P"),
                  dim("M3 x 8 button (ISO 7380)", "head O5.7 x 1.65, 2.0 key", 5.7, SRC["hw"], "spec"),
                  dim("M3 washer 12 x 1", "outside diameter", 12.0, "duet/bumpers/interface.json (E)", "E")]))
        out.append(dict(
            key="bumper_dome", name=f"Bumper dome R {g_['R']:g} (as node {n})", parent=f"dome {n}",
            material=p.get("DOME_MAT", "tpu_foam"), solid=to_mf(part_mesh(rows, f"dome {n}")), mass_printed_g=g_["mass"],
            checks="Prints crown up on its own flat bottom, every underside at 45 deg, no supports; sits in coupon "
                   "{#bumper_node}'s dish round its ring.",
            mates="bumper node (coupon {#bumper_node})",
            cut=f"the print file itself ({fname}, used by {len(nodes_)} nodes: {', '.join(nodes_)}); a stand-in from the face spec's "
                "ring numbers until duet/bumpers draws the dome",
            print_note=f"foaming TPU printed unfoamed (about 190 C), gyroid {100 * g_.get('rho', 0.25):.0f} %: {g_['mass']:.2f} g with "
                       "its screw, washer and insert (the bumper model, E)",
            dims=[]))
        return out, rows, a
    out.append(dict(
        key="bumper_node", name=f"Bumper node {n} (whole part)", parent=f"node {n}", material="pctg",
        solid=to_mf(part_mesh(rows, f"node {n}")),
        checks="Set the M2 brass insert (3.0 long) in the boss's 3.2 x 4.0 pilot with the iron, flush. Slide the tubes in dry "
               "(by hand). Push the dome (coupon {#bumper_dome}) on along its axis, the collars up its slots; washer and M2 x 4 "
               "button head down the counterbore with a 1.3 key until the washer lands on the PCTG face. No glue.",
        mates="dome (coupon {#bumper_dome}), M2 x 4 button (ISO 7380), M2 washer 8 x 0.6, M2 brass insert 3.0, 3.0 x 1.5 tubes",
        cut="the whole part",
        measured=dict(screw=g_.get("screw"), sink_mm=g_.get("sink"), stroke_mm=g_.get("stroke"), crown_mm=g_.get("crown")),
        dims=[dim("M2 brass heat-set insert", "3.0 long, in a 3.2 x 4.0 pilot", 3.0, "duet/bumpers/STUDY.md (E)", "E"),
              dim("M2 x 4 button (ISO 7380)", "head O3.5 x 1.3, 1.3 key", 3.5, SRC["hw"], "spec"),
              dim("M2 washer 8 x 0.6", "outside diameter", 8.0, "duet/bumpers/STUDY.md (E)", "E")]))
    out.append(dict(
        key="bumper_dome", name=f"Bumper dome R {g_['R']:g}, {g_['th']:g} deg (as node {n})", parent=f"dome {n}",
        material=p.get("DOME_MAT", "tpu_foam"), solid=to_mf(part_mesh(rows, f"dome {n}")), mass_printed_g=g_["mass"],
        checks="Prints crown up on its foot with no supports; slides onto coupon {#bumper_node} along its axis.",
        mates="bumper node (coupon {#bumper_node})",
        cut=f"the print file itself ({fname}, used by {len(nodes_)} nodes: {', '.join(nodes_)})",
        print_note=f"foaming TPU printed unfoamed (about 190 C), gyroid {100 * g_.get('rho', 0.25):.0f} %: {g_['mass']:.2f} g with "
                   "its screw, washer and insert (the bumper model)",
        dims=[]))
    return out, rows, a


NOT_MADE = [
    ("Radxa microSD and USB-C", "reached from the -y side over the rail (coupon {#body_stack} shows it); no coupon of their own"),
    ("LED strips (step 27)", "12 V strips taped along the front diagonal rods (T0-B7, T6-B7); nothing printed holds a strip"),
    ("Leads and ties", "the LEDs', the camera's USB, the SG90's and the UBEC's leads run along rods and the boom on 2.5 mm zip "
     "ties (E): nothing printed to test"),
]


def hardware(a):
    """the hardware list from the build's own count (assembly 'hardware'), with where each stands (nox/parts-list.md, Spark)"""
    hw = a.get("hardware") or {}
    counts = dict(hw.get("counts") or {})
    for k, v in (hw.get("in_domes") or {}).items():
        counts[k] = counts.get(k, 0) + v
    stand = {
        "M2 x 6 SHCS": ("CHECK on hand", "nox/parts-list.md 'M2 / M3 screws ... on hand' (length not recorded); the motors' own bag may hold M2 x 6"),
        "M2 x 6 washer 6 x 0.5": ("to buy", "not in the parts list"),
        "M2.5 x 6 pan head": ("CHECK on hand", "nox/parts-list.md row 'M2.5 x 6 ... on hand / CHECK'"),
        "M3 x 10 SHCS": ("on hand", "nox/parts-list.md 'M3 screws ... on hand'"),
        "M3 x 8 SHCS": ("on hand", "the FC kit's"),
        "M3 x 6 SHCS": ("on hand", "nox/parts-list.md 'M3 screws ... on hand' (length CHECK)"),
        "M3 heat-set insert": ("on hand", "nox/parts-list.md (Ruthex M3, on hand)"),
        "SG90 ear self-tapper (bag)": ("on hand", "the DORHEA SG90's bag (Spark bought it)"),
        "SG90 horn screw (bag)": ("on hand", "the SG90's bag"),
        "M1.6 x 6 self-tapping": ("on hand", "the SG90's bag (the horn screws)"),
        "M2 x 4 camera side screw": ("CHECK", "the Arducam case's own screws (not published)"),
        "M2 x 4 button (ISO 7380)": ("to buy", "duet/bumpers/STUDY.md: 12 on the Scout"),
        "M2 washer 8 x 0.6": ("to buy", "duet/bumpers/STUDY.md"),
        "M2 brass insert 3.0": ("to buy", "duet/bumpers/STUDY.md (only M3 / M5 inserts on hand)"),
        "2.5 mm zip tie": ("CHECK on hand", "nox/parts-list.md '2.5 mm cable ties ... to buy (CHECK on hand)'"),
    }
    items = [dict(item=k, qty=v, status=stand.get(k, ("CHECK", "not in the parts list"))[0], note=stand.get(k, ("", ""))[1])
             for k, v in counts.items()]
    items += [
        dict(item="J-B Weld Original (rods in sockets, the XT60W in its pocket)", qty=1, status="CHECK", note="not in the parts list"),
        dict(item="20 mm hook-and-loop strap, 450 (E)", qty=2, status="to buy", note="nox/parts-list.md"),
        dict(item="1 mm anti-slip strip", qty=1, status="to buy", note="E"),
        dict(item="double-sided foam tape, a 40 x 20 strip", qty=1, status="CHECK", note="the UBEC in its tray (E); not in the parts list"),
        dict(item="DORHEA SG90 (Amazon B0DFKPVRC2, 2 pack)", qty=1, status="on hand", note="Spark 3 Dec: the one he bought (his v5 note and the parts list name a Miuzei B0FGQ432JP: CHECK)"),
        dict(item="Arducam 12MP USB B030401, metal case", qty=1, status="on hand", note="Spark 3 Dec"),
        dict(item="usmile 12 V 1.5 W LED O11 x 26", qty=4, status="CHECK", note="the lights Spark named; not in the parts list"),
        dict(item="12 V step-down, Mini-360 class", qty=1, status="to buy", note="only if the FC has no 12 V pad"),
        dict(item="light switch (not named)", qty=1, status="to buy", note="4 x 8 x 4.5 body (E)"),
        dict(item="Heatsink 5519A", qty=1, status="CHECK", note="retailer listing"),
        dict(item="XT60W-M (drone side)", qty=1, status="CHECK", note="not in the parts list"),
        dict(item="carbon tube 3.0 x 1.5 x 300 pultruded", qty="the cut list (duet/results/scout_cutlist.md)", status="CHECK",
             note="Spark 3 Dec: resized to 3 mm"),
        dict(item="carbon tube 6 x 4", qty="the cut list", status="to buy", note="nox/parts-list.md"),
    ]
    return dict(grams_counted=hw.get("grams"), items=items)


def readme(coupons, findings, not_made, num, hw, study):
    L = ["# Duet Scout fit-test coupons", "",
         "Small prints that check each bought part, tube and bumper fits its drawn mount before the full parts are printed "
         "(Spark, 3 Dec). Built by `python3 -m duet.scout.coupons` from the current build (the assembly and its meshes): "
         "rerun it after the build changes and every coupon follows. Most are cut straight out of the part's own print file, "
         "so they are exactly the drawn geometry. Every file reads PASS on `python3 nox/solid_check.py` as written. Masses "
         "are mesh volume x the material's density (duet/lib/materials.py); print times are E (duet/tests/printability.py's "
         "rate).", "",
         f"**Body stack: coupon {num.get('body_stack', '?')}. Camera and SG90: coupon {num.get('head', '?')} (the head's "
         "frame and cradle, two files on one plate). Print coupon 00 first.**", ""]
    hd = next((c for c in coupons if c["key"] == "head"), None)
    if hd:
        L += ["**Servo:** " + hd["measured"]["servo"] + ". Its sizes are from Spark's v5 head library, not the maker (E): "
              + "; ".join(f"{d['dimension']} ({d['part']})" for d in hd["dims"] if d["tag"] == "E" and "SG90" in d["part"])
              + ". The ear pilots are slotted +-0.5 so a clone 27.2 to 28 apart still fits.", ""]
    L += ["## Coupons", "",
         "| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for c in coupons:
        mk = f" **[{c['marked']}]**" if c.get("marked") else ""
        L.append(f"| {c['num']} | `{c['file']}` | {c['name']}{mk} | {c['checks']} | {c['mates_with']} | {c['material_label']} | "
                 f"{' and '.join(' x '.join(f'{v:.1f}' for v in sz) for sz in c.get('print_sizes_mm', [c['print_size_mm']]))} | {c['mass_g']:.1f}"
                 f"{' (' + format(c['mass_printed_g'], '.1f') + ' printed)' if c.get('mass_printed_g') else ''} | {c['solid_check']} | "
                 f"{'yes' if c['confirmed'] else 'no'} |")
    L += ["", "Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec). "
          "Every number with its source is in `coupons.json` (`dims`).", "",
          "## Print order", "",
          "00 first (its answer sets the bores of every other print), then the rest fastest first.", "",
          "| Order | # | Coupon | Material | Time min (E) | Down on the bed |", "|---|---|---|---|---|---|"]
    order = sorted(coupons, key=lambda c: (not c.get("first"), c["print_time_min_E"]))
    for j, c in enumerate(order):
        L.append(f"| {j + 1} | {c['num']} | {c['name']} | {c['material_label']} | {c['print_time_min_E']:.0f} | {c['orientation']} |")
    L += ["", "Pairs to print together: " + ", ".join(f"{num[x]} + {num[y]} ({w})" for x, y, w in (
              ("rear_joint_strut", "rear_joint_core", "the rear joint"),
              ("bumper_node", "bumper_dome", "a bumper")) if x in num and y in num) + ". "
          f"PCTG-CF ({num['motor_pad']}) needs the hardened nozzle; the dome ({num['bumper_dome']}) is foaming TPU printed "
          "unfoamed (about 190 C).", "",
          "## The bumper study's own coupons (kept)", "",
          "Made by duet/bumpers/finalize.py (`duet/bumpers/coupons/`, its README has the print and fit notes); the build's "
          f"own node and dome are coupons {num['bumper_node']} and {num['bumper_dome']}.", "",
          "| File | Solid check |", "|---|---|"]
    L += [f"| `duet/bumpers/coupons/{s['file']}` | {s['solid_check']} |" for s in study]
    L += ["", "## Measure these (not published, or not measured)", "",
          "Each row is a bought-part number a coupon depends on that nobody has measured and no maker publishes (tag E). "
          "Measure the part, then the coupon tells you whether the mount is right.", "",
          "| Part | Dimension | Value we used (mm) | Why it is unconfirmed | Coupons |", "|---|---|---|---|---|"]
    seen = {}
    for c in coupons:
        for d in c["dims"]:
            if d["tag"] in CONFIRMED_TAGS:
                continue
            k = (d["part"], d["dimension"])
            seen.setdefault(k, [d, []])[1].append(c["num"])
    for (part, dimension), (d, cs) in seen.items():
        v = "none drawn" if d["value_mm"] is None else f"{d['value_mm']:g}"
        src_ = d["source"] if re.search(r"\(?\b%s\)?\s*$" % re.escape(d["tag"]), d["source"]) else f"{d['source']} ({d['tag']})"
        L.append(f"| {part} | {dimension} | {v} | {src_} | {', '.join(cs)} |")
    L += ["", "## Hardware", "",
          f"From the build's own screw list (the assembly's `hardware`: {hw['grams_counted']} g counted outside the bumpers) and "
          "the bumpers; status from nox/parts-list.md and Spark's messages.", "",
          "| Item | Qty | Status | Note |", "|---|---|---|---|"]
    L += [f"| {h['item']} | {h['qty']} | {h['status']} | {h['note']} |" for h in hw["items"]]
    L += ["", "## Found while making these", ""]
    L += [f"- {f}" for f in findings]
    L += ["", "## Not made", ""]
    L += [f"- **{w}:** {why}." for w, why in not_made]
    L += ["", "## Layout notes (no picture)", ""]
    for c in coupons:
        L.append(f"- **{c['num']} {c['name']}:** {c['cut']}." + (f" {c['layout']}." if c.get("layout") else "")
                 + (f" {c['print_note']}." if c.get("print_note") else ""))
    return "\n".join(L) + "\n"


def piece_row(c, num, rows, parent_down):
    """a coupon of several whole parts (one plate, one file each): each oriented, solid-checked and timed on its own"""
    files, sizes, mass, tmin, verdicts, infos, orient_ = [], [], 0.0, 0.0, [], {}, []
    for sfx, solid, parent in c["pieces"]:
        fn = f"{num[c['key']]}_{c['key']}_{sfx}.stl"
        t = to_tm(solid)
        pd_ = rows.get(parent, {}).get("print_down")
        m, n_down, area = orient(t, np.asarray(pd_, float) if pd_ else None)
        m.export(os.path.join(OUT, fn))
        v, info = solid_check(os.path.join(OUT, fn))
        if parent not in parent_down:
            parent_down[parent] = np.asarray(pd_, float) if pd_ else down_face(part_mesh(rows, parent))[0]
        same = bool(np.dot(parent_down[parent], n_down) > 0.999)
        g = abs(float(m.volume)) * MATS.rho(c["material"])
        files.append(fn); sizes.append([round(float(q), 1) for q in m.extents]); verdicts.append(v); infos[fn] = info
        mass += g
        tmin += print_time_min(m)[0]
        orient_.append(f"{sfx}: " + ("as the full part prints" if same else "differs from the full part's own pick") + f" ({area:.0f} mm2 face)")
        print(f"{fn:40s} {v}  {g:6.2f} g  {sizes[-1]}", flush=True)
    dims = c["dims"]
    row = dict(num=num[c["key"]], key=c["key"], file=" + ".join(files), files=files, name=c["name"], checks=c["checks"],
               mates_with=c["mates"], material=c["material"], material_label=MATS.MAT.get(c["material"], {}).get("label", c["material"]),
               print_size_mm=sizes[0], print_sizes_mm=sizes, mass_g=round(mass, 2),
               print_time_min_E=round(tmin - (len(files) - 1) * PLATE_MIN, 1),        # one plate
               solid_check="PASS" if all(v == "PASS" for v in verdicts) else "FAIL", solid_check_info=infos,
               cut_from=", ".join(q[2] for q in c["pieces"]), cut=c["cut"], dims=dims,
               confirmed=all(d["tag"] in CONFIRMED_TAGS for d in dims), orientation="; ".join(orient_))
    for k in ("measured", "layout", "print_note", "marked", "first"):
        if k in c:
            row[k] = c[k]
    return row


def main():
    os.makedirs(OUT, exist_ok=True)
    coupons, rows, a = build_coupons()
    num = {c["key"]: f"{i:02d}" for i, c in enumerate(coupons)}
    fill = lambda t: t if not isinstance(t, str) else re.sub(r"\{#(\w+)\}", lambda mo: num.get(mo.group(1), "?"), t)
    for c in coupons:
        for k in ("name", "checks", "mates", "cut"):
            c[k] = fill(c[k])
    keep = {f"{num[c['key']]}_{c['key']}.stl" for c in coupons if not c.get("pieces")}
    keep |= {f"{num[c['key']]}_{c['key']}_{sfx}.stl" for c in coupons for sfx, _, _ in c.get("pieces", [])}
    for f_ in os.listdir(OUT):
        if f_.endswith(".stl") and f_ not in keep:
            os.remove(os.path.join(OUT, f_))
    parent_down = {}
    res = []
    for c in coupons:
        if c.get("pieces"):
            res.append(piece_row(c, num, rows, parent_down))
            continue
        fn = f"{num[c['key']]}_{c['key']}.stl"
        path = os.path.join(OUT, fn)
        tried = []
        whole_down = None                         # a whole part prints as the part does (its print_down), not on its own pick
        if c["parent"] and c.get("cut") == "the whole part":
            pd0 = rows.get(c["parent"], {}).get("print_down")
            whole_down = np.asarray(pd0, float) if pd0 else None
        for label, solid in c.get("variants") or [(None, c["solid"])]:   # the first cut that passes the gate is kept
            t = to_tm(solid)
            m, n_down, area = orient(t, down=whole_down)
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
                pr = rows.get(c["parent"], {})
                pd_ = pr.get("print_down")
                parent_down[c["parent"]] = np.asarray(pd_, float) if pd_ else down_face(part_mesh(rows, c["parent"]))[0]
            same = bool(np.dot(parent_down[c["parent"]], n_down) > 0.999)
        tmin, sup = print_time_min(m)
        mat = c["material"]
        if "mass_printed_g" in c:                     # infilled print (the dome): time from what is laid down, no support
            tmin = c["mass_printed_g"] / MATS.rho(mat) / RATE_MM3_S / 60.0 + PLATE_MIN
        dims = c["dims"]
        row = dict(num=num[c["key"]], key=c["key"], file=fn, name=c["name"], checks=c["checks"], mates_with=c["mates"], material=mat,
                   material_label=MATS.MAT.get(mat, {}).get("label", mat), print_size_mm=[round(float(v), 1) for v in m.extents],
                   mass_g=round(abs(float(m.volume)) * MATS.rho(mat), 2), print_time_min_E=round(tmin, 1),
                   solid_check=verdict, solid_check_info=info, cut_from=c["parent"] or "built fresh", cut=c["cut"],
                   down_face_normal_assembly=[round(float(v), 3) for v in n_down], down_face_mm2=round(area, 1),
                   same_down_face_as_full_part=same, dims=dims,
                   confirmed=all(d["tag"] in CONFIRMED_TAGS for d in dims))
        for k in ("measured", "mass_printed_g", "layout", "print_note", "marked", "first"):
            if k in c:
                row[k] = c[k]
        if c.get("variants") and len(tried) > 1:
            row["cuts_tried"] = tried
        row["orientation"] = ("as the full part prints" if same else "differs from the full part's own pick" if same is False
                              else "fresh piece") + f" ({area:.0f} mm2 face)"
        res.append(row)
        print(f"{fn:40s} {verdict}  {row['mass_g']:6.2f} g  {row['print_size_mm']}  {row['print_time_min_E']:.0f} min  confirmed {row['confirmed']}", flush=True)
    study = []
    if os.path.isdir(BUMPER_COUPONS):
        for f_ in sorted(os.listdir(BUMPER_COUPONS)):
            if f_.startswith("scout_") and f_.endswith(".stl"):
                v, info = solid_check(os.path.join(BUMPER_COUPONS, f_))
                study.append(dict(file=f_, solid_check=v, info=info))
    findings = []
    mp = next(r for r in res if r["key"] == "motor_pad")["measured"]
    if mp.get("all_16_pass") is not None:
        findings.append("Motor screws: %s of the 16 M2 holes have the head and washer's room and a straight 4 x 60 key path from "
                        "below (duet/results/scout_screws.json); coupon %s shows pod 1's." % ("all" if mp["all_16_pass"] else "not all",
                                                                                              num["motor_pad"]))
    hd = next(r for r in res if r["key"] == "head")["measured"]
    if hd.get("nod_sweep_mm3"):
        worst = max(v for _, v in hd["nod_sweep_mm3"])
        findings.append(f"Head: the cradle, camera and horn turned through the nod {hd['nod_deg'][0]:g} to +{hd['nod_deg'][1]:g} "
                        f"(+ up, as Spark's v5) overlap the frame and the SG90 by {worst:g} mm3 at worst (0: they clear).")
    findings.append("Pack: dimensions.md A gives 70 x 32 x 33 (P); the Zeee listing 70 x 35.5 x 36.5. The guides stand %.1f apart, "
                    "so both fit; coupon %s shows the side play." % (next(r for r in res if r["key"] == "strap_tray_xt60w")["measured"]["guides_apart_mm"],
                                                                     num["strap_tray_xt60w"]))
    not_made = [(w, fill(why)) for w, why in NOT_MADE]
    hw = hardware(a)
    doc = dict(
        title="Duet Scout fit-test coupons",
        built_by="python3 -m duet.scout.coupons",
        from_build=dict(assembly="duet/scout/scout_duet.assembly.json", meshes="duet/scout/meshes/", mass_total_g=a.get("mass_total_g")),
        marked=dict(body_stack=[num["body_stack"]], camera=[num["head"]], first=num["socket_clearance"]),
        tags=dict(P="measured", spec="maker datasheet, drawing or maker's own page", listing="store page", E="estimated or guessed",
                  confirmed="true only when every bought-part dimension the coupon depends on is P or spec"),
        coupons=res, bumper_study_coupons=study, hardware=hw, findings=findings, not_made=[dict(what=w, why=why) for w, why in not_made])
    with open(os.path.join(OUT, "coupons.json"), "w") as f:
        json.dump(doc, f, indent=1, default=float)
    with open(os.path.join(OUT, "README.md"), "w") as f:
        f.write(readme(res, findings, not_made, num, hw, study))
    bad = [r["file"] for r in res if r["solid_check"] != "PASS"] + [s["file"] for s in study if s["solid_check"] != "PASS"]
    print("solid check:", "all PASS" if not bad else "FAIL " + ", ".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
