"""Fit-test coupons for the Overseer's electronics and bought-part mounts (Spark, 3 Dec: "i would like to print cfoupons for the
scout camera and body stack so i can check fitting first"; "yes we need to make sure all the electronics are actually mountable
this goes with the overseer as well").

Each coupon is a mounting feature with the least material that keeps its true shape, in the material the real part is planned
in, oriented for the Bambu A1 mini (a whole part as it prints; a cut piece on its largest flat face, turned to the smallest
footprint). Most are cut straight out of the printed part's own file (duet/overseer/meshes/, as the assembly lists it, in pose)
with a box round the feature, so the coupon is exactly the drawn geometry. Every cut is located from the build: the screws the
assembly lists (seat and axis of every screw), its `core_elec` row, the bought parts' envelopes and the design params (ELEC,
MOTOR_PLATE, the L2's size), never from coordinates typed in here, so the script reruns unchanged after the layout moves.

Every coupon must read PASS on `python3 nox/solid_check.py <stl>` on the exact file written; where a cut does not pass, the next
cut in its list is tried (a FAIL is fixed in the cut here or in the design, never on the mesh). Each one lists every bought-part
dimension its fit depends on, where that number comes from and its tag (P measured, spec maker datasheet, listing store page,
E estimated); `confirmed` is true only when every one is P or spec.

Run (repo root): python3 -m duet.overseer.coupons  -> duet/overseer/coupons/<nn>_<name>.stl, coupons.json, README.md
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
from duet.lib.design import _drop_null_shells                  # noqa: E402
from duet.overseer import design as DS                         # noqa: E402

OUT = os.path.join(HERE, "coupons_row27")     # retired set (row 27 mounts); the current set is duet/overseer/elec_coupons.py -> coupons/
BUILD = HERE                                                    # the build folder (assembly + meshes/); --from <dir> --out <dir> to test
ASSEMBLY = os.path.join(BUILD, "overseer_duet.assembly.json")    # a scratch build without touching the repo's files
SCREWS_RES = os.path.join(ROOT, "duet", "results", "overseer_screws.json")
RATE_MM3_S, PLATE_MIN, SUPPORT_FILL = 4.0, 6.0, 0.15            # print time (E), as duet/tests/printability.py
BED = 180.0
CONFIRMED_TAGS = ("P", "spec")

SRC = dict(
    dimM="nox/dimensions.md M (mounting interfaces of bought parts)",
    dimA="nox/dimensions.md A (bought hardware)",
    parts="nox/parts-list.md",
    elec="duet/overseer/design.py ELEC",
    tube="CLAUDE.md hard rules (Spark 27 Oct, the socket coupons: bore 6.2 fits the 6 mm tube)",
    rod="3.0 x 1.5 x 300 pultruded tube (listing, Spark 3 Dec)",
)


def dim(part, dimension, value_mm, source, tag, note=None):
    d = dict(part=part, dimension=dimension, value_mm=None if value_mm is None else round(float(value_mm), 2), source=source, tag=tag)
    if note:
        d["note"] = note
    return d


# ---------------------------------------------------------------- mesh helpers (as duet/scout/coupons.py)
def to_mf(t):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def intersect(a, region):
    return mf.Manifold.batch_boolean([a, region], mf.OpType.Intersect)


def part_mesh(rows, name):
    """the printed file the assembly lists for a part, in its pose (the file name resolved in this checkout's meshes/)"""
    r = rows[name]
    t = trimesh.load(os.path.join(BUILD, "meshes", os.path.basename(r["mesh"])), force="mesh")
    if "pose" in r:
        t.apply_transform(np.asarray(r["pose"], float))
    return t


def bought_box(rows, name):
    b = part_mesh(rows, name).bounds
    return b[0], b[1]


def obox(c, axes, half):
    """a box of half sizes `half` along the three unit axes, centred on c (design.py's own)"""
    return DS.obox(np.asarray(c, float), [unit(a) for a in axes], tuple(float(h) for h in half))


def section_holes(t, origin, normal, max_d=6.0):
    """the holes a plane section shows: [(centre xyz, diameter)] (diameter from the hole's area)"""
    from shapely.geometry import Polygon
    s = t.section(plane_origin=origin, plane_normal=normal)
    if s is None:
        return []
    p2, T = s.to_2D()
    out = []
    for poly in p2.polygons_full:
        for ring in poly.interiors:
            q = Polygon(ring)
            d = 2.0 * np.sqrt(q.area / np.pi)
            if d <= max_d:
                out.append((np.asarray((T @ np.array([q.centroid.x, q.centroid.y, 0.0, 1.0]))[:3]), d))
    return out


def rot_to_down(n):
    n = np.asarray(n, float); n = n / np.linalg.norm(n); t = np.array([0.0, 0.0, -1.0])
    v = np.cross(n, t); c = float(np.dot(n, t))
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


def down_face(t, min_area=20.0):
    """the largest flat face the piece can stand on (coplanar faces grouped by plane, kept where nothing stands out past it)"""
    groups = {}
    used = np.zeros(len(t.faces), bool)
    items = [(t.facets_normal[i], float(t.facets_area[i]), t.facets[i]) for i in range(len(t.facets))]
    for f in t.facets:
        used[f] = True
    items += [(t.face_normals[i], float(t.area_faces[i]), [i]) for i in np.nonzero(~used)[0]]
    for n, a, f in items:
        d = float(np.dot(n, t.triangles_center[f[0]]))
        g = groups.setdefault((tuple(np.round(n, 3)), round(d, 1)), [np.asarray(n, float), d, 0.0])
        g[2] += a
    best, vmax = None, {}
    for (kn, kd), (n, d, a) in groups.items():
        if a < min_area:
            continue
        if kn not in vmax:
            vmax[kn] = float((t.vertices @ n).max())
        if d < vmax[kn] - 0.02:
            continue
        if best is None or a > best[1]:
            best = (n, a)
    return best


def face_area(t, n, tol=0.02):
    """area of the piece's faces lying on its extreme plane along n (what touches the bed when n points down)"""
    n = np.asarray(n, float) / np.linalg.norm(n)
    d = t.triangles_center @ n
    on = (d > d.max() - tol) & (t.face_normals @ n > 0.999)
    return float(t.area_faces[on].sum())


def orient(t, down=None):
    """`down` (the full part's own print face, assembly axes) or the largest flat face down, then turned about z to the smallest
    footprint, long side along x; min corner on the bed at x y 0"""
    if down is None:
        n, area = down_face(t)
    else:
        n = np.asarray(down, float) / np.linalg.norm(down); area = face_area(t, n)
    m = t.copy()
    R = np.eye(4); R[:3, :3] = rot_to_down(n)
    m.apply_transform(R)
    from scipy.spatial import ConvexHull
    xy = m.vertices[:, :2]; H = xy[ConvexHull(xy).vertices]
    best = (0.0, 1e18)
    for i in range(len(H)):
        e = H[(i + 1) % len(H)] - H[i]
        a = -np.arctan2(e[1], e[0]); c, s = np.cos(a), np.sin(a)
        q = H @ np.array([[c, s], [-s, c]])
        ar = np.prod(q.max(0) - q.min(0))
        if ar < best[1]:
            best = (a, ar)
    a = best[0]
    Z = np.eye(4); Z[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    m.apply_transform(Z)
    if m.extents[1] > m.extents[0]:
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
    m.apply_transform(trimesh.transformations.translation_matrix(-m.bounds[0]))
    return m, n, area


def print_time_min(m):
    """E, as duet/tests/printability.py: (volume + tree support) / 4 mm3/s + 6 min a plate"""
    n = m.face_normals; zc = m.triangles_center[:, 2]
    over = (n[:, 2] < -np.cos(np.radians(45))) & (zc > 0.05)
    sup = float((m.area_faces[over] * np.abs(n[over, 2]) * zc[over]).sum()) * SUPPORT_FILL
    return (abs(m.volume) + sup) / RATE_MM3_S / 60.0 + PLATE_MIN


def solid_check(path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path], capture_output=True, text=True, cwd=ROOT)
    line = (r.stdout.strip().splitlines() or [""])[-1]
    ok = r.returncode == 0 and " PASS " in f" {line} "
    return ("PASS" if ok else "FAIL"), line[len(path):].strip()[:600]


def screws(A, group, node=None, name=None):
    return [s for s in A["screws"] if s["group"] == group and (node is None or s.get("node") == node)
            and (name is None or s["name"].startswith(name))]


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def frame_from(a):
    """two unit vectors square to a (e1 as level as it goes)"""
    e1 = np.cross(a, [0.0, 0.0, 1.0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross(a, [1.0, 0.0, 0.0])
    e1 = unit(e1)
    return e1, np.cross(a, e1)


# ---------------------------------------------------------------- the coupons
def build_coupons(A, rows):
    E_, M_, INS, P25 = DS.ELEC, DS.MOTOR_PLATE, DS.INS, DS.PILOT25
    p = DS.final_params()
    C = DS.core_v5(p)
    ce = A["core_elec"]
    core = part_mesh(rows, "core"); core_m = to_mf(core)
    out = []

    # 01 core floor: the Pi 5's four pads and the flow cup's two insert bosses, with the floor ring and cross between them
    pis = screws(A, "Pi 5", name="Pi 5 floor"); flows = screws(A, "flow")
    z0 = float(np.mean([s["seat"][2] for s in pis]))                   # the floor's underside (the standoffs' screws seat there)
    hx = [h[0] for h in ce["pi_holes"]]; hy = [abs(h[1]) for h in ce["pi_holes"]]
    ztop = z0 + INS["depth"] + 2.0 + 0.5                                # over the flow bosses' tops
    variants = []
    for mx, my in ((8.0, 8.0), (8.0, C["w"] - max(hy) + 0.5), (10.0, 9.0)):
        variants.append((f"x {min(hx) - mx:.0f} to {max(hx) + mx:.0f}, y +-{max(hy) + my:.1f}, floor to the bosses' tops",
                         intersect(core_m, G.box([min(hx) - mx, -max(hy) - my, z0 - 1.0], [max(hx) + mx, max(hy) + my, ztop]))))
    hol = section_holes(core, [0, 0, z0 + 2.0], [0, 0, 1])
    pi_h = [h for h in hol if h[1] < 3.5]; fl_h = [h for h in hol if 3.5 <= h[1] < 4.5 and abs(h[0][0]) < 10]
    px = sorted({round(float(h[0][0]), 1) for h in pi_h}); py = sorted({round(float(h[0][1]), 1) for h in pi_h})
    out.append(dict(
        key="core_floor", name="Core floor: Pi 5 pads and flow bosses", parent="core", material=rows["core"]["material"], variants=variants,
        checks="Four M2.5 x 8 F-F standoffs screw up through the Ø12 pads from below (M2.5 x 8) on the Pi 5's 58 x 49 holes, and the "
               "flow cup (coupon {#flow_cup}) bolts up under the two Ø12 bosses with 2 x M3 x 8 into Ruthex M3 inserts set from below.",
        mates="Raspberry Pi 5, 4 x M2.5 x 8 F-F standoffs, 4 x M2.5 x 8, 2 x Ruthex M3 inserts, flow cup (coupon {#flow_cup}), 2 x M3 x 8",
        cut="the core's floor ring and cross from the floor's underside to over the flow bosses ({variant})",
        measured=dict(pi_pattern_mm=[round(px[-1] - px[0], 2) if len(px) > 1 else None, round(py[-1] - py[0], 2) if len(py) > 1 else None],
                      pi_hole_d_mm=sorted({round(h[1], 2) for h in pi_h}), flow_insert_hole_d_mm=sorted({round(h[1], 2) for h in fl_h}),
                      flow_boss_spacing_mm=round(float(abs(flows[0]["seat"][1] - flows[1]["seat"][1])), 2) if len(flows) == 2 else None),
        dims=[dim("Raspberry Pi 5", "mounting holes (rectangle)", 58.0, SRC["dimM"] + " (Pi 5: 58 x 49, Ø2.7)", "spec",
                  "drawn %s on the mesh" % ([round(px[-1] - px[0], 2), round(py[-1] - py[0], 2)] if len(px) > 1 else None)),
              dim("Raspberry Pi 5", "mounting holes, other side", 49.0, SRC["dimM"], "spec"),
              dim("M2.5 x 8 F-F standoff", "hex body under the board (the pads are Ø12)", 5.0, "design.py (to buy, not chosen)", "E"),
              dim("Ruthex M3 insert", "hole Ø4.0, 6.7 deep (L + 1)", INS["d"], SRC["dimM"] + " heat-set inserts", "spec")]))

    # 02 shelf: the power deck (UBEC, buck, RX and switch seats, zip-tie slots), the FC's bars and insert posts, the cap's saddles
    zt = float(ce["deck_top"]); zsh = zt - 3.0
    fcs = screws(A, "FC stack")
    zhi = zt + max(E_["fc_post_h"], E_["cap"][0], 3.0) + 0.5           # over the posts' tops and the saddles (cap radius - 1)
    corners = [G.box([C["x1"] - 6.5 if sx > 0 else C["x0"] - 2.0, C["w"] - 6.5 if sy > 0 else -C["w"] - 2.0, zt],
                     [C["x1"] + 2.0 if sx > 0 else C["x0"] + 6.5, C["w"] + 2.0 if sy > 0 else -C["w"] + 6.5, zhi + 2.0])
               for sx in (1, -1) for sy in (1, -1)]
    # first: the whole ring with the corner pillars trimmed to it over the deck (the pillars' stubs read as blobs on the ring,
    # and inside the pillars the FC's front bar hangs on the two 3.0 side rails: a neck)
    variants = [("the core's whole shelf level, the corner pillars cut off at the deck's top (deck, bars, posts, saddles and the ring)",
                 G.diff(intersect(core_m, G.box([C["x0"] - 1.0, -C["w"] - 1.0, zsh - 0.5], [C["x1"] + 1.0, C["w"] + 1.0, zhi])), corners)),
                ("the core's whole shelf level (deck, bars, posts, saddles, the ring and the pillars' stubs)",
                 intersect(core_m, G.box([C["x0"] - 1.0, -C["w"] - 1.0, zsh - 0.5], [C["x1"] + 1.0, C["w"] + 1.0, zhi]))),
                ("the shelf inside the corner pillars",
                 intersect(core_m, G.box([C["x0"] + 6.5, -C["w"] - 1.0, zsh - 0.5], [C["x1"] - 6.5, C["w"] + 1.0, zhi])))]
    fh = [h for h in section_holes(core, [0, 0, zt + 2.0], [0, 0, 1]) if 3.5 <= h[1] < 4.5]
    fx = sorted({round(float(h[0][0]), 1) for h in fh}); fy = sorted({round(float(h[0][1]), 1) for h in fh})
    seats = {}
    for key, nm in (("ubec", "UBEC 5 V"), ("buck", "buck 12 V"), ("rx", "RX XR2"), ("sw", "light switch")):
        if nm in rows:
            lo, hi = bought_box(rows, nm); seats[nm] = [round(float(v), 1) for v in (hi - lo)]
    out.append(dict(
        key="shelf", name="Core shelf: FC posts and power deck", parent="core", material=rows["core"]["material"], variants=variants,
        checks="The FC stack's ESC sits on the four Ø10 posts on the 30.5 pattern with Ruthex M3 inserts set from the top (4 x M3 x 18 "
               "down through the FC and the ESC); the UBEC (on edge), the 12 V buck, the XR2 and the light switch each drop between "
               "their 2.0 rims and a zip tie goes up through one slot, over the board, down the other; the ESC capacitor lies in its "
               "two saddles with a tie round each.",
        mates="FC stack (MicoAir743-Lite on the 55A 4-in-1), 4 x Ruthex M3, 4 x M3 x 18, UBEC, buck, XR2, switch, ESC capacitor, 7 zip ties",
        cut="{variant}, from the shelf's underside to over the posts and saddles",
        measured=dict(fc_pattern_mm=[round(fx[-1] - fx[0], 2) if len(fx) > 1 else None, round(fy[-1] - fy[0], 2) if len(fy) > 1 else None],
                      fc_insert_hole_d_mm=sorted({round(h[1], 2) for h in fh}), post_top_over_deck_mm=E_["fc_post_h"],
                      seats_build_envelopes_mm=seats, fc_screws=len(fcs)),
        dims=[dim("MicoAir743-Lite", "mounting holes (square)", E_["fc_pat"], SRC["dimM"] + " (4 x Ø4 on 30.5)", "spec",
                  "drawn %s on the mesh" % ([round(fx[-1] - fx[0], 2), round(fy[-1] - fy[0], 2)] if len(fx) > 1 else None)),
              dim("MicoAir743-Lite", "screw size (M3 in the kit's grommets)", 3.0, SRC["dimM"] + " Q2 open", "E"),
              dim("55A 4-in-1 ESC", "board (the posts sit under its holes)", E_["esc"][0], SRC["elec"] + " esc (44 x 43.5 x 5.2)", "E"),
              dim("FC + ESC stack", "height", E_["stack_h"], SRC["dimM"] + " (MicoAir drawing)", "spec"),
              dim("5 V UBEC", "body 45 x 20 x 9, on edge between the rims (length)", E_["ubec"][1], SRC["dimM"] + " Q4 open (makers 43-50 x 17-25 x 7-10)", "E"),
              dim("12 V buck (Pololu D24V22F12 class)", "board 17.8 x 15.2, 4 tall", E_["buck"][1], SRC["parts"] + " (to buy); height E", "E"),
              dim("RadioMaster XR2", "16 x 12 x 6", 16.0, SRC["dimM"], "spec"),
              dim("light switch (12 V, to buy)", "body 10 x 20 x 10", E_["sw"][1], SRC["elec"] + " (not chosen)", "E"),
              dim("ESC capacitor", "Ø10 x 18 (the saddles' cradle r 5.3)", E_["cap"][0], SRC["elec"], "E"),
              dim("Ruthex M3 insert", "hole Ø4.0 (through post and bar, 7.5)", INS["d"], SRC["dimM"] + " heat-set inserts", "spec")]))

    # 03 camera mount (left): the X plate, the four Ø8.5 posts and their pilots, cut off the node behind the plate
    def cam_cut(node, part):
        ss = screws(A, "camera", node=node)
        q = np.array([s["seat"] for s in ss]); a = unit(np.mean([s["out"] for s in ss], axis=0)); qc = q.mean(0)
        e1 = unit((q[0] - qc) - a * float((q[0] - qc) @ a)); e1, e2 = unit(e1 + np.cross(a, e1)), unit(np.cross(a, e1 + np.cross(a, e1)))
        back = 1.6 + E_["cam_post_h"] + E_["cam_plate"]                     # board's front face to the plate's back face
        half_in = E_["cam_pat"] / 2 * np.sqrt(2.0) / 2 + E_["cam_post_d"] / 2 + 2.0 + 1.5
        half_in = max(half_in, E_["cam_pat"] / 2 + E_["cam_post_d"] / 2 + 2.0 + 1.5)
        m = to_mf(part_mesh(rows, part))
        vv = []
        for stub in (2.0, 3.0, 1.2, 4.5):
            lo_, hi_ = back + stub, 1.0
            c_ = qc - a * (lo_ + hi_) / 2
            vv.append((f"the plate, posts and pilots, {stub:g} of the stem behind the plate",
                       intersect(m, obox(c_, [a, e1, e2], ((lo_ - hi_) / 2, half_in, half_in)))))
        return vv, q, a
    def node_part(n):                                  # the printed body that holds node n: "node CML", or a merged "node CML+B0"
        return next(k for k in rows if k.startswith("node ") and n in k[5:].split("+"))
    pl_, pr_, pb_ = node_part("CML"), node_part("CMR"), node_part("CMB")
    variants, qL, aL = cam_cut("CML", pl_)
    vr, _, _ = cam_cut("CMB", pb_)
    vol_l, vol_r = abs(variants[0][1].volume()), abs(vr[0][1].volume())
    d_pat = sorted({round(float(np.linalg.norm(qL[i] - qL[j])), 2) for i in range(4) for j in range(i + 1, 4)})
    out.append(dict(
        key="camera_mount", name="Camera mount (left; right and rear the same)", parent=pl_, material=rows[pl_]["material"],
        variants=variants,
        checks="The DECXIN 2633V2 board sits on the four Ø8.5 posts on its 28 x 28 holes and four M2.5 x 6 self-tap through its corner "
               "holes into the posts' Ø2.2 pilots (4.4 of thread in the post), its back parts clear of the X plate.",
        mates="DECXIN 2633V2 camera board, 4 x M2.5 x 6",
        cut="{variant}; the node and its sockets are left off",
        measured=dict(hole_pattern_mm=d_pat[:2], post_h_mm=E_["cam_post_h"], pilot_d_mm=P25["d"],
                      rear_mount_volume_vs_left_pct=round(100.0 * vol_r / vol_l, 1)),
        layout=f"The left and right mounts are one file ({pr_} prints from {pl_} mirrored); the rear mount on {pb_} "
               "is the same drawn mount (cam_mount in design.py): the same posts, pilots and plate face toward the board; its plate "
               "runs %.1f thick back to its node, which sits further in behind its camera, and is trimmed round other rods (its cut is "
               "%.0f %% of this one's volume). One coupon checks all three" % (E_["cam_plate"] + float(A["design_params"].get("CAM_OUT_R", 17.0))
                                                                               - float(A["design_params"].get("CAM_OUT", 17.0)), 100.0 * vol_r / vol_l),
        dims=[dim("DECXIN 2633V2", "board 38 x 38, M2.5 on 28 x 28", E_["cam_pat"], SRC["dimA"] + " (P, Spark 23 Oct)", "P",
                  "drawn %s apart (side, diagonal)" % d_pat[:2]),
              dim("DECXIN 2633V2", "board thickness (the screw's length in the post)", 1.6, SRC["dimM"] + " Q3 open", "E"),
              dim("DECXIN 2633V2", "back parts behind the board (room to the plate: the posts' 4.5)", 3.5, SRC["elec"] + " (Q3 open)", "E"),
              dim("M2.5 x 6", "self-tapping into a Ø2.2 pilot in PCTG", P25["d"], SRC["elec"] + " PILOT25", "E")]))

    # 04 L2 plate: the plate behind the L2's base with its Ø3.4 holes on the Ø51 circle and the four Ø12 pads, posts trimmed behind it
    ls = screws(A, "L2")
    q = np.array([s["seat"] for s in sorted(ls, key=lambda s: s["name"])]); a = unit(-np.mean([s["out"] for s in ls], axis=0))
    qc = q.mean(0)                                                      # on the plate's back face (the heads' seats)
    _, _, u, yv = DS.l2_frame(p)                                        # the L2's base plane axes (its square sits on them)
    S = float(p["L2"]["side"])
    hm = to_mf(part_mesh(rows, "head mount"))
    variants = []
    for stub in (2.5, 4.0, 1.5):
        lo_, hi_ = -stub, 4.0 + 0.6                                     # from behind the back face (posts' stubs) to past the front face
        variants.append((f"the plate whole and {stub:g} of each post behind it",
                         intersect(hm, obox(qc + a * (lo_ + hi_) / 2, [a, u, yv], ((hi_ - lo_) / 2, S / 2 + 0.6, S / 2 + 0.6)))))
    r_bc = float(np.mean(np.linalg.norm(q - qc, axis=1)))
    out.append(dict(
        key="l2_plate", name="L2 plate (head mount)", parent="head mount", material=rows["head mount"]["material"], variants=variants,
        checks="The Unitree L2's base sits flat on the plate's front face with its four M3 holes (Ø51 circle, 22.5 deg off the cable "
               "axis) over the plate's Ø3.4 holes, and four M3 x 10 with washers go in from behind the 4 mm plate (5.2 of thread).",
        mates="Unitree L2, 4 x M3 x 10, 4 x M3 washers",
        cut="{variant} (the sockets and the cameras' brackets are left off)",
        measured=dict(bolt_circle_d_mm=round(2.0 * r_bc, 2), plate_side_mm=S),
        dims=[dim("Unitree L2", "base screws: 4 x M3 on a Ø51 circle, 22.5 deg off the cable axis", 51.0, SRC["dimM"] + " (Unitree L2)", "spec",
                  f"drawn Ø{2.0 * r_bc:.2f}"),
              dim("Unitree L2", "thread depth in the base (M3 x 10 through 4.0 plate + 0.8 washer leaves 5.2)", 6.0, SRC["dimM"], "spec"),
              dim("Unitree L2", "base 75 square (the plate's size)", S, SRC["dimM"], "spec")]))

    # 05 flow cup: the whole part (it is all mounting feature)
    fr = rows["flow cup"]
    flo, fhi = bought_box(rows, "flow MTF-02P")
    out.append(dict(
        key="flow_cup", name="Flow cup (whole part)", parent="flow cup", material=fr["material"], solid=to_mf(part_mesh(rows, "flow cup")),
        down=fr.get("print_down"),
        checks="The MTF-02P drops into the 22.4 x 16.4 x 8.2 pocket lens down over the 16 x 12 window, its plug leaves through the "
               "notch aft, and the cup bolts up under the core floor's bosses (coupon {#core_floor}) with 2 x M3 x 8.",
        mates="MicoAir MTF-02P, 2 x M3 x 8, core floor (coupon {#core_floor})",
        cut="the whole part",
        measured=dict(build_envelope_mm=[round(float(v), 2) for v in (fhi - flo)]),
        dims=[dim("MicoAir MTF-02P", "board 22 x 16", E_["flow"][0], SRC["dimA"] + " (P); spec 21.6 x 16", "P"),
              dim("MicoAir MTF-02P", "height (the pocket is 8.2 deep)", E_["flow"][2], SRC["dimA"] + " (P, spec 6.5 CHECK)", "P"),
              dim("MicoAir MTF-02P", "lens 6 from the nose edge and 6 from the right edge", 6.0, SRC["dimA"], "P"),
              dim("MicoAir MTF-02P", "plug on a short edge, exits sideways (the notch is aft)", None, SRC["dimM"], "spec")]))

    # 06 XT60W pocket: the carrier's front tab with the sleeve the XT60W-M's body is bonded in, and its window
    xlo, xhi = bought_box(rows, "XT60W-M (drone side)")
    car = part_mesh(rows, "pack carrier"); car_m = to_mf(car)
    xc = (xlo + xhi) / 2; zc0 = float(xhi[2])
    o_ = np.array([[xc[0] + (xhi[0] - xlo[0]) / 2 - 0.8, xc[1] + (xhi[1] - xlo[1]) / 2 - 0.8, zc0 - 3.0]])
    loc, _, _ = car.ray.intersects_location(o_, np.array([[0.0, 0.0, 1.0]]))
    zz = sorted(float(v[2]) for v in loc)
    ztab = zz[1] if len(zz) > 1 else zc0 + 5.0                          # the tab's top over the pocket's corner
    variants = []
    for m_ in (3.5, 2.6, 5.0):
        lo_ = [xlo[0] - 2.4 - m_, xlo[1] - 2.4 - m_, zc0 - E_["xt60w_depth"] - 0.5]
        hi_ = [xhi[0] + 2.4 + m_, xhi[1] + 2.4 + m_, ztab + 0.5]
        variants.append((f"{m_:g} round the sleeve, the tab whole over it", intersect(car_m, G.box(lo_, hi_))))
    out.append(dict(
        key="xt60w_pocket", name="XT60W pocket (pack carrier)", parent="pack carrier", material=rows["pack carrier"]["material"],
        variants=variants,
        checks=f"The Amass XT60W-M's body slides into the 8.7 x 16.1 sleeve {E_['xt60w_depth']:g} deep from below (a dry fit first, then J-B Weld), its "
               "solder cups up through the 6 x 12 window, and the pack's XT60W-F pushes up onto it.",
        mates="Amass XT60W-M (on hand), the pack's XT60W-F",
        cut="{variant}",
        measured=dict(sleeve_mm=[E_["xt60w"][0], E_["xt60w"][1], E_["xt60w_depth"]], tab_top_over_pocket_mm=round(ztab - zc0, 2)),
        dims=[dim("Amass XT60W-M", "body 8.7 x 16.1 (slide fit)", E_["xt60w"][1], SRC["elec"] + " (as the Scout's XT60, not measured)", "E"),
              dim("Amass XT60W-M", "body length (16; the sleeve takes 10)", E_["xt60w"][2], SRC["elec"], "E"),
              dim("Amass XT60W-M", "solder cups' footprint (window 6 x 12)", E_["xt60w_win"][1], SRC["elec"], "E")]))

    # 07 motor plate and 08 motor pod: both whole parts (all mounting feature)
    mp = rows["motor plate 1"]
    mt = part_mesh(rows, "motor plate 1")
    out.append(dict(
        key="motor_plate", name="Motor plate (whole part, all four)", parent="motor plate 1", material=mp["material"], solid=to_mf(mt),
        down=mp.get("print_down"),
        checks="The X2216 bolts to the plate on the bench with 4 x M3 x 6 and washers from below in the radial slots (its 16 and 19 "
               "pairs, either way round), its shaft end in the Ø10 relief; then the plate drops on the pod's four bosses (coupon "
               "{#motor_pod}) and 4 x M3 x 8 with washers go straight down from above into the Ruthex inserts.",
        mates="SunnySky X2216 II, 4 x M3 x 6, 4 x M3 x 8, 8 x M3 washers, motor pod (coupon {#motor_pod})",
        cut="the whole part (one file for all four)",
        measured=dict(r16_mm=M_["r16"], r19_mm=M_["r19"], lug_r_mm=M_["r_lug"], t_mm=M_["t"]),
        dims=[dim("SunnySky X2216 II", "base screws M3 x 0.5 in pairs at 16 and 19, 45 deg to the leads", 19.0, SRC["dimM"] + " (X2216)", "spec"),
              dim("SunnySky X2216 II", "thread depth 2.8 (3.0 plate + 0.8 washer leave 2.2 of an M3 x 6)", 2.8, SRC["dimM"], "spec"),
              dim("SunnySky X2216 II", "shaft and circlip under the base (relief Ø10)", M_["shaft"], SRC["dimM"] + " (shaft Ø3.175); clip size E", "E")]))
    pr = rows["motor pod 1"]
    out.append(dict(
        key="motor_pod", name="Motor pod 1 (whole part)", parent="motor pod 1", material=pr["material"],
        solid=to_mf(part_mesh(rows, "motor pod 1")), down=pr.get("print_down"),
        checks="Four Ruthex M3 inserts set into the Ø12 bosses (21 out on the diagonals); the plate (coupon {#motor_plate}) sits on "
               "them and every M3 x 8 has a straight 60 mm driver path from above; the arm's 6 x 4 tube and the two 3 mm tubes slide "
               "into their sockets for the J-B Weld fit.",
        mates="motor plate (coupon {#motor_plate}), 4 x Ruthex M3, 6 x 4 tube, 3.0 x 1.5 tubes",
        cut="the whole part",
        dims=[dim("Ruthex M3 insert", "hole Ø4.0, 6.7 deep", INS["d"], SRC["dimM"] + " heat-set inserts", "spec"),
              dim("carbon tube 6 x 4", "bore 6.2", 6.0, SRC["tube"], "P"),
              dim("carbon tube 3.0 x 1.5", "bore 3.2", 3.0, SRC["rod"], "listing")]))

    # 09 LED clip: the whole part
    lr = rows["LED clip left"]
    out.append(dict(
        key="led_clip", name="LED clip (whole part, both sides)", parent="LED clip left", material=lr["material"],
        solid=to_mf(part_mesh(rows, "LED clip left")), down=lr.get("print_down"),
        checks="The clip snaps onto a 3.0 tube (bore 3.2) and a zip tie round the saddle backs it; two usmile LEDs push into the "
               "Ø10.3 rings.",
        mates="2 x usmile 12 V 1.5 W LED (on hand), 3.0 tube, a zip tie",
        cut="the whole part (the right clip prints from the same file mirrored)",
        dims=[dim("usmile 12 V 1.5 W LED", "body Ø10 (rings 10.3)", E_["led_d"], SRC["elec"] + " (on hand, not measured)", "E"),
              dim("carbon tube 3.0 x 1.5", "outside diameter (saddle bore 3.2)", 3.0, SRC["rod"], "listing")]))
    return out


def hardware(A):
    """every fastener and fixing the mounts take, from the assembly's screws, with its status from nox/parts-list.md"""
    from collections import Counter
    c = Counter()
    ins = 0; wash = Counter()
    for s in A["screws"]:
        if s["group"] == "bumper":
            continue
        c[s["size"]] += 1
        if "insert" in s["into"].lower():
            ins += 1
        if s.get("washer_d"):
            wash[f"M{s['size'][1:].split(' ')[0]} washer {s['washer_d']:g} x {s['washer_t']:g}"] += 1
    nb = len([s for s in A["screws"] if s["group"] == "bumper"])
    rows = []
    status = {"M3 x 6": "CHECK on hand (parts list: M2 / M3 screws as built), else to buy",
              "M3 x 8": "4 on hand / CHECK (parts list: M3 x 8 x 4), the rest to buy",
              "M3 x 10": "CHECK on hand (the parts list's 16 are for the box's hook latch), else to buy",
              "M3 x 18": "CHECK (the FC stack kit's own screws may do), else to buy",
              "M2.5 x 6": "4 + 4 on hand / CHECK (parts list), the rest to buy", "M2.5 x 8": "to buy (CHECK spares)"}
    for k in sorted(c):
        rows.append(dict(item=f"{k} socket head", qty=c[k], status=status.get(k, "CHECK"), for_=", ".join(sorted({s["group"] for s in A["screws"] if s["size"] == k}))))
    for k in sorted(wash):
        rows.append(dict(item=k, qty=wash[k], status="CHECK", for_="under the heads"))
    rows.append(dict(item="Ruthex M3 heat-set insert (Ø4.0 hole)", qty=ins, status=f"2 Ruthex on hand and M3 brass inserts 'as drawn, on hand' (parts list, the box's): CHECK the count, else {max(ins - 2, 0)} to buy",
                     for_="FC posts, flow bosses, motor pod bosses"))
    rows.append(dict(item="M2.5 x 8 F-F brass hex standoff", qty=4, status="CHECK (the parts list's M2.5 set for the box's Pi), else to buy",
                     for_="Pi 5"))
    rows.append(dict(item="M2 x 4 button head (E)", qty=nb, status="CHECK spares (parts list: M2 / M3 screws as built), else to buy", for_="bumper domes, centre screw"))
    rows.append(dict(item="M2 washer 8 x 0.6 (E)", qty=nb, status="to buy (E; not on the parts list yet)", for_="bumper domes"))
    rows.append(dict(item="M2 brass insert, 3.0 long (E)", qty=nb, status="to buy (E; not on the parts list yet)", for_="bumper bosses in the nodes"))
    rows.append(dict(item="zip tie, 2.5 wide x 100 (E)", qty=9, status="CHECK", for_="UBEC 2, buck, RX, switch, capacitor 2, LED clips 2"))
    rows.append(dict(item="Amass XT60W pair", qty=1, status="on hand (Spark, 3 Dec)", for_="pack plug in the carrier's pocket"))
    rows.append(dict(item="usmile 12 V 1.5 W LED", qty=4, status="on hand", for_="front diagonals"))
    rows.append(dict(item="light switch, 12 V (E)", qty=1, status="to buy", for_="the LEDs, on the power deck"))
    rows.append(dict(item="J-B Weld Original", qty=1, status="CHECK", for_="every tube socket and the XT60W's sleeve"))
    return rows


def readme(coupons, findings, hw, num):
    L = ["# Overseer fit-test coupons", "",
         "Small prints that check each electronic and bought part fits its drawn mount before the full parts are printed (Spark, 3 Dec). "
         "Built by `python3 -m duet.overseer.coupons` from the current build (design.py, the assembly and its meshes): rerun it after "
         "the layout changes and every coupon follows. Most are cut straight out of the part's own print file, so they are exactly "
         "the drawn geometry. Every file reads PASS on `python3 nox/solid_check.py` as written and fits the 180 bed. Masses are mesh "
         "volume x the material's density (duet/lib/materials.py); print times are E (duet/tests/printability.py's rate).", "",
         "## Not confirmed: measure these", "",
         "Each row is a bought-part number a coupon depends on that nobody has measured and no maker datasheet gives (tag E). "
         "Measure the part, then the coupon tells you whether the mount is right.", "",
         "| Part | Dimension | Value we used (mm) | Why it is unconfirmed | Coupons |", "|---|---|---|---|---|"]
    seen = {}
    for i, c in enumerate(coupons):
        for d in c["dims"]:
            if d["tag"] in CONFIRMED_TAGS:
                continue
            seen.setdefault((d["part"], d["dimension"]), [d, []])[1].append(f"{i + 1:02d}")
    for (part, dimension), (d, cs) in seen.items():
        v = "none drawn" if d["value_mm"] is None else f"{d['value_mm']:g}"
        L.append(f"| {part} | {dimension} | {v} | {d['source']} ({d['tag']}) | {', '.join(cs)} |")
    L += ["", "## Coupons", "",
          "| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for i, c in enumerate(coupons):
        L.append(f"| {i + 1:02d} | `{c['file']}` | {c['name']} | {c['checks']} | {c['mates_with']} | {c['material_label']} | "
                 f"{' x '.join(f'{v:.1f}' for v in c['print_size_mm'])} | {c['mass_g']:.1f} | {c['solid_check']} | "
                 f"{'yes' if c['confirmed'] else 'no'} |")
    L += ["", "Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec). Every "
          "number with its source is in `coupons.json` (`dims`).", "",
          "## Print order (fastest first)", "",
          "| Order | # | Coupon | Material | Time min (E) | Down on the bed |", "|---|---|---|---|---|---|"]
    for j, (i, c) in enumerate(sorted(enumerate(coupons), key=lambda ic: ic[1]["print_time_min_E"])):
        L.append(f"| {j + 1} | {i + 1:02d} | {c['name']} | {c['material_label']} | {c['print_time_min_E']:.0f} | {c['orientation']} |")
    L += ["", f"Pairs to print together: {num['core_floor']} + {num['flow_cup']} (flow cup on the floor's bosses), {num['motor_plate']} + "
          f"{num['motor_pod']} (motor plate on the pod). PCTG-CF ({', '.join(f'{i + 1:02d}' for i, c in enumerate(coupons) if c['material'] == 'pctg_cf')}) "
          "needs the hardened nozzle. The bumper domes' own coupons (node seat with the M2 insert and the dome) are in "
          "`duet/bumpers/coupons/` (overseer_t0_*, overseer_b1_*).", "",
          "## Hardware (on hand / to buy)", "", "| Item | Qty | Status | For |", "|---|---|---|---|"]
    L += [f"| {h['item']} | {h['qty']} | {h['status']} | {h['for_']} |" for h in hw]
    L += ["", "## Found while making these", ""]
    L += [f"- {f}" for f in findings]
    L += ["", "## Layout notes (no picture)", ""]
    for i, c in enumerate(coupons):
        L.append(f"- **{i + 1:02d} {c['name']}:** {c['cut']}." + (f" {c['layout']}." if c.get("layout") else ""))
    return "\n".join(L) + "\n"


def main():
    global BUILD, ASSEMBLY, OUT
    if "--from" in sys.argv:
        BUILD = os.path.abspath(sys.argv[sys.argv.index("--from") + 1]); ASSEMBLY = os.path.join(BUILD, "overseer_duet.assembly.json")
    if "--out" in sys.argv:
        OUT = os.path.abspath(sys.argv[sys.argv.index("--out") + 1])
    os.makedirs(OUT, exist_ok=True)
    A = json.load(open(ASSEMBLY))
    rows = {r["name"]: r for r in A["parts"]}
    coupons = build_coupons(A, rows)
    num = {c["key"]: f"{i + 1:02d}" for i, c in enumerate(coupons)}
    fill = lambda t: t if not isinstance(t, str) else __import__("re").sub(r"\{#(\w+)\}", lambda mo: num.get(mo.group(1), "?"), t)
    for c in coupons:
        for k in ("name", "checks", "mates", "cut"):
            c[k] = fill(c[k])
    keep = {f"{i + 1:02d}_{c['key']}.stl" for i, c in enumerate(coupons)}
    for f_ in os.listdir(OUT):
        if f_.endswith(".stl") and f_ not in keep:
            os.remove(os.path.join(OUT, f_))
    res = []
    for i, c in enumerate(coupons):
        fn = f"{i + 1:02d}_{c['key']}.stl"
        path = os.path.join(OUT, fn)
        tried = []
        for label, solid in c.get("variants") or [(None, c["solid"])]:   # the first cut that passes the gate (and the bed) is kept
            t = _drop_null_shells(G.to_trimesh(solid))
            m, n_down, area = orient(t, c.get("down"))
            m.export(path)
            verdict, info = solid_check(path)
            on_bed = bool(max(m.extents) <= BED)
            tried.append(dict(variant=label, solid_check=verdict, on_bed=on_bed, info=info))
            if verdict == "PASS" and on_bed:
                break
        if c.get("variants"):
            c["cut"] = c["cut"].replace("{variant}", label)
        mat = c["material"]
        row = dict(file=fn, name=c["name"], checks=c["checks"], mates_with=c["mates"], material=mat,
                   material_label=MATS.MAT.get(mat, {}).get("label", mat), print_size_mm=[round(float(v), 1) for v in m.extents],
                   on_180_bed=on_bed, mass_g=round(abs(float(m.volume)) * MATS.rho(mat), 2), print_time_min_E=round(print_time_min(m), 1),
                   solid_check=verdict, solid_check_info=info, cut_from=c["parent"], cut=c["cut"],
                   down_face_normal_assembly=[round(float(v), 3) for v in n_down], down_face_mm2=round(area, 1), dims=c["dims"],
                   confirmed=all(d["tag"] in CONFIRMED_TAGS for d in c["dims"]))
        for k in ("measured", "layout"):
            if k in c:
                row[k] = c[k]
        if c.get("variants") and len(tried) > 1:
            row["cuts_tried"] = tried
        row["orientation"] = ("as the full part prints" if c.get("down") is not None else "largest flat face") + f" ({area:.0f} mm2 on the bed)"
        res.append(row)
        print(f"{fn:34s} {verdict}  {row['mass_g']:6.2f} g  {row['print_size_mm']}  {row['print_time_min_E']:.0f} min  confirmed {row['confirmed']}", flush=True)
    findings = []
    if os.path.exists(SCREWS_RES):
        sr = json.load(open(SCREWS_RES))
        mot = [r for r in sr["screws"] if r["group"] in ("motor", "motor plate")]
        findings.append(f"Screw probe (duet/overseer/screws.py on these meshes): {sr['passed']} screws pass; motor screws "
                        f"{sum(r['result'] == 'pass' for r in mot)} of {len(mot)} with head room and a straight Ø5 x 60 driver path "
                        "(coupons %s and %s show the bosses, the lugs and the open space above them)." % (num["motor_plate"], num["motor_pod"]))
        for r in sr["screws"]:
            if r["result"] != "pass":
                findings.append(f"{r['name']}: {r['result']} (straight path blocked by {', '.join(r['tool_blocked_by']) or 'nothing'})")
        for sl in sr.get("slides", []):
            findings.append(f"{sl['name']}: {sl['result']}" + (f", way in {sl['way_in']}" if sl.get("way_in") else ""))
    cm = next(r for r in res if r["file"].endswith("camera_mount.stl"))
    findings.append("Cameras: " + cm["layout"] + ".")
    fc = next(r for r in res if r["file"].endswith("flow_cup.stl"))["measured"]["build_envelope_mm"]
    findings.append("Flow sensor: the build's MTF-02P envelope is %.1f x %.1f x %.1f (the measured board, dimensions.md A, P); the spec "
                    "gives 6.5 tall: a 6.5 board sits 1.5 deeper in the 8.2 pocket, lens still over the window." % tuple(fc))
    hw = hardware(A)
    doc = dict(title="Overseer fit-test coupons", built_by="python3 -m duet.overseer.coupons",
               from_build=dict(design="duet/overseer/design.py", assembly="duet/overseer/overseer_duet.assembly.json",
                               meshes="duet/overseer/meshes/", mass_total_g=A.get("mass_total_g")),
               tags=dict(P="measured", spec="maker datasheet or drawing", listing="store page", E="estimated or guessed",
                         confirmed="true only when every bought-part dimension the coupon depends on is P or spec"),
               coupons=res, hardware=hw, findings=findings)
    with open(os.path.join(OUT, "coupons.json"), "w") as f:
        json.dump(doc, f, indent=1)
    with open(os.path.join(OUT, "README.md"), "w") as f:
        f.write(readme(res, findings, hw, num))
    bad = [r["file"] for r in res if r["solid_check"] != "PASS" or not r["on_180_bed"]]
    print("solid check and bed:", "all PASS" if not bad else "FAIL " + ", ".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
