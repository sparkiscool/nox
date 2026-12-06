"""Motor plate crack test (Spark 6 Dec). His field finding: the motor mounts that cracked had a shorter screw, i.e. less
material clamped between the screw head and the motor's base; the same arm with more there held. So: the V2 motor plate at 3, 4,
5 and 6 mm (today's radial slots), each with its own M3 length so the X2216's base threads take the same 2.2 mm at every
thickness, a bench mount that holds a plate exactly as the V2 pod does, and an adapter that puts the same pod interface on
his thrust stand's motor face.

    python3 -m duet.overseer.plate_test [--no-gate]
    -> duet/overseer/coupons/plate_test/: the STLs, pics/<file>.png, plate_test.json, README.md

Files (all posed on their print face, z up off the bed, import as saved):
  plate_3S / 4S / 5S / 6S   design.py motor_plate_local() with MOTOR_PLATE t = 3 / 4 / 5 / 6, nothing else changed (the pod
                            interface: four lugs, Ø3.4 holes on r 21 diagonals; the X2216's radial slots r 8 to 9.5, Ø3.4; the
                            Ø10 centre bore); the plate code and the motor screw recessed 0.4 into the underside (the bed face)
                            between the lugs, away from every washer and boss
  plate_3G                  today's design pick (topo_runs/plate1/pass5/plate1_print.stl, grown), with the 0.6 tall finish
                            bumps under its seat face cut flat so the seat face is the bed face (C)
  mount                     the pod interface (four Ø12 bosses on r 21 diagonals, Ruthex M3 holes Ø4.0 x 6.7, nothing else
                            touching the plate) on a 68 x 68 x 10 block with a Ø29 window under the motor
  stand_adapter             the same four bosses on a 50 x 50 x 9 flange that bolts to the stand's motor face through its
                            diagonal slots into four inserts in its back

Numbers: M mesh, C CAD, E estimate, P measured, spec maker data (dimensions.md M). Run from the repo root.
"""
import argparse, json, os, subprocess, sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "nox"))
from duet.lib import geom as G                     # noqa: E402
from duet.lib import materials as MATS             # noqa: E402
from duet.overseer import design as DS             # noqa: E402
from duet.overseer import coupons as CP            # noqa: E402  print_time_min, solid_check
from duet.bumpers import v2pics as P2              # noqa: E402  the repo's picture tool (no matplotlib)

OUT = os.path.join(HERE, "coupons", "plate_test")
PICS = os.path.join(OUT, "pics")
BRANCH = "claude/duet-version-u2vinb"
PICK = "duet/overseer/topo_runs/plate1/pass5/plate1_print.stl"          # topo/pass5/picks.json plate1 (5 Dec)
ASM = os.path.join(HERE, "overseer_duet_topo.assembly.json")

MP = dict(DS.MOTOR_PLATE)                           # t 3.0, r_disc 15.5, r_lug 21, lug_w 12, hole 3.4, r16 8, r19 9.5, shaft 10, boss_d 12
WASH = DS.SCREWS["M3"]                              # head Ø5.5 x 3.0, washer Ø9 x 0.8 (design.py)
INS = DS.INS                                        # Ruthex M3: hole Ø4.0 x 6.7 (dimensions.md M)
THREAD_DEPTH = 2.8                                  # X2216 II base: 4 x M3 x 0.5, 2.8 deep (dimensions.md M, spec)
ENGAGE = 2.2                                        # today's: M3 x 6 through the 3.0 plate + one 0.8 washer (design.py, C)
INSERT_L = 5.7                                      # Ruthex M3 length (dimensions.md M, spec)
DIAG = (45.0, 135.0, -135.0, -45.0)                 # the plate's lugs and slots, plate frame (x toward the core on the drone)

# label font: strokes in a 1 x 1.4 box (u right, v up), drawn as round-capped bars
FONT = {
    "3": [[(0, 1.4), (1, 1.4), (1, 0), (0, 0)], [(0.3, 0.7), (1, 0.7)]],
    "4": [[(0, 1.4), (0, 0.55), (1, 0.55)], [(0.75, 1.4), (0.75, 0)]],
    "5": [[(1, 1.4), (0, 1.4), (0, 0.75), (1, 0.75), (1, 0), (0, 0)]],
    "6": [[(1, 1.4), (0, 1.4), (0, 0), (1, 0), (1, 0.7), (0, 0.7)]],
    "7": [[(0, 1.4), (1, 1.4), (0.3, 0)]],
    "8": [[(0, 0), (1, 0), (1, 1.4), (0, 1.4), (0, 0)], [(0, 0.7), (1, 0.7)]],
    "9": [[(1, 0.7), (0, 0.7), (0, 1.4), (1, 1.4), (1, 0), (0, 0)]],
    "S": [[(1, 1.2), (0.8, 1.4), (0.2, 1.4), (0, 1.2), (0, 0.9), (0.2, 0.7), (0.8, 0.7), (1, 0.5), (1, 0.2), (0.8, 0), (0.2, 0),
           (0, 0.2)]],
    "x": [[(0, 0), (1, 0.9)], [(0, 0.9), (1, 0)]],
}
TXT = dict(h=2.8, w=2.0, gap=0.9, stroke=0.7, depth=0.4, r=12.25)   # cap height and width at the stroke centre, mm (C)


def screw_len(t):
    """the motor screw: the plate, one 9 x 0.8 washer and ENGAGE into the X2216's base"""
    return t + WASH["washer_t"] + ENGAGE


def pod_len(t):
    """the plate-to-pod screw the drone takes (the thickness study's table, NOTES.md): the shortest sold length that puts
    4.0 to the insert's 5.7 in"""
    for L in (6.0, 8.0, 10.0, 12.0, 14.0, 16.0):
        e = L - t - WASH["washer_t"]
        if 4.0 <= e <= INSERT_L:
            return L, e
    raise ValueError(t)


PLATES = [dict(code=f"{t}S", t=float(t), screw=screw_len(float(t))) for t in (3, 4, 5, 6)]


# ------------------------------------------------------------------------------------------------------------------ geometry
def text_cut(s, centre, h=TXT["h"], w=TXT["w"], gap=TXT["gap"], stroke=TXT["stroke"], depth=TXT["depth"]):
    """the label as a cutter for the underside (z 0), reading right way round when the plate is turned over about its x
    axis: a viewer below sees (u, v) at plate (x, y) = (u, -v); centre is the label's middle in the viewer's frame"""
    k = h / 1.4
    adv = w + gap
    width = len(s) * w + (len(s) - 1) * gap
    u0, v0 = centre[0] - width / 2, centre[1] - h / 2
    bars = []
    for i, ch in enumerate(s):
        for line in FONT[ch]:
            pts = [(u0 + i * adv + p[0] * w, v0 + p[1] * k) for p in line]
            for (ua, va), (ub, vb) in zip(pts[:-1], pts[1:]):
                a = [ua, -va, -0.5]; b = [ub, -vb, -0.5]
                bars.append(G.hull([G.cyl(a, [a[0], a[1], depth], stroke / 2, seg=16),
                                    G.cyl(b, [b[0], b[1], depth], stroke / 2, seg=16)]))
    return G.union(bars)


def plate(t, code, screw):
    """the V2 motor plate at thickness t (design.py, the same function the drone uses), labels cut into its underside"""
    DS.MOTOR_PLATE = dict(MP, t=float(t))
    try:
        body = DS.motor_plate_local()
    finally:
        DS.MOTOR_PLATE = dict(MP)
    labels = [text_cut(code, (0.0, TXT["r"])), text_cut(f"x{screw:.0f}", (0.0, -TXT["r"]))]
    return G.diff(body, labels)


def label_clearance():
    """C: the labels' nearest approach to every washer seat (Ø9, anywhere along each slot), the bore, the rim and the
    pod bosses (Ø12 on r 21), on the drawn plate's underside"""
    half_w = (2 * TXT["w"] + TXT["gap"]) / 2 + TXT["stroke"] / 2
    v_in, v_out = TXT["r"] - TXT["h"] / 2 - TXT["stroke"] / 2, TXT["r"] + TXT["h"] / 2 + TXT["stroke"] / 2
    corners = [np.array([u, v]) for u in (-half_w, half_w) for v in (v_in, v_out)]
    seg = []
    for ang in DIAG:
        e = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        seg.append((e * MP["r16"], e * MP["r19"]))

    def d_seg(p, a, b):
        ab = b - a; s = np.clip((p - a) @ ab / (ab @ ab), 0, 1)
        return float(np.linalg.norm(p - (a + s * ab)))
    washer = min(d_seg(c * [1, sy], a, b) for c in corners for sy in (1, -1) for a, b in seg) - WASH["washer_d"] / 2
    rim = MP["r_disc"] - max(float(np.linalg.norm(c)) for c in corners)
    bore = v_in - MP["shaft"] / 2
    return dict(box_mm=[round(2 * half_w, 2), round(v_out - v_in, 2)], to_washer=round(washer, 2), to_rim=round(rim, 2),
                to_bore=round(bore, 2))


def pick_plate():
    """today's pick, trimmed flat at its seat face (the 0.6 finish bumps under it cut off), in the plate frame"""
    m = trimesh.load(os.path.join(ROOT, PICK), force="mesh")
    A = json.load(open(ASM))
    c = np.array(A["props"][0]["centre"][:2])
    s0 = next(s for s in A["screws"] if s["name"] == "plate 1 to pod +45")["seat"]
    a = np.arctan2(s0[1] - c[1], s0[0] - c[0]) - np.radians(45.0)        # e1 (toward the core) in the drone's plan
    dn = m.face_normals[:, 2] < -0.99
    zc = m.triangles_center[:, 2]
    h, e = np.histogram(zc[dn], bins=np.arange(0.0, 4.01, 0.02), weights=m.area_faces[dn])
    z0 = e[int(np.argmax(h))]                                             # the seat face (drone z -40): the biggest flat
    near = dn & (np.abs(zc - z0 - 0.01) < 0.04)                           # face pointing down in the print file
    z_seat = float(np.average(zc[near], weights=m.area_faces[near]))
    R = np.eye(4); R[:2, :2] = [[np.cos(-a), -np.sin(-a)], [np.sin(-a), np.cos(-a)]]
    T = np.eye(4); T[:3, 3] = [-c[0], -c[1], -z_seat]
    m.apply_transform(R @ T)
    man = _to_manifold(m)
    man = man ^ G.box([-60, -60, 0.0], [60, 60, 20.0])
    info = dict(z_seat_in_print_file_M=round(z_seat, 2), angle_e1_deg=round(float(np.degrees(a)), 2),
                bumps_mm3_M=round(float(m.volume - abs(G.volume(man))), 1))
    return man, info


def _to_manifold(tm):
    import manifold3d as mf
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))


def boss_set(z0, z_top, cuts):
    """the V2 pod's plate interface: four Ø12 bosses on r 21 diagonals, tops at the plate's underside (z_top), a 1.5 cone
    gusset at the foot (z0), Ruthex M3 holes Ø4.0 x 6.7 from the top, then Ø3.4 on to 10.5 deep so a longer screw passes"""
    solids = []
    for ang in DIAG:
        q = MP["r_lug"] * np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        solids.append(G.cyl([q[0], q[1], z0 - 0.5], [q[0], q[1], z_top], MP["boss_d"] / 2, seg=48))
        solids.append(G.cyl([q[0], q[1], z0 - 0.01], [q[0], q[1], z0 + 1.5], MP["boss_d"] / 2 + 2.0, MP["boss_d"] / 2, seg=48))
        cuts.append(G.cyl([q[0], q[1], z_top - INS["depth"]], [q[0], q[1], z_top + 1.0], INS["d"] / 2, seg=32))
        cuts.append(G.cyl([q[0], q[1], z_top - HOLE_DEEP], [q[0], q[1], z_top - INS["depth"] + 0.1], 1.7, seg=24))
    return solids


HOLE_DEEP = 10.5          # the mount's and adapter's boss holes: insert 6.7, then Ø3.4 to 10.5 (one M3 x 12 fits every plate)
GAP = 7.0                 # under the plate: the pod keeps the motor screws' heads and washers (to 4.9 under, pass5h) clear
MOUNT = dict(side=68.0, floor=10.0, r_corner=4.0, window=29.0, bench_r=27.0, bench_d=5.5)
ADAPT = dict(side=50.0, base=9.0, r_corner=3.0, bore=10.0, back_r=10.0)


def vbox(h, z0, z1, r):
    """a square block, its vertical edges rounded (flat top and bottom: no overhang at the bed)"""
    c = h - r
    return G.hull([G.cyl([sx * c, sy * c, z0], [sx * c, sy * c, z1], r, seg=32) for sx in (1, -1) for sy in (1, -1)])


def mount():
    M = MOUNT; z0 = M["floor"]; zt = z0 + GAP; h = M["side"] / 2
    cuts = []
    solids = [vbox(h, 0.0, z0, M["r_corner"])] + boss_set(z0, zt, cuts)
    cuts.append(G.cyl([0, 0, -1.0], [0, 0, zt + 1.0], M["window"] / 2, seg=96))
    for ang in (0.0, 90.0, 180.0, 270.0):
        p = M["bench_r"] * np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        cuts.append(G.cyl([p[0], p[1], -1.0], [p[0], p[1], z0 + 1.0], M["bench_d"] / 2, seg=32))
    return G.diff(G.union(solids), cuts), zt


def adapter():
    A_ = ADAPT; z0 = A_["base"]; zt = z0 + GAP; h = A_["side"] / 2
    cuts = []
    solids = [vbox(h, 0.0, z0, A_["r_corner"])] + boss_set(z0, zt, cuts)
    cuts.append(G.cyl([0, 0, -1.0], [0, 0, zt + 1.0], A_["bore"] / 2, seg=48))
    for ang in DIAG:                       # the stand's diagonal slots (r 7.5 to 14.5): inserts from the back face (the bed)
        q = A_["back_r"] * np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        cuts.append(G.cyl([q[0], q[1], -1.0], [q[0], q[1], INS["depth"]], INS["d"] / 2, seg=32))
    return G.diff(G.union(solids), cuts), zt


# ------------------------------------------------------------------------------------------------------------------ checks
def orient(path, why=None):
    """nox/print_orient.py's numbers for the saved face and the other five: the saved face must hold the most bed contact"""
    import io, contextlib
    import print_orient as PO
    m0 = trimesh.load(path, force="mesh")
    rows = {}
    with contextlib.redirect_stdout(io.StringIO()):
        rows["saved"] = PO.analyse(m0, "saved")
        for ax, nm in ((0, "x"), (1, "y"), (2, "z")):
            for s in (1, -1):
                if ax == 2 and s == -1:
                    continue
                m = m0.copy(); m.apply_transform(PO.rot_to_down(ax, s))
                rows[f"{'-' if s < 0 else '+'}{nm} down"] = PO.analyse(m, nm)
    bed = {k: round(float(v[0]), 1) for k, v in rows.items()}
    best = max(v for k, v in bed.items() if k != "saved")
    out = dict(bed_mm2=bed["saved"], best_other_mm2=best, overhang_mm2=round(float(rows["saved"][1]), 1),
               thin_island_run_mm=round(float(rows["saved"][2]), 1))
    out["ok"] = bool(rows["saved"][2] <= 10.0 and (bed["saved"] >= best - 1.0 or (why and bed["saved"] >= 0.95 * best)))
    if why and bed["saved"] < best - 1.0:
        out["why"] = why
    return out


# ------------------------------------------------------------------------------------------------------------------ pictures
def sheet(path, out, title, lines, col, section_deg=45.0):
    """as printed, from below (the bed face: labels), from above, and a section along a lug's diagonal"""
    from PIL import Image
    m = trimesh.load(path, force="mesh")
    W, H = 1400, 760
    img = Image.new("RGB", (W, H), P2.BG)
    P2.text(img, (24, 14), [title], size=22)
    P2.text(img, (24, 48), lines, size=14)
    top = 56 + 18 * len(lines) + 8
    cell = (W - 48) // 4
    views = [((1, -1.3, 0.9), "as printed"), ((0.0001, 0.0001, -1), "from below (bed face)"), ((0.0001, 0.0001, 1), "from above")]
    sc = None
    flip = m.copy(); flip.apply_transform(np.diag([-1.0, -1.0, 1.0, 1.0]))      # turned 180 about z: from below, the
    for i, (v, nm) in enumerate(views):                                          # labels read as you hold the plate
        bx = (24 + i * cell, top + 24, 24 + (i + 1) * cell - 12, H - 40)        # turned over about its x axis
        s = P2.draw_meshes(img, bx, [(flip if i == 1 else m, col)], v, scale=sc, overhang=True)
        sc = sc or s
        P2.text(img, (bx[0], top), [nm], size=14)
    mr = m.copy()
    c = (m.bounds[0] + m.bounds[1]) / 2
    a = np.radians(-section_deg)
    R = np.eye(4); R[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T = np.eye(4); T[:2, 3] = -c[:2]
    mr.apply_transform(R @ T)
    bx = (24 + 3 * cell, top + 24, W - 24, H - 40)
    P2.draw_section(img, bx, [(mr, col)], scale=sc, origin=[0, 0, 0], normal=(0, 1, 0), axis_line=False)
    P2.text(img, (bx[0], top), ["section along a lug's diagonal"], size=14)
    P2.text(img, (24, H - 30), ["red: overhang past 45 deg; blue: on the bed; 10 mm = %.0f px" % (10 * sc)], size=12,
            fill=(110, 110, 110))
    img.save(out)
    return out


def assembly_png(meshes, out):
    """the mount with plate 4S, its motor (envelope) and screws; the adapter on a stand face block with the same plate"""
    from PIL import Image
    W, H = 1400, 700
    img = Image.new("RGB", (W, H), P2.BG)
    P2.text(img, (24, 14), ["Plate test: how it goes together (C)"], size=22)
    P2.text(img, (24, 48), ["left: bench mount, plate 4S on its four Ø12 bosses (as the V2 pod), X2216 envelope, 4 x M3 x 12 + washers "
                            "into Ruthex inserts",
                            "right: stand adapter on the thrust stand's 50 x 50 x 6 face (grey, Ø33 recess behind), 4 x M3 x 8 "
                            "from the back through its diagonal slots; thrust (+X) lifts the plate off the bosses as on the drone"],
            size=14)
    pl = meshes["plate_4S"]
    mot = G.to_trimesh(G.union([G.cyl([0, 0, 0], [0, 0, 4.0], 13.85, seg=64), G.cyl([0, 0, 4.0], [0, 0, 26.0], 16.0, seg=64),
                                G.cyl([0, 0, 26.0], [0, 0, 37.0], 2.5, seg=24)]))
    heads = []
    for ang in DIAG:
        q = MP["r_lug"] * np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
        heads.append(G.cyl([q[0], q[1], 4.0], [q[0], q[1], 4.8], 4.5, seg=24))
        heads.append(G.cyl([q[0], q[1], 4.8], [q[0], q[1], 7.8], 2.75, seg=24))
    hd = G.to_trimesh(G.union(heads))
    items_l = []
    for tmesh, dz, col in ((meshes["mount"], 0.0, P2.COL["pctg"]), (pl, meshes["mount_z"], (90, 90, 96)),
                           (mot, meshes["mount_z"] + 4.0, (200, 140, 60)), (hd, meshes["mount_z"], P2.COL["steel"])):
        t = tmesh.copy(); t.apply_translation([0, 0, dz]); items_l.append((t, col))
    v = (1, -1.3, 0.75)
    P2.draw_meshes(img, (24, 110, W // 2 - 12, H - 20), items_l, v)
    face = G.to_trimesh(G.diff(G.rbox([-25, -25, -6.0], [25, 25, 0.0], 2.0), [G.cyl([0, 0, -7], [0, 0, -3.0], 16.5, seg=64),
                                                                              G.cyl([0, 0, -7], [0, 0, 1], 5.0, seg=32)]))
    items_r = [(face, (160, 160, 160))]
    for tmesh, dz, col in ((meshes["stand_adapter"], 0.0, P2.COL["pctg"]), (pl, meshes["adapter_z"], (90, 90, 96)),
                           (mot, meshes["adapter_z"] + 4.0, (200, 140, 60)), (hd, meshes["adapter_z"], P2.COL["steel"])):
        t = tmesh.copy(); t.apply_translation([0, 0, dz]); items_r.append((t, col))
    P2.draw_meshes(img, (W // 2 + 12, 110, W - 24, H - 20), items_r, v)
    img.save(out)
    return out


# ------------------------------------------------------------------------------------------------------------------ README
TESTS = {
    "3S": "today's drawn 3 mm plate (the print folder's motor_plate_1.stl plus its labels): the baseline",
    "4S": "+1 mm under every screw head, M3 x 7: the same 2.2 of thread in the motor, 1 mm more clamped",
    "5S": "+2 mm clamped, M3 x 8",
    "6S": "+3 mm clamped, M3 x 9 (on the drone 6 mm needs the plate-down option or the HU rods moved, since a 3 mm rise brings HU-RC to 11.82 of the prop band, under 12: NOTES.md, Motor plate "
          "thickness)",
    "3G": "today's design pick as it would fly (pass5, grown): does what is on the drone crack",
}


def readme(res):
    rows = res["files"]; pl = [r for r in rows if r["kind"] == "plate"]
    mt = next(r for r in rows if r["kind"] == "mount"); ad = next(r for r in rows if r["kind"] == "adapter")
    base = "duet/overseer/coupons/plate_test"
    g_cf = sum(r["grams_M"] for r in pl); g_pc = mt["grams_M"] + ad["grams_M"]
    t_all = sum(r["time_min_E"] for r in rows)
    trim = next(r for r in pl if r["code"] == "3G")["trim"]
    lc = res["label_clearance_C"]

    def sz(r):
        return " x ".join(f"{v:g}" for v in r["size_mm_M"])
    L = ["# Motor plate crack test (Overseer V2)", "",
         "Spark 6 Dec, his finding: \"the cracking around the motor mounts had to do with how much material is behind the screw "
         "that we mount it with and the motor base ... the same arm with less material cracked\", then \"no not around the screw "
         "i meant how long the screw is\". So the variable is the material clamped between the screw head and the motor's base: "
         "the plate's thickness, with a screw long enough to keep the same thread in the motor. \"lets build a motor test mount "
         "and multiple plate thicknesses so i can test which one cracks and which ones hold\".", "",
         f"Script: `duet/overseer/plate_test.py` (`python3 -m duet.overseer.plate_test` from the repo root rewrites every file "
         f"here). Numbers: M mesh, C CAD, E estimate, P measured, spec maker data (`nox/dimensions.md` M).", "",
         f"![how it goes together](pics/_assembly.png)", "",
         "## Which plate is V2 today", "",
         f"- **Design pick (what the V2 assembly flies):** `{PICK}`, the grown pass5 plate (`duet/overseer/topo/pass5/picks.json`, "
         "5 Dec), posed in `overseer_duet_topo.assembly.json` as `duet/overseer/meshes_topo/plate1_topo.stl`; 3.67 g PCTG-CF (M), "
         "3.0 at every screw seat (M). Here: `plate_3G.stl`.",
         "- **Print folder:** `duet/overseer/print/motor_plate_1.stl` (print set of 4 Dec, before the pick) is still the drawn 3.0 "
         "plate, 4.19 g. Here: `plate_3S.stl` is that plate exactly, plus its labels.",
         f"- The pick's own print file stands on finish bumps: 0 mm2 on the bed, its seat face {trim['z_seat_in_print_file_M']} up "
         f"(M). `plate_3G.stl` has them cut flat ({trim['bumps_mm3_M']} mm3, M); nothing else changed. Its disc between the eight "
         "screw pads also sits 0.5 over the seat plane (2.5 thick under the motor), so that part prints as a short bridge.", "",
         "## Files", "",
         "| File | What it tests | Material | g (M) | Size mm (M) | Print min (E) | Solid check | Picture |",
         "|---|---|---|---|---|---|---|---|"]
    for r in pl:
        L.append(f"| `{os.path.basename(r['file'])}` | {TESTS[r['code']]} | {r['material']} | {r['grams_M']:.2f} | {sz(r)} | "
                 f"{r['time_min_E']:.0f} | {r.get('solid', '-')} | `pics/{os.path.basename(r['picture'])}` |")
    L.append(f"| `mount.stl` | the bench mount: holds a plate exactly as the V2 pod does (four Ø12 bosses on r 21 diagonals, "
             f"Ruthex M3, nothing else under the plate for {GAP:g} mm), on a {MOUNT['side']:g} x {MOUNT['side']:g} x "
             f"{MOUNT['floor']:g} block with a Ø{MOUNT['window']:g} window to watch the underside | {mt['material']} | "
             f"{mt['grams_M']:.2f} | {sz(mt)} | {mt['time_min_E']:.0f} | {mt.get('solid', '-')} | `pics/mount.png` |")
    L.append(f"| `stand_adapter.stl` | the same pod interface on the thrust stand's motor face, so a plate runs at full thrust | "
             f"{ad['material']} | {ad['grams_M']:.2f} | {sz(ad)} | {ad['time_min_E']:.0f} | {ad.get('solid', '-')} | "
             f"`pics/stand_adapter.png` |")
    L += ["", f"Total {g_cf:.1f} g PCTG-CF + {g_pc:.1f} g PCTG, about {t_all / 60:.1f} h of printing (E). Print a second set of "
               "plates if you want a repeat (about 2 h, 29 g).", "",
          "The plates are design.py's own `motor_plate_local()` with only `t` changed: the pod interface (four lugs, Ø3.4 holes on "
          "r 21 diagonals), the X2216's radial slots (Ø3.4, r 8 to 9.5, its 16 and 19 pairs either way round) and the Ø10 centre "
          "bore, exactly as on the drone (C). The same shapes went through the thickness study (`duet/overseer/plate_t.py`, GitHub "
          "run 47578462488): every thickness passed drawn. On the drone the extra thickness goes up (the motor rises t - 3, the "
          "plate's underside stays on the pod bosses), so the mount's bosses are the same for every plate.", "",
          f"Labels: recessed {TXT['depth']} into the underside (the bed face), strokes {TXT['stroke']}, {TXT['h']} tall: the plate "
          f"code on one side of the bore and the motor screw length on the other (`x7` = M3 x 7). They sit between the lugs, "
          f"{lc['to_washer']} clear of any washer wherever it sits on its slot, {lc['to_rim']} in from the rim, off every boss "
          "(C): outside every screw's clamp and the plate's load path. If a crack starts at a label, write that down apart.", "",
          "The mount's bosses are rigid where the drawn pod's sit on Ø6 ribs, and the grown pods in the pick reach up under more "
          "of the plate (M). Bosses-only on a rigid base is the harsher case for the plate: a plate that holds here holds on "
          "either pod (C).", "",
          "## Screws, inserts, torque", "",
          f"The X2216's base threads are M3 x 0.5, {THREAD_DEPTH} deep (spec, `nox/dimensions.md` M; not measured). Today's 3 mm "
          f"plate takes M3 x 6 with one 9 x 0.8 washer: {ENGAGE} in the motor (design.py). Each plate keeps that {ENGAGE}: screw "
          f"= t + 0.8 + {ENGAGE}, {THREAD_DEPTH - ENGAGE:.1f} short of the threads' bottom (C on the spec; screw length tolerance "
          "about 0.2, E).", "",
          "| Plate | t | Motor to plate (from below) | In the motor | Plate to mount, one set for all | In the insert | Drone's plate-to-pod screw |",
          "|---|---|---|---|---|---|---|"]
    for r in pl:
        L.append(f"| {r['code']} | {r['t']:g} | {r['motor_screw']} + one 9 x 0.8 washer | {r['motor_thread_in']:.1f} | "
                 f"{r['pod_screw_one_set']} + washer | {r['pod_thread_in_one_set']:.1f} | {r['pod_screw_drone']} + washer "
                 f"({r['pod_thread_in_drone']:.1f} in) |")
    L += ["",
          "- M3 x 7 and M3 x 9 are less common lengths. If you cannot get them: 4S takes M3 x 8 with two washers and 6S M3 x 10 with "
          "two washers (2.4 in the motor, the thickness study's pick). That keeps the clamp the same; the thread goes up 0.2.",
          f"- Measure first (P): run an M3 x 10 into one motor's base by hand until it stops, measure the gap under its head; "
          f"depth = 10 minus the gap. If it reads under {THREAD_DEPTH}, stop and say so (the lengths move).",
          f"- The mount's insert holes run {HOLE_DEEP} deep (Ø4.0 x 6.7, then Ø3.4), so one set of 4 x M3 x 12 + washers holds every "
          "plate and the plates swap with the same screws. The drone's own lengths fit too.",
          "- Stand adapter to the stand: 4 x M3 x 8 + washers from inside the arm's channel through the face's diagonal slots "
          f"(r {ADAPT['back_r']:g}, inside the 19 x 19 range) into the adapter's back inserts: 3 face + 0.8 washer, 4.2 in the "
          "insert. Line the adapter's edges up with the face's 50 x 50 edges: then the plate's axis is the thrust line.",
          "- Inserts: 12 Ruthex M3 (Ø4.0 x 5.7): 4 in the mount's bosses, 4 in the adapter's bosses (from the top), 4 in the "
          "adapter's back (from the back face). Flush, square.",
          "- Buy or check: 4 each of M3 x 6, 7, 8, 9 (socket head); 4 x M3 x 12; 4 x M3 x 8; 16 x M3 9 x 0.8 washers; 12 Ruthex "
          "M3; 4 x M5 bolts if the mount goes on a bench.",
          "- Torque (E: no maker number in the repo): motor screws 0.5 N m to assemble, the ladder below stops at 0.8 N m (2.2 of "
          "thread in the motor's aluminium base strips at about 1 N m, E); plate to mount and adapter to stand 0.5 N m (a Ruthex "
          "M3 spins in PCTG well above that, E). Dry, no threadlocker, so a turned screw shows.", "",
          "## Print", "",
          "- Plates: PCTG-CF, hardened nozzle. Import as saved: underside down, the labels on the bed (they print as gaps in the "
          "first layers), do not re-orient. 6 walls, 100 %, 5 top / 5 bottom, 0.16 mm layers, no supports, no brim (bed contact "
          + ", ".join(f"{r['code']} {r['orient']['bed_mm2']:.0f}" for r in pl if r.get("orient")) + " mm2, M). 3G: its disc "
          "between the pads bridges 0.5 over the bed; no supports under it.",
          f"- Mount: PCTG, floor down as saved, 6 walls, 100 %, 5 top / 5 bottom, 0.2 mm layers, no supports needed, no brim "
          f"(bed contact {mt.get('orient', {}).get('bed_mm2', 0):.0f} mm2, M). Solid so it is never the part that breaks.",
          f"- Stand adapter: PCTG, back face down as saved, 6 walls, 100 %, 0.2 mm layers, no supports (the four Ø4 insert holes in "
          f"the back bridge over at 6.7), no brim (bed contact {ad.get('orient', {}).get('bed_mm2', 0):.0f} mm2, M).",
          "- Every file: `nox/solid_check.py` PASS on the exact STL (table above); `nox/print_orient.py`: the saved face has the "
          "most bed contact, except the labelled plates, whose top face has the labels' 23 mm2 more (the underside stays down so "
          "the labels read from below and keep off the motor's seat).", "",
          "## Test procedure", "",
          "1. Measure one motor's thread depth (above). Clamp the mount in a vise by its floor, or bolt it down.",
          "2. Per plate: on the bench, bolt the motor to the plate with that plate's screws + washers (table), 0.5 N m, and draw a "
          "paint line across each head and the washer. Set the plate on the mount's bosses, 4 x M3 x 12 + washers, 0.5 N m.",
          "3. Torque ladder: take the motor screws to 0.6, 0.7, 0.8 N m. After each step look through the window and round the "
          "motor base with a light and a loupe: white stress marks or a crack from a slot end, the washer sinking in, the lug "
          "roots, the bore.",
          "4. Side load: hook a luggage scale round the bell's top and pull sideways, toward a boss, then between two bosses: 10 N "
          "steps to 60 N, look after each. To find where it breaks, go on in 20 N steps until something cracks (a spare motor "
          "for this: past about 60 N the bearings take it too, E).",
          "5. Thrust: plates that held go on the stand adapter (prop pulling the motor away from the face, as on the drone, where "
          "thrust lifts the plate off the bosses onto its four screws): 5 min at hover, 3 x 1 min at full throttle. Then check "
          "the paint lines (a turned screw lost its clamp), the breakaway torque, and look again.",
          "6. A plate holds when nothing whitens or cracks and every paint line is unmoved after all steps. The thinnest plate "
          "that holds is the answer.", "",
          "Record one row a plate (copy into the chat or a sheet) and one photo a step, `<code>_<step>.jpg`:", "",
          "| Plate | Screws used | Thread depth (P) | First mark at torque | Side load at first mark / crack | Where | Paint lines after thrust | Breakaway N m | Holds? |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in pl:
        L.append(f"| {r['code']} | {r['motor_screw']} | | | | | | | |")
    L += ["", "## Laptop slicing session", "", "```",
          "Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git "
          f"fetch origin {BRANCH} && git checkout FETCH_HEAD -- {base} (the files only; stay on main).",
          f"Part: Overseer V2 motor plate crack test, files {base}/ (every file solid_check PASS): PCTG-CF plates "
          + ", ".join(f"{os.path.basename(r['file'])} ({r['grams_M']:.2f} g, {sz(r)} mm)" for r in pl)
          + f"; PCTG mount.stl ({mt['grams_M']:.1f} g, {sz(mt)} mm) and stand_adapter.stl ({ad['grams_M']:.1f} g, {sz(ad)} mm).",
          "Bambu Studio, A1 mini. Plate 1, PCTG-CF with the hardened nozzle: the five plates, each imported as saved (underside "
          "down, the recessed labels on the bed, do not re-orient), no supports, no brim, 6 walls, 100 % infill, 5 top / 5 bottom, "
          "0.16 mm layers. Plate 2, PCTG: mount.stl and stand_adapter.stl as saved (flat face down, do not re-orient), tree(auto) "
          "supports 30 deg global (should make none), 6 walls, 100 % infill, 5 top / 5 bottom, 0.2 mm layers, no brim.",
          "Ctrl+R slice; report time, filament g, support g per plate (over ~25 % of a part's mass: stop and tell Spark). Check the "
          "labels show as gaps in the plates' first layers (3S x6, 4S x7, 5S x8, 6S x9), the slots, bores and insert holes stay "
          "free of support, and 3G's disc between its pads bridges with nothing under it.",
          "Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.",
          "```", ""]
    open(os.path.join(OUT, "README.md"), "w").write("\n".join(L))


# ------------------------------------------------------------------------------------------------------------------ main
def export(man, name, mat, gate=True, why=None):
    path = os.path.join(OUT, name + ".stl")
    G.save(man, path)
    tm = trimesh.load(path, force="mesh")
    row = dict(file=os.path.relpath(path, ROOT), material=MATS.MAT[mat]["label"], material_key=mat,
               grams_M=round(abs(float(tm.volume)) * MATS.rho(mat), 2), size_mm_M=[round(float(v), 1) for v in tm.extents],
               time_min_E=round(CP.print_time_min(tm), 0), watertight=bool(tm.is_watertight))
    if gate:
        row["solid"], row["solid_line"] = CP.solid_check(path)
        row["orient"] = orient(path, why)
    return row, tm


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-gate", action="store_true")
    a = ap.parse_args(argv)
    os.makedirs(PICS, exist_ok=True)
    rows, meshes = [], {}
    for p in PLATES:
        L = p["screw"]
        assert ENGAGE <= THREAD_DEPTH - 0.5, "the motor screw would reach within 0.5 of the thread's bottom"
        r, tm = export(plate(p["t"], p["code"], L), f"plate_{p['code']}", "pctg_cf", not a.no_gate,
                       why="underside down: its recessed labels read from below and stay off the motor's seat (the top face "
                           "has the labels' 23 mm2 more)")
        pl, pe = pod_len(p["t"])
        r.update(kind="plate", code=p["code"], t=p["t"], motor_screw=f"M3 x {L:.0f}", motor_washers=1,
                 motor_thread_in=round(L - p["t"] - WASH["washer_t"], 2), pod_screw_drone=f"M3 x {pl:.0f}", pod_thread_in_drone=pe,
                 pod_screw_one_set="M3 x 12", pod_thread_in_one_set=round(min(12.0 - p["t"] - WASH["washer_t"], INSERT_L), 2),
                 label=[p["code"], f"x{L:.0f}"])
        rows.append(r); meshes[f"plate_{p['code']}"] = tm
    man, info = pick_plate()
    r, tm = export(man, "plate_3G", "pctg_cf", not a.no_gate)
    r.update(kind="plate", code="3G", t=3.0, motor_screw="M3 x 6", motor_washers=1, motor_thread_in=ENGAGE,
             pod_screw_drone="M3 x 8", pod_thread_in_drone=4.2, pod_screw_one_set="M3 x 12", pod_thread_in_one_set=INSERT_L,
             label=None, source=PICK, trim=info)
    rows.append(r); meshes["plate_3G"] = tm
    m, zt = mount()
    r, tm = export(m, "mount", "pctg", not a.no_gate)
    r.update(kind="mount", plate_underside_z=zt)
    rows.append(r); meshes["mount"] = tm; meshes["mount_z"] = zt
    m, zt = adapter()
    r, tm = export(m, "stand_adapter", "pctg", not a.no_gate)
    r.update(kind="adapter", plate_underside_z=zt, stand_screw="M3 x 8", stand_thread_in=round(8.0 - 3.0 - WASH["washer_t"], 2))
    rows.append(r); meshes["stand_adapter"] = tm; meshes["adapter_z"] = zt
    # pictures
    for r in rows:
        nm = os.path.splitext(os.path.basename(r["file"]))[0]
        col = (90, 90, 96) if r["material_key"] == "pctg_cf" else P2.COL["pctg"]
        if r["kind"] == "plate":
            ttl = f"{nm}.stl: motor plate {r['code']} ({r['t']:g} mm), {r['material']}"
            ln = [f"{r['grams_M']} g (M), {' x '.join(str(v) for v in r['size_mm_M'])} mm, about {r['time_min_E']:.0f} min (E); "
                  f"solid check {r.get('solid', '-')}",
                  f"motor to plate: {r['motor_screw']} + one 9 x 0.8 washer from below, {r['motor_thread_in']} in the X2216's base "
                  f"(threads {THREAD_DEPTH} deep, spec)",
                  f"plate to mount: {r['pod_screw_one_set']} + washer into the Ruthex inserts (drone: {r['pod_screw_drone']})",
                  ("label recessed 0.4 in the underside: " + " / ".join(r["label"])) if r["label"] else
                  "today's design pick (pass5, grown): no label, its organic shape is the mark"]
        elif r["kind"] == "mount":
            ttl = f"{nm}.stl: bench mount (the V2 pod's plate interface), {r['material']}"
            ln = [f"{r['grams_M']} g solid (M), {' x '.join(str(v) for v in r['size_mm_M'])} mm, about {r['time_min_E']:.0f} min (E); "
                  f"solid check {r.get('solid', '-')}",
                  "four Ø12 bosses on r 21 diagonals, Ruthex M3 from the top, 7 clear under the plate; Ø29 window under the motor",
                  "bench: Ø5.5 holes on the axes at r 27 (M5), sides flat for a vise"]
        else:
            ttl = f"{nm}.stl: thrust stand adapter, {r['material']}"
            ln = [f"{r['grams_M']} g solid (M), {' x '.join(str(v) for v in r['size_mm_M'])} mm, about {r['time_min_E']:.0f} min (E); "
                  f"solid check {r.get('solid', '-')}",
                  "back (bed face): 4 Ruthex M3 at r 10 on the diagonals for 4 x M3 x 8 through the stand's diagonal slots",
                  "front: the pod's four Ø12 bosses on r 21 diagonals, Ruthex M3, 7 clear under the plate; Ø10 centre bore"]
        r["picture"] = os.path.relpath(sheet(os.path.join(ROOT, r["file"]), os.path.join(PICS, nm + ".png"), ttl, ln, col), ROOT)
    asm_png = os.path.relpath(assembly_png(meshes, os.path.join(PICS, "_assembly.png")), ROOT)
    res = dict(source="duet/overseer/plate_test.py (Spark 6 Dec: motor plate crack test)", branch=BRANCH,
               v2_plate_today=dict(design_pick=PICK, assembly_mesh="duet/overseer/meshes_topo/plate1_topo.stl",
                                   print_folder="duet/overseer/print/motor_plate_1.stl (drawn 3.0, print set of 4 Dec)"),
               thread_depth_spec=THREAD_DEPTH, engagement_C=ENGAGE, label=TXT, label_clearance_C=label_clearance(),
               mount=MOUNT, adapter=ADAPT, gap_under_plate=GAP, hole_deep=HOLE_DEEP, assembly_picture=asm_png, files=rows)
    json.dump(res, open(os.path.join(OUT, "plate_test.json"), "w"), indent=1, default=float)
    readme(res)
    for r in rows:
        print(f"{os.path.basename(r['file']):24s} {r.get('solid', '-'):4s} {r['grams_M']:6.2f} g {r['size_mm_M']} "
              f"{r['time_min_E']:.0f} min  orient {r.get('orient', {}).get('ok')}", flush=True)
    return res


if __name__ == "__main__":
    main()
