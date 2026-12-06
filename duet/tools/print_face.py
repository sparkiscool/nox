"""Print-face pass rule (Spark 6 Dec, relayed: "im fine with no bed contacts for nodes and stuff that are supposed to be organic
those can be with supports thats fine" and "yes parts where a flat face is actually required needs to be flat").

Two kinds of printed part (the list is KIND below, with the reason for each):
  flat     plate- or seat-like parts (motor plates, pods, core, head mount, pack carrier, flow clip, TPU pads and domes). PASS needs
           a real flat bed face: the coplanar face nox/print_orient.py counts as bed contact (normal under -0.99, within 0.3 of the
           lowest point) is FLAT_SHARE (DEFAULT 25 %) or more of the part's footprint (its shadow on the bed), or it covers
           SEAT_COVER (DEFAULT 90 %) of every seat that faces the bed.
  organic  nodes, lugs, the rear stop: no bed face needed; supports are fine, but none may touch a fit feature.
Every part, either kind:
  supports  where print_orient puts support (a face pointing down within 60 deg of straight down, not on the bed), a column runs
            straight down to the part or the bed (GRID raster). A column whose ceiling is on a fit feature, that lands on one or that
            passes through a bore fails the part. Inside a bore or hole the design's own rule decides (design.py SOCKET_FX: a face
            at 44 deg or steeper prints unsupported, the teardrop roof; a flat strip no wider than BRIDGE_MM is bridged).
  seats     every mating face (a motor seat, a pad under a screw, a boss top, a camera post top, a bumper face's floor, the L2 plate)
            flat to FLAT_TOL (0.1 mm) over the part of it that is there, and SEAT_PRESENT (DEFAULT 80 %) of it there.
A part whose supports hit a fit feature is tried on 26 other print directions; the best clear one is reported (a turn of 180 deg
keeps the layer planes, so the part's vm:1.54 / im rating stands; any other direction needs a re-rate).

Fit features come from the design data, never from the mesh: duet/overseer/overseer_duet_topo.assembly.json (the V2 build that
topo_swap posed: carbon ends, screws, tips) with overseer_duet_topo.frame.json (socket depth and bore), design.py's constants
(SOCKET_FX, INS, MOTOR_PLATE, ELEC, SCREWS), v2.py's FACE and RET16, and topo_prep's regions (the rear stop's bond and pack patch).

    python3 duet/tools/print_face.py                      # every V2 print file and grown pick -> duet/overseer/print_face/
    python3 duet/tools/print_face.py --only "node T0,motor plate 1"
    python3 duet/tools/print_face.py --file some_print.stl --part "motor pod 2" [--drone some_drone.stl] [--orient]
      exit 1 when a checked part fails. Results: print_face.json, pics/<file>.png (bed face from below, support columns from the
      side; blue bed, orange supports, red supports on a fit feature, purple fit features)

Numbers: M mesh, C CAD (design data), E estimate. Materials as today (PCTG, PCTG-CF); Spark's spools (branch materials-spools) do not
change this check.
"""
import os, sys, json, math, argparse, io, contextlib
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, os.path.join(ROOT, "nox"))
sys.path.insert(0, ROOT)
import print_orient as PO                                     # noqa: E402  nox/print_orient.py (read only): bed and overhang rule

OV = os.path.join(DUET, "overseer")
ASM = os.path.join(OV, "overseer_duet_topo.assembly.json")
FRAME = os.path.join(OV, "overseer_duet_topo.frame.json")
GROWN = os.path.join(OV, "topo", "grown_view.json")
PRINTSET = os.path.join(OV, "print", "print.json")
OUT = os.path.join(OV, "print_face")

# ---------------------------------------------------------------------------------------------------------------- the rule
SUPPORT_NZ = -0.5       # nox/print_orient.py analyse(): overhang = a face whose normal is within 60 deg of straight down
BED_NZ, BED_DZ = -0.99, 0.3   # print_orient: bed contact = faces pointing down (n_z < -0.99) within 0.3 of the lowest point
FLAT_SHARE = 0.25       # DEFAULT: a flat part's bed face >= 25 % of its footprint (shadow on the bed) ...
SEAT_COVER = 0.90       # DEFAULT: ... or the bed face covers >= 90 % of every seat facing the bed
FLAT_TOL = 0.1          # Spark (relayed): a mating face is flat to 0.1 mm
SEAT_PRESENT = 0.80     # DEFAULT: at least this share of a seat's area is there (within 1 mm of its plane, holes taken out)
BORE_SELF_NZ = -0.766   # in a fit feature a face at 40 deg or steeper prints unsupported (design.py SOCKET_FX: the 45 deg teardrop
#                         roof, 5 deg for the mesh's facets)
BRIDGE_MM = 6.5         # DEFAULT: a ceiling inside a hole no wider than the hole (and this) is bridged, its support blocked in the
#                         hole (the slicing prompt: supports kept out of the sockets and screw holes): a blind bore's floor facing
#                         down (3.2 / 6.2), an insert hole's (4.0), a teardrop's flat (0.2 / 0.8)
HIT_MIN_MM2 = 1.0       # DEFAULT: a fit feature's hit smaller than this (4 cells at 0.5) is below the raster's resolution, reported
#                         under support_noise, not a fail (a tree support's tip is about 1 mm across)
GRID = 0.5              # support raster pitch, mm (coarser for big parts: <= MAX_RAYS rays)
MAX_RAYS = 120000

# design constants (C), copied from the design modules so the check runs without building the drone
INS_D, INS_L = 4.0, 6.7                     # design.py INS: Ruthex M3 hole Ø4.0 x 6.7
CLEAR_D = 3.4                               # design.py MOTOR_PLATE hole: M3 clearance
WASHER_R = 4.5                              # design.py SCREWS M3 washer Ø9
PLATE_T = 3.0                               # design.py MOTOR_PLATE t
BOSS_R = 6.0                                # design.py MOTOR_PLATE boss_d 12 (pod bosses), the L2 plate's Ø12 pads
MOTOR_SEAT_R, SHAFT_R = 14.0, 5.0           # the X2216's base on the plate (E: Ø28), shaft bore Ø10 (MOTOR_PLATE shaft)
CAM_BOARD_T, CAM_POST_R, CAM_HOLE_D, CAM_HOLE_L = 1.6, 4.25, 3.2, 6.0   # design.py cam_mount: board 1.6, posts Ø8.5; V2 Ø3.2 x 6 holes
FACE_R_FLOOR, FACE_PILOT_D, FACE_PILOT_L, FACE_HEAD_OVER = 9.2, 4.0, 7.0, 8.05 - 1.65   # v2.py FACE, RET16 (screw seat over floor)
L2_PLATE_T = 4.0                            # design.py head: the 4 mm L2 plate, screws from behind
PI_HOLE_D, PI_HOLE_L, PI_POST_R = 2.2, 4.0, 3.5   # assembly: "Ø2.2 x 4 pilot in the core's post", Ø7 posts
FC_STACK_H, FC_POST_R = 17.5, 5.0           # design.py ELEC stack_h, fc_post_d 10 (the stud's post under the stack, E)
FLOW_FLANGE_T = 3.0                         # assembly flow clip: 3.0 flange on two M3 x 10

# ---------------------------------------------------------------------------------------------------------------- the parts
# name -> (kind, why). Mirror twins and posed copies take their base's kind.
KIND = {
    "motor plate": ("flat", "a plate: its pads seat on the pod's bosses and the motor's base seats on it"),
    "motor pod": ("flat", "its four boss tops are the motor plate's seat"),
    "core": ("flat", "the electronics' seats (posts, shelf, floor bosses) and the pack's claws"),
    "head mount": ("flat", "the L2's base seats on its plate"),
    "pack carrier": ("flat", "the pack's spine plate and the strap bars' feet"),
    "flow clip": ("flat", "a flange on two screws into the core's floor bosses"),
    "anti-slip pad": ("flat", "a flat TPU strip"),
    "dome": ("flat", "its base seats on the node's face floor (TPU)"),
    "node": ("organic", "a socket node: grown round its bores, supports allowed off its fit features"),
    "pack rear stop": ("organic", "two posts and two bonded arms, grown: supports allowed off the bond and the pack faces"),
}
# the print-face worker's parts (6 Dec); every other part is reported for its owner
MINE = {"motor plate 1", "motor plate 2", "motor plate 3", "motor plate 4", "motor pod 2", "motor pod 3", "node B2", "node B4", "node B3",
        "node RC", "node T0", "node T7", "node T3", "node T4", "node CMB", "node CML", "node CMR", "node RB", "node KB+", "node KB-",
        "pack rear stop"}


def kind_of(name):
    for k, v in KIND.items():
        if name == k or name.startswith(k + " ") or name.startswith(k):
            return v
    return ("organic", "not listed: treated as organic")


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def load(path):
    """nox/solid_check.py's loading: trimesh.load(path, force="mesh")"""
    return trimesh.load(path, force="mesh")


# ---------------------------------------------------------------------------------------------------------------- fit features
def body_part(pb):
    if pb.startswith("P") and pb[1:].isdigit():
        return f"motor pod {int(pb[1:]) + 1}"
    return {"core": "core", "carrier": "pack carrier", "head": "head mount"}.get(pb, "node " + pb)


def bore(name, a0, u, L, r, what):
    """a hole as a cylinder: a0 its floor (deepest point), u out toward the mouth, L its depth, r its radius"""
    return dict(kind="bore", what=what, name=name, a0=np.asarray(a0, float), u=unit(u), L=float(L), r=float(r))


def seat(name, c, n, r, r_in=0.0, what="seat"):
    """a mating face: a flat disc or annulus at c facing n (out of the part)"""
    return dict(kind="seat", what=what, name=name, c=np.asarray(c, float), n=unit(n), r=float(r), r_in=float(r_in))


def features(name, A, F):
    """every fit feature of this printed part in the drone frame (C, from the design data)"""
    out = []
    nn = F["node_names"]
    carbon = {c["name"]: c for c in A["carbon"]}
    for m in F["members"]:
        c = carbon.get(m["name"])
        if c is None:
            continue
        for key, idx in (("socket_i", "i"), ("socket_j", "j")):
            s = m.get(key)
            if not s or body_part(s["printed_body"]) != name:
                continue
            node = nn[m[idx]]
            ia = 0 if c["a"] == node else 1
            a0, o = np.asarray(c["ends"][ia], float), np.asarray(c["ends"][1 - ia], float)
            out.append(bore(f"socket {m['name']} at {node}", a0, o - a0, s["depth_mm"], s["bore_mm"] / 2, "rod socket"))
    nodes = {n: np.asarray(p, float) for n, p in zip(nn, F["nodes"])}
    for sc in A.get("screws", []):
        g, q, a = sc["group"], np.asarray(sc["seat"], float), unit(sc["out"])
        nm = sc["name"]
        if g == "camera" and name == f"node {sc.get('node')}":
            top = q - a * CAM_BOARD_T
            out.append(seat(f"{nm} post top", top, a, CAM_POST_R, CAM_HOLE_D / 2, "camera post"))
            out.append(bore(f"{nm} insert hole", top - a * CAM_HOLE_L, a, CAM_HOLE_L, CAM_HOLE_D / 2, "insert hole"))
        elif g == "bumper" and name == f"node {sc.get('node')}":
            fl = q - a * FACE_HEAD_OVER                                   # the pilot's mouth on the face's floor
            out.append(bore(f"{nm} pilot", fl - a * FACE_PILOT_L, a, FACE_PILOT_L, FACE_PILOT_D / 2, "insert hole"))
            n_ = sc.get("node")
            tip = (A.get("tips") or {}).get(n_) or {}
            if tip.get("face") and not any(f["name"] == f"face {n_} floor" for f in out):
                v = unit(tip["v"])
                out.append(seat(f"face {n_} floor", nodes[n_] + v * tip["face"]["z_f"], v, FACE_R_FLOOR, 0.0, "bumper face"))
        elif g == "motor plate":
            k = int(nm.split()[1])
            if name == f"motor pod {k}":
                top = q - a * PLATE_T
                out.append(seat(f"{nm}: boss top", top, a, BOSS_R, INS_D / 2, "plate seat"))
                out.append(bore(f"{nm}: insert hole", top - a * INS_L, a, INS_L, INS_D / 2, "insert hole"))
            if name == f"motor plate {k}":
                out.append(seat(f"{nm}: washer face", q, a, WASHER_R, CLEAR_D / 2, "screw seat"))
                out.append(seat(f"{nm}: pad on the boss", q - a * PLATE_T, -a, BOSS_R, CLEAR_D / 2, "pad"))
                out.append(bore(f"{nm}: hole", q - a * PLATE_T, a, PLATE_T, CLEAR_D / 2, "screw hole"))
        elif g == "motor":
            k = int(nm.split()[1])
            if name == f"motor plate {k}":
                out.append(seat(f"{nm}: washer face", q, a, WASHER_R, CLEAR_D / 2, "screw seat"))
                out.append(bore(f"{nm}: slot", q, -a, PLATE_T, CLEAR_D / 2, "screw hole"))
                ms = f"motor {k} seat"
                if not any(f["name"] == ms for f in out):
                    pc = nodes[f"P{k - 1}"]
                    out.append(seat(ms, [pc[0], pc[1], q[2] + PLATE_T], -a, MOTOR_SEAT_R, SHAFT_R, "motor seat"))
        elif g == "L2" and name == "head mount":
            out.append(seat(f"{nm}: washer face", q, a, WASHER_R, CLEAR_D / 2, "screw seat"))
            out.append(seat(f"{nm}: L2 pad", q - a * L2_PLATE_T, -a, BOSS_R, CLEAR_D / 2, "L2 seat"))
            out.append(bore(f"{nm}: hole", q - a * L2_PLATE_T, a, L2_PLATE_T, CLEAR_D / 2, "screw hole"))
        elif g == "Pi 5" and name == "core":
            top = q - a * 1.6
            out.append(seat(f"{nm}: post top", top, a, PI_POST_R, PI_HOLE_D / 2, "Pi post (E)"))
            out.append(bore(f"{nm}: pilot", top - a * PI_HOLE_L, a, PI_HOLE_L, PI_HOLE_D / 2, "pilot hole"))
        elif g == "FC stack" and name == "core":
            top = q - a * FC_STACK_H
            out.append(seat(f"{nm}: post top", top, a, FC_POST_R, INS_D / 2, "FC post (E)"))
            out.append(bore(f"{nm}: insert", top - a * INS_L, a, INS_L, INS_D / 2, "insert hole (E)"))
        elif g == "flow":
            face = q - a * FLOW_FLANGE_T
            if name == "core":
                out.append(seat(f"{nm}: boss face", face, -a, BOSS_R, INS_D / 2, "flow boss"))
                out.append(bore(f"{nm}: insert", face + a * INS_L, -a, INS_L, INS_D / 2, "insert hole"))
            if name == "flow clip":
                out.append(seat(f"{nm}: washer face", q, a, WASHER_R, CLEAR_D / 2, "screw seat"))
                out.append(seat(f"{nm}: flange on the boss", face, -a, BOSS_R, CLEAR_D / 2, "flange"))
                out.append(bore(f"{nm}: hole", face, a, FLOW_FLANGE_T, CLEAR_D / 2, "screw hole"))
    if name == "pack rear stop":                     # topo_prep's regions: the bond under the aft bar and the pack's patch
        sd = os.path.join(OV, "topo", "pass7", "rearstop")
        if os.path.exists(os.path.join(sd, "setup.json")):
            js = json.load(open(os.path.join(sd, "setup.json")))
            R = np.asarray(js["R_drone_to_print"], float); T = np.eye(4); T[:3, :3] = R.T
            for rn, fn in js["regions"].items():
                r = load(os.path.join(sd, fn)); r.apply_transform(T)
                out.append(dict(kind="region", what="bond" if rn == "bond" else "pack face", name=rn, mesh=r))
    return out


def move(feats, T):
    """the features under a 4 x 4 transform (drone frame -> file frame)"""
    R, t = T[:3, :3], T[:3, 3]
    out = []
    for f in feats:
        g = dict(f)
        if f["kind"] == "bore":
            g["a0"] = R @ f["a0"] + t; g["u"] = unit(R @ f["u"])
        elif f["kind"] == "seat":
            g["c"] = R @ f["c"] + t; g["n"] = unit(R @ f["n"])
        else:
            g["mesh"] = f["mesh"].copy(); g["mesh"].apply_transform(T)
        out.append(g)
    return out


# ---------------------------------------------------------------------------------------------------------------- pose
def procrustes(P, Q):
    """T with Q ~ T P (rotation or reflection + translation), rms"""
    cp, cq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - cp).T @ (Q - cq))
    R = Vt.T @ U.T
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = cq - R @ cp
    rms = float(np.sqrt(((P @ R.T + T[:3, 3] - Q) ** 2).sum(1).mean()))
    return T, rms


def register(drone, file_m):
    """drone frame -> file frame. Same faces in the same order (a run's _drone / _print pair, a posed print): exact; else ICP
    (trimesh.registration.mesh_other) and its mean distance"""
    if len(drone.faces) == len(file_m.faces):
        T, rms = procrustes(drone.triangles_center, file_m.triangles_center)
        if rms < 0.05:
            return T, dict(how="same mesh", rms_mm=round(rms, 4))
    M, cost = trimesh.registration.mesh_other(drone, file_m, samples=1500, scale=False, icp_first=10, icp_final=60)
    return M, dict(how="icp (file differs from the design's mesh)", mean_mm=round(float(cost), 3))


def turn_to_down(d):
    """rotation taking direction d to -z (print_orient.rot_to_down for any direction)"""
    T = np.eye(4); T[:3, :3] = trimesh.geometry.align_vectors(unit(d), [0.0, 0.0, -1.0])[:3, :3]
    return T


# ---------------------------------------------------------------------------------------------------------------- supports
WALL_GROW = 0.6         # a point on a bore's wall: within its radius + 0.6 (the teardrop's roof 0.5 over the bore, the 0.6 lead-in);
#                         the collar's outside stands >= 2.0 further out, so nothing outside the hole reads as in it


MOUTH = 0.7             # the hole starts 0.7 in from its mouth: the 0.6 x 45 deg lead-in (SOCKET_FX) and the collar's face round
#                         it are outside surfaces


def in_bore(P, f, grow=WALL_GROW, t_hi=0.0):
    """in the hole: from 0.3 behind its floor to its mouth + t_hi, within its radius + grow"""
    d = P - f["a0"]; t = d @ f["u"]; rad = np.linalg.norm(d - np.outer(t, f["u"]), axis=1)
    return (t >= -0.3) & (t <= f["L"] + t_hi) & (rad <= f["r"] + grow)


def on_seat(P, f, tol=0.3):
    d = P - f["c"]; h = d @ f["n"]; rad = np.linalg.norm(d - np.outer(h, f["n"]), axis=1)
    return (np.abs(h) <= tol) & (rad <= f["r"] + 0.2) & (rad >= max(f["r_in"] - 0.2, 0.0))


def in_region(P, f, tol=0.3):
    try:
        sd = trimesh.proximity.signed_distance(f["mesh"], P)          # > 0 inside
    except Exception:                                                  # noqa: BLE001
        return np.zeros(len(P), bool)
    return sd >= -tol


def raster(m, grid=None):
    lo, hi = m.bounds
    g = grid or GRID
    while ((hi[0] - lo[0]) / g) * ((hi[1] - lo[1]) / g) > MAX_RAYS:
        g *= 1.25
    xs = np.arange(lo[0] + g / 2, hi[0], g); ys = np.arange(lo[1] + g / 2, hi[1], g)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    o = np.stack([X.ravel(), Y.ravel(), np.full(X.size, hi[2] + 1.0)], 1)
    loc, ri, ti = m.ray.intersects_location(o, np.tile([0.0, 0.0, -1.0], (len(o), 1)), multiple_hits=True)
    return g, xs, ys, o, loc, ri, ti


def columns(m, grid=None):
    """support columns (print_orient's overhang faces, straight down to the part or the bed), the bed cells and the shadow"""
    g, xs, ys, o, loc, ri, ti = raster(m, grid)
    z0 = m.bounds[0][2]
    nz = m.face_normals[:, 2]
    order = np.lexsort((-loc[:, 2], ri))
    loc, ri, ti = loc[order], ri[order], ti[order]
    cols, bed = [], np.zeros(len(o), bool)
    shadow = np.zeros(len(o), bool); shadow[np.unique(ri)] = True
    st = np.r_[0, np.nonzero(np.diff(ri))[0] + 1, len(ri)]
    for a, b in zip(st[:-1], st[1:]):
        if b <= a:
            continue
        z, tr = loc[a:b, 2], ti[a:b]
        keep = np.r_[True, np.abs(np.diff(z)) > 1e-4]
        z, tr = z[keep], tr[keep]
        r_ = ri[a]
        for k in range(len(z)):
            if nz[tr[k]] >= 0:
                continue
            if z[k] <= z0 + BED_DZ:
                if nz[tr[k]] < BED_NZ:
                    bed[r_] = True
                continue
            if nz[tr[k]] < SUPPORT_NZ:
                zb = z[k + 1] if k + 1 < len(z) else z0
                cols.append((r_, z[k], zb, tr[k], tr[k + 1] if k + 1 < len(z) else -1))
    C = np.array(cols, float).reshape(-1, 5)
    return dict(grid=g, xs=xs, ys=ys, o=o, cols=C, bed=bed, shadow=shadow, z0=z0)


def support_hits(m, S, feats):
    """drops the columns a fit feature's own rule prints without support; returns the hits on fit features"""
    C = S["cols"]
    if not len(C):
        return C, [], np.zeros(0, bool)
    nz = m.face_normals[:, 2]
    xy = S["o"][C[:, 0].astype(int), :2]
    top = np.c_[xy, C[:, 1] - 1e-3]; bot = np.c_[xy, C[:, 2] + 1e-3]
    keep = np.ones(len(C), bool)
    g = S["grid"]
    for f in feats:                                                   # the design's own unsupported features in bores and holes
        if f["kind"] != "bore":
            continue
        inb = in_bore(top, f, t_hi=-MOUTH)
        steep = inb & (nz[C[:, 3].astype(int)] >= BORE_SELF_NZ)
        keep &= ~steep
        flat = inb & ~steep
        if flat.any():
            P = xy[flat]
            ax = f["u"][:2]
            if np.linalg.norm(ax) > 1e-3:                             # width across the bore's axis in plan
                ax = ax / np.linalg.norm(ax); w = P @ np.array([-ax[1], ax[0]])
                width = float(w.max() - w.min()) + g
            else:
                width = float(min(np.ptp(P[:, 0]), np.ptp(P[:, 1]))) + g
            if width <= min(BRIDGE_MM, 2 * f["r"] + 0.5 + g):
                keep &= ~flat
    C, top, bot, xy = C[keep], top[keep], bot[keep], xy[keep]
    hits, noise, bad = [], [], np.zeros(len(C), bool)
    for f in feats:
        if f["kind"] == "bore":
            on = in_bore(top, f, t_hi=-MOUTH); land = in_bore(bot, f, t_hi=-MOUTH)   # in the hole past its lead-in
            thr = np.zeros(len(C), bool)
            for s in np.linspace(0.0, 1.0, 1 + int(np.ceil(max(1.0, (C[:, 1] - C[:, 2]).max() if len(C) else 1.0) / 0.25))):
                P = np.c_[xy, C[:, 1] + s * (C[:, 2] - C[:, 1])]
                thr |= in_bore(P, f, grow=0.0, t_hi=-MOUTH)   # through the hole's own air, inside the part
        elif f["kind"] == "seat":
            on = on_seat(top, f); land = on_seat(bot, f); thr = np.zeros(len(C), bool)
        else:
            on = in_region(top, f); land = in_region(bot, f); thr = np.zeros(len(C), bool)
        h = on | land | thr
        if h.any():
            row = dict(feature=f["name"], what=f["what"], cells=int(h.sum()), area_mm2=round(float(h.sum()) * g * g, 2),
                       support_on=int(on.sum()), lands_on=int(land.sum()), passes_through=int((thr & ~on & ~land).sum()))
            if row["area_mm2"] < HIT_MIN_MM2:
                noise.append(row)
            else:
                bad |= h
                hits.append(row)
    return C, hits, bad, noise


# ---------------------------------------------------------------------------------------------------------------- seats
def seat_flatness(m, f, others):
    """rays along -n over the seat's disc: the first hit's offset from the design plane (+ = proud). Holes (bores) taken out"""
    n = f["n"]; e1 = unit(np.cross(n, [1.0, 0, 0]) if abs(n[0]) < 0.9 else np.cross(n, [0, 1.0, 0])); e2 = np.cross(n, e1)
    s = np.arange(-f["r"], f["r"] + 1e-9, 0.35)
    U, V = np.meshgrid(s, s, indexing="ij"); U, V = U.ravel(), V.ravel(); rr = np.hypot(U, V)
    ok = (rr <= f["r"] - 0.2) & (rr >= f["r_in"] + 0.2)
    P = f["c"] + np.outer(U[ok], e1) + np.outer(V[ok], e2)
    for o in others:
        if o["kind"] == "bore":
            P = P[~in_bore(P, o, grow=0.3)]
    if not len(P):
        return dict(seat=f["name"], what=f["what"], present=0.0, dev_mm=None, ok=False)
    org = P + n * 3.0
    loc, ri, _ = m.ray.intersects_location(org, np.tile(-n, (len(org), 1)), multiple_hits=False)
    off = np.full(len(P), np.nan)
    if len(ri):
        off[ri] = 3.0 - np.linalg.norm(loc - org[ri], axis=1)
    present = np.abs(off) <= 1.0
    share = float(present.mean())
    dev = float(np.nanmax(np.abs(off[present]))) if present.any() else None
    spread = float(np.ptp(off[present])) if present.any() else None
    return dict(seat=f["name"], what=f["what"], present=round(share, 2), dev_mm=None if dev is None else round(dev, 3),
                spread_mm=None if spread is None else round(spread, 3),
                ok=bool(share >= SEAT_PRESENT and dev is not None and dev <= FLAT_TOL))


# ---------------------------------------------------------------------------------------------------------------- one part
def bed_numbers(m):
    """print_orient's bed contact and overhang (analyse()), without its island pass"""
    n = m.face_normals; a = m.area_faces; zc = m.triangles_center[:, 2]; z0 = m.bounds[0][2]
    bedf = (n[:, 2] < BED_NZ) & (zc < z0 + BED_DZ)
    return float(a[bedf].sum()), float(a[(n[:, 2] < SUPPORT_NZ) & ~bedf].sum()), bedf


def check_pose(m, feats, kind, grid=None, seats=True):
    bed, over, bedf = bed_numbers(m)
    S = columns(m, grid)
    g = S["grid"]
    foot = float(S["shadow"].sum()) * g * g
    C, hits, bad, noise = support_hits(m, S, feats)
    sup_mm3 = float(((C[:, 1] - C[:, 2]).sum() if len(C) else 0.0) * g * g)
    r = dict(bed_mm2=round(bed, 1), footprint_mm2=round(foot, 1), bed_share=round(bed / foot, 3) if foot else 0.0,
             overhang_mm2=round(over, 1), support_cells=int(len(C)), support_mm3_E=round(sup_mm3, 0), support_hits=hits,
             support_noise=noise)
    z0 = m.bounds[0][2]
    bed_seats = []
    for f in feats:
        if f["kind"] == "seat" and f["n"][2] < -0.99 and abs(f["c"][2] - z0) < BED_DZ:
            bed_seats.append(f["name"])
    r["seats_on_bed"] = bed_seats
    if seats:
        flat = [seat_flatness(m, f, [o for o in feats if o["kind"] == "bore"]) for f in feats if f["kind"] == "seat"]
        r["seats"] = flat
    else:
        r["seats"] = []
    # seats facing the bed: covered by the bed face?
    cover = []
    for f in feats:
        if f["kind"] == "seat" and f["n"][2] < -0.99:
            on = on_seat(m.triangles_center[bedf], f, tol=BED_DZ)
            area = float(m.area_faces[bedf][on].sum()); full = math.pi * (f["r"] ** 2 - f["r_in"] ** 2)
            cover.append(round(area / full, 2) if abs(f["c"][2] - z0) < BED_DZ else 0.0)
    r["bed_seat_cover"] = cover
    flat_ok = r["bed_share"] >= FLAT_SHARE or (len(cover) > 0 and min(cover) >= SEAT_COVER)
    r["bed_ok"] = bool(flat_ok) if kind == "flat" else None
    r["seats_ok"] = bool(all(s["ok"] for s in r["seats"]))
    r["supports_ok"] = not hits
    r["pass"] = bool(r["supports_ok"] and r["seats_ok"] and (flat_ok if kind == "flat" else True))
    r["_cols"], r["_S"], r["_bad"], r["_bedf"] = C, S, bad, bedf
    return r


DIRS = [np.array(d, float) for d in
        [(0, 0, -1), (0, 0, 1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)] +
        [(a, b, 0) for a in (1, -1) for b in (1, -1)] + [(a, 0, b) for a in (1, -1) for b in (1, -1)] +
        [(0, a, b) for a in (1, -1) for b in (1, -1)] + [(a, b, c) for a in (1, -1) for b in (1, -1) for c in (1, -1)]]


def search(m, feats, kind, extra=()):
    """the part (file frame) on 26 print directions (+ extra): the clear ones, least support first"""
    rows = []
    for d in list(extra) + DIRS:
        T = turn_to_down(d)
        mm = m.copy(); mm.apply_transform(T)
        Tt = np.eye(4); Tt[:3, 3] = [0, 0, -mm.bounds[0][2]]; mm.apply_transform(Tt)
        ff = move(feats, Tt @ T)
        r = check_pose(mm, ff, kind, grid=0.75, seats=False)
        rows.append(dict(down_in_file=np.round(unit(d), 3).tolist(), same_layers=bool(abs(unit(d)[2]) > 0.999),
                         hits=sum(h["cells"] for h in r["support_hits"]), support_mm3_E=r["support_mm3_E"], bed_mm2=r["bed_mm2"],
                         bed_share=r["bed_share"], ok=bool(r["supports_ok"] and (r["bed_ok"] if kind == "flat" else True))))
    rows.sort(key=lambda x: (not x["ok"], x["hits"], x["support_mm3_E"]))
    return rows


# ---------------------------------------------------------------------------------------------------------------- picture
def picture(m, r, feats, title, out, px=300):
    from PIL import Image, ImageDraw
    S, C, bad = r["_S"], r["_cols"], r["_bad"]
    g = S["grid"]; xs, ys = S["xs"], S["ys"]
    lo, hi = m.bounds
    span = max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) + 4.0
    k = (px - 20) / span
    W_, H_ = 2 * px + 30, px + 78
    im = Image.new("RGB", (W_, H_), (255, 255, 255)); dr = ImageDraw.Draw(im)
    dr.text((8, 4), title[:110], fill=(20, 20, 20))
    lines = [f"{r['kind']}  bed {r['bed_mm2']:.0f} mm2 = {100 * r['bed_share']:.0f} % of {r['footprint_mm2']:.0f}  supports "
             f"{r['support_mm3_E']:.0f} mm3 E  hits {sum(h['cells'] for h in r['support_hits'])}  "
             f"seats {'flat' if r['seats_ok'] else 'NOT flat'}  {'PASS' if r['pass'] else 'FAIL'}"]
    dr.text((8, 18), lines[0][:120], fill=(20, 110, 40) if r["pass"] else (180, 30, 30))
    y0 = 36
    # panel 1: the bed face from below (x right, y up as seen from under the bed: mirrored), shadow grey, bed blue
    ox = 10
    nx = len(xs)
    def P1(x, y):
        return ox + 10 + (x - lo[0]) * k, y0 + px - 10 - (y - lo[1]) * k
    sh, bd = S["shadow"], S["bed"]
    for i in np.nonzero(sh)[0]:
        x, y = S["o"][i, :2]; a, b = P1(x - g / 2, y + g / 2); c, d = P1(x + g / 2, y - g / 2)
        dr.rectangle([a, b, c, d], fill=(55, 95, 200) if bd[i] else (205, 205, 200))
    for j, cc in enumerate(C):
        x, y = S["o"][int(cc[0]), :2]; a, b = P1(x - g / 2, y + g / 2); c, d = P1(x + g / 2, y - g / 2)
        dr.rectangle([a, b, c, d], fill=(215, 40, 30) if bad[j] else (240, 160, 60))
    for f in feats:
        if f["kind"] == "bore":
            p0, p1 = f["a0"], f["a0"] + f["u"] * f["L"]
            dr.line([P1(*p0[:2]), P1(*p1[:2])], fill=(140, 40, 170), width=2)
        elif f["kind"] == "seat":
            a, b = P1(f["c"][0] - f["r"], f["c"][1] + f["r"]); c, d = P1(f["c"][0] + f["r"], f["c"][1] - f["r"])
            dr.ellipse([a, b, c, d], outline=(140, 40, 170))
    dr.text((ox + 10, y0 + px - 4), "bed face (plan): blue bed, grey shadow, orange / red supports", fill=(60, 60, 60))
    # panel 2: side (x-z): the part's faces grey, support columns orange, hits red
    ox2 = px + 20
    def P2(x, z):
        return ox2 + 10 + (x - lo[0]) * k, y0 + px - 10 - (z - lo[2]) * k
    T = m.triangles
    nzf = m.face_normals[:, 2]
    order = np.argsort(T[:, :, 1].mean(1))[::-1]
    for t_ in order[:: max(1, len(order) // 40000)]:
        tri = T[t_]
        sh_ = int(150 + 70 * abs(nzf[t_]))
        dr.polygon([P2(tri[0, 0], tri[0, 2]), P2(tri[1, 0], tri[1, 2]), P2(tri[2, 0], tri[2, 2])], fill=(sh_, sh_, sh_ - 5))
    for j, cc in enumerate(C):
        x = S["o"][int(cc[0]), 0]
        dr.line([P2(x, cc[1]), P2(x, cc[2])], fill=(215, 40, 30) if bad[j] else (240, 160, 60), width=1)
    dr.line([P2(lo[0] - 2, lo[2]), P2(hi[0] + 2, lo[2])], fill=(55, 95, 200), width=2)
    dr.text((ox2 + 10, y0 + px - 4), "side (x-z): supports down to the part or the bed", fill=(60, 60, 60))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    im.save(out)
    return out


# ---------------------------------------------------------------------------------------------------------------- the list
def posed(p):
    t = load(os.path.join(ROOT, p["mesh"][p["mesh"].find("duet/"):]))
    if p.get("pose") is not None:
        t.apply_transform(np.asarray(p["pose"], float))
    return t


def targets(A):
    """every current V2 print file: the print set (duet/overseer/print, print.json), every grown pick with a run
    (topo/grown_view.json) and the V2 parts with neither (drawn, on their print_down)"""
    parts = {p["name"]: p for p in A["parts"] if p.get("printed")}
    out = []
    G_ = json.load(open(GROWN))
    grown = set()
    for row in G_["parts"]:
        run = row.get("run")
        if not run:
            continue
        key = run.split("/")[0]
        d = os.path.join(OV, "topo_runs", run)
        f, dd = os.path.join(d, f"{key}_print.stl"), os.path.join(d, f"{key}_drone.stl")
        out.append(dict(part=row["part"], file=f, drone=dd, source=f"grown pick {run} ({row.get('status')})",
                        copies=sorted((row.get("copies") or {}).keys())))
        grown.add(row["part"])
    PS = json.load(open(PRINTSET))
    inset = set()
    for r in PS["files"]:
        if r["material_key"].startswith("tpu"):
            src = "print set (TPU)"
        else:
            src = "print set (4 Dec)"
        out.append(dict(part=r["name"], file=os.path.join(ROOT, r["file"]), drone=None, source=src, copies=[x for x in r["parts"] if x != r["name"]]))
        inset |= set(r["parts"])
    for nm, p in parts.items():
        if nm in grown or nm in inset or any(nm in (t["copies"] or []) for t in out):
            continue
        out.append(dict(part=nm, file=None, drone=None, source="V2 drawn (no print file): on its print_down", copies=[], down=p.get("print_down")))
    return out


def run_one(t, A, F, orient=False, pics=True, log=print):
    name = t["part"]
    kind, why = kind_of(name)
    p = next((x for x in A["parts"] if x["name"] == name), None)
    feats = features(name, A, F)
    if t.get("file"):
        fm = load(t["file"])
        dm = load(t["drone"]) if t.get("drone") and os.path.exists(t["drone"]) else (posed(p) if p else None)
        if dm is None:
            return dict(part=name, file=t["file"], error="no design mesh to place the fit features")
        T, reg = register(dm, fm)
    else:
        dm = posed(p)
        dn = t.get("down") or [0.0, 0.0, -1.0]
        T = turn_to_down(dn)
        fm = dm.copy(); fm.apply_transform(T)
        Tt = np.eye(4); Tt[:3, 3] = [0, 0, -fm.bounds[0][2]]; fm.apply_transform(Tt); T = Tt @ T
        reg = dict(how=f"drawn mesh on print_down {np.round(dn, 3).tolist()}")
    ff = move(feats, T)
    r = check_pose(fm, ff, kind)
    r.update(part=name, kind=kind, why=why, owner="print-face" if name in MINE else "other", source=t["source"],
             file=os.path.relpath(t["file"], ROOT) if t.get("file") else None, copies=t.get("copies", []), registration=reg,
             features=dict(bores=sum(f["kind"] == "bore" for f in feats), seats=sum(f["kind"] == "seat" for f in feats),
                           regions=sum(f["kind"] == "region" for f in feats)))
    if orient or (not r["pass"] and (r["support_hits"] or r.get("bed_ok") is False)):
        r["orientations"] = search(fm, ff, kind)[:6]
    if pics:
        base = os.path.splitext(os.path.basename(t["file"]))[0] if t.get("file") else name.replace(" ", "_").replace("+", "p").replace("-", "m")
        tag = "grown_" if "grown" in t["source"] else ("drawn_" if not t.get("file") else "")
        r["picture"] = os.path.relpath(picture(fm, r, ff, f"{name}: {t['source']}", os.path.join(OUT, "pics", tag + base + ".png")), ROOT)
    for k in [k for k in r if k.startswith("_")]:
        r.pop(k)
    log(line(r))
    return r


def line(r):
    if r.get("error"):
        return f"{r['part']}: ERROR {r['error']}"
    hits = sum(h["cells"] for h in r["support_hits"])
    s = (f"{r['part']:<16} {r['kind']:<7} {r['source'][:44]:<44} bed {r['bed_mm2']:7.1f} mm2 {100 * r['bed_share']:5.1f} % of "
         f"{r['footprint_mm2']:7.0f}  support hits {hits:4d}  seats {'ok' if r['seats_ok'] else 'NOT flat'}  "
         f"{'PASS' if r['pass'] else 'FAIL'}")
    if r.get("orientations"):
        b = r["orientations"][0]
        s += f"  | best down {b['down_in_file']} {'clear' if b['ok'] else 'not clear'} (hits {b['hits']}, same layers {b['same_layers']})"
    return s


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="", help="comma-separated part names")
    ap.add_argument("--source", default="", help="only targets whose source contains this (grown, print set, drawn)")
    ap.add_argument("--file"); ap.add_argument("--part"); ap.add_argument("--drone")
    ap.add_argument("--orient", action="store_true", help="also try 26 print directions")
    ap.add_argument("--no-pics", action="store_true")
    ap.add_argument("--json", default=os.path.join(OUT, "print_face.json"))
    a = ap.parse_args(argv)
    A, F = json.load(open(ASM)), json.load(open(FRAME))
    if a.file:
        ts = [dict(part=a.part, file=os.path.abspath(a.file), drone=os.path.abspath(a.drone) if a.drone else None, source="file", copies=[])]
    else:
        ts = targets(A)
        if a.only:
            want = {s.strip() for s in a.only.split(",")}
            ts = [t for t in ts if t["part"] in want]
        if a.source:
            ts = [t for t in ts if a.source in t["source"]]
    rows = [run_one(t, A, F, orient=a.orient, pics=not a.no_pics) for t in ts]
    if not a.file:
        os.makedirs(os.path.dirname(a.json), exist_ok=True)
        prev = json.load(open(a.json)) if os.path.exists(a.json) and (a.only or a.source) else None
        if prev:
            key = lambda r: (r["part"], r.get("file"))
            got = {key(r) for r in rows}
            rows = [r for r in prev["rows"] if key(r) not in got] + rows
        json.dump(dict(rule=dict(support_nz=SUPPORT_NZ, bed=[BED_NZ, BED_DZ], flat_share=FLAT_SHARE, seat_cover=SEAT_COVER,
                                 flat_tol_mm=FLAT_TOL, seat_present=SEAT_PRESENT, bore_self_nz=BORE_SELF_NZ, bridge_mm=BRIDGE_MM,
                                 grid_mm=GRID, kinds={k: v for k, v in KIND.items()}),
                       design=dict(assembly=os.path.relpath(ASM, ROOT), frame=os.path.relpath(FRAME, ROOT)),
                       rows=rows), open(a.json, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    bad = [r for r in rows if r.get("error") or not r.get("pass")]
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
