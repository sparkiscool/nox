"""Print-layer strength check for every printed part of a Duet drone (Spark 3 Dec: printed plastic, PCTG-CF too, is much weaker
between layers than along them: "lets make sure we account for that").

python3 duet/tests/layers.py <assembly.json> [out.json] [--frame <frame.json>] [--no-t4]
(the frame defaults to <name>.frame.json beside the assembly; out defaults to duet/results/layers_<drone>.json)

1. Printed parts: the manifest's printed flag (else a printable material on a part that is not bought, tests/mesh_common.py),
   never by name, so merged node groups and new trays are picked up. Each is loaded in pose (drone axes).
2. Print orientation, in this order:
     a. what the build records: a part's own "print_down" / "down_normal" (drone axes) or "build_dir"; a note that says it
        prints "crown up" (the crush domes: their file is drawn crown up, so local -z goes down, turned by the pose); a merged
        node group ("nodes" on the row) prints its bars flat (duet/lib/design.py bar: the w face on the bed), so drone +-z,
        whichever is the larger flat face;
     b. else the largest flat face it can stand on (coplanar faces with no vertex beyond their plane, duet/scout/coupons.py)
        that fits the A1 mini (180 x 180 x 180), turned about z to the smallest footprint (tests/printability.py); the next
        faces by area when the largest does not fit.
   build_dir (the layer normal) = -down_normal, drone axes. T8's pick (printability.orient) is reported beside it.
3. Which printed body holds each socket: the frame's socket printed_body (else its node's name), matched to a part by name
   (a merged group's "nodes", "node <X>", the name itself or a whole word of it), else by geometry (the part whose mesh
   comes closest to the node centre and the socket axis, within 6 mm). A rigid body's springs (the pack seat, the crush
   domes) go to the part that holds that body (a swap part for the pack) or the dome on that node.
4. The frame model with the print-layer rule (tests/frame.py module doc, "Print layers"): T3 (all its cases) gives every
   socket's pull-out, side and moment utilisation in-plane (the old numbers) and across the layers; per part the worst of
   each, the case and the socket. T4 is run with and without the rule (crash speeds: worst direction, mean, worst corner hit,
   the top hit straight up); a part whose socket is T4's first failure in a direction is named there.
5. A part whose layer utilisation reaches 1 is tried in the other bed-fitting orientations (its six main faces down, drone
   axes, the build direction square to its main load, turned for the lowest utilisation, and each flat face it can stand on)
   and the best goes to "suggest": a passing one with a real flat face first, else the lowest utilisation (with a note when
   none passes: that part needs a design change). A part whose socket sets a headline crash speed that the rule lowered (T4
   worst direction or worst corner hit) has that T4 case rerun with each of its other bed-fitting orientations ("t4_suggest").
   Every part gets its top three load directions (the largest forces into it over the T3 cases, distinct by 30 deg), in drone
   and print axes, for topology runs that set their own orientation.
Numbers are E (frame model on C geometry); orientations and print sizes M (the meshes). Nothing in the designs is changed.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, re, time, argparse

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
import mesh_common as mc          # noqa: E402
from duet.lib import materials as MATS   # noqa: E402

BED, ZMAX = 180.0, 180.0
AXES = [("+x", [1, 0, 0]), ("-x", [-1, 0, 0]), ("+y", [0, 1, 0]), ("-y", [0, -1, 0]), ("+z", [0, 0, 1]), ("-z", [0, 0, -1])]
_CACHE = {}


# ------------------------------------------------------------------------------------------------------------ the parts
def mesh_path(path, base):
    """a manifest mesh: this repo's own copy where the path names a duet/ file (an assembly written in another worktree keeps
    that worktree's absolute paths), else as given, else resolved by mesh_common"""
    if os.path.isabs(path) and "/duet/" in path:
        own = os.path.join(ROOT, "duet", path.split("/duet/", 1)[1])
        if os.path.exists(own):
            return own
    if os.path.isabs(path) and os.path.exists(path):
        return path
    try:
        return mc.resolve(path if not os.path.isabs(path) else os.path.basename(path), base)
    except FileNotFoundError:
        q = os.path.join(base, "meshes", os.path.basename(path))
        if os.path.exists(q):
            return q
        raise


def pose_matrix(pose):
    T = np.asarray(pose, float)
    if T.shape == (4, 4):
        return T
    mc.repo_tools()
    import system_check as sc
    return np.asarray(sc.pose_matrix(pose), float)


def load_posed(p, base):
    """the part's mesh in drone axes and its pose (4 x 4, identity when none)"""
    T = pose_matrix(p["pose"]) if p.get("pose") is not None else np.eye(4)
    if "mesh" in p:
        m = trimesh.load(mesh_path(p["mesh"], base), force="mesh")
        m.apply_transform(T)
    else:
        m = mc.load_mesh(p, posed=True)
    return m, T


def printed(M):
    return [p for p in M["parts"] if mc.is_printed(p) and not mc.is_carbon(p) and mc.material(p) not in ("bought", "carbon", "epoxy")
            and ("mesh" in p or "box" in p or "cylinder" in p)]


def mat_strength(mat):
    m = MATS.MAT.get(str(mat or "").strip().lower()) or {}
    return m.get("strength_xy"), m.get("strength_z")


# ------------------------------------------------------------------------------------------------------- orientation
def rot_to_down(n):
    """rotation taking unit vector n onto -z (tests/printability.py)"""
    n = np.array(n, float); n /= np.linalg.norm(n); t = np.array([0, 0, -1.0])
    v = np.cross(n, t); c = float(np.dot(n, t))
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1, -1, -1.0])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


def stand_faces(m, min_area=20.0):
    """flat faces the part can stand on: coplanar faces grouped by plane, kept only where no vertex lies beyond the plane
    (duet/scout/coupons.py down_face); [(outward normal, area)], largest first"""
    groups = {}
    used = np.zeros(len(m.faces), bool)
    items = [(m.facets_normal[i], float(m.facets_area[i]), m.facets[i]) for i in range(len(m.facets))]
    for f in m.facets:
        used[f] = True
    items += [(m.face_normals[i], float(m.area_faces[i]), [i]) for i in np.nonzero(~used)[0]]
    for n, a, f in items:
        d = float(np.dot(n, m.triangles_center[f[0]]))
        key = (tuple(np.round(n, 3)), round(d, 1))
        g = groups.setdefault(key, [np.asarray(n, float), d, 0.0]); g[2] += a
    vmax = {}; out = []
    for (kn, kd), (n, d, a) in groups.items():
        if a < min_area:
            continue
        if kn not in vmax:
            vmax[kn] = float((m.vertices @ n).max())
        if d < vmax[kn] - 0.02:
            continue
        out.append((n / np.linalg.norm(n), a))
    out.sort(key=lambda x: -x[1])
    return out


def place(m, n):
    """down normal n on the bed, turned about z to the smallest footprint: (extents, R drone -> print axes)"""
    from printability import min_rect
    R = rot_to_down(n); V = m.vertices @ R.T
    a, w, h = min_rect(V[:, :2]); c, s = math.cos(a), math.sin(a)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    V = V @ Rz.T
    return np.ptp(V, axis=0), Rz @ R


def face_area(m, n, faces=None):
    """bed contact (mm2) with down normal n: the stand face with that normal, else 0"""
    faces = stand_faces(m) if faces is None else faces
    return max((a for f, a in faces if float(np.dot(f, n)) > 0.9999), default=0.0)


def recorded(p, m, T, faces):
    """the orientation the build records, (down normal in drone axes, source) or None"""
    for k in ("print_down", "down_normal"):
        if p.get(k) is not None:
            return np.asarray(p[k], float) / np.linalg.norm(p[k]), f"the manifest's {k}"
    if p.get("build_dir") is not None:
        b = np.asarray(p["build_dir"], float); return -b / np.linalg.norm(b), "the manifest's build_dir"
    note = (p.get("note") or "").lower()
    if "crown up" in note:
        n = T[:3, :3] @ np.array([0, 0, -1.0]); n /= np.linalg.norm(n)
        return n, "recorded: prints crown up (its file is drawn crown up, local -z on the bed, turned by its pose)"
    if p.get("nodes"):
        a_dn, a_up = face_area(m, np.array([0, 0, -1.0]), faces), face_area(m, np.array([0, 0, 1.0]), faces)
        return (np.array([0, 0, 1.0]) if a_up > a_dn else np.array([0, 0, -1.0])), \
            "recorded: a merged node group prints its bars flat (duet/lib/design.py bar: the w face on the bed), drone z"
    return None


def orientation(p, m, T):
    faces = stand_faces(m)
    rec = recorded(p, m, T, faces)
    rows = []
    if rec:
        n, src = rec
        ext, Rp = place(m, n)
        rows.append(dict(n=n, src=src, area=face_area(m, n, faces), ext=ext, Rp=Rp))
    else:
        for k, (n, a) in enumerate(faces[:12] or [(np.array([0, 0, -1.0]), 0.0)]):
            ext, Rp = place(m, n)
            rows.append(dict(n=n, src="largest flat face down" if k == 0 else f"flat face {k + 1} by area (the larger ones do not fit the bed)",
                             area=a, ext=ext, Rp=Rp))
            if ext[0] <= BED and ext[1] <= BED and ext[2] <= ZMAX:
                break
    fit = lambda r: bool(r["ext"][0] <= BED and r["ext"][1] <= BED and r["ext"][2] <= ZMAX)
    ch = next((r for r in rows if fit(r)), rows[0])
    ch["fits"] = fit(ch)
    ch["faces"] = faces
    ch["ties"] = []
    if not rec and ch["area"] > 0:                              # faces as large as the chosen one (within 2 %): equal choices
        for n, a in faces[:12]:
            if a >= 0.98 * ch["area"] and float(np.dot(n, ch["n"])) < 0.9999:
                ext, Rp = place(m, n)
                r = dict(n=n, src=ch["src"], area=a, ext=ext, Rp=Rp)
                if fit(r):
                    ch["ties"].append(r)
    try:                                                        # T8's own pick, for comparison
        import printability as PB
        c8, _ = PB.orient(m)
        ch["t8"] = np.asarray(c8["normal"], float)
    except Exception:                                           # noqa: BLE001
        ch["t8"] = None
    return ch


# ------------------------------------------------------------------------------------------------------- body mapping
def _words(s):
    return [w for w in re.split(r"[^a-z0-9+\-]+", str(s).lower()) if w]


def _dist(m, pts):
    """smallest distance (mm) from any of the points to the mesh (0 inside)"""
    lo, hi = m.bounds
    near = [q for q in pts if np.all(q > lo - 15.0) and np.all(q < hi + 15.0)]
    if not near:
        return np.inf
    q = np.asarray(near, float)
    try:
        inside = m.contains(q) if m.is_watertight else np.zeros(len(q), bool)
    except Exception:                                           # noqa: BLE001
        inside = np.zeros(len(q), bool)
    if inside.any():
        return 0.0
    _, d, _ = trimesh.proximity.closest_point(m, q)
    return float(np.min(d))


def body_keys(frame):
    """{key: [(node index, socket axis), ...]}: every socket's printed body (else its node's name) and every printed bar's end nodes"""
    X = np.asarray(frame["nodes"], float); names = frame.get("node_names") or [str(i) for i in range(len(X))]
    keys = {}
    for m in frame["members"]:
        i, j = int(m["i"]), int(m["j"])
        a = X[j] - X[i]; a = a / np.linalg.norm(a)
        for e, node, ax in (("socket_i", i, a), ("socket_j", j, -a)):
            sk = m.get(e)
            if sk:
                keys.setdefault(sk.get("printed_body") or names[node], []).append((node, ax))
        sec = frame["sections"][m["section"]]
        if str(sec.get("material", "")).lower() in ("pctg", "pctg_cf", "petg", "pla", "pla_foam", "tpu"):
            keys.setdefault(names[i], []).append((i, a)); keys.setdefault(names[j], []).append((j, -a))
    return keys, X, names


def match_bodies(parts, meshes, frame):
    """{key: (part index, how, distance mm)} for every socket body and bar node of the frame"""
    keys, X, names = body_keys(frame)
    strong = [k for k, p in enumerate(parts) if mat_strength(mc.material(p))[0]]
    out = {}
    for key, socks in keys.items():
        pts = [X[n] + ax * t for n, ax in socks for t in (0.0, 4.0, 8.0, 12.0)]
        kw = str(key).lower()
        by = [k for k in strong if key in (parts[k].get("nodes") or [])]
        by = by or [k for k in strong if parts[k]["name"].lower() in (f"node {kw}", kw)]
        by = by or [k for k in strong if kw in _words(parts[k]["name"])]
        how = "name"
        if len(by) > 1:
            by = sorted(by, key=lambda k: _dist(meshes[k], pts))[:1]
        if by:
            d = _dist(meshes[by[0]], pts)
            if d <= 10.0:
                out[key] = (by[0], how, d); continue
        dd = [(_dist(meshes[k], pts), k) for k in strong]
        d, k = min(dd) if dd else (np.inf, None)
        if k is not None and d <= 6.0:
            out[key] = (k, "geometry", d)
    return out


def print_dirs(assembly, frame=None):
    """{frame body key: {"build_dir", "down_normal", "material", "part"}} for tests/frame.py Model (cached per file and mtime)"""
    st = _state(assembly, frame)
    return {k: dict(build_dir=(-st["orient"][pi]["n"]).tolist(), down_normal=st["orient"][pi]["n"].tolist(),
                    material=mc.material(st["parts"][pi]), part=st["parts"][pi]["name"], match=how)
            for k, (pi, how, d) in st["match"].items()}


def _state(assembly, frame=None):
    assembly = os.path.abspath(assembly)
    fpath = None
    if frame is None:
        fpath = assembly[:-len(".assembly.json")] + ".frame.json" if assembly.endswith(".assembly.json") else None
        frame = json.load(open(fpath))
    elif isinstance(frame, str):
        fpath = frame; frame = json.load(open(frame))
    key = (assembly, os.path.getmtime(assembly), json.dumps(frame.get("node_names")), len(frame["members"]))
    if key in _CACHE:
        return _CACHE[key]
    M = json.load(open(assembly)); base = os.path.dirname(assembly)
    parts = printed(M)
    meshes, poses, orient = [], [], []
    by_file = {}
    for p in parts:
        m, T = load_posed(p, base)
        meshes.append(m); poses.append(T)
        fk = (p.get("mesh"), json.dumps(p.get("pose")), p.get("note", "")[:40], bool(p.get("nodes")))
        if fk not in by_file:
            by_file[fk] = orientation(p, m, T)
        orient.append(by_file[fk])
    st = dict(M=M, parts=parts, meshes=meshes, poses=poses, orient=orient, frame=frame,
              match=match_bodies(parts, meshes, frame))
    break_ties(st)
    _CACHE[key] = st
    return st


def break_ties(st):
    """a part with several equal largest faces (a node's collar mouths) takes the one with the lowest across-layer utilisation
    over the T3 cases (forces from the frame model, which the orientation does not change), then the lowest print height"""
    ends_of = {}
    for key, (pi, how, d) in st["match"].items():
        ends_of.setdefault(pi, set()).add(key)
    tied = [k for k, o in enumerate(st["orient"]) if o.get("ties") and k in ends_of]
    if not tied:
        return
    import frame as F
    data = st["frame"]
    model = F.Model(data, layers=False)
    raw = F.t3(model, "full", keep=True)["_raw"]
    names = model.node_names
    for pk in tied:
        keys = ends_of[pk]
        ends = []
        for k, m in enumerate(data["members"]):
            for e, sk, node in ((0, m.get("socket_i"), m["i"]), (1, m.get("socket_j"), m["j"])):
                if sk and (sk.get("printed_body") or names[int(node)]) in keys:
                    ends.append((k, e))
        if not ends:
            continue
        r = F.strength_ratio(mc.material(st["parts"][pk])) or 1.0
        Rr = np.ones((len(model.members), 2))
        for k, e in ends:
            Rr[k, e] = r
        o = st["orient"][pk]
        best = None
        for cand in [dict(o)] + o["ties"]:
            B = np.zeros((len(model.members), 2, 3))
            for k, e in ends:
                B[k, e] = -np.asarray(cand["n"], float)
            u = 0.0
            for rr in raw:
                pu, si, mo = F.socket_utils(model, rr["f"], B=B, Rr=Rr)
                u = max(u, max(max(float(pu[k, e]), float(si[k, e]), float(mo[k, e])) for k, e in ends))
            score = (round(u, 4), round(float(cand["ext"][2]), 1))
            if best is None or score < best[0]:
                best = (score, cand)
        c = best[1]
        o.update(n=c["n"], area=c["area"], ext=c["ext"], Rp=c["Rp"])
        o["src"] = (f"largest flat face down ({len(o['ties']) + 1} equal faces: the one with the lowest across-layer "
                    f"utilisation in T3, {best[0][0]:.3f})")


# ------------------------------------------------------------------------------------------------------------- loads
def spring_force(model, s, u, state):
    """a spring's internal force (global, at its midpoint): +f on its i node, -f on its j node"""
    import frame as F
    d = model.spring_defl(u)[s["k"]]
    Dm, off = F.spring_D(s, (state or {}).get(s["k"]) if state else None)
    return Dm[:3, :3] @ d[:3] + off[:3]


def node_body(model, node):
    """the rigid body a node is slaved to (its name), else None"""
    for b in model.bodies:
        if node in b["nodes"] or node == b["master"]:
            return b["name"]
    return None


def _uniq_dirs(rows, n=3, deg=30.0):
    out = []
    for r in sorted(rows, key=lambda r: -r["value"]):
        if r["value"] <= 1e-9:
            break
        if all(float(np.dot(r["dir"], q["dir"])) < math.cos(math.radians(deg)) for q in out):
            out.append(r)
        if len(out) >= n:
            break
    return out


def run(assembly, frame_path=None, t4=True, log=print):
    import frame as F
    import impact as IM
    t0 = time.time()
    assembly = os.path.abspath(assembly)
    frame_path = frame_path or assembly[:-len(".assembly.json")] + ".frame.json"
    data = json.load(open(frame_path))
    st = _state(assembly, data)
    parts, orient, meshes = st["parts"], st["orient"], st["meshes"]
    pdirs = print_dirs(assembly, data)
    model = F.Model(data, print_dirs=pdirs)
    log(f"  {len(parts)} printed parts, {len(st['match'])} frame bodies matched ({time.time() - t0:.1f} s); layer rule {model.layer_note}")
    pidx = {p["name"]: k for k, p in enumerate(parts)}
    # ---- T3 with the rule (and the in-plane numbers from the same solutions)
    r3 = F.t3(model, "full", keep=True)
    raw = r3.pop("_raw")
    log(f"  T3 {len(raw)} cases ({time.time() - t0:.1f} s)")
    nm = len(model.members)
    # part of each member end, each printed bar
    end_part = [[(pidx.get(model.layer_body[k][e]) if model.layer_body[k][e] else None) for e in range(2)] for k in range(nm)]
    bar_part = {}
    for k, m in enumerate(model.members):
        if str(m["material"]).lower() in F.PRINTED_SECTIONS:
            for node in (data["members"][k]["i"], data["members"][k]["j"]):
                pd = pdirs.get(model.node_names[int(node)])
                if pd:
                    bar_part[k] = pidx.get(pd["part"]); break
    # springs: the part on each side
    def node_part(node):
        nmn = model.node_names[node]
        if nmn in pdirs:
            return pidx.get(pdirs[nmn]["part"])
        b = node_body(model, node)
        if b and b in pdirs:
            return pidx.get(pdirs[b]["part"])
        if b:                                                    # a body no socket names (the pack): its swap part, else by name
            cands = [k for k, p in enumerate(parts) if b.lower() in _words(p["name"]) and mat_strength(mc.material(p))[0]
                     and k not in {pidx.get(v["part"]) for v in pdirs.values()}]
            sw = [k for k in cands if parts[k].get("swap")]
            return (sw or cands or [None])[0]
        return None
    spring_sides = []
    for s in model.springs:
        if s["role"] == "bumper":
            nd = model.node_names[s["i"]]
            dome = next((k for k, p in enumerate(parts) if p["name"].lower() == f"dome {nd}".lower()), None)
            if dome is None:
                c = model.X[s["i"]]
                dd = [(float(np.linalg.norm(poses_t(st, k) - c)), k) for k, p in enumerate(parts) if "dome" in p["name"].lower()]
                dome = min(dd)[1] if dd and min(dd)[0] < 30 else None
            spring_sides.append((dome, None, "crush (the wall's push)"))
        else:
            spring_sides.append((node_part(s["i"]), node_part(s["j"]), s["role"]))
    # ---- per part: loads, utils (in-plane, layer) over the cases
    P = {k: dict(loads=[], u_in=(0.0, "", ""), u_ly=(0.0, "", ""), ends=[], bars=[]) for k in range(len(parts))}
    for k in range(nm):
        for e in range(2):
            if end_part[k][e] is not None:
                P[end_part[k][e]]["ends"].append((k, e))
    for k, pk in bar_part.items():
        if pk is not None:
            P[pk]["bars"].append(k)
    check_names = ("pull-out", "side bearing", "end moment")
    for rr in raw:
        c, f, u = rr["case"], rr["f"], rr["u"]
        U_in = F.socket_utils(model, f, layers=False); U_ly = F.socket_utils(model, f, layers=True)
        Fend = np.stack([-(np.einsum("kij,ki->kj", model.v_R, f[:, 0:3])), -(np.einsum("kij,ki->kj", model.v_R, f[:, 6:9]))], 1)
        Mend = np.stack([np.linalg.norm(f[:, 3:6][:, 1:], axis=1), np.linalg.norm(f[:, 9:12][:, 1:], axis=1)], 1)
        N, Vi, Vj, Mi, Mj = F.end_checks(model, f)
        sig = (np.abs(N) / model.v_A + np.maximum(Mi, Mj) / model.v_Z) / model.v_str
        for pk, D in P.items():
            for k, e in D["ends"]:
                mname = model.members[k]["name"]
                for q in range(3):
                    a_in, a_ly = float(U_in[q][k, e]), float(U_ly[q][k, e])
                    feat = f"socket {mname} ({'i' if e == 0 else 'j'} end) {check_names[q]}"
                    if a_in > D["u_in"][0]:
                        D["u_in"] = (a_in, c["name"], feat)
                    if a_ly > D["u_ly"][0]:
                        D["u_ly"] = (a_ly, c["name"], feat)
                fv = Fend[k, e]; fm = float(np.linalg.norm(fv))
                if fm > 1e-6:
                    D["loads"].append(dict(dir=fv / fm, value=fm, case=c["name"], feature=f"socket {mname}",
                                           moment_Nmm=round(float(Mend[k, e]), 1)))
            for k in D["bars"]:
                a_in = float(sig[k]); a_ly = a_in / float(model.k_bar[k])
                feat = f"printed bar {model.members[k]['name']} stress"
                if a_in > D["u_in"][0]:
                    D["u_in"] = (a_in, c["name"], feat)
                if a_ly > D["u_ly"][0]:
                    D["u_ly"] = (a_ly, c["name"], feat)
        for s, (pi, pj, role) in zip(model.springs, spring_sides):
            fg = spring_force(model, s, u, rr.get("spring_state"))
            fm = float(np.linalg.norm(fg))
            if fm <= 1e-6:
                continue
            for pk, sgn, side in ((pi, 1.0, "i"), (pj, -1.0, "j")):
                if pk is None:
                    continue
                D = P[pk]
                D["loads"].append(dict(dir=sgn * fg / fm, value=fm, case=c["name"], feature=f"{s['role']} spring {s['name'][:60]}"))
                if s["cap"] and role == "seat":
                    a = fm / float(s["cap"]); feat = "seat latch (the build's own capacity, stated across the layers)"
                    if a > D["u_in"][0]:
                        D["u_in"] = (a, c["name"], feat)
                    if a > D["u_ly"][0]:
                        D["u_ly"] = (a, c["name"], feat)
    # ---- T4 with and without the rule
    crash = {}
    if t4:
        m0 = F.Model(data, layers=False)
        for tag, mdl in (("before", m0), ("layer", model)):
            r4 = IM.t4(mdl, "pinned")
            top = next((d for d in r4["directions"] if d["dir"] == [0.0, 0.0, 1.0]), None)
            crash[tag] = dict(r4=r4, list=[r4["v_survive_min_mps"]["value"], r4["v_survive_mean_mps"],
                                          (r4.get("corners") or {}).get("v_survive_min_mps"), top["v_survive_mps"] if top else None])
            log(f"  T4 {tag}: worst {crash[tag]['list'][0]} mean {crash[tag]['list'][1]} corner {crash[tag]['list'][2]} top {crash[tag]['list'][3]} m/s "
                f"({r4['v_survive_min_mps']['failure']['check']} {r4['v_survive_min_mps']['failure']['where']}) ({time.time() - t0:.1f} s)")
    # T4 first failures on a part's socket (the layer run)
    t4_hits = {}
    if t4:
        r4 = crash["layer"]["r4"]
        rows = [(d["name"], d["first_failure"]) for d in r4["directions"]] + [(c_["name"], c_["failure"]) for c_ in (r4.get("corners") or {}).get("cases", [])]
        seen = set()
        for nmc, ff in rows:
            if not ff or nmc in seen:
                continue
            seen.add(nmc)
            chk = ff.get("check", "")
            if chk[:-2] in ("pullout", "side", "moment") and chk[-2:] in ("_i", "_j"):
                k = next((q for q, m in enumerate(model.members) if m["name"] == ff.get("where")), None)
                if k is not None:
                    pk = end_part[k][0 if chk.endswith("_i") else 1]
                    if pk is not None:
                        t4_hits.setdefault(pk, []).append(dict(case=nmc, check=chk, member=ff["where"], lambda_g=ff.get("lam")))
    # the headline crash speeds (worst direction, worst corner) the rule lowered, set by a part's socket: that part is retried
    t4_head = {}
    if t4:
        for key, i in (("worst direction", 0), ("worst corner hit", 2)):
            vb, vl = crash["before"]["list"][i], crash["layer"]["list"][i]
            r4 = crash["layer"]["r4"]
            row = r4["v_survive_min_mps"] if i == 0 else (r4.get("corners") or {})
            ff = row.get("failure") or {}; chk = ff.get("check", "")
            if vb is None or vl is None or vl >= vb - 0.005 or not (chk[:-2] in ("pullout", "side", "moment") and chk[-2:] in ("_i", "_j")):
                continue
            k = next((q for q, m in enumerate(model.members) if m["name"] == ff.get("where")), None)
            pk = None if k is None else end_part[k][0 if chk.endswith("_i") else 1]
            if pk is not None:
                t4_head.setdefault(pk, []).append(dict(speed=key, case=row["case"], v_before=vb, v_layer=vl, check=chk, member=ff["where"]))
    # ---- per part records
    out_parts = []
    for pk, p in enumerate(parts):
        o = orient[pk]; D = P[pk]; mat = mc.material(p)
        Rp = o["Rp"]; n = o["n"]; b = -n
        loads = []
        for r in _uniq_dirs(D["loads"]):
            row = dict(dir=np.round(r["dir"], 4).tolist(), dir_print=np.round(Rp @ r["dir"], 4).tolist(), value=round(r["value"], 1),
                       unit="N", case=r["case"], feature=r["feature"])
            if "moment_Nmm" in r:
                row["moment_Nmm"] = r["moment_Nmm"]
            loads.append(row)
        has_check = bool(D["ends"] or D["bars"]) or D["u_ly"][0] > 0
        xy, z = mat_strength(mat)
        rec = dict(name=p["name"], material=mat, role=p.get("role"), group=p.get("group"),
                   down_normal=np.round(n, 4).tolist(), build_dir=np.round(b, 4).tolist(), orientation_source=o["src"],
                   bed_face_mm2=round(float(o["area"]), 1), size_mm=np.round(o["ext"], 1).tolist(), fits_bed=bool(o["fits"]),
                   t8_down_normal=None if o.get("t8") is None else np.round(o["t8"], 4).tolist(),
                   same_as_t8=None if o.get("t8") is None else bool(float(np.dot(o["t8"], n)) > 0.999),
                   print_axes="x, y on the bed, z up (the build direction); dir_print = R dir, R drone -> print",
                   R_drone_to_print=np.round(Rp, 5).tolist(),
                   strength_xy_MPa=xy, strength_z_MPa=z, loads=loads,
                   sockets=len(D["ends"]), printed_bars=len(D["bars"]),
                   util_in_plane=round(D["u_in"][0], 3) if has_check else None, util_layer=round(D["u_ly"][0], 3) if has_check else None,
                   case=D["u_ly"][1] or None, feature=D["u_ly"][2] or None,
                   ok=bool(D["u_ly"][0] < 1.0) if has_check else None, suggest=None,
                   topo=bool(p.get("role") == "structure"))
        if not has_check:
            rec["note"] = ("foaming TPU crush dome: no strength values (materials.py), its crush law is the domes study's, printed crown up "
                           "so a hit crushes it across its layers in compression" if mat == "tpu_foam" else
                           "the frame model loads it (its spring) but gives that joint no capacity: loads only, no check" if loads else
                           "no socket, bar or latch of the frame model is in this part: no load path modelled, no check")
        if pk in t4_hits:
            rec["t4_first_failure"] = t4_hits[pk]
        if pk in t4_head:
            rec["t4_suggest"] = t4_suggest(model, t4_head[pk], D, meshes[pk], o, F, IM)
        if has_check and D["u_ly"][0] >= 1.0:
            rec["suggest"] = suggest(model, raw, D, meshes[pk], o, loads, F)
        out_parts.append(rec)
    fails = [r for r in out_parts if r["ok"] is False]
    fails_in = [r for r in out_parts if r["util_in_plane"] is not None and r["util_in_plane"] >= 1.0]
    chk = [r for r in out_parts if r["util_layer"] is not None]
    w = max(chk, key=lambda r: r["util_layer"]) if chk else None
    res = dict(test="print layers", assembly=os.path.relpath(assembly, ROOT), frame=os.path.relpath(frame_path, ROOT),
               generated=time.strftime("%Y-%m-%d %H:%M"),
               rule=F.LAYER_RULE, layer_rule=dict(on=model.layers_on, note=model.layer_note),
               tags="utilisations E (frame model on C geometry, E strengths); orientations, sizes M (meshes)",
               materials={k: dict(strength_xy=v.get("strength_xy"), strength_z=v.get("strength_z"),
                                  ratio=round(v["strength_z"] / v["strength_xy"], 3) if v.get("strength_z") and v.get("strength_xy") else None)
                          for k, v in MATS.MAT.items() if k in {r["material"] for r in out_parts}},
               parts=out_parts,
               summary=dict(parts=len(out_parts), checked=len(chk), fail_layer=len(fails), fail_in_plane=len(fails_in),
                            fail_layer_names=[r["name"] for r in fails], not_fitting_bed=[r["name"] for r in out_parts if not r["fits_bed"]],
                            worst=None if w is None else dict(name=w["name"], util_layer=w["util_layer"], util_in_plane=w["util_in_plane"],
                                                              case=w["case"], feature=w["feature"])),
               body_match={k: dict(part=parts[pi]["name"], how=how, dist_mm=round(d, 2)) for k, (pi, how, d) in sorted(st["match"].items())},
               t3_before=r3["worst_in_plane"]["socket_pullout"]["value"], t3_layer=r3["worst"]["socket_pullout"]["value"],
               t3_detail=dict(before=r3["worst_in_plane"], layer={k: r3["worst"][k] for k in ("socket_pullout", "socket_side", "socket_moment", "stress")},
                              worst_util_layer=r3["worst_util"], cases=r3["n_cases"],
                              note="the same T3 solutions (the rule changes capacities, not loads); before = every socket in-plane"),
               t5="unchanged: T5 has no strength check and the frame model holds printed bodies rigid")
    if t4:
        res["crash_keys"] = ["worst direction (m/s)", "mean of the 14 directions", "worst corner hit", "top hit (moving straight up)"]
        res["crash_before"] = crash["before"]["list"]; res["crash_layer"] = crash["layer"]["list"]
        res["crash_detail"] = {t: dict(worst=crash[t]["r4"]["v_survive_min_mps"], corner=(crash[t]["r4"].get("corners") or {}).get("case"),
                                       corner_failure=(crash[t]["r4"].get("corners") or {}).get("failure"))
                               for t in ("before", "layer")}
    res["seconds"] = round(time.time() - t0, 1)
    return mc.to_jsonable(res)


def poses_t(st, k):
    return st["poses"][k][:3, 3] if st["parts"][k].get("pose") is not None else np.asarray(st["parts"][k].get("cg") or st["meshes"][k].centroid, float)


# ----------------------------------------------------------------------------------------------------------- suggest
def suggest(model, raw, D, m, o, loads, F):
    """the best bed-fitting orientation for a part that fails across its layers: its six main faces down (drone axes) and the
    build direction square to its main load (turned for the lowest utilisation)"""
    ends = D["ends"]

    def util(b):
        B = model.layer_b.copy()
        for k, e in ends:
            B[k, e] = b
        worst = 0.0
        for r_ in raw:
            pu, si, mo = F.socket_utils(model, r_["f"], B=B)
            for k, e in ends:
                worst = max(worst, float(pu[k, e]), float(si[k, e]), float(mo[k, e]))
        for k in D["bars"]:
            kb = float(F.layer_factor(abs(float(model.v_R[k, 0] @ b)), model.bar_r[k]))
            for r_ in raw:
                N, Vi, Vj, Mi, Mj = F.end_checks(model, r_["f"])
                worst = max(worst, float((abs(N[k]) / model.v_A[k] + max(Mi[k], Mj[k]) / model.v_Z[k]) / model.v_str[k]) / kb)
        return worst
    faces = o["faces"]
    cands = []
    for lab, n in AXES:
        n = np.asarray(n, float)
        cands.append((f"{lab} face down (drone axes)", n))
    if loads:
        d = np.asarray(loads[0]["dir"], float)
        e1 = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.9 else np.cross(d, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
        best = min(((util(math.cos(t) * e1 + math.sin(t) * e2), t) for t in np.radians(np.arange(0, 180, 15))), key=lambda x: x[0])
        b = math.cos(best[1]) * e1 + math.sin(best[1]) * e2
        n = -b if face_area(m, -b, faces) >= face_area(m, b, faces) else b
        cands.append(("build square to the main load, turned for the lowest utilisation", n))
    for k, (n, a) in enumerate(faces[:12]):                    # every flat face it can stand on (printable as is)
        if not any(float(np.dot(n, c)) > 0.9999 for _, c in cands):
            cands.append((f"flat face {k} down ({a:.0f} mm2)", np.asarray(n, float)))
    rows = []
    for lab, n in cands:
        ext, _ = place(m, n)
        fits = bool(ext[0] <= BED and ext[1] <= BED and ext[2] <= ZMAX)
        rows.append(dict(how=lab, down_normal=np.round(n, 4).tolist(), build_dir=np.round(-n, 4).tolist(), util_layer=round(util(-n), 3),
                         fits_bed=fits, size_mm=np.round(ext, 1).tolist(), bed_face_mm2=round(face_area(m, n, faces), 1)))
    ok = [r for r in rows if r["fits_bed"]] or rows
    good = [r for r in ok if r["util_layer"] < 1.0]
    if good:      # passing: a real flat face first (no sacrificial flat or raft), then the lowest utilisation
        best = min(good, key=lambda r: (r["bed_face_mm2"] <= 0, r["util_layer"], -r["bed_face_mm2"]))
    else:         # nothing passes: the lowest utilisation, a design change is needed
        best = min(ok, key=lambda r: (r["util_layer"], -r["bed_face_mm2"]))
    best = dict(best, passes=bool(best["util_layer"] < 1.0),
                note=None if best["util_layer"] < 1.0 else "no bed-fitting orientation passes: the part needs a design change (more socket depth or wall), not a new orientation",
                tried=[{k: r[k] for k in ("how", "util_layer", "fits_bed", "bed_face_mm2")} for r in rows])
    if best["bed_face_mm2"] <= 0:
        best["note"] = (best["note"] + "; " if best["note"] else "") + "no flat face this way down: print on a raft or add a sacrificial flat"
    return best


def find_case(model, F, name):
    """a T4 case by its name (impact.t4 builds them the same way)"""
    for d in F.crash_dirs():
        touch, nrm = F.contact(model.contact_X, d, model.cg)
        nm = f"impact dir ({d[0]:+.2f} {d[1]:+.2f} {d[2]:+.2f}) on " + "-".join(model.node_names[model.contact_nodes[i]] for i in touch)
        if nm == name:
            return dict(kind="crash", name=nm, d=d, n=nrm, g=1.0, touch=touch)
    for c in F.build_cases(model, "full"):
        if c["kind"] == "corner" and c["name"] == name:
            return dict(c, g=1.0)
    return None


def t4_suggest(model, heads, D, m, o, F, IM):
    """a part whose socket sets a headline crash speed the rule lowered (T4 worst direction or worst corner) is printed each
    other bed-fitting way (six main faces down, drone axes, and each flat face it stands on) and those T4 cases rerun"""
    cases = [find_case(model, F, h["case"]) for h in heads]
    cases = [c for c in cases if c is not None]
    if not cases:
        return None
    faces = o["faces"]
    cands = [("current", np.asarray(o["n"], float))] + [(f"{lab} face down (drone axes)", np.asarray(n, float)) for lab, n in AXES]
    for k, (n, a) in enumerate(faces[:12]):
        cands.append((f"flat face {k} down ({a:.0f} mm2)", np.asarray(n, float)))
    keep = []
    for lab, n in cands:
        if lab == "current" or not any(float(np.dot(n, c)) > 0.9999 for _, c in keep):
            keep.append((lab, n))
    B0, Bb0, kb0 = model.layer_b.copy(), model.bar_b.copy(), model.k_bar.copy()
    rows = []
    try:
        for lab, n in keep:
            b = -n
            for k, e in D["ends"]:
                model.layer_b[k, e] = b
            for k in D["bars"]:
                model.bar_b[k] = b
            model.k_bar = F.layer_factor(np.abs(np.einsum("ki,ki->k", model.v_R[:, 0], model.bar_b)), model.bar_r)
            rr = [IM.run_case(model, c) for c in cases]
            ext, _ = place(m, n)
            fits = bool(ext[0] <= BED and ext[1] <= BED and ext[2] <= ZMAX)
            ff = [r["first_failure"] for r in rr]
            rows.append(dict(how=lab, down_normal=np.round(n, 4).tolist(), build_dir=np.round(b, 4).tolist(), fits_bed=fits,
                             bed_face_mm2=round(face_area(m, n, faces), 1), v_mps=[r["v_survive_mps"] for r in rr],
                             failure=[None if f is None else f"{f.get('check')} {f.get('where')}" for f in ff]))
            model.layer_b[:] = B0; model.bar_b[:] = Bb0; model.k_bar = kb0.copy()
    finally:
        model.layer_b[:] = B0; model.bar_b[:] = Bb0; model.k_bar = kb0
    ok = [r for r in rows if r["fits_bed"]] or rows
    vmax = max(min(r["v_mps"]) for r in ok)                     # within 2 % of the best speed a real flat face wins
    best = max((r for r in ok if min(r["v_mps"]) >= 0.98 * vmax), key=lambda r: (r["bed_face_mm2"] > 0, min(r["v_mps"]), r["bed_face_mm2"]))
    cur = rows[0]
    return dict(cases=[dict(h, v_before=round(h["v_before"], 3), v_layer=round(h["v_layer"], 3)) for h in heads],
                best=dict({k: best[k] for k in ("how", "down_normal", "build_dir", "fits_bed", "bed_face_mm2", "v_mps", "failure")},
                          gain_mps=[round(a - b, 3) for a, b in zip(best["v_mps"], cur["v_mps"])]),
                current_v_mps=cur["v_mps"],
                note="the same T4 case (pinned Euler) with only this part's build direction changed; the case's other parts as built"
                     + ("" if best["bed_face_mm2"] > 0 else "; no flat face this way down: a raft or a sacrificial flat"),
                tried=[{k: r[k] for k in ("how", "v_mps", "fits_bed", "bed_face_mm2", "failure")} for r in rows])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("assembly"); ap.add_argument("out", nargs="?")
    ap.add_argument("--frame"); ap.add_argument("--no-t4", action="store_true")
    a = ap.parse_args(argv)
    res = run(a.assembly, a.frame, t4=not a.no_t4)
    out = a.out
    if not out:
        stem = os.path.basename(a.assembly).split(".")[0]
        drone = "scout" if "scout" in stem else "overseer" if "overseer" in stem else stem
        out = os.path.join(DUET, "results", f"layers_{drone}.json")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    json.dump(res, open(out, "w"), indent=1)
    s = res["summary"]
    print(f"wrote {out} ({res['seconds']} s): {s['parts']} parts, {s['checked']} checked, layer fails {s['fail_layer']} "
          f"(in-plane {s['fail_in_plane']}); worst {s['worst']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
