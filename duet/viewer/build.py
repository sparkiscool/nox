"""Duet version page generator.

    cd /home/user/nox && python3 -m duet.viewer.build        (or python3 duet/viewer/build.py)
    options: --budget N (triangles per drone version, default 90000), --no-cache, --jobs N

Reads
  duet/scout/scout_duet.assembly.json, duet/overseer/overseer_duet.assembly.json (skipped while missing)
  /home/claude/sparkiscool/noxen/systems/scout_v5.assembly.json, .../overseer.assembly.json (read-only baselines)
  duet/viewer/metrics.json, duet/viewer/content.json (placeholders written once if missing)
  duet/viewer/template.html
  duet/results/loads_<drone>.json (the Load view; duet/results/loads.py reruns it first when the frame or assembly changed),
  duet/results/<drone>_duet.json (corner hits) and <drone>_domes_study.json (the pick), for the domes panel
Writes (only under duet/viewer/, plus loads_<drone>.json when stale)
  site/index.html, site/data/<drone>_<version>.json (meshes), site/data/<drone>_dome_<shape>.json (domes up close),
  .cache/ (decimated meshes and dome models, safe to delete)

Page: header (viewer with a Load switch, headline figures per drone), Domes up close, What is left to do (still open, the
carbon cut list, the sizes to measure), then Everything else as closed sections that keep their old anchors.
Dome file, one per dome shape, the dome alone in its print frame (z up along the screw, the bed at z = 0, cut plane y = 0):
  {"drone", "g", "keys" (the domes it draws), "col", "fill", "walls", "cell" (gyroid cell, mm), "layers", "zs" (screw seat z), "top",
  "r", "screw": {"wd", "wt", "hd", "hh", "sl", "il", "id"}, "cut_mm2", "sparse_mm2", "parts": {"whole", "half", "wall",
  "skin": mesh fields as below}, "sparse": {"lh", "w", "s", "q", "bb", "L": per layer [base64 int16 loops]}} (the page draws
  the infill's lines on the cut face and meshes the gyroid inside the sparse loops); the inside is domecut.py's model of the
  slicer, not the print file.

Mesh file format: {"id", "drone", "version", "label", "tc": thrust centre [x,y,z], "props": [{"c", "r", "a"}],
  "parts": [{"name", "g" (viewer group), "col", "op", "mass", "mat", "note", "tag", "role", "printed",
             "mn", "sp" (bbox min and span: v = mn + (q + 32768) * sp / 65535), "p" (base64 int16 xyz),
             "i" (base64 indices), "it" (16 | 32), "nv", "nt"}],
  "undrawn": [{"name", "mass", "why"}], "mass_g", "ntris"}
Frame: x forward, y left, z up, mm. The page aligns versions on "tc" (mean of the prop centres).
"""
import os, sys, json, re, html, base64, hashlib, time, argparse, math
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
NOXEN = "/home/claude/sparkiscool/noxen"
SITE = os.path.join(HERE, "site")
DATA = os.path.join(SITE, "data")
CACHE = os.path.join(HERE, ".cache")

DRONES = [
    {"key": "scout", "name": "Scout",
     "duet": os.path.join(REPO, "duet/scout/scout_duet.assembly.json"),
     "current": os.path.join(NOXEN, "systems/scout_v5.assembly.json"), "current_label": "Scout V1"},
    {"key": "overseer", "name": "Overseer",
     "duet": os.path.join(REPO, "duet/overseer/overseer_duet.assembly.json"),
     "current": os.path.join(NOXEN, "systems/overseer.assembly.json"), "current_label": "Overseer V1",
     # the Conquest (Spark 5 Dec: versions only, "Overseer should have V1, V2 Conquest"): the wheel layout in basic shapes;
     # duet/conquest/view.py writes it from duet/conquest/layout_wheels/ and refuses a mesh that does not read solid check PASS
     "conquest": os.path.join(REPO, "duet/conquest/conquest_view.assembly.json"), "conquest_label": "Overseer Conquest"},
]
GROUPS = [("cage", "Cage"), ("carbon", "Carbon"), ("pods", "Pods / arms"), ("core", "Core"),
          ("pack", "Pack"), ("electronics", "Electronics"), ("sensors", "Sensors"), ("props", "Props")]
GROUP_KEYS = [g for g, _ in GROUPS]
PRINTED_MATS = {"petg", "pctg", "tpu", "pla", "asa", "abs", "pa", "pa-cf", "petg-cf"}
DECIMATE_VERSION = 3                                      # bump when decimate() changes, so the cache is rebuilt
KEY_FIGURES = [("all-up mass", "Mass"), ("hover time", "Hover time"), ("survivable impact speed, worst", "Worst crash survived")]


def log(*a):
    print(*a, flush=True)


# ---------------------------------------------------------------- geometry
def pose_matrix(p):
    """Same convention as the repo's tools/system_check.py."""
    if p is None: return np.eye(4)
    if isinstance(p, dict):
        r, pi, y = np.radians(p.get("rpy_deg", [0, 0, 0]))
        cx, sx, cy, sy, cz, sz = np.cos(r), np.sin(r), np.cos(pi), np.sin(pi), np.cos(y), np.sin(y)
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]); Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        T = np.eye(4); T[:3, :3] = Rz @ Ry @ Rx; T[:3, 3] = p.get("t", [0, 0, 0]); return T
    T = np.asarray(p, float)
    return T if T.shape == (4, 4) else np.eye(4)


def resolve(path, bases):
    if os.path.isabs(path):
        if os.path.exists(path): return path
        # an assembly written in a worker's worktree keeps that worktree's absolute path; the worktree is removed once merged,
        # so read the same file from this checkout (4 Dec: the page lost most of both drones when two worktrees were removed)
        i = path.find("/.claude/worktrees/")
        if i >= 0:
            rest = path[i + len("/.claude/worktrees/"):].split("/", 1)
            q = os.path.join(REPO, rest[1]) if len(rest) == 2 else None
            if q and os.path.exists(q): return q
        return None
    for b in bases:
        q = os.path.join(b, path)
        if os.path.exists(q): return q
    return None


def geom_source(p, bases):
    """-> (kind, detail) or (None, why)."""
    if p.get("mesh"):
        f = resolve(p["mesh"], bases)
        return ("mesh", f) if f else (None, "mesh file missing: " + os.path.basename(p["mesh"]))
    for k in ("box", "cylinder", "sphere"):
        if p.get(k) is not None: return (k, p[k])
    return (None, "no geometry in the manifest")


def build_mesh(kind, detail, pose):
    if kind == "mesh":
        m = trimesh.load(detail, force="mesh")
    elif kind == "box":
        x0, x1, y0, y1, z0, z1 = detail
        m = trimesh.creation.box([x1 - x0, y1 - y0, z1 - z0]); m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    elif kind == "cylinder":
        c = detail
        if "p0" in c:
            m = trimesh.creation.cylinder(radius=c["r"], segment=[c["p0"], c["p1"]], sections=32)
        else:
            ax = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}.get(c.get("axis", "z"), c.get("axis"))
            ax = np.asarray(ax, float); ax /= np.linalg.norm(ax); ctr = np.asarray(c.get("center", [0, 0, 0]), float)
            m = trimesh.creation.cylinder(radius=c["r"], segment=[ctr - ax * c["h"] / 2, ctr + ax * c["h"] / 2], sections=32)
    else:
        m = trimesh.creation.icosphere(subdivisions=2, radius=detail["r"]); m.apply_translation(detail.get("center", [0, 0, 0]))
    m.apply_transform(pose_matrix(pose))
    return np.asarray(m.vertices, np.float64), np.asarray(m.faces, np.int64)


def cluster(V, F, h):
    mn = V.min(0)
    k = np.floor((V - mn) / h).astype(np.int64)
    key = (k[:, 0] * 1000003 + k[:, 1]) * 1000003 + k[:, 2]
    _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    NV = np.zeros((len(cnt), 3))
    for a in range(3): NV[:, a] = np.bincount(inv, V[:, a], minlength=len(cnt)) / cnt
    NF = inv[F]
    ok = (NF[:, 0] != NF[:, 1]) & (NF[:, 1] != NF[:, 2]) & (NF[:, 0] != NF[:, 2])
    NF = NF[ok]
    if len(NF):
        _, u = np.unique(np.sort(NF, 1), axis=0, return_index=True); NF = NF[np.sort(u)]
    used = np.unique(NF)
    remap = -np.ones(len(NV), np.int64); remap[used] = np.arange(len(used))
    return NV[used], remap[NF]


def decimate_cluster(V, F, target):
    diag = float(np.linalg.norm(V.max(0) - V.min(0))) or 1.0
    lo, hi = diag / 4000, diag / 6
    best = None
    for _ in range(14):
        h = math.sqrt(lo * hi)
        NV, NF = cluster(V, F, h)
        if len(NF) > target: lo = h
        else:
            hi = h
            if best is None or len(NF) > len(best[1]): best = (NV, NF)
    return best if best is not None and len(best[1]) >= 4 else cluster(V, F, lo)


def mesh_topology(F):
    """(pieces, genus) of a triangle mesh: pieces joined through shared edges, genus summed over the pieces, (2 - chi) / 2 each
    (a through hole, a vent or a tunnel adds 1)"""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    F = np.asarray(F, np.int64).reshape(-1, 3)
    if not len(F): return 0, 0.0
    nv, nf = int(F.max()) + 1, len(F)
    E = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); E.sort(1)
    ek, ei = np.unique(E[:, 0] * nv + E[:, 1], return_inverse=True)
    G = coo_matrix((np.ones(3 * nf, np.int8), (np.tile(np.arange(nf), 3), nf + ei.ravel())), shape=(nf + len(ek),) * 2)
    n, lab = connected_components(G, directed=False)
    fl = lab[:nf]
    vk = np.unique(np.repeat(fl, 3) * nv + F.ravel())                       # (piece, vertex) pairs
    chi = np.bincount(vk // nv, minlength=n) - np.bincount(lab[nf:], minlength=n) + np.bincount(fl, minlength=n)
    return int(n), float(np.sum(2 - chi) / 2)


def _mf_topology(S):
    """(pieces, genus summed over the pieces) of a manifold3d Manifold"""
    k = len(S.decompose())
    return k, float(S.genus() + k - 1)


def _shed_crumbs(S, keep, diag):
    """S without the crumbs an edge collapse leaves (a vent pinched shut at both ends stays behind as a sealed bubble, T2 and T5 on
    6 Dec): while it has more pieces than keep, drop its smallest piece if that is under 2 % of the triangles and 5 % of the
    part's size; anything bigger stays, so the pass is refused"""
    ps = S.decompose()
    if len(ps) <= keep: return S
    import manifold3d as mf
    nt = S.num_tri()
    ps.sort(key=lambda p: p.num_tri())
    while len(ps) > keep:
        b = ps[0].bounding_box()
        if ps[0].num_tri() > 0.02 * nt or math.dist(b[:3], b[3:]) > 0.05 * diag: return S
        ps.pop(0)
    return mf.Manifold.compose(ps)


def decimate(V, F, target):
    """Manifold edge-collapse (shape kept within a tolerance) when the mesh is a manifold, else vertex clustering.
    Spark (6 Dec): "the meshes on the viewr shows ... floating parts ... is that just a viewer thing": a collapse pass may pinch
    a thin wall, so a piece breaks off (T2 and T5 kept pinched-off vent bubbles as loose pieces) or a tunnel opens. Every pass is
    checked against the source: never more pieces, never a higher genus (crumbs of < 2 % of the triangles are dropped instead);
    the same genus while the target allows it, then a vent or bore may close. A part that cannot reach the target that way keeps
    more triangles.
    -> (V, F, how, (pieces, genus) of the source as the check sees it): how is simplify, simplify (holes closed): fewer through
    holes than the source; simplify (over): above the target to keep the topology; cluster or kept."""
    if len(F) <= target: return V, F, "kept", mesh_topology(F)
    try:
        import manifold3d as mf
        M = mf.Manifold(mf.Mesh(vert_properties=np.asarray(V, np.float32), tri_verts=np.asarray(F, np.uint32)))
        if M.status() == mf.Error.NoError and M.num_tri() > 0:
            diag = float(np.linalg.norm(V.max(0) - V.min(0))) or 1.0
            p0, g0 = _mf_topology(M)
            # progressive passes: repeat a tolerance while it still removes triangles, then raise it
            S, tol, n, strict, fails = M, diag * 2e-4, M.num_tri(), True, 0
            for _ in range(60):
                if n <= target or tol > diag * 0.03: break
                S2 = S.simplify(tol); n2 = S2.num_tri()
                if n2 == 0: break
                if n2 < target * 0.45 and n > target * 1.2: tol /= 1.3; continue       # one pass too far: smaller step
                if n2 < n:
                    S2 = _shed_crumbs(S2, p0, diag)
                    p2, g2 = _mf_topology(S2)
                    if p2 > p0 or g2 > g0 + 0.01 or (strict and g2 < g0 - 0.01):        # a split, a new tunnel or a closed hole
                        fails += 1
                        if fails >= 4:
                            if not strict or n <= target * 1.6: break                  # stalled, and close enough to the target
                            strict, fails = False, 0                                   # the same genus stalls: let a hole close
                        tol /= 1.6; continue
                    fails = 0
                if n2 > n * 0.97: tol *= 1.6
                if n2 < n: S, n = S2, S2.num_tri()
            mm = S.to_mesh()
            g = _mf_topology(S)[1]
            how = "simplify" if g > g0 - 0.01 else "simplify (holes closed)"
            if n > target * 1.6: how = "simplify (over)"
            return np.asarray(mm.vert_properties[:, :3], np.float64), np.asarray(mm.tri_verts, np.int64), how, (p0, g0)
    except Exception as e:  # noqa: BLE001
        log("   manifold simplify failed:", e)
    # not a manifold: vertex clustering, finer until it keeps the pieces apart no more than the source does
    tp = mesh_topology(F); t = target
    while True:
        NV, NF = decimate_cluster(V, F, t)
        if mesh_topology(NF)[0] <= tp[0]: return NV, NF, "cluster", tp
        if t >= len(F) / 1.5: return V, F, "kept", tp
        t = int(t * 1.5)


def _job(args):
    """-> (V, F, how, [source pieces, source genus, viewer pieces, viewer genus])"""
    kind, detail, pose, target, ck = args
    if ck and os.path.exists(ck):
        z = np.load(ck); return z["V"], z["F"], str(z["how"]), z["topo"].tolist()
    V, F = build_mesh(kind, detail, pose)
    V2, F2, how, tp = decimate(V, F, target)
    topo = list(tp) + list(mesh_topology(F2))
    if ck:
        os.makedirs(CACHE, exist_ok=True)
        tmp = ck + ".tmp.npz"
        np.savez(tmp, V=V2.astype(np.float32), F=F2.astype(np.int32), how=how, topo=np.asarray(topo, float)); os.replace(tmp, ck)
    return V2.astype(np.float32), F2.astype(np.int32), how, topo


def mesh_stats(kind, detail, pose):
    """(triangle count, surface area) of the full mesh, cached by file identity."""
    V, F = build_mesh(kind, detail, pose)
    tri = V[F]; area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).sum()
    return len(F), float(area), V, F


# ---------------------------------------------------------------- manifests
def classify(p):
    vg = p.get("viewer_group")
    if vg in GROUP_KEYS: return vg
    full = (p.get("name") or "").lower()
    n = full.split(":")[0]                                 # long baseline names describe the part after a colon
    g = (p.get("group") or "").lower(); mat = (p.get("material") or "").lower(); role = (p.get("role") or "").lower()
    has = lambda *ks: any(k in n for k in ks)
    if re.search(r"\bprops?\b", n) or g == "props": return "props"
    if mat == "carbon" or g == "carbon" or has("carbon", "rods", "tubes", "spokes", "boom", "epoxy"): return "carbon"
    if re.match(r"(cage )?nodes?\b", n) or has("carrier", "foot", "feet", "skid"): return "cage"
    if has("camera", "lidar", "flow", "servo", "horn", "cradle", "head", "gimbal") or re.search(r"\bl2\b", n) \
            or g in ("head", "camera", "sensors"): return "sensors"
    if has("motor", "pod") or re.search(r"\barms?\b", n) or g in ("pods", "motors", "arms"): return "pods"
    if has("battery", "pack", "plug", "xt60", "tray", "keel", "cartridge", "band") or g in ("pack", "battery"): return "pack"
    if role != "bought" and has("mount", "deck", "plate", "base", "cover", "lid", "chassis", "core", "frame"): return "core"
    if has("fc", "esc", "radxa", "pi 5", "ubec", "buck", "receiver", "rx ", "xr2", "wir", "lead", "switch", "light",
           "cooler", "stack", "vtx", "gps") or g in ("electronics", "lights"): return "electronics"
    if role == "cage" or "cage" in g or has("cage"): return "cage"
    return "core"


def is_printed(p):
    if "printed" in p: return bool(p["printed"])
    return (p.get("role") or "") != "bought" and (p.get("material") or "").lower() in PRINTED_MATS


def is_disc(p, nt, V):
    n = (p.get("name") or "").lower()
    if classify(p) != "props": return False
    if "disc" in n: return True
    ext = V.max(0) - V.min(0)
    flat = ext[2] < 0.15 * max(ext[0], ext[1]) and abs(ext[0] - ext[1]) < 0.08 * max(ext[0], ext[1])
    return ("swept" in n and nt < 1500) or (flat and nt < 600 and "blade" not in n)


def display_colour(c, group):
    defaults = {"cage": "#e8e4da", "carbon": "#2b2b2b", "pods": "#d9d2c3", "core": "#d9d2c3", "pack": "#3a3f47",
                "electronics": "#2b5d8a", "sensors": "#1d5e3a", "props": "#3b6ea8"}
    c = c if isinstance(c, str) and re.fullmatch(r"#[0-9a-fA-F]{6}", c or "") else defaults[group]
    rgb = np.array([int(c[i:i + 2], 16) for i in (1, 3, 5)], float) / 255
    lum = 0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]
    floor = 0.16                                          # very dark parts would vanish on the deep blue ground
    if lum < floor:
        lift = np.array([0.36, 0.40, 0.46])
        t = (floor - lum) / max(floor, 1e-6)
        rgb = rgb * (1 - t) + lift * t
    return "#" + "".join(f"{int(round(v * 255)):02x}" for v in np.clip(rgb, 0, 1))


def mat_label(p):
    m = str(p.get("material") or "")
    if m.lower() in PRINTED_MATS: return m.upper()
    return m or ("bought" if p.get("role") == "bought" else "")


def nice_time(s):
    try:
        from datetime import datetime, timezone
        t = datetime.fromisoformat(str(s).replace("Z", "+00:00"))
        if t.tzinfo: t = t.astimezone(timezone.utc)
        return f"{t.day} {t.strftime('%b %Y, %H:%M')} UTC"
    except Exception:  # noqa: BLE001
        return str(s or "")


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode("ascii")


def num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


GROWN_VIEW = os.path.join(REPO, "duet/overseer/topo/grown_view.json")
# a grown node keeps at least this many triangles on the page (Spark 6 Dec, "the rear camera mount looks like it has floating
# parts": at 2.2k the CMB's grown knobs over its top camera bosses read as loose shards with a crease across the boss face, at
# 3.4k as the print file has them); the floor is on top of the drone's budget, so no other part loses triangles to it
GROWN_FLOOR = 3500


def grown_overlay(man):
    """Spark (5 Dec): "i dont see any the generated materiuals on the artifact drone v2". The Overseer V2 in the viewer shows
    each printed part as its topology result (duet/overseer/topo/grown_view.json), coloured pass / passes as drawn / still
    regrowing; the assembly itself is not changed. Returns man with those rows swapped in, and man["_grown"] the counts."""
    if not os.path.exists(GROWN_VIEW): return man
    G = json.load(open(GROWN_VIEW))
    cols, labels = G["colours"], G["labels"]
    rows = {p.get("name"): p for p in man.get("parts", [])}
    MIR = np.diag([1.0, -1.0, 1.0, 1.0])
    counts = {k: 0 for k in cols}
    vol = lambda f, T=None: abs(float(trimesh.load(f, force="mesh").volume))   # noqa: E731
    add = []
    for g in G["parts"]:
        st = g["status"]; name = g["part"]
        base = rows.get(name)
        if g.get("new"):                                    # a node the assembly does not have yet (v2 frame)
            like = rows.get(g["new"].get("like")) or {}
            base = {k: v for k, v in like.items() if k not in ("mesh", "pose", "cg", "mass_g", "at_node", "print_down")}
            f = os.path.join(REPO, g["new"]["mesh"])
            dens = (num(like.get("mass_g")) or 0) / max(vol(resolve(like["mesh"], [REPO])), 1e-9) if like.get("mesh") else 1.21e-3
            base.update(name=name, mesh=g["new"]["mesh"], mass_g=round(vol(f) * dens, 2), note=g["new"].get("note", ""))
            add.append(base)
        if base is None:
            log(f"  grown view: {name} not in the assembly, skipped"); continue
        src_pose = pose_matrix(base.get("pose"))
        grown = None
        if g.get("run"):
            f = os.path.join(REPO, "duet/overseer/topo_runs", g["run"], g["run"].split("/")[0] + "_drone.stl")
            if os.path.exists(f): grown = f
            else: log(f"  grown view: {name} run mesh missing ({g['run']}), drawn shown")
        drawn_f = resolve(base["mesh"], [REPO]) if base.get("mesh") else None
        scale = 1.0
        if grown and drawn_f:
            vd = vol(drawn_f)
            scale = vol(grown) / vd if vd > 0 else 1.0
        note = labels[st] + (": its last grown shape" if st == "regrowing" and grown else
                             ": not grown yet, drawn shape" if st == "regrowing" else "")
        targets = [(base, None)] + [(rows[c], how) for c, how in (g.get("copies") or {}).items() if c in rows]
        if g.get("new"):                                    # its mirror twin, also new
            for c, how in (g.get("copies") or {}).items():
                if c not in rows:
                    twin = dict(base, name=c, pose=MIR.tolist()); add.append(twin); targets.append((twin, "mirror_new"))
        for r, how in targets:
            if grown:
                if how is None: T = np.eye(4)
                elif how == "pose": T = pose_matrix(r.get("pose")) @ np.linalg.inv(src_pose)
                else: T = MIR
                r["mesh"] = os.path.relpath(grown, REPO); r["pose"] = T.tolist()
                if str(r.get("name", "")).startswith("node "): r["viewer_floor"] = GROWN_FLOOR
                if num(r.get("mass_g")) is not None: r["mass_g"] = round(num(r["mass_g"]) * scale, 2)
            r["color"] = cols[st]; r["note"] = note
            counts[st] += 1
    man["parts"] = man.get("parts", []) + add
    man["_grown"] = {"counts": counts, "colours": cols, "labels": labels}
    log(f"  grown view: Overseer V2 " + ", ".join(f"{v} {k}" for k, v in counts.items()))
    return man


# the Overseer V2's feet (Spark 6 Dec: "I think the current tpu feet seems too stiff"; "get a few options ready for printing"):
# the soft-feet pick's print files (duet/overseer/tpu2_soft_print.py, TPU_V2.md section 10) drawn on the bottom nodes and in the
# bumpers panel; the assembly itself is not changed. Missing: the drawn feet as the assembly has them.
FEET_VIEW = os.path.join(REPO, "duet/overseer/print/tpu_soft/viewer_feet.json")


def feet_view():
    try:
        return json.load(open(FEET_VIEW)) if os.path.exists(FEET_VIEW) else None
    except Exception:  # noqa: BLE001
        return None


def feet_overlay(man):
    """the Overseer V2's bottom domes drawn as the soft-feet pick's print file, placed on each node (viewer_feet.json: the print
    frame into the drawn dome's frame, then the row's own pose, so a mirrored node stays mirrored)"""
    J = feet_view()
    if not J: return man
    n = 0
    for r in man.get("parts", []):
        nm = str(r.get("name", ""))
        if not nm.startswith("dome B"): continue
        e = (J.get("nodes") or {}).get(nm.split()[1])
        if not e or not os.path.exists(os.path.join(REPO, e["file"])): continue
        r["mesh"] = e["file"]; r["pose"] = (pose_matrix(r.get("pose")) @ np.asarray(e["T"], float)).tolist()
        r["mass_g"] = e["mass_g_E"]; r["material"] = "tpu"; r["note"] = J.get("note", r.get("note", ""))
        n += 1
    man["_feet"] = {"pick": J.get("pick"), "label": J.get("label"), "n": n}
    log(f"  feet: Overseer V2 bottom domes drawn as the soft-feet pick {J.get('pick')} ({n} nodes)")
    return man


def export_version(drone, version, manifest_path, budget, jobs, use_cache):
    man = json.load(open(manifest_path))
    if drone["key"] == "overseer" and version == "duet":
        man = grown_overlay(man)
        man = feet_overlay(man)
    bases = [os.path.dirname(manifest_path), NOXEN if manifest_path.startswith(NOXEN) else REPO, REPO, os.getcwd()]
    parts = man.get("parts", [])
    rows, undrawn = [], []
    for p in parts:
        kind, detail = geom_source(p, bases)
        if kind is None:
            undrawn.append({"name": p.get("name", "?"), "mass": num(p.get("mass_g")), "why": detail}); continue
        rows.append({"p": p, "kind": kind, "detail": detail})
    # stats for budget allocation (full meshes; cached by file identity)
    t0 = time.time()
    for r in rows:
        ident = r["detail"] if r["kind"] != "mesh" else [r["detail"], os.path.getmtime(r["detail"]), os.path.getsize(r["detail"])]
        r["key"] = hashlib.sha1(json.dumps([r["kind"], ident, r["p"].get("pose")], default=str).encode()).hexdigest()[:20]
        sk = os.path.join(CACHE, "stat_" + r["key"] + ".json")
        st = None
        if use_cache and os.path.exists(sk):
            try: st = json.load(open(sk))
            except Exception: st = None  # noqa: BLE001
        if st is None:
            nt, area, V, F = mesh_stats(r["kind"], r["detail"], r["p"].get("pose"))
            ext = (V.max(0) - V.min(0)).tolist()
            st = {"nt": nt, "area": area, "min": V.min(0).tolist(), "max": V.max(0).tolist(), "ext": ext,
                  "disc": bool(is_disc(r["p"], nt, V))}
            if classify(r["p"]) == "props":
                ctr = (V.max(0) + V.min(0)) / 2
                st["ctr"] = ctr.tolist(); st["r"] = float(np.max(np.linalg.norm(V[:, :2] - ctr[:2], axis=1)))
                st["verts_xy"] = None
            os.makedirs(CACHE, exist_ok=True); json.dump(st, open(sk, "w"))
        r["st"] = st
    # budget: proportional to surface area, every part keeps at least min(nt, 120); then a grown node is raised to
    # min(nt, GROWN_FLOOR) on top of the budget
    draw = [r for r in rows if not r["st"]["disc"]]
    tgt = {id(r): min(r["st"]["nt"], 120) for r in draw}
    left = budget - sum(tgt.values())
    for _ in range(4):
        open_rows = [r for r in draw if tgt[id(r)] < r["st"]["nt"]]
        A = sum(r["st"]["area"] for r in open_rows) or 1.0
        if left <= 0 or not open_rows: break
        spent = 0
        for r in open_rows:
            add = min(r["st"]["nt"] - tgt[id(r)], int(left * r["st"]["area"] / A))
            tgt[id(r)] += add; spent += add
        left -= spent
        if spent == 0: break
    for r in draw:
        tgt[id(r)] = max(tgt[id(r)], min(r["st"]["nt"], int(num(r["p"].get("viewer_floor")) or 0)))
    jobs_in = []
    for r in draw:
        t = max(12, int(tgt[id(r)]))
        ck = os.path.join(CACHE, f"m{DECIMATE_VERSION}_{r['key']}_{t}.npz") if use_cache else None
        jobs_in.append((r["kind"], r["detail"], r["p"].get("pose"), t, ck))
    if jobs > 1 and len(jobs_in) > 4:
        from multiprocessing import Pool
        with Pool(jobs) as pool: res = pool.map(_job, jobs_in, chunksize=1)
    else:
        res = [_job(j) for j in jobs_in]
    out_parts, ntris, hows, worse, closed = [], 0, {}, [], []
    for r, (V, F, how, tp) in zip(draw, res):
        p = r["p"]; g = classify(p)
        if len(F) and not how.startswith("simplify"):      # a simplify result is closed: dropping its flat slivers opens it
            tri = V[F].astype(np.float64)
            area2 = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
            keep = area2 > 1e-9 * max(1.0, float(np.ptp(V, axis=0).max()) ** 2)
            if keep.any(): F = F[keep]
        if how != "kept":                                  # the page's mesh against its source: no split, no new tunnel
            pv, gv = mesh_topology(F)
            if pv > tp[0] or gv > tp[1] + 0.01: worse.append(f"{p.get('name')} {tp[0]:.0f}/{tp[1]:.0f} -> {pv}/{gv:.0f}")
            elif gv < tp[1] - 0.01: closed.append(f"{p.get('name')} {tp[1] - gv:.0f}")
        mn = V.min(0).astype(np.float64); mx = V.max(0).astype(np.float64); sp = np.maximum(mx - mn, 1e-6)
        q = np.clip(np.round((V - mn) / sp * 65535) - 32768, -32768, 32767).astype("<i2")
        it = 16 if len(V) < 65536 else 32
        idx = F.astype("<u2" if it == 16 else "<u4")
        op = num(p.get("opacity")); op = 1.0 if op is None else op
        out_parts.append({
            "name": str(p.get("name", "?")), "g": g, "col": display_colour(p.get("color"), g), "op": round(op, 2),
            "mass": num(p.get("mass_g")), "mat": mat_label(p),
            "note": str(p.get("note") or "")[:400], "tag": p.get("tag") or "", "role": p.get("role") or "",
            "printed": is_printed(p),
            "mn": [round(float(v), 4) for v in mn], "sp": [round(float(v), 5) for v in sp],
            "p": b64(q), "i": b64(idx), "it": it, "nv": int(len(V)), "nt": int(len(F))})
        ntris += len(F); hows[how] = hows.get(how, 0) + 1
    # props and thrust centre
    props = []
    if man.get("props"):
        for pr in man["props"]:
            props.append({"c": [float(v) for v in pr["centre"]], "r": float(pr.get("r_mm", 60)),
                          "a": [float(v) for v in pr.get("axis", [0, 0, 1])]})
    else:
        discs = [r for r in rows if r["st"]["disc"]]
        if discs:
            for r in discs:
                props.append({"c": r["st"]["ctr"], "r": max(r["st"]["ext"][0], r["st"]["ext"][1]) / 2, "a": [0, 0, 1]})
        else:
            motors = {re.sub(r"\D", "", r["p"]["name"].split("(")[0]): r for r in rows
                      if re.match(r"\s*motor\s*\d", r["p"].get("name", "").lower())}
            for r in rows:
                if classify(r["p"]) != "props" or "ctr" not in r["st"]: continue
                k = re.sub(r"\D", "", r["p"]["name"].split("(")[0])
                c = list(r["st"]["ctr"])
                if k in motors:
                    mst = motors[k]["st"]; c[0] = (mst["min"][0] + mst["max"][0]) / 2; c[1] = (mst["min"][1] + mst["max"][1]) / 2
                    V, F = build_mesh(r["kind"], r["detail"], r["p"].get("pose"))
                    rad = float(np.max(np.linalg.norm(V[:, :2] - np.array(c[:2]), axis=1)))
                else:
                    rad = r["st"]["r"]
                props.append({"c": c, "r": rad, "a": [0, 0, 1]})
    if props:
        tc = np.mean([pr["c"] for pr in props], 0).tolist()
    else:
        tc = man.get("cg_ref") or [0, 0, 0]
    mass = num(man.get("mass_total_g"))
    if mass is None: mass = sum(num(p.get("mass_g")) or 0 for p in parts)
    label = man.get("title") or man.get("name") or version
    data = {"id": f"{drone['key']}_{version}", "drone": drone["key"], "version": version, "label": label,
            "tc": [round(float(v), 3) for v in tc], "props": props, "parts": out_parts, "undrawn": undrawn,
            "mass_g": round(mass, 1), "ntris": int(ntris)}
    fn = os.path.join(DATA, f"{drone['key']}_{version}.json")
    with open(fn, "w") as f: json.dump(data, f, separators=(",", ":"))
    log(f"  {drone['key']}_{version}: {len(out_parts)} parts drawn, {len(undrawn)} not drawn, {ntris} tris "
        f"({', '.join(f'{k} {v}' for k, v in hows.items())}), {time.time() - t0:.1f} s")
    if closed: log(f"    through holes closed at this budget (part, holes): {'; '.join(closed)}")
    if worse: log(f"    TOPOLOGY: more pieces or tunnels than the source (pieces/genus): {'; '.join(worse)}")
    return man, data, fn


# ---------------------------------------------------------------- text inputs
_PM = [  # (metric, unit, better, tag, group): every value below is a deliberately fake 100 / 90 / 110
    ("All-up mass", "g", "lower", "E", "Mass and balance"), ("CG offset", "mm", "lower", "C", "Mass and balance"),
    ("Thrust to weight", ":1", "higher", "E", "Propulsion"), ("Hover time", "min", "higher", "E", "Propulsion"),
    ("Worst static utilisation", "%", "lower", "E", "Frame"), ("Survivable impact speed", "m/s", "higher", "E", "Frame"),
    ("Peak g at 3 m/s", "g", "lower", "E", "Frame"), ("Motor pod first mode", "Hz", "higher", "E", "Stiffness"),
    ("Camera / lidar mount first mode", "Hz", "higher", "E", "Stiffness"),
    ("Sphere probe through the cage", "mm", "lower", "C", "Protection"), ("Downwash loss", "%", "lower", "E", "Protection"),
    ("Printed parts", "", "lower", "C", "Build"), ("Print time", "h", "lower", "E", "Build")]
_LOSSES = {"CG offset", "Print time"}                     # two rows lose, so the loss styling shows


def _pm(scale):
    out = []
    for m, u, better, tag, grp in _PM:
        win = (90 if better == "lower" else 110) if m not in _LOSSES else (110 if better == "lower" else 90)
        out.append({"metric": m, "unit": u, "current": 100 * scale, "duet": win * scale, "better": better, "tag": tag,
                    "group": grp, "note": "PLACEHOLDER: fake value"})
    return out


PLACE_METRICS = {"placeholder": True, "scout": _pm(1), "overseer": _pm(2)}

PLACE_CONTENT = {
    "placeholder": True,
    "headline": "Placeholder: the Duet designs are lighter and survive faster crashes than the current ones.",
    "subtitle": "Placeholder subtitle. Duet rebuilds Scout and Overseer; every number on this page is a placeholder until metrics.json and content.json are written.",
    "drones": {
        k: {"name": n, "summary": f"Placeholder summary for the Duet {n}.",
            "changes": [{"rank": i + 1, "title": f"Placeholder change {i + 1}", "why": "Why it matters (placeholder).",
                         "gain": "What it buys (placeholder).", "sources": ["s1"]} for i in range(3)],
            "unverified": ["Placeholder: a claim that could not be checked."],
            "parts_note": "Placeholder parts note."}
        for k, n in (("scout", "Scout"), ("overseer", "Overseer"))},
    "innovations": [{"title": "Placeholder innovation", "what": "What it is.", "why_new": "Why it is new.", "status": "placeholder"}],
    "upgrades": [{"part": "Placeholder part", "replaces": "What it replaces", "why": "Why.", "gain": "Gain.", "price_note": "about $0 (placeholder)"}],
    "method": ["Placeholder method step."],
    "sources": [{"id": "s1", "title": "Placeholder source", "url": "https://example.com"}],
    "updated": "2026-12-02T00:00:00Z",
}


def load_or_placeholder(path, placeholder):
    if not os.path.exists(path):
        with open(path, "w") as f: json.dump(placeholder, f, indent=1)
        log(f"  wrote placeholder {os.path.relpath(path, REPO)}")
    try:
        return json.load(open(path)), None
    except Exception as e:  # noqa: BLE001
        log(f"  WARNING {path} does not parse ({e}); using the placeholder")
        return dict(placeholder), f"{os.path.basename(path)} did not parse: {e}"


# ---------------------------------------------------------------- html rendering
E = lambda s: html.escape("" if s is None else str(s), quote=True)


def clean(s):
    """No em dashes in the page text."""
    return "" if s is None else str(s).replace("—", ", ").replace("–", "-")


def T(s):
    return E(clean(s))


NO_UNIT = {"", "count", "x", "-", "ratio"}


def row_dec(*vals):
    """One number of decimals for a row, so current, Duet and the change line up: about 3 significant figures."""
    xs = [abs(v) for v in vals if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)]
    if not xs: return None
    if all(float(x).is_integer() for x in xs): return 0
    m = max(xs)
    if m >= 100: return 0
    if m >= 10: return 1
    if m >= 1: return 2
    if m == 0: return 2
    return int(min(4, 1 - math.floor(math.log10(m))))


def fmt(v, unit="", dec=None):
    if v is None: return "n/a"
    if isinstance(v, bool): return "yes" if v else "no"
    if not isinstance(v, (int, float)): return T(v)
    if dec is None: dec = row_dec(v)
    s = f"{v:,.{dec}f}".replace("-", "\u2212")
    u = clean(unit or "").strip()
    if u.lower() in NO_UNIT: return s
    if u.startswith(":"): return s + u
    if u == "%": return s + "\u2009%"
    return f"{s}\u2009{E(u)}"


def verdict(row):
    c, d = num(row.get("current")), num(row.get("duet"))
    if c is None or d is None: return "na", None, None
    diff = d - c
    pct = (diff / abs(c) * 100) if c else None
    if abs(diff) <= 1e-9 * max(1, abs(c)): return "same", diff, pct
    better = row.get("better", "lower")
    win = diff < 0 if better == "lower" else diff > 0
    return ("win" if win else "loss"), diff, pct


def safe_url(u):
    u = str(u or "")
    return u if re.match(r"^https?://[^\s\"'<>]+$", u) else None


def key_figures(metrics, drones_present):
    out = []
    for d in DRONES:
        rows = metrics.get(d["key"]) or []
        cells = []
        for key, label in KEY_FIGURES:
            r = next((x for x in rows if key in str(x.get("metric", "")).lower()), None)
            if not r: continue
            v, diff, pct = verdict(r)
            ch = ""
            if pct is not None and v != "same":
                ch = f"{'+' if pct > 0 else '−'}{abs(pct):.0f} %"
            elif v == "same": ch = "same"
            if v == "loss": ch += " worse"
            cls = {"win": "win", "loss": "loss"}.get(v, "")
            cu, du = num(r.get("current")), num(r.get("duet"))
            dec = row_dec(cu, du)
            dv = fmt(du, r.get("unit"), dec) if du is not None else "not yet"
            cv = fmt(cu, r.get("unit"), dec) if cu is not None else "n/a"
            cells.append(f'<div class="kf {cls}{"" if du is not None else " na"}"><div class="kf-l">{T(label)}</div>'
                         f'<div class="kf-v">{dv}</div>'
                         f'<div class="kf-c"><span class="kf-was">from {cv}</span>'
                         f'{f" <b>{ch}</b>" if ch else ""}</div></div>')
        cells.append(checks_cell(rows))
        if any(cells):
            out.append(f'<div class="kf-row"><div class="kf-d">{T(d["name"])}</div>{"".join(cells)}</div>')
    return "".join(out)


def compare_table(drone, rows, behind=None):
    behind = behind or {}
    if not rows: return f'<p class="muted">No metrics for the {T(drone["name"])} yet.</p>'
    order = {}
    for r in rows: order.setdefault(r.get("group") or "", len(order))
    rows = sorted(rows, key=lambda r: order[r.get("group") or ""])            # stable: keeps the order inside a group
    wins = sum(1 for r in rows if verdict(r)[0] == "win"); losses = sum(1 for r in rows if verdict(r)[0] == "loss")
    scored = sum(1 for r in rows if verdict(r)[0] in ("win", "loss", "same"))
    maxpct = max([abs(verdict(r)[2]) for r in rows if verdict(r)[2] is not None] + [1])
    maxpct = min(maxpct, 100)
    body, last_group = [], None
    for r in rows:
        g = r.get("group")
        if g and g != last_group:
            body.append(f'<tr class="grp"><th colspan="6" scope="rowgroup">{T(g)}</th></tr>'); last_group = g
        v, diff, pct = verdict(r)
        unit = r.get("unit") or ""
        cur = num(r.get("current")); du = num(r.get("duet")); dec = row_dec(cur, du)
        if diff is None: ch = "n/a"; bar = ""
        else:
            sgn = "+" if diff > 0 else "−" if diff < 0 else ""
            ch = f"{sgn}{fmt(abs(diff), '' if unit.startswith(':') else unit, dec)}" if diff else "0"
            if pct is not None and diff: ch += f' <span class="pct">{sgn}{abs(pct):.0f} %</span>'
            w = 0 if pct is None else min(abs(pct), maxpct) / maxpct * 100
            bar = f'<span class="cbar {v}"><i style="width:{w:.0f}%"></i></span>'
        mark = {"win": '<span class="mk win">Duet better</span>', "loss": '<span class="mk loss">Duet worse</span>',
                "same": '<span class="mk same">Same</span>', "na": '<span class="mk na">Not measured</span>'}[v]
        note = f'<div class="mnote">{T(r.get("note"))}</div>' if r.get("note") else ""
        if v == "loss" and behind.get(r.get("metric")):
            note += f'<div class="mnote mwhy"><b>Why the Duet is behind:</b> {T(behind[r.get("metric")])}</div>'
        better = "lower is better" if r.get("better", "lower") == "lower" else "higher is better"
        body.append(
            f'<tr class="r-{v}"><td data-l="Metric"><div class="mname">{T(r.get("metric"))}</div><div class="mbetter">{better}</div>{note}</td>'
            f'<td data-l="Current" class="n cur">{fmt(cur if cur is not None else r.get("current"), unit, dec)}</td>'
            f'<td data-l="Duet" class="n du">{fmt(du if du is not None else r.get("duet"), unit, dec)}</td>'
            f'<td data-l="Change" class="n ch"><span>{ch}</span>{bar}</td>'
            f'<td data-l="Result">{mark}</td><td data-l="Tag" class="tag">{T(r.get("tag"))}</td></tr>')
    if scored: head = f'<h3>{T(drone["name"])}: Duet better on {wins} of {scored} measured, worse on {losses}</h3>'
    else: head = f'<h3>{T(drone["name"])}: the Duet version is not measured yet</h3>'

    return (head + '<div class="scroll"><table class="cmp stack"><thead><tr><th scope="col">Metric</th>'
            '<th scope="col" class="n">Current</th><th scope="col" class="n">Duet</th><th scope="col" class="n">Change</th>'
            '<th scope="col">Result</th><th scope="col">Tag</th></tr></thead><tbody>' + "".join(body) + "</tbody></table></div>")


def size_svg(it):
    """plan (top) and side views of one drone: today's envelope solid, each smaller step dashed, props as circles (E numbers)"""
    now = it["now"]; steps = it.get("steps") or []
    W = 300.0; pad = 14.0
    span = max(now["l"], now["w"]); k = (W - 2 * pad) / span
    cx = cy = W / 2
    col = {"now": "var(--ink)", "hand": "var(--sky)", "upgrade": "var(--pink)"}
    out = [f'<svg viewBox="0 0 {W + 150:.0f} {W:.0f}" role="img" aria-label="{E(it["name"])}: top view and side view, today and smaller" '
           f'style="width:100%;max-width:470px;height:auto;display:block">']
    def rect(l, w, x0, c, dash, lab=None):
        x = cx + x0 * k - l * k / 2; y = cy - w * k / 2
        d = ' stroke-dasharray="6 5"' if dash else ""
        out.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{l * k:.1f}" height="{w * k:.1f}" rx="{14 * k:.1f}" fill="none" stroke="{c}" stroke-width="1.6"{d}/>')
    def props(pr, c, dash):
        if not pr:
            return
        d = ' stroke-dasharray="3 4"' if dash else ""
        for sx in (-1, 1):
            for sy in (-1, 1):
                out.append(f'<circle cx="{cx + (pr.get("x0", 0) + sx * pr["c"]) * k:.1f}" cy="{cy + sy * pr["c"] * k:.1f}" r="{pr["r"] * k:.1f}" '
                           f'fill="none" stroke="{c}" stroke-width="1" opacity=".75"{d}/>')
    props(it.get("props"), "var(--mut)", False)
    rect(now["l"], now["w"], now.get("x0", 0), col["now"], False)
    for st in steps:
        c = col.get(st.get("kind"), "var(--sky)")
        if st.get("props"):
            props(st["props"], c, True)
        if (st["l"], st["w"]) != (now["l"], now["w"]):
            rect(st["l"], st["w"], st.get("x0", now.get("x0", 0)), c, True)
    out.append(f'<text x="{pad}" y="{W - 4}" fill="var(--mut)" font-size="12">top view</text>')
    # side view: heights as bars on a common scale
    hx = W + 24; hk = (W - 2 * pad - 40) / max([now["h"]] + [s["h"] for s in steps])
    bars = [("today", now["h"], col["now"], False)] + [(st.get("short") or st["label"], st["h"], col.get(st.get("kind"), "var(--sky)"), True) for st in steps]
    bw = 30; base = W - pad - 16
    for i, (lab, h, c, dash) in enumerate(bars):
        x = hx + i * (bw + 10); d = ' stroke-dasharray="6 5"' if dash else ""
        out.append(f'<rect x="{x}" y="{base - h * hk:.1f}" width="{bw}" height="{h * hk:.1f}" fill="none" stroke="{c}" stroke-width="1.6"{d}/>')
        out.append(f'<text x="{x + bw / 2}" y="{base - h * hk - 5:.1f}" fill="{c}" font-size="12" text-anchor="middle">{h:.0f}</text>')
        out.append(f'<text x="{x + bw / 2}" y="{base + 14:.1f}" fill="var(--mut)" font-size="11" text-anchor="middle">{E(lab)}</text>')
    out.append(f'<text x="{hx}" y="14" fill="var(--mut)" font-size="12">height, mm</text>')
    out.append("</svg>")
    return "".join(out)


def size_block(sz):
    if not sz:
        return '<p class="muted">Not checked yet.</p>'
    cards = []
    for it in sz.get("items") or []:
        now = it["now"]
        rows = [f'<tr><td data-l="Version">Today</td><td data-l="Size">{now["l"]:.0f} x {now["w"]:.0f} x {now["h"]:.0f}</td>'
                f'<td data-l="How">{T(it.get("now_note") or "")}</td><td data-l="Cost">-</td></tr>']
        for st in it.get("steps") or []:
            sw = {"hand": "var(--sky)", "upgrade": "var(--pink)"}.get(st.get("kind"), "var(--sky)")
            rows.append(f'<tr><td data-l="Version"><b style="color:{sw}">{T(st["label"])}</b></td>'
                        f'<td data-l="Size">{st["l"]:.0f} x {st["w"]:.0f} x {st["h"]:.0f}</td>'
                        f'<td data-l="How">{T(st.get("what"))}</td><td data-l="Cost">{T(st.get("cost"))}</td></tr>')
        cards.append(f'<div class="col"><h3>{T(it["name"])}: {T(it["answer"])}</h3>{size_svg(it)}'
                     f'<p class="muted" style="font-size:13px;margin:6px 0 12px">Solid: today. Dashed blue: parts on hand. Dashed pink: with an upgrade. Circles: the props. Sizes in mm, length x width x height (E).</p>'
                     f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Version</th><th scope="col">Size</th>'
                     f'<th scope="col">How</th><th scope="col">What it costs in the tests</th></tr></thead><tbody>{"".join(rows)}</tbody></table></div>'
                     f'<p><b>What sets the floor</b> {T(it.get("floor"))}</p></div>')
    rec = f'<p class="lede" style="margin-top:22px"><b>Recommendation</b> {T(sz.get("recommendation"))}</p>' if sz.get("recommendation") else ""
    return f'<p class="lede">{T(sz.get("lede"))}</p><div class="cols">{"".join(cards)}</div>{rec}'


def changes_block(drone, dc, srcmap):
    ch = sorted(dc.get("changes") or [], key=lambda c: (num(c.get("rank")) or 99))
    items = []
    for c in ch:
        links = []
        for sid in c.get("sources") or []:
            s = srcmap.get(sid)
            if not s: links.append(f'<span class="src">{T(sid)}</span>'); continue
            u = safe_url(s.get("url"))
            lab = f'[{T(s["n"])}] {T(s.get("title") or sid)}'
            links.append(f'<a class="src" href="{E(u)}" rel="noopener">{lab}</a>' if u else f'<span class="src">{lab}</span>')
        rank = num(c.get("rank"))
        why = f"<p>{T(c.get('why'))}</p>" if c.get("why") else ""
        gain = f"<p class='gain'><b>Gain</b> {T(c.get('gain'))}</p>" if c.get("gain") else ""
        srcs = f"<p class='srcs'>{' '.join(links)}</p>" if links else ""
        items.append(f'<li><div class="rk">{int(rank) if rank is not None else ""}</div><div class="rb">'
                     f'<h4>{T(c.get("title"))}</h4>{why}{gain}{srcs}</div></li>')
    summ = f'<p class="lede">{T(dc.get("summary"))}</p>' if dc.get("summary") else ""
    return (f'<div class="col"><h3>{T(dc.get("name") or drone["name"])}</h3>{summ}'
            f'<ol class="ranked">{"".join(items) or "<li class=muted>No changes listed yet.</li>"}</ol></div>')


def parts_block(drone, man, cur_man, dc):
    if man is None:
        return (f'<div class="col"><h3>{T(drone["name"])}</h3><p class="muted">The Duet {T(drone["name"])} manifest '
                f'is not written yet; its parts list appears on the next build.</p></div>')
    parts = man.get("parts", [])
    printed = [p for p in parts if is_printed(p)]
    bought = [p for p in parts if not is_printed(p) and (p.get("role") == "bought" or (p.get("material") or "").lower() == "bought")]
    other = [p for p in parts if p not in printed and p not in bought]
    m = lambda ps: sum(num(p.get("mass_g")) or 0 for p in ps)
    def table(ps, cols):
        rows = []
        for p in sorted(ps, key=lambda p: (classify(p), str(p.get("name")))):
            mat = p.get("material") or ""
            tg = "" if not p.get("tag") else f' <span class="tg">{T(p.get("tag"))}</span>'
            cells = [f'<td data-l="Part">{T(p.get("name"))}</td>',
                     f'<td data-l="Mass" class="n"><span>{fmt(num(p.get("mass_g")), "g")}{tg}</span></td>']
            if "mat" in cols: cells.append(f'<td data-l="Material">{T(mat_label(p))}</td>')
            rows.append("<tr>" + "".join(cells) + "</tr>")
        head = '<th scope="col">Part</th><th scope="col" class="n">Mass</th>' + ('<th scope="col">Material</th>' if "mat" in cols else "")
        return f'<div class="scroll"><table class="pl stack"><thead><tr>{head}</tr></thead><tbody>{"".join(rows)}</tbody></table></div>'
    carbon = man.get("carbon") or []
    cuts = {}
    for c in carbon:
        k = (c.get("role") or "", c.get("section") or "", round((num(c.get("cut_mm")) or 0) * 2) / 2)
        e = cuts.setdefault(k, [0, 0.0]); e[0] += 1; e[1] += num(c.get("mass_g")) or 0
    cut_rows = "".join(
        f'<tr><td data-l="Count" class="n">{n} ×</td><td data-l="Cut length" class="n">{fmt(L, "mm")}</td>'
        f'<td data-l="Rod">{T(sec)}</td><td data-l="Role">{T(role)}</td><td data-l="Mass" class="n">{fmt(mg, "g")}</td></tr>'
        for (role, sec, L), (n, mg) in sorted(cuts.items(), key=lambda kv: (kv[0][0], kv[0][1], -kv[0][2])))
    total_len = sum(num(c.get("cut_mm")) or 0 for c in carbon); total_cm = sum(num(c.get("mass_g")) or 0 for c in carbon)
    allup = num(man.get("mass_total_g")) or m(parts)
    cur_line = ""
    if cur_man:
        cp = cur_man.get("parts", []); cpr = [p for p in cp if is_printed(p)]
        cur_line = (f'<p class="muted small">Current design for scale: {len(cpr)} printed parts, {fmt(m(cpr), "g")} printed, '
                    f'{fmt(m(cp), "g")} all-up (sum of its manifest).</p>')
    figs = (f'<div class="tot"><div><b>{fmt(allup, "g")}</b><span>all-up</span></div>'
            f'<div><b>{len(printed)}</b><span>printed parts, {fmt(m(printed), "g")}</span></div>'
            f'<div><b>{len(bought)}</b><span>bought parts, {fmt(m(bought), "g")}</span></div>'
            f'<div><b>{len(carbon)}</b><span>carbon cuts, {fmt(total_len / 1000, "m")}, {fmt(total_cm, "g")}</span></div></div>')
    note = f'<p>{T(dc.get("parts_note"))}</p>' if dc.get("parts_note") else ""
    oth = (f'<h4>Other mass ({len(other)}, {fmt(m(other), "g")})</h4>' + table(other, ("mat",))) if other else ""
    cut_tbl = (f'<h4>Carbon cut list ({len(carbon)} cuts, {fmt(total_len, "mm")} total)</h4><div class="scroll"><table class="pl stack">'
               '<thead><tr><th scope="col" class="n">Count</th><th scope="col" class="n">Cut length</th><th scope="col">Rod</th>'
               f'<th scope="col">Role</th><th scope="col" class="n">Mass</th></tr></thead><tbody>{cut_rows}</tbody></table></div>') if carbon else ""
    return (f'<div class="col"><h3>{T(drone["name"])}</h3>{figs}{note}{cur_line}'
            f'<details open><summary>Printed parts ({len(printed)}, {fmt(m(printed), "g")})</summary>{table(printed, ("mat",))}</details>'
            f'<details open><summary>Bought parts ({len(bought)}, {fmt(m(bought), "g")})</summary>{table(bought, ())}</details>'
            f'{oth}{cut_tbl}</div>')


def weight_svg(it):
    """three bar groups (weight, hover, thrust blocked by the frame): Spark's current, the previous Duet, the new Duet (E)"""
    rows = it["rows"]
    col = {"current": "var(--cur)", "prev": "var(--sky)", "new": "var(--pink)"}
    metrics = [("Weight, g", "mass", "lower"), ("Cage, g", "cage", "lower"), ("Hover, min", "hover", "higher"), ("Thrust blocked, %", "wash", "lower")]
    W = 460.0; gh = 74.0; pad = 8.0; lab = 150.0
    out = [f'<svg viewBox="0 0 {W:.0f} {gh * len(metrics) + 10:.0f}" role="img" aria-label="{E(it["name"])}: weight, hover time and '
           f'thrust blocked, current against Duet" style="width:100%;max-width:520px;height:auto;display:block">']
    for gi, (title, key, _) in enumerate(metrics):
        y0 = gi * gh + 4
        vals = [r.get(key) for r in rows]
        top = max(v for v in vals if v is not None) or 1.0
        out.append(f'<text x="{pad}" y="{y0 + 12}" fill="var(--mut)" font-size="12">{E(title)}</text>')
        for i, r in enumerate(rows):
            v = r.get(key)
            if v is None:
                continue
            y = y0 + 18 + i * 17; w = (W - lab - 60) * v / top; c = col.get(r.get("kind"), "var(--sky)")
            out.append(f'<text x="{pad}" y="{y + 11}" fill="var(--ink)" font-size="11">{E(r["short"])}</text>')
            out.append(f'<rect x="{lab}" y="{y}" width="{w:.1f}" height="12" rx="2" fill="{c}" opacity="{0.95 if r.get("kind") == "new" else 0.7}"/>')
            fmtv = f"{v:.0f}" if key in ("mass", "cage") else f"{v:.1f}"
            out.append(f'<text x="{lab + w + 6:.1f}" y="{y + 11}" fill="{c}" font-size="12">{fmtv}</text>')
    out.append("</svg>")
    return "".join(out)


def wsplit(r):
    if r.get("wash_below") is None:
        return ""
    return f'<br><span class="muted" style="font-size:12px">{r["wash_below"]:.1f} below the props, {r["wash_above"]:.1f} above</span>'


def plan_svg(pl, view):
    """one cage seen from above (view "top", nose up) or from the side (view "side", nose right): members (pink where they
    cross under a prop's disc, faint where over it), domes as circles, prop discs as dashed outlines"""
    L = pl["lines"]; D = pl["domes"]; P = pl["discs"]
    if view == "top":
        pt = lambda x, y, z: (-y, -x)
    else:
        pt = lambda x, y, z: (x, -z)
    xs = []; ys = []
    for l in L:
        for a in (pt(*l[0:3]), pt(*l[3:6])):
            xs.append(a[0]); ys.append(a[1])
    for d in D:
        a = pt(*d[0:3]); xs += [a[0] - d[3], a[0] + d[3]]; ys += [a[1] - d[3], a[1] + d[3]]
    for d in P:
        a = pt(*d[0:3])
        if view == "top":
            xs += [a[0] - d[3], a[0] + d[3]]; ys += [a[1] - d[3], a[1] + d[3]]
        else:
            xs += [a[0] - d[3], a[0] + d[3]]; ys.append(a[1])
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    pad = 0.04 * max(x1 - x0, y1 - y0)
    vb = f"{x0 - pad:.0f} {y0 - pad:.0f} {x1 - x0 + 2 * pad:.0f} {y1 - y0 + 2 * pad:.0f}"
    sw = 0.006 * max(x1 - x0, y1 - y0)
    o = [f'<svg viewBox="{vb}" role="img" aria-label="{E(pl["label"])}, {"from above" if view == "top" else "from the side"}" '
         f'style="width:100%;height:auto;display:block;max-height:{220 if view == "top" else 120}px">']
    for d in P:
        a = pt(*d[0:3])
        if view == "top":
            o.append(f'<circle cx="{a[0]:.1f}" cy="{a[1]:.1f}" r="{d[3]:.1f}" fill="var(--sky)" fill-opacity=".08" stroke="var(--sky)" stroke-width="{sw:.2f}" stroke-dasharray="{3 * sw:.1f} {2 * sw:.1f}"/>')
        else:
            o.append(f'<line x1="{a[0] - d[3]:.1f}" y1="{a[1]:.1f}" x2="{a[0] + d[3]:.1f}" y2="{a[1]:.1f}" stroke="var(--sky)" stroke-width="{2 * sw:.2f}" stroke-dasharray="{3 * sw:.1f} {2 * sw:.1f}"/>')
    for l in sorted(L, key=lambda l: l[6] == "below"):
        a = pt(*l[0:3]); b = pt(*l[3:6])
        col = "var(--pink)" if l[6] == "below" else "var(--ink)"
        op = "1" if l[6] == "below" else ".55"
        o.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="{col}" stroke-opacity="{op}" stroke-width="{(1.6 if l[6] == "below" else 1) * sw:.2f}" stroke-linecap="round"/>')
    for d in D:
        a = pt(*d[0:3])
        o.append(f'<circle cx="{a[0]:.1f}" cy="{a[1]:.1f}" r="{d[3]:.1f}" fill="var(--cur)" fill-opacity=".35" stroke="var(--cur)" stroke-width="{0.7 * sw:.2f}"/>')
    o.append("</svg>")
    return "".join(o)


def plans_block(it):
    pls = it.get("plans") or []
    if not pls:
        return ""
    cols = []
    for pl in pls:
        sp = f' ({pl["wash_below"]:.1f} below the props)' if pl.get("wash_below") is not None else ""
        cols.append(f'<div><p style="margin:0 0 4px;font-size:13px"><b>{T(pl["label"])}</b><br>cage {pl["cage"]:.0f} g, thrust blocked '
                    f'{pl["wash"]:.1f} %{sp}<br>{pl["members"]} members, {pl["below"]} under a prop besides its arms, {len(pl["domes"])} domes'
                    f'{"<br><i>" + T(pl["why"]) + "</i>" if pl.get("why") else ""}</p>'
                    f'{plan_svg(pl, "top")}<div style="margin-top:6px">{plan_svg(pl, "side")}</div></div>')
    return (f'<h4 style="margin:16px 0 6px">The cage from above and from the side</h4>'
            f'<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px">{"".join(cols)}</div>'
            f'<p class="muted" style="font-size:13px;margin-top:6px">Nose up in the top views, nose right in the side views. Pink: members '
            f'that cross under a prop\'s blades besides its own arms (they cost the most thrust). Dashed blue: prop discs. Brown circles: '
            f'TPU crush domes. Cage = nodes, tubes and domes.</p>')


def removed_block(it):
    rs = it.get("removed") or []
    if not rs:
        return ""
    tot = sum(float(r.get("grams") or 0) for r in rs)
    rows = "".join(f'<tr><td data-l="Removed"><b>{T(r["what"])}</b></td><td data-l="Grams">{float(r.get("grams") or 0):.1f} g</td>'
                   f'<td data-l="Why">{T(r.get("why"))}</td></tr>' for r in rs)
    return (f'<h4 style="margin:16px 0 6px">Removed, {tot:.0f} g in all</h4><div class="scroll"><table class="up stack"><thead><tr>'
            f'<th scope="col">Removed</th><th scope="col">Grams</th><th scope="col">Why it can go</th></tr></thead><tbody>{rows}</tbody></table></div>')


def research_block(rs, srcmap):
    """what the cage research found: a few rules, each with its sources, and proven cages' weight share against ours"""
    if not rs:
        return ""
    li = []
    for r in rs.get("rules") or []:
        links = []
        for sid in r.get("sources") or []:
            s = srcmap.get(sid)
            if not s:
                continue
            u = safe_url(s.get("url"))
            lab = f'[{T(s["n"])}]'
            links.append(f'<a class="src" href="{E(u)}" rel="noopener" title="{E(s.get("title") or sid)}">{lab}</a>' if u else f'<span class="src">{lab}</span>')
        li.append(f'<li>{T(r["text"])} {" ".join(links)}</li>')
    rows = "".join(f'<tr><td data-l="Drone"><b>{T(x["drone"])}</b></td><td data-l="Cage">{T(x["cage"])}</td><td data-l="Take-off">{T(x["takeoff"])}</td>'
                   f'<td data-l="Share">{T(x["share"])}</td><td data-l="How">{T(x["how"])}</td></tr>' for x in rs.get("table") or [])
    tab = (f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Drone</th><th scope="col">Cage</th><th scope="col">Take-off</th>'
           f'<th scope="col">Cage share</th><th scope="col">How it protects</th></tr></thead><tbody>{rows}</tbody></table></div>') if rows else ""
    return (f'<div class="col" style="margin-bottom:18px"><h3>{T(rs.get("title"))}</h3><ul style="margin:0 0 12px;padding-left:20px">{"".join(li)}</ul>'
            f'{tab}<p class="muted" style="font-size:13px;margin-top:6px">{T(rs.get("note"))}</p></div>')


def materials_block(mt, srcmap):
    """the print materials: one row per material (what it is for, density, stiffness, strength, heat limit), each drone's
    printed grams by material, and the dome finding"""
    if not mt:
        return '<p class="muted">Not run yet.</p>'
    def src(ids):
        out = []
        for sid in ids or []:
            s = srcmap.get(sid)
            if s:
                u = safe_url(s.get("url"))
                out.append(f'<a class="src" href="{E(u)}" rel="noopener" title="{E(s.get("title") or sid)}">[{T(s["n"])}]</a>' if u else f'<span class="src">[{T(s["n"])}]</span>')
        return " ".join(out)
    rows = "".join(f'<tr><td data-l="Material"><b>{T(r["label"])}</b></td><td data-l="For">{T(r["use"])}</td><td data-l="Density">{T(r["rho"])}</td>'
                   f'<td data-l="Stiffness">{T(r["E"])}</td><td data-l="Strength, in plane / across layers">{T(r["strength"])}</td>'
                   f'<td data-l="Heat limit">{T(r["hdt"])}</td><td data-l="Source">{src(r.get("sources"))}</td></tr>' for r in mt.get("rows") or [])
    tab = (f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Material</th><th scope="col">For</th><th scope="col">Density</th>'
           f'<th scope="col">Stiffness</th><th scope="col">Strength, in plane / across layers</th><th scope="col">Heat limit</th><th scope="col">Source</th>'
           f'</tr></thead><tbody>{rows}</tbody></table></div>')
    cards = []
    for it in mt.get("drones") or []:
        mats = it["by_material"]
        tot = sum(m["grams"] for m in mats) or 1.0
        bars = "".join(f'<div style="display:flex;align-items:center;gap:8px;margin:3px 0;font-size:13px"><span style="width:110px">{T(m["label"])}</span>'
                       f'<span style="flex:1;background:var(--line);height:10px;border-radius:5px;overflow:hidden"><span style="display:block;height:100%;'
                       f'width:{100 * m["grams"] / tot:.1f}%;background:var(--{m.get("color", "new")})"></span></span>'
                       f'<span style="width:64px;text-align:right">{m["grams"]:.0f} g</span></div>' for m in mats)
        cards.append(f'<div class="col"><h3>{T(it["name"])}: {T(it["answer"])}</h3>{bars}<p>{T(it.get("note"))}</p></div>')
    dome = f'<p><b>Domes</b> {T(mt.get("dome"))}</p>' if mt.get("dome") else ""
    notes = "".join(f"<li>{T(n)}</li>" for n in mt.get("notes") or [])
    return (f'<p class="lede">{T(mt.get("lede"))}</p>{tab}<div class="cols" style="margin-top:16px">{"".join(cards)}</div>{dome}'
            f'<ul style="padding-left:20px">{notes}</ul>')


def weight_block(wt, srcmap=None):
    if not wt:
        return '<p class="muted">Not run yet.</p>'
    cards = []
    for it in wt.get("items") or []:
        head = "".join(f'<th scope="col">{E(h)}</th>' for h in ("Version", "Weight", "Cage", "Hover", "Thrust blocked", "Survives impacts up to, worst / mean"))
        rows = []
        for r in it["rows"]:
            cr = "-" if r.get("crash_min") is None else f'{r["crash_min"]:.2f} / {r["crash_mean"]:.2f} m/s'
            cg = "-" if r.get("cage") is None else f'{r["cage"]:.0f} g'
            rows.append(f'<tr><td data-l="Version"><b>{T(r["label"])}</b></td><td data-l="Weight">{r["mass"]:.0f} g</td><td data-l="Cage">{cg}</td>'
                        f'<td data-l="Hover">{r["hover"]:.1f} min</td><td data-l="Thrust blocked">{r["wash"]:.1f} %{wsplit(r)}</td>'
                        f'<td data-l="Crash">{cr}</td></tr>')
        lad = ""
        if it.get("ladder"):
            lr = []
            for st in it["ladder"]:
                cr = "-" if st.get("crash_min") is None else f'{st["crash_min"]:.2f} / {st["crash_mean"]:.2f}'
                dg = "" if st.get("dg") is None else f' ({st["dg"]:+.0f})'
                cgl = "-" if st.get("cage_mass") is None else f'{st["cage_mass"]:.0f} g'
                lr.append(f'<tr><td data-l="Step">{T(st["step"])}</td><td data-l="Weight">{st["mass"]:.0f} g{dg}</td><td data-l="Cage">{cgl}</td>'
                          f'<td data-l="Hover">{"-" if st.get("hover") is None else format(st["hover"], ".1f") + " min"}</td>'
                          f'<td data-l="Blocked">{"-" if st.get("wash") is None else format(st["wash"], ".1f") + " %"}</td>'
                          f'<td data-l="Crash">{cr}</td><td data-l="Kept">{T(st.get("kept") or "")}</td></tr>')
            lad = (f'<h4 style="margin:16px 0 6px">Every cut and what it costs in crash speed</h4><div class="scroll"><table class="up stack">'
                   f'<thead><tr><th scope="col">Cut</th><th scope="col">Weight</th><th scope="col">Cage</th><th scope="col">Hover</th><th scope="col">Blocked</th>'
                   f'<th scope="col">Crash, worst / mean (m/s)</th><th scope="col">Kept</th></tr></thead><tbody>{"".join(lr)}</tbody></table></div>')
        cards.append(f'<div class="col"><h3>{T(it["name"])}: {T(it.get("answer"))}</h3>{weight_svg(it)}'
                     f'<p class="muted" style="font-size:13px;margin:6px 0 12px">Grey: your current design. Blue: the Duet version before this pass. Pink: the Duet version now. All E, the same tests on every design.</p>'
                     f'<div class="scroll"><table class="up stack"><thead><tr>{head}</tr></thead><tbody>{"".join(rows)}</tbody></table></div>'
                     f'{plans_block(it)}{removed_block(it)}{lad}<p>{T(it.get("note"))}</p></div>')
    rec = f'<p class="lede" style="margin-top:22px"><b>Recommendation</b> {T(wt.get("recommendation"))}</p>' if wt.get("recommendation") else ""
    return f'<p class="lede">{T(wt.get("lede"))}</p>{research_block(wt.get("research"), srcmap or {})}<div class="cols">{"".join(cards)}</div>{rec}'


def cams_svg(lay):
    """top view of one camera layout: each camera's horizontal field as a wedge, forward up, the L2's forward field faint"""
    import math
    S = 190.0; c = S / 2; R = 78.0
    out = [f'<svg viewBox="0 0 {S:.0f} {S + 18:.0f}" role="img" aria-label="{E(lay["name"])}: camera fields seen from above, forward up" '
           f'style="width:100%;max-width:230px;height:auto;display:block;margin:0 auto">']
    out.append(f'<circle cx="{c}" cy="{c}" r="{R}" fill="none" stroke="var(--line2)" stroke-width="1"/>')
    def pt(az, r):                                   # az: deg from forward (up), positive to the left
        a = math.radians(az); return c - r * math.sin(a), c - r * math.cos(a)
    if lay.get("l2"):
        h = lay["l2"]
        x1, y1 = pt(h, R * 0.55); x2, y2 = pt(-h, R * 0.55)
        out.append(f'<path d="M{c},{c} L{x1:.1f},{y1:.1f} A{R * 0.55},{R * 0.55} 0 0 1 {x2:.1f},{y2:.1f} Z" fill="var(--sky)" opacity=".18"/>')
    for yaw, hf, blocked in lay["cams"]:
        x1, y1 = pt(yaw + hf / 2, R); x2, y2 = pt(yaw - hf / 2, R)
        col = "var(--cur)" if blocked else "var(--pink)"
        out.append(f'<path d="M{c},{c} L{x1:.1f},{y1:.1f} A{R},{R} 0 0 1 {x2:.1f},{y2:.1f} Z" fill="{col}" opacity="{0.25 if blocked else 0.55}" stroke="{col}" stroke-width="1"/>')
    out.append(f'<rect x="{c - 9}" y="{c - 12}" width="18" height="24" rx="4" fill="var(--bg3)" stroke="var(--ink)" stroke-width="1"/>')
    out.append(f'<path d="M{c},{c - 20} l-5,8 h10 z" fill="var(--ink)"/>')
    out.append(f'<text x="{c}" y="{S + 12}" fill="var(--mut)" font-size="11" text-anchor="middle">{E(lay.get("short") or lay["name"])}</text>')
    out.append("</svg>")
    return "".join(out)


def sensors_block(sn):
    if not sn:
        return '<p class="muted">Not checked yet.</p>'
    fr = "".join(f'<tr><td data-l="Sensor"><b>{T(f["sensor"])}</b></td><td data-l="Before">{T(f["before"])}</td><td data-l="Now">{T(f["now"])}</td></tr>'
                 for f in sn.get("findings") or [])
    lays = sn.get("layouts") or []
    pics = "".join(f'<div>{cams_svg(l)}</div>' for l in lays)
    lr = "".join(f'<tr><td data-l="Layout"><b>{T(l["name"])}</b></td><td data-l="Horizon">{l["horizon"]:.0f} %</td>'
                 f'<td data-l="Band">{l["band"]:.0f} %</td><td data-l="Gap">{l["gap"]:.0f} deg</td><td data-l="Cameras">{T(l["cost"])}</td></tr>'
                 for l in lays)
    return (f'<p class="lede">{T(sn.get("lede"))}</p>'
            f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Sensor</th><th scope="col">Duet before</th>'
            f'<th scope="col">Duet now</th></tr></thead><tbody>{fr}</tbody></table></div>'
            f'<h3 style="margin-top:22px">Two cameras, three cameras, or three spaced 120 degrees</h3>'
            f'<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px;margin:10px 0">{pics}</div>'
            f'<p class="muted" style="font-size:13px">Seen from above, forward up. Pink: what each camera sees across its 89 degree width. '
            f'Grey: a field the drone itself blocks. Faint blue: the L2 lidar\'s forward field.</p>'
            f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Layout</th><th scope="col">Horizon seen</th>'
            f'<th scope="col">Within 30 deg of level</th><th scope="col">Largest blind gap at the horizon</th><th scope="col">Cameras, grams, watts, ports</th></tr></thead>'
            f'<tbody>{lr}</tbody></table></div>'
            f'<p class="lede" style="margin-top:18px"><b>Recommendation</b> {T(sn.get("recommendation"))}</p>')


def coupon_svg(rings, label):
    if not rings:
        return ""
    xs = [x for r in rings for x, _ in r["ext"]]; ys = [-y for r in rings for _, y in r["ext"]]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys); pad = 2.0
    path = "".join("M" + " L".join(f"{x:.1f} {-y:.1f}" for x, y in ring) + "Z"
                   for r in rings for ring in [r["ext"]] + r["holes"])
    return (f'<svg viewBox="{x0 - pad:.1f} {y0 - pad:.1f} {x1 - x0 + 2 * pad:.1f} {y1 - y0 + 2 * pad:.1f}" role="img" aria-label="{E(label)}" '
            f'style="width:100%;height:auto;max-height:120px;display:block"><path d="{path}" fill="var(--sky)" fill-opacity=".22" '
            f'fill-rule="evenodd" stroke="var(--ink)" stroke-width="{max(x1 - x0, y1 - y0) / 220:.2f}"/></svg>')


def coupons_block(cp, measure_on_show=True):
    if not cp or not cp.get("items"):
        return '<p class="muted">The coupons are still being made.</p>'
    miss = cp.get("missing") or []
    mt = ""
    if miss and measure_on_show:                       # the list sits on show in "What is left to do"; not repeated here
        mt = f'<p>The {len(miss)} sizes to measure are in <a href="#measure">Measure these first</a>.</p>'
    elif miss:
        rows = "".join(f'<tr><td data-l="Part"><b>{T(m["part"])}</b></td><td data-l="Size">{T(m["dimension"])}</td>'
                       f'<td data-l="Used">{T("n/a" if m["value"] is None else str(m["value"]) + " mm")}</td>'
                       f'<td data-l="Why not confirmed">{T(m["why"])}{(". " + T(m["looked"][:1].upper() + m["looked"][1:])) if m.get("looked") else ""}</td>'
                       f'<td data-l="Coupon">{T(m["coupon"])}</td></tr>' for m in miss)
        fd = "".join(f'<li>{T(f["part"])}, {T(f["dimension"])}: {f["value"]} mm from the {T(f["tag"])}, the design used '
                     f'{f["used"]} mm' + (", close enough, so it is off the list" if f["used"] is not None and abs(f["value"] - f["used"]) <= 0.3
                                          else ", <b>the coupon changes</b>") + '</li>' for f in (cp.get("found") or []))
        mt = (f'<h3>Not confirmed: measure these first ({len(miss)})</h3>'
              + (f'<p>{T(cp["looked"])}</p>' if cp.get("looked") else "") + (f'<ul>{fd}</ul>' if fd else "")
              + f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Part</th>'
              f'<th scope="col">Size</th><th scope="col">Used</th><th scope="col">Why not confirmed</th><th scope="col">Coupon</th></tr>'
              f'</thead><tbody>{rows}</tbody></table></div>')
    f1 = lambda v: "n/a" if v is None else (f"{v:.1f}" if isinstance(v, (int, float)) else str(v))
    sz = lambda v: " x ".join(f"{x:.0f}" for x in v) + " mm" if isinstance(v, (list, tuple)) else f1(v)
    cards = "".join(
        f'<div style="border:1px solid var(--line, rgba(127,127,127,.3));border-radius:8px;padding:8px">'
        f'<p style="font-size:13px;margin:0 0 4px"><b>{T(c["name"])}</b></p>'
        f'<div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;align-items:end">{coupon_svg(c["top"], c["name"] + " from above")}'
        f'{coupon_svg(c["side"], c["name"] + " from the side")}</div>'
        f'<p style="font-size:13px;margin:6px 0 2px">{T(c["checks"])}</p>'
        f'<p class="muted" style="font-size:12px;margin:0">{T(c["material"])}, {sz(c["size"])}, {f1(c["grams"])} g, solid check '
        f'{T(str(c["solid"]))}{"" if c.get("confirmed") else ", <b>sizes not all confirmed</b>"}. File {T(c["file"])}</p></div>'
        for c in cp["items"])
    return (f'<p class="lede">{T(cp.get("lede"))}</p>{mt}'
            f'<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px;margin-top:12px">{cards}</div>'
            f'<p class="muted" style="font-size:13px">Each coupon from above (left) and the side (right), as it sits on the bed. '
            f'The STLs are in the project folder, noxen/duet/scout_coupons.</p>')


def shape_svg(it, view, box):
    """one Scout shape's cage hull from the front (y across, z up) or the side (x across, nose right), all at one scale"""
    Q = it.get(view) or []
    if not Q:
        return '<p class="muted">No outline.</p>'
    x0, x1, y0, y1 = box
    pad = 8.0; sw = 2.2
    pt = (lambda a, b: (-a, -b)) if view == "front" else (lambda a, b: (a, -b))
    poly = " ".join("%.1f,%.1f" % pt(a, b) for a, b in Q)
    col = "var(--sky)" if it.get("picked") else "var(--mut)"
    return (f'<svg viewBox="{x0 - pad:.0f} {y0 - pad:.0f} {x1 - x0 + 2 * pad:.0f} {y1 - y0 + 2 * pad:.0f}" role="img" '
            f'aria-label="{E(it["name"])}, {"from the front" if view == "front" else "from the side"}" '
            f'style="width:100%;height:auto;display:block">'
            f'<line x1="{x0:.0f}" y1="0" x2="{x1:.0f}" y2="0" stroke="var(--pink)" stroke-opacity=".5" stroke-width="{sw:.1f}" stroke-dasharray="6 4"/>'
            f'<polygon points="{poly}" fill="{col}" fill-opacity=".10" stroke="{col}" stroke-width="{sw:.1f}"/></svg>')


def shape_block(sh):
    if not sh or not sh.get("items"):
        return '<p class="muted">The shape comparison is still being built.</p>'
    its = sh["items"]
    xs, ys = [], []
    for it in its:
        for v, f in (("front", lambda a, b: (-a, -b)), ("side", lambda a, b: (a, -b))):
            for a, b in it.get(v) or []:
                q = f(a, b); xs.append(q[0]); ys.append(q[1])
    box = (min(xs), max(xs), min(ys), max(ys)) if xs else (0, 1, 0, 1)
    f1 = lambda v, d=1: "n/a" if v is None else f"{v:.{d}f}"
    cards = "".join(
        f'<div class="{"pick" if it["picked"] else ""}" style="border:1px solid var(--line, rgba(127,127,127,.3));border-radius:8px;padding:8px">'
        f'<p style="font-size:13px;margin:0 0 4px"><b>{T(it["name"])}</b>{" (picked)" if it["picked"] else ""}</p>'
        f'<div style="display:grid;grid-template-columns:1fr 1fr;gap:6px">{shape_svg(it, "front", box)}{shape_svg(it, "side", box)}</div>'
        f'<p class="muted" style="font-size:12px;margin:4px 0 0">{f1(it["mass"])} g, {f1(it["hover"], 2)} min</p></div>'
        for it in its)
    rows = "".join(
        f'<tr><td data-l="Shape"><b>{T(it["name"])}</b></td><td data-l="Mass g">{f1(it["mass"])}</td>'
        f'<td data-l="Hover min">{f1(it["hover"], 2)}</td>'
        f'<td data-l="Thrust blocked % (below / above)">{f1(it["wash_below"], 2)} / {f1(it["wash_above"], 2)}</td>'
        f'<td data-l="Crash m/s (worst / mean / corner / top)">{" / ".join(f1(c, 2) for c in it["crash"])}</td>'
        f'<td data-l="Camera inside the cage">{"n/a" if it["cam"] is None else f1(it["cam"], 0) + " mm"}</td>'
        f'<td data-l="Kept">{T(it["kept"])}</td></tr>' for it in its)
    return (f'<p class="lede">{T(sh.get("lede"))}</p>'
            f'<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;margin:12px 0">{cards}</div>'
            f'<p class="muted" style="font-size:13px">Each cage\'s outer skin, domes included, from the front (left) and the side '
            f'(right, nose right), all at one scale. Dashed pink: the prop plane. Blue: the shape picked.</p>'
            f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Shape</th><th scope="col">Mass g</th>'
            f'<th scope="col">Hover min</th><th scope="col">Thrust blocked % (below / above)</th>'
            f'<th scope="col">Crash m/s (worst / mean / corner / top)</th><th scope="col">Camera inside the cage</th>'
            f'<th scope="col">Kept</th></tr></thead><tbody>{rows}</tbody></table></div>')


def inside_svg(it, view):
    """one drone from above (nose up) or the side (nose right): the cage's outer skin (hull, domes included) shaded, cage members
    faint, each sensor as a dot (green: 3 mm or more inside the skin, pink: can be hit first) with its axis; where it moved, its
    old spot hollow and dashed"""
    if view == "top":
        pt = lambda x, y, z: (-y, -x); H = it["hull_top"]; HB = it["hull_top_before"]; hp = lambda a, b: (-b, -a)
    else:
        pt = lambda x, y, z: (x, -z); H = it["hull_side"]; HB = it["hull_side_before"]; hp = lambda a, b: (a, -b)
    hs = [hp(*q) for q in H]; hb = [hp(*q) for q in HB]
    xs = [q[0] for q in hs + hb]; ys = [q[1] for q in hs + hb]
    for sn in it["sensors"]:
        for c in (sn.get("before"), sn.get("now")):
            if c:
                a = pt(*c); xs.append(a[0]); ys.append(a[1])
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    span = max(x1 - x0, y1 - y0); pad = 0.06 * span; sw = 0.006 * span
    o = [f'<svg viewBox="{x0 - pad:.0f} {y0 - pad:.0f} {x1 - x0 + 2 * pad:.0f} {y1 - y0 + 2 * pad:.0f}" role="img" '
         f'aria-label="{E(it["name"])} sensors against the cage, {"from above" if view == "top" else "from the side"}" '
         f'style="width:100%;height:auto;display:block;max-height:{260 if view == "top" else 150}px">']
    poly = lambda Q: " ".join(f"{a:.1f},{b:.1f}" for a, b in Q)
    if hb != hs:
        o.append(f'<polygon points="{poly(hb)}" fill="none" stroke="var(--mut)" stroke-width="{sw:.2f}" stroke-dasharray="{3 * sw:.1f} {2 * sw:.1f}"/>')
    o.append(f'<polygon points="{poly(hs)}" fill="var(--sky)" fill-opacity=".07" stroke="var(--sky)" stroke-width="{1.2 * sw:.2f}"/>')
    for l in it["lines"]:
        a = pt(*l[0:3]); b = pt(*l[3:6])
        o.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="var(--ink)" stroke-opacity=".28" stroke-width="{0.8 * sw:.2f}"/>')
    r = 0.018 * span
    for sn in it["sensors"]:
        c, cb = sn.get("now"), sn.get("before")
        if not c:
            continue
        a = pt(*c)
        if cb and max(abs(c[k] - cb[k]) for k in range(3)) > 1.0:
            b = pt(*cb)
            o.append(f'<line x1="{b[0]:.1f}" y1="{b[1]:.1f}" x2="{a[0]:.1f}" y2="{a[1]:.1f}" stroke="var(--mut)" stroke-width="{0.8 * sw:.2f}" stroke-dasharray="{2 * sw:.1f} {1.5 * sw:.1f}"/>')
            o.append(f'<circle cx="{b[0]:.1f}" cy="{b[1]:.1f}" r="{r:.1f}" fill="none" stroke="var(--pink)" stroke-width="{0.8 * sw:.2f}" stroke-dasharray="{1.5 * sw:.1f} {1 * sw:.1f}"/>')
        ok = (sn.get("depth") is not None and sn["depth"] >= 3.0)
        col = "var(--good, #5fd38d)" if ok else "var(--pink)"
        if sn.get("axis"):
            d = pt(*[c[k] + 0.12 * span * sn["axis"][k] for k in range(3)])
            o.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{d[0]:.1f}" y2="{d[1]:.1f}" stroke="{col}" stroke-width="{1.2 * sw:.2f}" stroke-linecap="round"/>')
        o.append(f'<circle cx="{a[0]:.1f}" cy="{a[1]:.1f}" r="{r:.1f}" fill="{col}"/>')
    o.append("</svg>")
    return "".join(o)


def inside_block(ins):
    if not ins:
        return ""
    cols = []
    for it in ins.get("items") or []:
        rows = "".join(f'<tr><td data-l="Sensor"><b>{T(r["sensor"])}</b></td><td data-l="Yours">{T(r.get("yours") or "not measured")}</td>'
                       f'<td data-l="Duet before">{T(r["before"])}</td>'
                       f'<td data-l="Now">{T(r["now"])}, {T(r["first"])}</td>'
                       f'<td data-l="Largest ball that reaches it">{T(r.get("ball_now") or "not measured")}</td></tr>'
                       for r in it["rows"])
        cost = f'<p style="font-size:14px"><b>Cost</b> {T(it["cost"])}</p>' if it.get("cost") else (
            '<p style="font-size:14px"><b>Cost</b> none: nothing moved.</p>' if not it.get("changed") else "")
        cols.append(f'<div><h3>{T(it["name"])}</h3>{inside_svg(it, "top")}<div style="margin-top:6px">{inside_svg(it, "side")}</div>'
                    f'<div class="scroll"><table class="up stack" style="margin-top:10px"><thead><tr><th scope="col">Sensor</th>'
                    f'<th scope="col">Yours</th><th scope="col">Duet before</th><th scope="col">Duet now</th><th scope="col">Largest ball that reaches it</th></tr></thead>'
                    f'<tbody>{rows}</tbody></table></div>{cost}</div>')
    return (f'<h3 style="margin-top:26px">Inside the cage</h3><p class="lede">{T(ins.get("lede"))}</p>'
            f'<div class="cols">{"".join(cols)}</div>'
            f'<p class="muted" style="font-size:13px">Nose up from above, nose right from the side. Blue: the cage\'s outer skin, domes '
            f'included (dashed grey: before). Green dot: 3 mm or more inside it, so the cage takes any hit first. Pink: can be hit '
            f'first; hollow pink: where a sensor was before. The short line is where it looks.</p>')


def merged_svg(it, view):
    """one drone from above (nose up) or the side (nose right): every cage member faint, each merged rod thick pink"""
    pt = (lambda x, y, z: (-y, -x)) if view == "top" else (lambda x, y, z: (x, -z))
    segs = [(pt(*l[0:3]), pt(*l[3:6])) for l in it["lines"]]
    hot = [(pt(*r["ends"][0]), pt(*r["ends"][1])) for r in it["rods"] if r.get("ends")]
    xs = [p[0] for s in segs + hot for p in s]; ys = [p[1] for s in segs + hot for p in s]
    if not xs:
        return ""
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    span = max(x1 - x0, y1 - y0); pad = 0.06 * span; sw = 0.006 * span
    o = [f'<svg viewBox="{x0 - pad:.0f} {y0 - pad:.0f} {x1 - x0 + 2 * pad:.0f} {y1 - y0 + 2 * pad:.0f}" role="img" '
         f'aria-label="{E(it["name"])} merged rods, {"from above" if view == "top" else "from the side"}" '
         f'style="width:100%;height:auto;display:block;max-height:{260 if view == "top" else 150}px">']
    for a, b in segs:
        o.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="var(--ink)" stroke-opacity=".3" stroke-width="{0.8 * sw:.2f}"/>')
    for a, b in hot:
        o.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="var(--pink)" stroke-width="{4 * sw:.2f}" stroke-linecap="round" stroke-opacity=".85"/>')
    o.append("</svg>")
    return "".join(o)


def merged_block(mg):
    if not mg or not mg.get("items"):
        return '<p class="muted">The merge is still being built.</p>'
    f1 = lambda v, d=1: "n/a" if v is None else (f"{v:.{d}f}" if isinstance(v, (int, float)) else str(v))
    sz = lambda v: " x ".join(f"{x:.0f}" for x in v) + " mm" if isinstance(v, (list, tuple)) else f1(v)
    cols = []
    for it in mg["items"]:
        rr = "".join(f'<tr><td data-l="Rod"><b>{T(r["rod"])}</b></td><td data-l="Exposed carbon">{f1(r["exposed"])} mm</td>'
                     f'<td data-l="Node to node">{f1(r["centre"])} mm</td><td data-l="Now part of">{T(r["into"])}</td>'
                     f'<td data-l="Carbon saved">{f1(r["grams"], 2)} g</td></tr>' for r in it["rods"])
        br = "".join(f'<tr><td data-l="Body"><b>{T(b["name"])}</b></td><td data-l="Printed size">{sz(b["size"])}</td>'
                     f'<td data-l="Mass">{f1(b["grams"])} g</td><td data-l="Solid check">{T(str(b["solid"]))}</td>'
                     f'<td data-l="At an impact point">{"yes" if b["impact"] else "no"}</td></tr>' for b in it["bodies"])
        tot = (f'<p style="font-size:14px"><b>Whole drone</b> {f1(it["before"])} g to {f1(it["after"])} g'
               f'{"" if it["before"] is None or it["after"] is None else f" ({it["after"] - it["before"]:+.1f} g)"}.</p>')
        cst = f'<p style="font-size:14px"><b>Cost</b> {T(it["cost"])}</p>' if it.get("cost") else ""
        nt = f'<p style="font-size:14px">{T(it["note"])}</p>' if it.get("note") else ""
        cols.append(f'<div><h3>{T(it["name"])}</h3>{merged_svg(it, "top")}<div style="margin-top:6px">{merged_svg(it, "side")}</div>'
                    f'<div class="scroll"><table class="up stack" style="margin-top:10px"><thead><tr><th scope="col">Rod</th>'
                    f'<th scope="col">Exposed carbon</th><th scope="col">Node to node</th><th scope="col">Now part of</th>'
                    f'<th scope="col">Carbon saved</th></tr></thead><tbody>{rr or "<tr><td>None merged.</td></tr>"}</tbody></table></div>'
                    f'<div class="scroll"><table class="up stack" style="margin-top:10px"><thead><tr><th scope="col">Body</th>'
                    f'<th scope="col">Printed size</th><th scope="col">Mass</th><th scope="col">Solid check</th>'
                    f'<th scope="col">At an impact point</th></tr></thead><tbody>{br}</tbody></table></div>{tot}{cst}{nt}</div>')
    return (f'<p class="lede">{T(mg.get("lede"))}</p><div class="cols">{"".join(cols)}</div>'
            f'<p class="muted" style="font-size:13px">Nose up from above, nose right from the side. Thick pink: each short rod now '
            f'printed as part of one body. Faint lines: the rest of the frame.</p>')


def domes_block(dm):
    if not dm or not dm.get("items"):
        return '<p class="muted">The bumper study is still running.</p>'
    f1 = lambda v, d=1: "n/a" if v is None else (f"{v:.{d}f}" if isinstance(v, (int, float)) else str(v))
    sz = lambda v: " x ".join(f"{x:.0f}" for x in v) if isinstance(v, (list, tuple)) else f1(v)
    out = []
    for it in dm["items"]:
        rs = it["rows"]
        xs, ys = [], []
        for r in rs:
            for v, f in (("front", lambda a, b: (-a, -b)), ("side", lambda a, b: (a, -b))):
                for a, b in r.get(v) or []:
                    q = f(a, b); xs.append(q[0]); ys.append(q[1])
        box = (min(xs), max(xs), min(ys), max(ys)) if xs else (0, 1, 0, 1)
        cards = "".join(
            f'<div style="border:1px solid var(--line, rgba(127,127,127,.3));border-radius:8px;padding:8px">'
            f'<p style="font-size:13px;margin:0 0 4px"><b>{T(r["name"])}</b>{" (picked)" if r["picked"] else ""}</p>'
            f'<div style="display:grid;grid-template-columns:1fr 1fr;gap:6px">{shape_svg(r, "front", box)}{shape_svg(r, "side", box)}</div>'
            f'<p class="muted" style="font-size:12px;margin:4px 0 0">{f1(r["mass"])} g, {sz(r["size"])} mm</p></div>'
            for r in rs if r.get("front") or r.get("side"))
        rows = "".join(
            f'<tr><td data-l="Try"><b>{T(r["name"])}</b></td><td data-l="Mass g">{f1(r["mass"])}</td>'
            f'<td data-l="Hover min">{f1(r["hover"], 2)}</td><td data-l="Size mm">{sz(r["size"])}</td>'
            f'<td data-l="Dome proud mm">{f1(r["proud"])}</td><td data-l="Rods shorter mm">{f1(r["rods"])}</td>'
            f'<td data-l="Crash m/s (worst / mean / corner / top)">{" / ".join(f1(c, 2) for c in r["crash"])}</td>'
            f'<td data-l="Feet footprint mm, tip-over deg">{sz(r["footprint"])}, {f1(r["tip"], 0)}</td>'
            f'<td data-l="Prop margin mm">{f1(r["prop"])}</td>'
            f'<td data-l="Sensors clear">{"yes" if r["sensors"] else ("no" if r["sensors"] is not None else "n/a")}</td>'
            f'<td data-l="Kept">{T(r["kept"])}</td></tr>' for r in rs)
        why = f'<p style="font-size:14px"><b>Pick</b> {T(it["reason"])}</p>' if it.get("reason") else ""
        out.append(f'<h3>{T(it["name"])}</h3>{why}'
                   + (f'<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;margin:12px 0">{cards}</div>' if cards else "")
                   + f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Try</th><th scope="col">Mass g</th>'
                   f'<th scope="col">Hover min</th><th scope="col">Size mm</th><th scope="col">Dome proud mm</th>'
                   f'<th scope="col">Rods shorter mm</th><th scope="col">Crash m/s (worst / mean / corner / top)</th>'
                   f'<th scope="col">Feet footprint mm, tip-over deg</th><th scope="col">Prop margin mm</th>'
                   f'<th scope="col">Sensors clear</th><th scope="col">Kept</th></tr></thead><tbody>{rows}</tbody></table></div>')
    return (f'<p class="lede">{T(dm.get("lede"))}</p>{"".join(out)}'
            f'<p class="muted" style="font-size:13px">Each try\'s cage outer skin, domes included, from the front (left) and the side '
            f'(right, nose right), at one scale per drone. Dashed pink: the prop plane. Blue: the pick.</p>')


def layers_block(ly):
    if not ly or not ly.get("items"):
        return '<p class="muted">The print-layer check is still running.</p>'
    f2 = lambda v: "n/a" if v is None else f"{v:.2f}"
    out = []
    for it in ly["items"]:
        rows = "".join(
            f'<tr><td data-l="Part"><b>{T(r["part"])}</b></td><td data-l="Material">{T(r["material"])}</td>'
            f'<td data-l="On the bed">{T(r["face"])}</td><td data-l="Along the layers only">{f2(r["inplane"])}</td>'
            f'<td data-l="With the layers">{"<b>" if not r["ok"] else ""}{f2(r["layer"])}{"</b>" if not r["ok"] else ""}</td>'
            f'<td data-l="Holds">{"yes" if r["ok"] else "no"}</td>'
            f'<td data-l="Fix">{T(r["fix"]) if r["fix"] else ""}</td></tr>' for r in it["rows"])
        cb, cl = it["crash"]
        ct = ""
        if cb and cl:
            ct = (f'<p style="font-size:14px"><b>Crash speed with the layer rule</b> worst {cb[0]:.2f} to {cl[0]:.2f} m/s, mean '
                  f'{cb[1]:.2f} to {cl[1]:.2f}, corner {cb[2]:.2f} to {cl[2]:.2f}, top {cb[3]:.2f} to {cl[3]:.2f}. Worst socket '
                  f'load ratio in the static cases {f2(it["t3"][0])} to {f2(it["t3"][1])}.</p>')
        fl = (f'<p style="font-size:14px"><b>Fails across the layers</b> {T(", ".join(it["fails"]))}.</p>' if it["fails"]
              else '<p style="font-size:14px"><b>Every printed part holds</b> across the layers.</p>')
        tp = "".join(
            f'<tr><td data-l="Part"><b>{T(t["part"])}</b></td><td data-l="On the bed">{T(t["face"])}</td>'
            f'<td data-l="Main loads (drone axes: x nose, y left, z up)">'
            + "; ".join(f'({", ".join(f"{x:+.2f}" for x in l["dir"])}) {l["value"]:.0f} {T(l["unit"])}' for l in t["loads"] if l.get("value") is not None)
            + f'</td><td data-l="Same in print axes (z = build direction)">'
            + "; ".join(f'({", ".join(f"{x:+.2f}" for x in l["dir_print"])})' for l in t["loads"])
            + '</td></tr>' for t in it["topo"])
        out.append(f'<h3>{T(it["name"])}</h3>{fl}{ct}'
                   f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Part</th><th scope="col">Material</th>'
                   f'<th scope="col">On the bed</th><th scope="col">Along the layers only</th><th scope="col">With the layers</th>'
                   f'<th scope="col">Holds</th><th scope="col">Fix</th></tr></thead><tbody>{rows}</tbody></table></div>'
                   + (f'<p style="font-size:14px;margin-top:14px"><b>For your topology runs</b>: each part\'s print orientation and '
                      f'its three biggest loads.</p><div class="scroll"><table class="up stack"><thead><tr><th scope="col">Part</th>'
                      f'<th scope="col">On the bed</th><th scope="col">Main loads (drone axes: x nose, y left, z up)</th>'
                      f'<th scope="col">Same in print axes (z = build direction)</th></tr></thead><tbody>{tp}</tbody></table></div>'
                      if tp else ""))
    return f'<p class="lede">{T(ly.get("lede"))}</p>{"".join(out)}'


def pack_svg(it, view):
    """one drone from below (nose up) or the side (nose right): cage faint, pack box, tray or rails, strap, feet, the XT60"""
    if view == "bottom":
        pt = lambda x, y, z: (y, -x)                                   # seen from below: left and right swap
    else:
        pt = lambda x, y, z: (x, -z)
    segs = [(pt(*l[0:3]), pt(*l[3:6])) for l in it["lines"]]
    lo, hi = it.get("lo"), it.get("hi")
    rect = None
    if lo and hi:
        c = [pt(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
        rect = (min(p[0] for p in c), min(p[1] for p in c), max(p[0] for p in c), max(p[1] for p in c))
    xs = [p[0] for s in segs for p in s]; ys = [p[1] for s in segs for p in s]
    if not xs:
        return ""
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    span = max(x1 - x0, y1 - y0); pad = 0.06 * span; sw = 0.006 * span
    o = [f'<svg viewBox="{x0 - pad:.0f} {y0 - pad:.0f} {x1 - x0 + 2 * pad:.0f} {y1 - y0 + 2 * pad:.0f}" role="img" '
         f'aria-label="{E(it["name"])} pack mount, {"from below" if view == "bottom" else "from the side"}" '
         f'style="width:100%;height:auto;display:block;max-height:{260 if view == "bottom" else 150}px">']
    for a, b in segs:
        o.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="var(--ink)" stroke-opacity=".22" stroke-width="{0.8 * sw:.2f}"/>')
    if view == "bottom":
        for poly in it.get("trays") or []:
            q = " ".join("%.1f,%.1f" % pt(a, b, 0) for a, b in poly)
            o.append(f'<polygon points="{q}" fill="var(--mut)" fill-opacity=".25" stroke="var(--mut)" stroke-width="{0.8 * sw:.2f}"/>')
    if rect:
        o.append(f'<rect x="{rect[0]:.1f}" y="{rect[1]:.1f}" width="{rect[2] - rect[0]:.1f}" height="{rect[3] - rect[1]:.1f}" '
                 f'fill="var(--sky)" fill-opacity=".25" stroke="var(--sky)" stroke-width="{1.2 * sw:.2f}"/>')
        if view == "side":                                             # the slide-in direction
            cx = (rect[0] + rect[2]) / 2
            o.append(f'<line x1="{cx:.1f}" y1="{rect[3] + 0.16 * span:.1f}" x2="{cx:.1f}" y2="{rect[3] + 0.03 * span:.1f}" '
                     f'stroke="var(--sky)" stroke-width="{1.6 * sw:.2f}" marker-end="url(#pk)"/>')
    for s in it.get("straps") or []:
        q = " ".join("%.1f,%.1f" % pt(*p) for p in s)
        o.append(f'<polyline points="{q}" fill="none" stroke="var(--pink)" stroke-width="{2.4 * sw:.2f}" stroke-linejoin="round"/>')
    for f in it.get("feet") or []:
        if f:
            a = pt(*f)
            o.append(f'<circle cx="{a[0]:.1f}" cy="{a[1]:.1f}" r="{0.02 * span:.1f}" fill="var(--good, #5fd38d)"/>')
    if it.get("xt60"):
        a = pt(*it["xt60"]); w = 0.03 * span
        o.append(f'<rect x="{a[0] - w / 2:.1f}" y="{a[1] - w / 2:.1f}" width="{w:.1f}" height="{w:.1f}" fill="var(--amber, #e0a040)"/>')
    o.append(f'<defs><marker id="pk" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="4" markerHeight="4" orient="auto-start-reverse">'
             f'<path d="M0,0 L10,5 L0,10 z" fill="var(--sky)"/></marker></defs></svg>')
    return "".join(o)


def pack_block(pk):
    if not pk or not pk.get("items"):
        return '<p class="muted">The strap mount is still being built.</p>'
    f1 = lambda v, d=1: "n/a" if v is None else (f"{v:.{d}f}" if isinstance(v, (int, float)) else str(v))
    cols = []
    for it in pk["items"]:
        facts = []
        if it.get("before") is not None and it.get("after") is not None:
            facts.append(f'<b>Mount mass</b> {f1(it["before"])} g to {f1(it["after"])} g ({it["after"] - it["before"]:+.1f} g)')
        if it.get("gap") is not None:
            facts.append(f'<b>Slide-in clearance</b> {f1(it["gap"])} mm at the tightest point, feet and cage')
        if it.get("cost"):
            facts.append(f'<b>Whole drone</b> {T(it["cost"])}')
        if it.get("swap"):
            facts.append(f'<b>Swap</b> {T(it["swap"])}')
        cols.append(f'<div><h3>{T(it["name"])}</h3>{pack_svg(it, "bottom")}<div style="margin-top:6px">{pack_svg(it, "side")}</div>'
                    + "".join(f'<p style="font-size:14px;margin:6px 0">{x}</p>' for x in facts) + '</div>')
    return (f'<p class="lede">{T(pk.get("lede"))}</p><div class="cols">{"".join(cols)}</div>'
            f'<p class="muted" style="font-size:13px">From below (nose up) and from the side (nose right). Blue: the pack, the arrow '
            f'the way it slides in. Pink: the strap. Grey: the tray or rails. Green dots: the feet. Amber: the XT60.</p>')


def mount_svg():
    """section through one motor mount: motor base, G10 plate, PCTG pod, wide washer, bolt (not to scale)"""
    o = ['<svg viewBox="0 0 330 170" role="img" aria-label="Section through a motor mount: motor, thin G10 plate, printed pod, wide washer under the bolt head" style="width:100%;max-width:420px;height:auto;display:block">']
    o.append('<rect x="70" y="14" width="150" height="40" rx="4" fill="var(--bg3)" stroke="var(--ink)" stroke-width="1.2"/>')
    o.append('<text x="145" y="39" fill="var(--ink)" font-size="12" text-anchor="middle">motor base (metal)</text>')
    o.append('<rect x="62" y="56" width="166" height="7" fill="var(--sky)" opacity=".85"/>')
    o.append('<rect x="40" y="65" width="210" height="44" fill="none" stroke="var(--mut)" stroke-width="1.2"/>')
    for x in range(44, 250, 9):
        o.append(f'<line x1="{x}" y1="107" x2="{x + 8}" y2="67" stroke="var(--mut)" stroke-width=".6" opacity=".6"/>')
    for bx in (100, 190):
        o.append(f'<rect x="{bx - 3}" y="40" width="6" height="80" fill="var(--ink)" opacity=".85"/>')
        o.append(f'<rect x="{bx - 14}" y="111" width="28" height="5" fill="var(--pink)"/>')
        o.append(f'<rect x="{bx - 7}" y="116" width="14" height="9" rx="1.5" fill="var(--ink)"/>')
    o.append('<text x="10" y="148" fill="var(--sky)" font-size="11">G10 plate: spreads the clamp and keeps motor heat off the print</text>')
    o.append('<text x="10" y="163" fill="var(--pink)" font-size="11">Wide washer: about 3.5 x less pressure on the print under each bolt head</text>')
    o.append("</svg>")
    return "".join(o)


def swap_svg(sw):
    """three steps of the strap swap, seen from the side: unplug and peel, the pack drops, push a new one up and strap it"""
    o = ['<svg viewBox="0 0 450 175" role="img" aria-label="Battery swap in three steps: unplug and peel the strap, the pack drops into the hand, push a new one up, strap it and plug in" style="width:100%;max-width:560px;height:auto;display:block">']
    steps = [("1 unplug, peel the strap", 0, "open"), ("2 the pack drops out", 30, "off"), ("3 push up, strap, plug in", 0, "shut")]
    for i, (lab, drop, st) in enumerate(steps):
        x0 = 10 + i * 148
        o.append(f'<rect x="{x0 + 10}" y="12" width="110" height="30" rx="5" fill="var(--bg3)" stroke="var(--ink)" stroke-width="1"/>')
        o.append(f'<text x="{x0 + 65}" y="31" fill="var(--ink)" font-size="11" text-anchor="middle">core</text>')
        for gx in (x0 + 16, x0 + 110):
            o.append(f'<rect x="{gx}" y="42" width="4" height="14" fill="var(--ink)"/>')
        o.append(f'<rect x="{x0 + 116}" y="34" width="8" height="12" fill="var(--sky)"/>')
        y = 46 + drop
        o.append(f'<rect x="{x0 + 21}" y="{y}" width="88" height="36" rx="4" fill="none" stroke="var(--pink)" stroke-width="1.6"/>')
        o.append(f'<text x="{x0 + 65}" y="{y + 22}" fill="var(--pink)" font-size="11" text-anchor="middle">pack</text>')
        if st == "shut":
            o.append(f'<path d="M{x0 + 14},{42} v{y + 40 - 42} h102 v{-(y + 40 - 42)}" fill="none" stroke="var(--sky)" stroke-width="3"/>')
            o.append(f'<path d="M{x0 + 120},{y + 28} q8,-6 4,-30" fill="none" stroke="var(--pink)" stroke-width="1.4"/>')
        elif st == "open":
            o.append(f'<path d="M{x0 + 14},{42} v{y + 40 - 42} h70" fill="none" stroke="var(--sky)" stroke-width="3"/>')
            o.append(f'<path d="M{x0 + 84},{y + 40} q16,6 26,22" fill="none" stroke="var(--sky)" stroke-width="3" stroke-dasharray="4 3"/>')
        else:
            o.append(f'<path d="M{x0 + 14},{42} v{42} q0,26 30,34" fill="none" stroke="var(--sky)" stroke-width="3" stroke-dasharray="4 3"/>')
        if i == 1:
            o.append(f'<path d="M{x0 + 65},{y + 40} v14" stroke="var(--mut)" stroke-width="1.4" marker-end="url(#ar)"/>')
        if i == 2:
            o.append(f'<path d="M{x0 + 65},{y + 62} v-14" stroke="var(--mut)" stroke-width="1.4" marker-end="url(#ar)"/>')
        o.append(f'<text x="{x0 + 65}" y="168" fill="var(--ink)" font-size="11" text-anchor="middle">{E(lab)}</text>')
    o.insert(1, '<defs><marker id="ar" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="var(--mut)"/></marker></defs>')
    o.append('<text x="10" y="152" fill="var(--sky)" font-size="10">blue: the strap and the XT60 on the core; black: the guides the pack slides between</text>')
    o.append("</svg>")
    return "".join(o)


def fixes_block(fx):
    if not fx:
        return '<p class="muted">Not done yet.</p>'
    cards = []
    for it in fx.get("items") or []:
        pic = swap_svg(it) if it.get("pic") == "swap" else mount_svg() if it.get("pic") == "mount" else ""
        rows = "".join(f'<tr><td data-l="Drone"><b>{T(r["drone"])}</b></td><td data-l="Grams">{T(r["grams"])}</td><td data-l="What">{T(r["what"])}</td></tr>'
                       for r in it.get("rows") or [])
        tbl = (f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Drone</th><th scope="col">Grams</th>'
               f'<th scope="col">What</th></tr></thead><tbody>{rows}</tbody></table></div>') if rows else ""
        cards.append(f'<div class="col"><h3>{T(it["title"])}</h3>{pic}<p>{T(it.get("what"))}</p>{tbl}'
                     f'<p class="muted">{T(it.get("note"))}</p></div>')
    return f'<p class="lede">{T(fx.get("lede"))}</p><div class="cols">{"".join(cards)}</div>'


def tube_svg(pair):
    """two cross-sections to scale (today's member and the pick) with g/m and buckling under each"""
    S = 9.0                                            # px per mm
    W = 300.0; H = 150.0
    o = [f'<svg viewBox="0 0 {W:.0f} {H:.0f}" role="img" aria-label="{E(pair["drone"])}: cross-section of today\'s carbon member and the pick, to scale" '
         f'style="width:100%;max-width:340px;height:auto;display:block">']
    for i, t in enumerate((pair["today"], pair["pick"])):
        cx = 75 + i * 150; cy = 52
        col = "var(--cur)" if i == 0 else "var(--pink)"
        ro = t["od"] / 2 * S; ri = (t.get("id") or 0) / 2 * S
        if ri > 0:
            o.append(f'<path d="M{cx - ro:.1f},{cy} a{ro:.1f},{ro:.1f} 0 1,0 {2 * ro:.1f},0 a{ro:.1f},{ro:.1f} 0 1,0 {-2 * ro:.1f},0 '
                     f'M{cx - ri:.1f},{cy} a{ri:.1f},{ri:.1f} 0 1,1 {2 * ri:.1f},0 a{ri:.1f},{ri:.1f} 0 1,1 {-2 * ri:.1f},0 z" fill="{col}" fill-rule="evenodd"/>')
        else:
            o.append(f'<circle cx="{cx}" cy="{cy}" r="{ro:.1f}" fill="{col}"/>')
        o.append(f'<text x="{cx}" y="{cy + 50}" fill="var(--ink)" font-size="12" text-anchor="middle">{E(t["label"])}</text>')
        o.append(f'<text x="{cx}" y="{cy + 66}" fill="{col}" font-size="12" text-anchor="middle">{t["g_per_m"]:.1f} g/m</text>')
        o.append(f'<text x="{cx}" y="{cy + 82}" fill="var(--mut)" font-size="11" text-anchor="middle">buckles at {t["buckle"]:.0f} N ({pair["L"]} mm)</text>')
    o.append('</svg>')
    return "".join(o)


def carbon_block(cb):
    if not cb:
        return '<p class="muted">Not picked yet.</p>'
    cards = []
    for it in cb.get("items") or []:
        rows = "".join(f'<tr><td data-l="Option"><b>{T(r["name"])}</b></td><td data-l="Size">{T(r["size"])}</td><td data-l="g/m">{T(r["gpm"])}</td>'
                       f'<td data-l="Buckling">{T(r["buckle"])}</td><td data-l="Price">{T(r["price"])}</td><td data-l="Note">{T(r["note"])}</td></tr>'
                       for r in it.get("rows") or [])
        cards.append(f'<div class="col"><h3>{T(it["title"])}</h3>{tube_svg(it["pair"])}<p>{T(it.get("what"))}</p>'
                     f'<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Option</th><th scope="col">OD x ID</th>'
                     f'<th scope="col">g/m</th><th scope="col">Buckling</th><th scope="col">Price</th><th scope="col">Note</th></tr></thead>'
                     f'<tbody>{rows}</tbody></table></div><p class="muted">{T(it.get("note"))}</p></div>')
    return f'<p class="lede">{T(cb.get("lede"))}</p><div class="cols">{"".join(cards)}</div>'


ON_SHOW = ("Still open before the full print", "Carbon on your stock")      # overnight cards shown in "What is left to do"
DROPPED = ("Carbon (on your stock)",)                                        # the Scout-only cut list repeats the both-drones card


ELEC = ("Overseer electronics on your mounts", "Overseer fit coupons")      # content_elec.py's cards: their own band near the top
BUMP = ("V2 bumpers", "Bumper shape and infill")                              # content_bumpers.py and content_infill.py: their own band near the top
NODES = ("Nodes grown round the rods: one node up close",)
TOPO = ("Overseer parts through topology",)                                 # content_topo_parts.py: its own band near the top
# the Conquest tab: duet/conquest/view.py holds the gate (every layout mesh reads solid check PASS)
CONQUEST_SHOWN = True
# the old Conquest cards (core, side bumper, core B): superseded by the wheel layout (5 Dec night), kept off the band and the folds
CONQUEST = ("The Conquest core", "Conquest side bumper", "Conquest core B")
# the Conquest band: the wheel layout's pictures (duet/conquest/layout_wheels/layout.py), a short label each; the swing-arm
# bumper's press view is gone with the bumper
CONQUEST_PICS_DIR = os.path.join(REPO, "duet/conquest/layout_wheels/pics")
CONQUEST_PICS = [("plan.png", "From above", "the Conquest from above with the props' wash keep-outs: wheels right behind the front props", 1000, False),
                 ("drive.png", "Takeoff and drive", "the Conquest from the side: level on its stand for takeoff, nose up to drive",
                  1400, True),
                 ("section.png", "Beside the wheel", "a section beside the wheel: wheel, axle, gears and motor clear of the props' wash", 1300, True),
                 ("candidates.png", "Wheel mounts", "four ways to carry the wheel: through-axle, stub axles, fork off the cage, A-frame", 1290, True),
                 ("flight.png", "In flight", "the Conquest in flight: four props, a drive wheel each side on the through-axle", 1100, False)]
JOINTS = ("Stronger joints for landings",)                                    # content_joints.py: its own band near the top                    # content_node_preview.py: its own band near the top


def conquest_block():
    """the Conquest band: the wheel layout's pictures as JPEG, a short label each; empty until layout.py has drawn them"""
    import io
    from PIL import Image
    cards = []
    for fn, lab, alt, w, wide in CONQUEST_PICS:
        fp = os.path.join(CONQUEST_PICS_DIR, fn)
        if not os.path.exists(fp): continue
        buf = io.BytesIO(); Image.open(fp).convert("RGB").save(buf, "JPEG", quality=82, optimize=True)
        u = "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()
        cards.append(f'<div class="col"{" style=\"grid-column:1/-1\"" if wide else ""}><h3>{T(lab)}</h3>'
                     f'<figure style="margin:4px 0"><img src="{u}" alt="{E(alt)}" loading="lazy" style="width:100%;max-width:{w}px;'
                     f'height:auto;display:block;margin:0 auto;background:#fff;border-radius:6px"></figure></div>')
    return f'<div class="cols">{"".join(cards)}</div>' if cards else ""


def overnight_block(ov, only=None):
    """the overnight Scout pass (3 Dec): a lede, then cards, each with text, an optional table, list and picture. only: show just
    the cards whose titles start with one of these (the electronics band), without the lede"""
    if not ov:
        return '<p class="muted">Not done yet.</p>'
    cards = []
    for g in ov.get("groups") or []:
        t = str(g.get("title", ""))
        if (not t.startswith(only)) if only else t.startswith(ON_SHOW + DROPPED + ELEC + BUMP + NODES + JOINTS + TOPO + CONQUEST): continue
        hs = g.get("headers") or []
        rows = "".join("<tr>" + "".join(f'<td data-l="{T(hs[i] if i < len(hs) else "")}">{("<b>" + T(str(c)) + "</b>") if i == 0 else T(str(c))}</td>'
                                        for i, c in enumerate(r)) + "</tr>" for r in g.get("rows") or [])
        tbl = (f'<div class="scroll"><table class="up stack"><thead><tr>' + "".join(f'<th scope="col">{T(h)}</th>' for h in hs)
               + f'</tr></thead><tbody>{rows}</tbody></table></div>') if rows else ""
        lst = "".join(f"<li>{T(x)}</li>" for x in g.get("list") or [])
        pic = g.get("svg") or ""
        cards.append(f'<div class="col"{" style=\"grid-column:1/-1\"" if g.get("wide") else ""}><h3>{T(g["title"])}</h3>{pic}'
                     + (f'<p>{T(g.get("text"))}</p>' if g.get("text") else "") + tbl + (f"<ul>{lst}</ul>" if lst else "")
                     + (f'<p class="muted">{T(g.get("note"))}</p>' if g.get("note") else "") + "</div>")
    if only:
        return f'<div class="cols">{"".join(cards)}</div>' if cards else '<p class="muted">Not done yet.</p>'
    return f'<p class="lede">{T(ov.get("lede"))}</p><div class="cols">{"".join(cards)}</div>'


# ---------------------------------------------------------------- what is left to do (on show under the viewers)
CHECK_ROWS = [  # (metric starts with, label, passes(duet value), how a fail reads)
    ("repo system check gates", "system check", lambda v: v is True, lambda v, L: "The repo system check fails (cage first, probes, shell, balance)."),
    ("repo solid check fails", "solid check", lambda v: v == 0, lambda v, L: f"{v:.0f} printed parts fail the solid check."),
    ("worst load ratio, 35 g crashes", "loads", lambda v: v < 1,
     lambda v, L: f"Worst load in the 35 g crashes and 6 g landings is {v:.1f} times the limit (over 1 breaks)"
                  + (f": rods {', '.join(m['name'] for m in L['most'])} buckle first." if L and L.get("most") else ".")),
    ("crash probe hits on a protected part", "crash probes", lambda v: v == 0,
     lambda v, L: f"{v:.0f} crash probes reach a protected part before the cage does."),
    ("cg off the thrust axis, pack in", "balance", lambda v: v <= 3, lambda v, L: f"The CG is {v:.1f} mm off the thrust axis (3 allowed)."),
]


def checks_of(rows):
    """[(label, passed, duet value, row)] for the five gates the headline counts"""
    out = []
    for key, label, ok, _ in CHECK_ROWS:
        r = next((x for x in rows if str(x.get("metric", "")).lower().startswith(key)), None)
        if r is None or r.get("duet") is None: continue
        v = r["duet"]
        out.append((label, bool(ok(v)), v, r))
    return out


def checks_cell(rows):
    cs = checks_of(rows)
    if not cs: return ""
    bad = [c for c in cs if not c[1]]
    n = len(cs) - len(bad)
    def short(c):
        label, _, v, _ = c
        if label == "loads": return f"load {v:.1f}"
        if label == "crash probes": return f"{v:.0f} probe hits"
        if label == "balance": return f"CG {v:.1f} mm"
        return label
    tail = "all pass" if not bad else "fails: " + ", ".join(short(c) for c in bad)
    return (f'<div class="kf{" win" if not bad else " bad"}"><div class="kf-l">Checks</div><div class="kf-v">{n} of {len(cs)}</div>'
            f'<div class="kf-c">{"<b>" + T(tail) + "</b>" if not bad else T(tail)}</div></div>')


def first_sentence(s):
    m = re.match(r"(.+?[.!?])(\s|$)", str(s or ""))
    return m.group(1) if m else str(s or "")


def open_block(content, metrics, loads):
    """Still open, per drone: the Scout's open list from the overnight pass, any failing gate; what is not tested yet folded"""
    ov = {str(g.get("title", "")): g for g in ((content.get("overnight") or {}).get("groups") or [])}
    still = next((g for t, g in ov.items() if t.startswith("Still open before the full print")), None)
    cols = []
    for d in DRONES:
        dc = (content.get("drones") or {}).get(d["key"]) or {}
        items = []
        for label, ok, v, _ in checks_of(metrics.get(d["key"]) or []):
            if not ok: items.append(next(q[3] for q in CHECK_ROWS if q[1] == label)(v, loads.get(d["key"])))
        if d["key"] == "scout" and still: items += still.get("list") or []
        unv = dc.get("unverified") or []
        lst = "".join(f"<li>{T(x)}</li>" for x in items) or "<li>Nothing blocks it.</li>"
        fold = (f'<details class="fold"><summary>Not tested yet ({len(unv)})</summary><ul>'
                + "".join(f"<li>{T(first_sentence(x))}</li>" for x in unv) + "</ul></details>") if unv else ""
        cols.append(f'<div class="col"><h4>{T(dc.get("name") or d["name"])}</h4><ul class="todo">{lst}</ul>{fold}</div>')
    return f'<div class="cols">{"".join(cols)}</div>'


def cutlist_block(content):
    """the carbon cut list on Spark's stock (both drones), from the overnight card content_rods.py writes"""
    groups = (content.get("overnight") or {}).get("groups") or []
    g = next((x for x in groups if str(x.get("title", "")).startswith("Carbon on your stock")), None)
    if not g: return '<p class="muted">The cut list is not written yet.</p>'
    hs = g.get("headers") or []
    rows = "".join("<tr>" + "".join(f'<td data-l="{T(hs[i] if i < len(hs) else "")}"{"" if i == 0 else " class=n"}>'
                                    f'{("<b>" + T(str(c)) + "</b>") if i == 0 else T(str(c))}</td>' for i, c in enumerate(r)) + "</tr>"
                   for r in g.get("rows") or [])
    tbl = (f'<div class="scroll"><table class="up stack"><thead><tr>' + "".join(
        f'<th scope="col"{"" if i == 0 else " class=n"}>{T(h)}</th>' for i, h in enumerate(hs)) + f'</tr></thead><tbody>{rows}</tbody></table></div>') if rows else ""
    notes = "".join(f"<li>{T(x)}</li>" for x in g.get("list") or [])
    fold = (f'<details class="fold"><summary>Notes on the cut</summary><ul>{notes}</ul>'
            + (f'<p class="muted small">{T(g.get("note"))}</p>' if g.get("note") else "") + "</details>") if notes or g.get("note") else ""
    return (f'<p class="big">{T(g.get("text"))}</p>' if g.get("text") else "") + tbl + (g.get("svg") or "") + fold


def measure_block(content):
    """the sizes the makers do not publish: print the coupon, measure, send the number"""
    miss = (content.get("coupons") or {}).get("missing") or []
    if not miss: return '<p class="muted">Nothing left to measure.</p>'
    rows = "".join(f'<tr><td data-l="Part"><b>{T(m.get("part"))}</b></td><td data-l="Size to check">{T(m.get("dimension"))}</td>'
                   f'<td data-l="Drawn at" class="n">{T("n/a" if m.get("value") is None else str(m["value"]) + " mm")}</td>'
                   f'<td data-l="Coupon">{T(m.get("coupon"))}</td></tr>' for m in miss)
    return (f'<p>The makers do not publish these {len(miss)} sizes, so each part is drawn at a guess. Print its coupon, measure, '
            f'and send me the number.</p><div class="scroll"><table class="up stack"><thead><tr><th scope="col">Part</th>'
            f'<th scope="col">Size to check</th><th scope="col" class="n">Drawn at</th><th scope="col">Coupon</th></tr></thead>'
            f'<tbody>{rows}</tbody></table></div>')


# ---------------------------------------------------------------- load view: duet/results/loads_<drone>.json
LOADS_PY = os.path.join(REPO, "duet", "results", "loads.py")


def _sha12(path):
    return hashlib.sha1(open(path, "rb").read()).hexdigest()[:12] if os.path.exists(path) else None


def loads_file(key):
    """duet/results/loads_<drone>.json; duet/results/loads.py reruns first when its frame or assembly file changed (sha1)"""
    d = os.path.join(REPO, "duet", key)
    frame, asm = os.path.join(d, f"{key}_duet.frame.json"), os.path.join(d, f"{key}_duet.assembly.json")
    out = os.path.join(REPO, "duet", "results", f"loads_{key}.json")
    if not os.path.exists(frame): return None
    try: L = json.load(open(out))
    except Exception: L = None  # noqa: BLE001
    if L and L.get("frame_sha1") == _sha12(frame) and L.get("assembly_sha1") == _sha12(asm): return L
    import subprocess
    log(f"  loads_{key}: {'frame or assembly changed' if L else 'missing'}, running duet/results/loads.py")
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    r = subprocess.run([sys.executable, LOADS_PY, key], cwd=REPO, env=env, capture_output=True, text=True)
    if r.returncode:
        log(f"  loads_{key}: FAILED, the page keeps the last load map\n{r.stderr[-800:]}")
        if L: L["stale"] = True
        return L
    return json.load(open(out))


SIDES = (("nose", "tail"), ("left side", "right side"), ("top", "bottom"))
TIPS = (("forward", "back"), ("left", "right"))


def case_label(name, contacts):
    """the frame model's case name in plain words: '35 g hit on dome T0', '6 g landing, tipped left'"""
    n = str(name)
    m = re.match(r"corner hit ([\d.]+ g) on (\S+) alone", n)
    if m: return f"{m.group(1)} hit on {contacts.get(m.group(2)) or 'node ' + m.group(2)}"
    g = re.search(r"(\d+(?:\.\d+)?) g", n); g = g.group(1) + " g" if g else ""
    v = re.search(r"dir \(([-+]?[\d.]+) ([-+]?[\d.]+) ([-+]?[\d.]+)\)", n)
    v = [float(x) for x in v.groups()] if v else None
    if n.startswith("crash") and v:
        a = max(range(3), key=lambda i: abs(v[i]))
        return f"{g} crash on the {SIDES[a][0 if v[a] > 0 else 1]}"
    if n.startswith("rough landing") and v:
        a = 0 if abs(v[0]) > abs(v[1]) else 1
        return f"{g} landing, tipped {TIPS[a][0 if v[a] > 0 else 1]}"
    if n.startswith("side landing") and v:
        return f"{g} landing on its {SIDES[1][0 if v[1] > 0 else 1]}"
    if n.startswith("landing"): return f"{g} flat landing"
    m = re.match(r"swap: pack (pushed in|pulled out), (\d+ N)", n)
    if m: return f"battery swap, pack {m.group(1)} ({m.group(2)})"
    return n


def load_cfg(L):
    """the Load view's numbers for the page, compact: case names once, every rod with its ends, printed parts and domes"""
    if not L or not L.get("range"): return None
    cases, idx = [], {}
    def ci(name):
        if name not in idx: idx[name] = len(cases); cases.append(case_label(name, L.get("contacts") or {}))
        return idx[name]
    members = [{"n": k, "u": v["u"], "k": v["check"], "c": ci(v["case"]), "od": v.get("od") or 3.0,
                "e": [round(x, 1) for e in v["ends"] for x in e]} for k, v in L["members"].items()]
    parts = {k: {"u": v["u"], "k": v["check"], "c": ci(v["case"]), "rp": v.get("rods_peak")} for k, v in L["parts"].items()}
    domes = {k: {"u": v["u"], "k": v["check"], "c": ci(v["case"]), "t": v.get("travel_mm"), "s": v.get("stroke_mm"),
                 "f": v.get("force_N")} for k, v in L["domes"].items()}
    pick = lambda r: [{"n": x["name"], "u": x["u"], "k": x["check"], "c": ci(x["case"])} for x in r]
    worst = max(L["domes"].items(), key=lambda kv: kv[1]["u"]) if L["domes"] else None
    return {"min": L["range"]["min"], "max": L["range"]["max"], "tag": L.get("tag"), "stale": bool(L.get("stale")),
            "made": L.get("generated"), "most": pick(L.get("most") or []), "least": pick(L.get("least") or []),
            "dw": ({"n": worst[0], "u": worst[1]["u"], "c": ci(worst[1]["case"]), "f": worst[1].get("force_N")} if worst else None),
            "m": members, "p": parts, "d": domes, "cases": cases}


# ---------------------------------------------------------------- domes up close: data/<drone>_dome_<shape>.json
# Spark 4 Dec: "i literally just want to see the dome" and "are they hollow?": each dome alone in its print frame, whole or cut
# in half with the inside the slicer lays down (domecut.py, a model for the page; the print files stay solid STLs).
DOMECUT_VERSION = 3                                      # bump when domecut.py or the budget changes, so the cache is rebuilt
DOME_BUDGET = dict(t_whole=1600, t_half=1100)
DOME_PARTS = ("whole", "half", "wall", "skin")
DOME_NEED = ("whole", "half", "wall")        # a dome file without these cannot show the dome or its cut face


def dome_list(man):
    """[(key, dome part, node part, geometry)] for every dome the Duet assembly puts on a node, top ring first"""
    geo = dict(man.get("tips") or {}); geo.update(man.get("domes") or {})
    names = {p.get("name"): p for p in man.get("parts") or []}
    out = [(k, names[f"dome {k}"], names[f"node {k}"], g) for k, g in geo.items() if f"dome {k}" in names and f"node {k}" in names]
    return sorted(out, key=lambda r: (r[0][0] != "T", r[0]))


def dome_fill(g):
    """(gyroid infill fraction, walls) of a dome as its assembly gives them"""
    return num(g.get("rho") if g.get("rho") is not None else g.get("infill")), int(g.get("walls") or 1)


def unit(v):
    v = np.asarray(v, float); n = float(np.linalg.norm(v)) or 1.0
    return (v / n).tolist()


def dome_screw(man, k):
    """the screw that holds dome k: seat on the node's boss face, the axis out through the dome, washer, button head, insert"""
    for s in man.get("screws") or []:
        if str(s.get("name", "")) not in (f"dome {k} centre screw", f"bumper {k}"): continue
        out = s.get("out") or [-x for x in (s.get("axis") or [0, 0, -1])]
        wm = re.search(r"(\d+(?:\.\d+)?) x (\d+(?:\.\d+)?)", str(s.get("washer") or ""))
        wd, wt = (num(s.get("washer_d")), num(s.get("washer_t"))) if s.get("washer_d") else ((float(wm.group(1)), float(wm.group(2))) if wm else (8.0, 0.6))
        hd, hh = (num(s.get("head_d")), num(s.get("head_h"))) if s.get("washer_d") else (3.5, 1.3)     # ISO 7380 M2 button head (E)
        lm = re.search(r"M2 x (\d+(?:\.\d+)?)", str(s.get("size") or s.get("kind") or ""))
        im = re.search(r"insert (\d+(?:\.\d+)?)", str(s.get("insert") or s.get("into") or ""))
        return {"dome": k, "seat": [round(float(x), 3) for x in s["seat"]], "out": [round(x, 4) for x in unit(out)],
                "wd": wd, "wt": wt, "hd": hd, "hh": hh, "sl": float(lm.group(1)) if lm else 4.0,
                "il": float(im.group(1)) if im else 3.0, "id": 3.2}
    return None


def _pack(V, F):
    mn = V.min(0).astype(np.float64); sp = np.maximum(V.max(0).astype(np.float64) - mn, 1e-6)
    q = np.clip(np.round((V - mn) / sp * 65535) - 32768, -32768, 32767).astype("<i2")
    it = 16 if len(V) < 65536 else 32
    return {"mn": [round(float(v), 4) for v in mn], "sp": [round(float(v), 5) for v in sp], "p": b64(q),
            "i": b64(F.astype("<u2" if it == 16 else "<u4")), "it": it, "nv": int(len(V)), "nt": int(len(F))}


def _dome_job(args):
    """one dome shape through domecut.model, cached on its mesh file, pose, screw axis, infill and walls"""
    src, pose, seat, out, fill, walls, ck = args
    if ck and os.path.exists(ck):
        z = np.load(ck)
        m = {p: (z[p + "_V"].astype(np.float64), z[p + "_F"].astype(np.int64)) for p in DOME_PARTS}
        m.update(json.loads(str(z["meta"])))
        return m
    try:
        from . import domecut as DC
    except ImportError:                                   # run as a plain script from duet/viewer
        import domecut as DC
    V, F = build_mesh("mesh", src, pose)
    m = DC.model(V, F, seat, out, fill, walls, **DOME_BUDGET)
    meta = {k: m[k] for k in ("zs", "top", "r", "cell", "layers", "areas", "sparse_area", "sparse")}
    if ck:
        os.makedirs(CACHE, exist_ok=True)
        tmp = ck + ".tmp.npz"
        np.savez(tmp, meta=json.dumps(meta), **{p + "_V": m[p][0].astype(np.float32) for p in DOME_PARTS},
                 **{p + "_F": m[p][1].astype(np.int32) for p in DOME_PARTS})
        os.replace(tmp, ck)
    return {**{p: m[p] for p in DOME_PARTS}, **meta}


def export_domes(drone, man, path, jobs, use_cache):
    """data/<drone>_dome_<shape>.json, one per dome shape: the dome alone in its print frame (crown up, the screw on z, the bed
    at z = 0), its whole mesh and, cut in half on y = 0, its outer surface, the cut face by region and the gyroid inside.
    Domes printed from one file at one infill share a shape; mx -1 draws the mirror of it.
    -> ({dome key: {"g", "mx", "f", "b"}}, [files], [domes not drawn])"""
    domes = dome_list(man)
    if not domes: return None
    bases = [os.path.dirname(path), REPO, os.getcwd()]
    pre = drone["key"]
    for fn in os.listdir(DATA):                            # this build's own earlier dome files: shapes come and go
        if re.fullmatch(rf"{pre}_dome_\w+\.json|{pre}_domes\.json", fn): os.remove(os.path.join(DATA, fn))
    shapes, jobs_in, out, missing = {}, [], {}, []
    for k, dp, _, g in domes:
        kind, src = geom_source(dp, bases)
        fill, walls = dome_fill(g); scr = dome_screw(man, k)
        if kind != "mesh" or not fill or not scr:
            missing.append(f"dome {k}" + ("" if kind == "mesh" else f" ({src})")); continue
        det = 1 if np.linalg.det(pose_matrix(dp.get("pose"))[:3, :3]) > 0 else -1
        sk = (src, round(fill, 4), walls)
        if sk in shapes:
            sh = shapes[sk]; sh["keys"].append(k); out[k] = {"g": sh["g"], "mx": det * sh["det"]}; continue
        ident = [src, os.path.getmtime(src), os.path.getsize(src), dp.get("pose"), scr["seat"], scr["out"], fill, walls,
                 DOMECUT_VERSION, DOME_BUDGET]
        key = hashlib.sha1(json.dumps(ident, default=str).encode()).hexdigest()[:20]
        ck = os.path.join(CACHE, f"dome{DOMECUT_VERSION}_{key}.npz") if use_cache else None
        shapes[sk] = {"g": k.lower(), "det": det, "keys": [k], "scr": scr, "fill": fill, "walls": walls, "i": len(jobs_in),
                      "col": display_colour(dp.get("color"), "cage")}
        jobs_in.append((src, dp.get("pose"), scr["seat"], scr["out"], fill, walls, ck))
        out[k] = {"g": k.lower(), "mx": 1}
    if jobs > 1 and len(jobs_in) > 2:
        from multiprocessing import Pool
        with Pool(min(jobs, len(jobs_in))) as pool: res = pool.map(_dome_job, jobs_in, chunksize=1)
    else:
        res = [_dome_job(j) for j in jobs_in]
    files, ntri = [], 0
    for sh in shapes.values():
        m, scr = res[sh["i"]], sh["scr"]
        data = {"drone": pre, "g": sh["g"], "keys": sh["keys"], "col": sh["col"], "fill": sh["fill"], "walls": sh["walls"],
                "cell": round(m["cell"], 2), "layers": m["layers"], "zs": round(m["zs"], 3), "top": round(m["top"], 3),
                "r": round(m["r"], 3), "screw": {k: scr[k] for k in ("wd", "wt", "hd", "hh", "sl", "il", "id")},
                "cut_mm2": {k: round(v, 2) for k, v in m["areas"].items()}, "sparse_mm2": round(m["sparse_area"], 2),
                "parts": {p: _pack(*m[p]) for p in DOME_PARTS if len(m[p][1])},
                "sparse": {k: v for k, v in m["sparse"].items() if k != "loops"}}
        # each layer's sparse loops as base64 int16 (0.01 mm): the page meshes the gyroid inside them (gyroidMesh)
        data["sparse"]["L"] = [[b64(np.asarray(lp, "<i2")) for lp in layer] for layer in m["sparse"]["loops"]]
        ntri += sum(p["nt"] for p in data["parts"].values())
        fn = os.path.join(DATA, f"{pre}_dome_{sh['g']}.json")
        with open(fn, "w") as f: json.dump(data, f, separators=(",", ":"))
        url = f"data/{os.path.basename(fn)}?v=" + hashlib.sha1(open(fn, "rb").read()).hexdigest()[:10]
        for k in sh["keys"]: out[k].update(f=url, b=os.path.getsize(fn))
        files.append(fn)
    log(f"  {pre}_dome_*: {len(out)} domes in {len(files)} shapes, {ntri} tris, {len(missing)} not drawn, "
        f"{sum(os.path.getsize(f) for f in files) / 1024:.0f} KB")
    return out, files, missing


def _fx(v, d=1):
    return "n/a" if v is None else f"{v:.{d}f}"


def _pct(f):
    return f"{f * 100:.0f} %"


def dome_answer(man):
    """Spark asked if the domes are hollow: the one line by the viewer, from this drone's own infill and walls"""
    ring = {}
    for k, _, _, g in dome_list(man):
        f, w = dome_fill(g)
        ring.setdefault("top" if k.startswith("T") else "bottom", set()).add(f); ring.setdefault("walls", set()).add(w)
    walls = sorted(ring.pop("walls", {1}))
    wt = f"{walls[0]} wall" + ("s" if walls[0] != 1 else "") if len(walls) == 1 else f"{walls[0]} to {walls[-1]} walls"
    fills = {r: sorted(v) for r, v in ring.items() if all(x for x in v)}
    if len({x for v in fills.values() for x in v}) == 1:
        ft = _pct(next(iter(fills.values()))[0]) + " in every dome"
    else:
        ft = ", ".join(f"{' to '.join(_pct(x) for x in v)} in the {r} ring" for r, v in fills.items())
    try:
        from . import domecut as DC
    except ImportError:                                   # run as a plain script from duet/viewer
        import domecut as DC
    return (f"Not hollow. Each dome prints in foaming TPU at {DC.LAYER:g} mm layers with {wt}, {DC.TOP} top and {DC.BOTTOM} "
            f"bottom layers, and gyroid infill inside ({ft}). Cut in half shows a model of what the slicer lays down; the print "
            f"file itself is one solid.")


def dome_info(drone, man, L, files=None):
    """the panel beside the dome viewer: per dome its node, size, how it prints, screw, stroke, worst case and the node's load;
    files: export_domes' {key: {"f", "mx", "b"}} for the viewer"""
    try:
        from . import domecut as DC
    except ImportError:
        import domecut as DC
    names = {p.get("name"): p for p in man.get("parts") or []}
    rf = os.path.join(REPO, "duet", "results", f"{drone['key']}_duet.json")
    res = json.load(open(rf)) if os.path.exists(rf) else {}
    corners = (((res.get("T4") or {}).get("corners") or {}).get("cases")) or []
    st = os.path.join(REPO, "duet", "results", f"{drone['key']}_domes_study.json")
    study = json.load(open(st)) if os.path.exists(st) else {}
    pick = next((r for r in study.get("rows") or [] if r.get("key") == study.get("pick")), None)
    contacts = (L or {}).get("contacts") or {}
    items = {}
    for k, dp, npart, g in dome_list(man):
        R = num(g.get("R")); th = num(g.get("th") if g.get("th") is not None else g.get("theta"))
        proud = num(g.get("proud_node") if g.get("proud_node") is not None else g.get("proud"))
        fill, walls = dome_fill(g)
        stroke = num(g.get("stroke")); scr = dome_screw(man, k)
        dl = (L or {}).get("domes", {}).get(f"dome {k}") or {}
        nl = (L or {}).get("parts", {}).get(f"node {k}") or {}
        rows = [["Node", f"node {k}, {mat_label(npart) or 'printed'}, {_fx(num(npart.get('mass_g')))} g"],
                ["Size", f"R {R:g} mm, {th:g} deg half-angle cap, stands {_fx(proud)} mm proud of the node, sunk {_fx(num(g.get('sink')))} mm"
                 if R and th else "not given"],
                ["Prints as", f"foaming TPU printed unfoamed, {_fx(num(g.get('mass') or dp.get('mass_g')))} g: {DC.LAYER:g} mm layers, "
                              f"{walls} wall{'s' if walls != 1 else ''} {DC.WIDTH:g} wide, {DC.TOP} top and {DC.BOTTOM} bottom layers, "
                              + (f"gyroid {_pct(fill)} (a cell every {DC.cell(fill):.1f} mm), " if fill else "infill not given, ")
                              + "crown up on its foot, no supports"],
                ["Held by", (f"M2 x {scr['sl']:g} button head down the counterbore through its middle, washer {scr['wd']:g} x {scr['wt']:g}, "
                             f"into an M2 brass insert {scr['il']:g} long in the node's boss") if scr else "not given"],
                ["Crush stroke", f"{_fx(stroke)} mm before it bottoms on the node"]]
        if dl:
            rows.append(["Worst case", f"{case_label(dl['case'], contacts)}: uses {_fx(dl.get('travel_mm'))} of "
                                       f"{_fx(dl.get('stroke_mm'))} mm ({dl['u'] * 100:.0f} %), {_fx(dl.get('force_N'), 0)} N"
                                       + (", bottomed: the rest goes into the node" if dl["u"] >= 0.98 else "")])
        c = next((x for x in corners if dl.get("contact") and re.match(rf"corner hit [\d.]+ g on {re.escape(dl['contact'])} alone", str(x.get("name", "")))), None)
        if c and c.get("v") is not None:
            f = c.get("failure") or {}
            rows.append(["Hit on this dome alone", f"survives {c['v']:.1f} m/s"
                         + (f"; faster and rod {f.get('where')} fails first ({f.get('check')})" if f.get("where") else "")])
        if nl:
            ck = re.sub(r"\s*\((\S+)\)$", r" at rod \1", str(nl["check"]))
            rows.append(["Node load", f"{nl['u']:.2f} of its limit ({ck}); the rods into it peak at {nl.get('rods_peak', 0):.2f}"])
        it = {"name": f"dome {k}", "node": f"node {k}", "u": dl.get("u"), "rows": rows}
        fx = (files or {}).get(k)
        if fx and fx.get("f"): it.update(f=fx["f"], mx=fx["mx"], b=fx["b"])
        items[k] = it
    worst = max(((k, v) for k, v in items.items() if v["u"] is not None), key=lambda kv: kv[1]["u"], default=None)
    lede = []
    if pick: lede.append(f"Picked in the domes study: {pick.get('label')}.")
    if worst:
        dl = L["domes"][f"dome {worst[0]}"]
        cl = case_label(dl["case"], contacts).replace(f"hit on dome {worst[0]}", "hit on it")
        lede.append(f"Hardest worked: dome {worst[0]} uses {dl['u'] * 100:.0f} % of its stroke in the "
                    f"{cl} ({_fx(dl.get('force_N'), 0)} N)"
                    + (", so it bottoms and the node takes the rest." if dl["u"] >= 0.98 else "."))
    return {"items": items, "order": [k for k, _, _, _ in dome_list(man)], "lede": " ".join(lede), "ans": dome_answer(man),
            "tag": "E: frame model on CAD geometry; the crush law is an estimate until one dome is drop tested. The inside is "
                   "a model of the slicer's walls, skins and gyroid, not a scan."}


# ---------------------------------------------------------------- V2 bumpers up close (Spark 4 Dec: "I don't see it in the
# domes section"): each drone's V2 bumpers (Scout S2, Overseer OS1) from their print files in duet/bumpers/print_v2, one data
# file per ring (foot, top), drawn as saved (crown up, the bed at z = 0), whole or cut on y = 0 with what the slicer lays down
# (domecut.bumper: walls, skins, the solid modifier, the honeycomb by zone) and, on the Overseer, the captured PCTG plate.
BUMP_DIR = os.path.join(REPO, "duet", "bumpers", "print_v2")
BUMP_VERSION = 1                                        # bump when domecut.bumper or the budget changes, so the cache is rebuilt
BUMP_PARTS = ("whole", "half", "wall", "skin", "solid", "plate", "plate_half", "plate_cut")
BUMP_NEED = ("whole", "half", "wall", "skin", "solid")  # a bumper file without these cannot show it or its cut face
RING_NAME = {"foot": "foot", "top": "top"}


def _bv():
    """duet/bumpers/v2.py's retention numbers (C), or None when it does not import"""
    try:
        from duet.bumpers import v2 as BV
        return BV
    except Exception:  # noqa: BLE001
        return None


def bumper_set(key):
    """{"R": the drone's results.json entry, "foot": ring, "top": ring} when every V2 print file of this drone is there: each
    ring's print file, solid modifier, honeycomb zones [(density, modifier path or None)], plate file, results part"""
    rf = os.path.join(BUMP_DIR, "results.json")
    if not os.path.exists(rf): return None
    R = (json.load(open(rf)).get("drones") or {}).get(key)
    if not R or not R.get("parts"): return None
    out = {"R": R}
    pl = (R["parts"].get("plate") or {}).get("file")
    pl = os.path.join(REPO, pl) if pl else None
    fv = feet_view() if key == "overseer" else None
    if fv and fv.get("ring"):                              # the soft-feet pick's foot (FEET_VIEW) in place of OS1's
        fr = fv["ring"]
        R = dict(R, parts=dict(R["parts"], foot=dict(spec=fr["spec"], file=fr["file"], modifier=fr.get("modifier"),
                                                     **{k: v for k, v in fr.items() if k.endswith(("_E", "_C", "_M", "_F"))})))
        out = {"R": R, "feet_pick": fv.get("pick"), "feet_label": fv.get("label")}
    for ring in ("foot", "top"):
        p = R["parts"].get(ring) or {}
        sp = p.get("spec") or {}
        if not p.get("file") or sp.get("law") != "hex" or not num(sp.get("rho")): return None
        f, m, cm = (os.path.join(REPO, x) if x else None for x in (p["file"], p.get("modifier"), p.get("cap_modifier")))
        if not all(os.path.exists(x) for x in (f, m, cm) if x): return None
        zones = [(float(sp["rho"]), None)]
        if cm and num(sp.get("rho_cap")): zones.append((float(sp["rho_cap"]), cm))
        out[ring] = {"part": p, "spec": sp, "file": f, "solid": m, "zones": zones,
                     "plate": pl if pl and os.path.exists(pl) and key == "overseer" else None}
    return out


def bumper_hw(key):
    """the hardware in the print frame as ghost cylinders [x, y, z0, z1, r bottom, r top, "steel" | "brass"] (C, v2.py and
    v2build.py; the installed node frame + the 0.2 squeeze, so each head or washer sits on the printed shelf or plate)"""
    BV = _bv()
    sq = 0.2
    ins = lambda x: [x, 0.0, -5.7 + sq, sq, 2.3, 2.3, "brass"]              # Ruthex M3 x 5.7, OD 4.6
    if key == "scout":
        shelf = BV.SC["shelf_top"] if BV else 2.4; L = BV.SC["screw_L"] if BV else 8.0
        wd, wt = BV.SC["washer"] if BV else (12.0, 1.0)
        zh = shelf + wt
        return [[0.0, 0.0, shelf, zh, wd / 2, wd / 2, "steel"], [0.0, 0.0, zh, zh + 1.65, 2.85, 2.85 * 0.75, "steel"],
                [0.0, 0.0, zh - L, zh, 1.5, 1.5, "steel"], ins(0.0)]
    pt = BV.OS["plate_top"] if BV else 6.4; L = BV.OS["screw_L"] if BV else 12.0; sx = BV.OS["screw_x"] if BV else 5.0
    out = []
    for x in (sx, -sx):
        out += [[x, 0.0, pt, pt + 1.65, 2.85, 2.85 * 0.75, "steel"], [x, 0.0, pt - L, pt, 1.5, 1.5, "steel"], ins(x)]
    return out


def _load_stl(path):
    m = trimesh.load(path, force="mesh", process=True)
    return np.asarray(m.vertices, np.float64), np.asarray(m.faces, np.int64)


def _plate_pose(path):
    """the Overseer's plate in its bumper's print frame: turned over (bosses down) with its top face on the pocket's top
    (v2.py OS plate_top, the layer before the pause), as v2build.py draws it installed"""
    BV = _bv()
    V, F = _load_stl(path)
    V = V.copy(); V[:, 2] = (BV.OS["plate_top"] if BV else 6.4) - V[:, 2]
    return V, F[:, [0, 2, 1]]


def _bumper_job(args):
    """one bumper ring through domecut.bumper, cached on its print files, zones and version"""
    ring, ck = args
    if ck and os.path.exists(ck):
        z = np.load(ck)
        m = {p: (z[p + "_V"].astype(np.float64), z[p + "_F"].astype(np.int64)) for p in BUMP_PARTS if p + "_V" in z}
        m.update(json.loads(str(z["meta"])))
        return m
    try:
        from . import domecut as DC
    except ImportError:                                   # run as a plain script from duet/viewer
        import domecut as DC
    V, F = _load_stl(ring["file"])
    zones = [(r, _load_stl(f) if f else None) for r, f in ring["zones"]]
    m = DC.bumper(V, F, zones, solid=_load_stl(ring["solid"]) if ring["solid"] else None,
                  plate=_plate_pose(ring["plate"]) if ring["plate"] else None, **DOME_BUDGET)
    meta = {k: m[k] for k in ("top", "r", "layers", "areas", "sparse_area", "zone_areas", "sparse")}
    if ck:
        os.makedirs(CACHE, exist_ok=True)
        tmp = ck + ".tmp.npz"
        np.savez(tmp, meta=json.dumps(meta), **{p + "_V": m[p][0].astype(np.float32) for p in BUMP_PARTS if p in m},
                 **{p + "_F": m[p][1].astype(np.int32) for p in BUMP_PARTS if p in m})
        os.replace(tmp, ck)
    return {**{p: m[p] for p in BUMP_PARTS if p in m}, **meta}


def export_bumpers(drone, man, bs, jobs, use_cache):
    """data/<drone>_dome_<ring>.json, one per ring (foot, top): the V2 bumper as saved for printing, whole and cut, its
    inside by region and its honeycomb's sparse loops by zone (the page meshes the walls and draws their lines on the cut),
    the hardware as ghosts. Every bumpered node of the assembly draws its ring's file; mx -1 draws the mirror.
    -> ({dome key: {"g", "mx", "f", "b"}}, [files], [bumpers not drawn])"""
    domes = dome_list(man)
    if not domes: return None
    pre = drone["key"]
    for fn in os.listdir(DATA):                            # this build's own earlier dome files: shapes come and go
        if re.fullmatch(rf"{pre}_dome_\w+\.json|{pre}_domes\.json", fn): os.remove(os.path.join(DATA, fn))
    shapes, out = {}, {}
    for k, dp, _, g in domes:
        ring = "top" if k.startswith("T") else "foot"
        det = 1 if np.linalg.det(pose_matrix(dp.get("pose"))[:3, :3]) > 0 else -1
        sh = shapes.setdefault(ring, {"keys": [], "det": det, "col": display_colour(dp.get("color"), "cage")})
        sh["keys"].append(k); out[k] = {"g": ring, "mx": det * sh["det"]}
    rings = list(shapes)
    jobs_in = []
    for ring in rings:
        r = bs[ring]
        files = [r["file"], r["solid"], r["plate"]] + [f for _, f in r["zones"]]
        ident = [[(f, os.path.getmtime(f), os.path.getsize(f)) for f in files if f], r["zones"], BUMP_VERSION, DOME_BUDGET]
        key = hashlib.sha1(json.dumps(ident, default=str).encode()).hexdigest()[:20]
        jobs_in.append((r, os.path.join(CACHE, f"bump{BUMP_VERSION}_{key}.npz") if use_cache else None))
    if jobs > 1 and len(jobs_in) > 1:
        from multiprocessing import Pool
        with Pool(min(jobs, len(jobs_in))) as pool: res = pool.map(_bumper_job, jobs_in, chunksize=1)
    else:
        res = [_bumper_job(j) for j in jobs_in]
    hw = bumper_hw(pre)
    files, ntri = [], 0
    for ring, m in zip(rings, res):
        sh, r = shapes[ring], bs[ring]
        sp = m["sparse"]
        data = {"drone": pre, "g": ring, "law": "hex", "keys": sh["keys"], "col": sh["col"], "plate_col": "#f2b134",
                "fill": sp["zones"][0]["rho"], "walls": 1, "cell": round(sp["zones"][0]["D"], 2), "layers": m["layers"],
                "top": round(m["top"], 3), "r": round(m["r"], 3), "hw": hw, "plate": "plate" in m,
                "cut_mm2": {k: round(v, 2) for k, v in m["areas"].items()}, "sparse_mm2": round(m["sparse_area"], 2),
                "zones_mm2": [{k: round(v, 2) for k, v in z.items()} for z in m["zone_areas"]],
                "parts": {p: _pack(*m[p]) for p in BUMP_PARTS if p in m and len(m[p][1])},
                "sparse": {k: v for k, v in sp.items() if k not in ("loops", "zl")}}
        # each layer's sparse loops as base64 int16 (0.01 mm) with their zones: the page meshes the honeycomb inside them
        data["sparse"]["L"] = [[b64(np.asarray(lp, "<i2")) for lp in layer] for layer in sp["loops"]]
        data["sparse"]["Z"] = sp["zl"]
        ntri += sum(p["nt"] for p in data["parts"].values())
        fn = os.path.join(DATA, f"{pre}_dome_{ring}.json")
        with open(fn, "w") as f: json.dump(data, f, separators=(",", ":"))
        url = f"data/{os.path.basename(fn)}?v=" + hashlib.sha1(open(fn, "rb").read()).hexdigest()[:10]
        for k in sh["keys"]: out[k].update(f=url, b=os.path.getsize(fn))
        files.append(fn)
    log(f"  {pre}_dome_*: {len(out)} V2 bumpers in {len(files)} shapes, {ntri} tris, "
        f"{sum(os.path.getsize(f) for f in files) / 1024:.0f} KB")
    return out, files, []


def _ring_fill(r):
    """'30 %' or '20 % (the top 5 mm at 15 %)' for a ring's honeycomb"""
    sp = r["spec"]
    t = _pct(float(sp["rho"]))
    if len(r["zones"]) > 1: t += f" (the top {num(sp.get('cap')):g} mm at {_pct(r['zones'][1][0])})"
    return t


def bumper_answer(key, bs):
    """Spark asked if the domes are hollow: the one line by the viewer, for this drone's V2 bumpers"""
    ft, tp = bs["foot"], bs["top"]
    if _ring_fill(ft) == _ring_fill(tp): fill = _ring_fill(ft)
    elif ft["spec"]["rho"] == tp["spec"]["rho"] and len(ft["zones"]) > 1:
        fill = f"{_pct(float(ft['spec']['rho']))} (the feet's top {num(ft['spec'].get('cap')):g} mm at {_pct(ft['zones'][1][0])})"
    else: fill = f"{_ring_fill(ft)} in the feet and {_ring_fill(tp)} in the tops"
    held = "solid round the screws and plate" if ft["plate"] else "solid round the screw"
    return (f"Not hollow. TPU 95A, one wall, a honeycomb inside at {fill}, {held}; a model of what the slicer lays down (E).")


def _drops(d):
    """the feet's drop tests in words: the highest whole and the first broken, with the stroke each used (F)"""
    ds = sorted(((float(h), v) for h, v in (d or {}).items()), key=lambda x: x[0])
    ok = [x for x in ds if not x[1].get("broken")]; bad = [x for x in ds if x[1].get("broken")]
    t = []
    if ok: t.append(f"a {ok[-1][0]:g} m flat drop uses {ok[-1][1]['stroke_used'] * 100:.0f} % of its stroke, whole")
    if bad: t.append(f"at {bad[0][0]:g} m rod {bad[0][1].get('member')} breaks, not the foot")
    return "; ".join(t)


def bumper_info(drone, man, L, files, bs):
    """the panel beside the viewer for the V2 bumpers: per node its form, how it prints, grams, proud, how it is held, the
    plate, its stroke use in the frame model's worst case and what it survives"""
    try:
        from . import domecut as DC
    except ImportError:
        import domecut as DC
    key, R = drone["key"], bs["R"]
    contacts = (L or {}).get("contacts") or {}
    rel = (R.get("release_N_E") or {}).get("tau 4 MPa")
    items, uses = {}, {}
    for k, dp, npart, g in dome_list(man):
        ring = "top" if k.startswith("T") else "foot"
        r = bs[ring]; p, sp = r["part"], r["spec"]
        Ds = [DC.hex_cell(z) for z, _ in r["zones"]]
        if sp.get("kind") == "dome":
            form = (f"Flat dome: an R {num(sp.get('R')):g} crown {p['crown_over_floor_C']:.1f} mm over the floor (C), "
                    f"{p['size_mm_M'][0]:.1f} mm across (M), on a straight honeycomb core.")
        else:
            form = (("Dual-rate column" if len(r["zones"]) > 1 else "Column") +
                    f": radius {num(sp.get('a')):g}, {p['crown_over_floor_C']:.1f} mm over the floor (C), its top edge rounded"
                    + (f"; the top {num(sp.get('cap')):g} mm is softer." if len(r["zones"]) > 1 else "."))
        prints = (f"TPU 95A crown up, no supports: {DC.LAYER:g} mm layers, 1 wall {DC.WIDTH:g} wide, {DC.TOP} top and "
                  f"{DC.BOTTOM} bottom layers, honeycomb {_pct(r['zones'][0][0])} (a cell {Ds[0]:.1f} mm across, E)")
        if len(r["zones"]) > 1:
            prints += (f", the top {num(sp.get('cap')):g} mm (from {num(p.get('z_split_C')):g} mm up) at {_pct(r['zones'][1][0])} "
                       f"(cells {Ds[1]:.1f} mm, E)")
        prints += (", solid under the plate (the modifier, 100 %); a pause at 6.6 mm drops the plate in." if r["plate"]
                   else ", solid round the screw (the modifier, 100 %).")
        hw = R.get("hardware_g_E")
        if r["plate"]:
            plate_g = (R["parts"].get("plate") or {}).get("g_E")
            mass = (f"{p['part_g_E']:.2f} g fitted (E): TPU {p['tpu_g_E']:.2f} g, plate {plate_g:.2f} g, two screws {hw:.2f} g.")
            held = ("Two M3 x 12 button heads through the captured plate into two Ruthex M3 inserts in the node (C)."
                    + (f" Pulled, it lets go at about {rel:.0f} N (E), before the inserts." if rel else ""))
        else:
            mass = f"{p['part_g_E']:.2f} g fitted (E): TPU {p['tpu_g_E']:.2f} g, screw and washer {hw:.2f} g."
            held = ("One M3 x 8 button head through an M3 x 12 x 1 washer into a Ruthex M3 insert in the node (C)."
                    + (f" Pulled, it lets go at about {rel:.0f} N (E), before the insert." if rel else ""))
        rows = [["Form", form], ["Prints as", prints], ["Mass", mass],
                ["Proud", f"{p['proud_over_face_edge_C']:.1f} mm proud of the node face's edge (C)."], ["Held by", held]]
        if r["plate"]:
            sz = (R["parts"].get("plate") or {}).get("size_mm_M") or []
            BV = _bv()
            pt = f", {BV.OS['plate_t']:g} thick (C)" if BV else ""
            rows.append(["Plate", (f"A PCTG stadium {sz[0]:g} x {sz[1]:g}{pt} with two bosses under it, {sz[2]:g} mm overall (M); "
                                   if len(sz) == 3 else "A PCTG stadium with two bosses; ")
                         + "dropped in at the pause and printed over. Orange in the view."])
        dl = (L or {}).get("domes", {}).get(f"dome {k}") or {}
        u = None
        st = num(p.get("stroke_to_heads_C"))
        if dl and st is not None and abs(num(dl.get("stroke_mm")) - st) < 0.3:     # the Load view runs this bumper
            cl = case_label(dl["case"], contacts).replace(f"hit on dome {k}", "hit on it")
            u = dl["u"]
            rows.append(["Stroke used", f"{cl}: {_fx(dl.get('travel_mm'))} of {_fx(dl.get('stroke_mm'))} mm ({u * 100:.0f} %)"
                                        + (f", {_fx(dl.get('force_N'), 0)} N" if u < 0.98 else ", bottomed") + " (F)."])
        elif st is not None:                               # the Load view still runs a stand-in here: its numbers are not this one's
            rows.append(["Stroke", f"{st:.1f} mm to the screw head (C). "
                         + (f"The Load view still runs the stand-in dome ({_fx(dl.get('stroke_mm'))} mm), so its stroke use is "
                            "not this bumper's yet." if dl else "Not in the Load view yet.")])
        lf, cf = p.get("landing_cm_F"), p.get("crash_cm_F")
        if lf:
            wc = re.sub(r"one foot \S+ tilt (\d+)", r"on one foot tilted \1 deg", str(lf.get("worst_case", "")))
            sv = f"Landings from {lf['worst']:.1f} cm {wc}, {lf['flat']:.1f} cm flat (F)"
            dr = _drops(lf.get("drops"))
            rows.append(["Survives", sv + (f"; {dr}." if dr else ".")])
        elif cf:
            rows.append(["Survives", f"Crashes from {cf['worst_cm']:.1f} cm in the worst case, {cf['top_cm']:.1f} cm onto the top (F)."])
        nl = (L or {}).get("parts", {}).get(f"node {k}") or {}
        if nl:
            ck = re.sub(r"\s*\((\S+)\)$", r" at rod \1", str(nl["check"]))
            rows.append(["Node load", f"{nl['u']:.2f} of its limit ({ck}); the rods into it peak at {nl.get('rods_peak', 0):.2f} (F)."])
        it = {"name": f"{RING_NAME[ring]} {k}", "node": f"node {k}", "u": u, "rows": rows}
        fx = (files or {}).get(k)
        if fx and fx.get("f"): it.update(f=fx["f"], mx=fx["mx"], b=fx["b"])
        items[k] = it
        if u is not None: uses[k] = dl
    nf = sum(1 for k in items if k.startswith("B")); nt = len(items) - nf
    if key == "scout":
        lede = [f"Scout S2: a flat hex-core dome under each of the {nf} bottom nodes and a hex column on each of the {nt} "
                "top corners, one M3 each. One print file a ring."]
    elif bs.get("feet_pick"):
        lede = [f"Overseer V2: the soft feet {bs['feet_pick']} ({bs['feet_label']}), a hex column under each of the {nf} bottom "
                "nodes on a captured PCTG plate and two M3"
                + (f", and a hex column on each of the {nt} top nodes." if nt else "; the top ring is bare.")]
    else:
        lede = [f"Overseer OS1: a dual-rate hex column under each of the {nf} bottom nodes and a hex column on each of the "
                f"{nt} top nodes, each on a captured PCTG plate and two M3. One print file a ring."]
    if uses:
        k, dl = max(uses.items(), key=lambda kv: kv[1]["u"])
        cl = case_label(dl["case"], contacts).replace(f"hit on dome {k}", "hit on it")
        lede.append(f"Hardest worked: {items[k]['name']} uses {dl['u'] * 100:.0f} % of its stroke in the {cl}.")
    return {"items": items, "order": [k for k, _, _, _ in dome_list(man)], "lede": " ".join(lede), "ans": bumper_answer(key, bs),
            "law": "hex",
            "tag": ("E: the inside is a model of what the slicer lays down (walls, skins, the modifiers, the honeycomb), not a "
                    "scan. Cell flat-to-flat D = 2 x line spacing / density (E, from wall length per area); the honeycomb's "
                    "turn and offset on the bed are a guess. Grams E, sizes C, landings and stroke F.")}


def render(metrics, content, mans, cur_mans, cfg, problems, loads=None):
    srcs = content.get("sources") or []
    srcmap = {}
    for i, s in enumerate(srcs):
        if isinstance(s, dict) and s.get("id") is not None: srcmap[s["id"]] = dict(s, n=i + 1)
    dcs = content.get("drones") or {}
    placeholder = []
    if metrics.get("placeholder"): placeholder.append("metrics.json")
    if content.get("placeholder"): placeholder.append("content.json")
    notice = ""
    if placeholder or problems:
        bits = []
        if placeholder: bits.append(f"Placeholder text and numbers from {' and '.join(placeholder)}; not results.")
        bits += problems
        notice = f'<div class="notice" role="note">{T(" ".join(bits))}</div>'
    hd = {}
    hd["NOTICE"] = notice
    hd["HEADLINE"] = T(content.get("headline") or "")
    hd["SUBTITLE"] = T(content.get("subtitle") or "")
    hd["KEYFIG"] = key_figures(metrics, mans)
    hd["COMPARE"] = "".join(f'<div class="cmpd">{compare_table(d, metrics.get(d["key"]) or [], ((content.get("drones") or {}).get(d["key"]) or {}).get("behind"))}</div>' for d in DRONES)
    hd["CHANGES"] = "".join(changes_block(d, dcs.get(d["key"]) or {}, srcmap) for d in DRONES)
    inn = content.get("innovations") or []
    hd["INNOV"] = "".join(
        f'<article class="inn"><div class="st">{T(i.get("status"))}</div><h3>{T(i.get("title"))}</h3>'
        f'<p>{T(i.get("what"))}</p><p class="muted"><b>Why it is new</b> {T(i.get("why_new"))}</p></article>' for i in inn) \
        or '<p class="muted">None listed yet.</p>'
    dec = content.get("decisions") or []
    hd["DECISIONS"] = "".join(
        f'<article class="inn"><h3>{T(i.get("title"))}</h3><p>{T(i.get("what"))}</p>'
        f'<p class="muted"><b>Why</b> {T(i.get("why"))}</p></article>' for i in dec) or '<p class="muted">None listed yet.</p>'
    hd["SIZE"] = size_block(content.get("size"))
    hd["WEIGHT"] = weight_block(content.get("weight"), srcmap)
    hd["SHAPE"] = shape_block(content.get("shape"))
    hd["COUPONS"] = coupons_block(content.get("coupons"))
    hd["OPEN"] = open_block(content, metrics, loads or {})
    hd["CUTLIST"] = cutlist_block(content)
    hd["MEASURE"] = measure_block(content)
    hd["NMEASURE"] = str(len((content.get("coupons") or {}).get("missing") or []))
    hd["MERGED"] = merged_block(content.get("merged"))
    hd["PACK"] = pack_block(content.get("pack"))
    hd["DOMES"] = domes_block(content.get("domes"))
    hd["LAYERS"] = layers_block(content.get("layers"))
    hd["MATERIALS"] = materials_block(content.get("materials"), srcmap)
    hd["SENSORS"] = sensors_block(content.get("sensors")) + inside_block(content.get("inside"))
    hd["FIXES"] = fixes_block(content.get("fixes"))
    hd["CARBON"] = carbon_block(content.get("carbon"))
    hd["OVERNIGHT"] = overnight_block(content.get("overnight"))
    hd["ELEC"] = overnight_block(content.get("overnight"), only=ELEC)
    hd["BUMP"] = overnight_block(content.get("overnight"), only=BUMP)
    hd["NODES"] = overnight_block(content.get("overnight"), only=NODES)
    hd["TOPO"] = overnight_block(content.get("overnight"), only=TOPO)
    hd["CONQUEST"] = conquest_block()
    hd["JOINTS"] = overnight_block(content.get("overnight"), only=JOINTS)
    hd["PARTS"] = "".join(parts_block(d, mans.get(d["key"]), cur_mans.get(d["key"]), dcs.get(d["key"]) or {}) for d in DRONES)
    def wiring_block(drone, dc):
        rows = dc.get("wiring") or []
        items = "".join(f'<li><div class="rb"><h4>{T(w.get("what"))}</h4><p>{T(w.get("how"))}</p></div></li>' for w in rows)
        return (f'<div class="col"><h3>{T(dc.get("name") or drone["name"])}</h3>'
                f'<ol class="ranked">{items or "<li class=muted>Not listed yet.</li>"}</ol></div>')
    hd["WIRING"] = "".join(wiring_block(d, dcs.get(d["key"]) or {}) for d in DRONES)
    ups = content.get("upgrades") or []
    hd["UPGRADES"] = ('<div class="scroll"><table class="up stack"><thead><tr><th scope="col">Part</th><th scope="col">Replaces</th>'
                      '<th scope="col">Why</th><th scope="col">Gain</th><th scope="col">Price</th></tr></thead><tbody>' +
                      "".join(f'<tr><td data-l="Part"><b>{T(u.get("part"))}</b></td><td data-l="Replaces">{T(u.get("replaces"))}</td>'
                              f'<td data-l="Why">{T(u.get("why"))}</td><td data-l="Gain">{T(u.get("gain"))}</td>'
                              f'<td data-l="Price">{T(u.get("price_note"))}</td></tr>' for u in ups) +
                      "</tbody></table></div>") if ups else '<p class="muted">None recommended yet.</p>'
    hd["METHOD"] = "".join(f"<li>{T(x)}</li>" for x in (content.get("method") or [])) or "<li>Not written yet.</li>"
    sl = []
    for i, s in enumerate(srcs):
        if not isinstance(s, dict): continue
        u = safe_url(s.get("url"))
        t = T(s.get("title") or s.get("id"))
        link = f'<a href="{E(u)}" rel="noopener">{t}</a> <span class="muted url">{E(u)}</span>' if u else t
        sl.append(f'<li id="src-{E(s.get("id"))}">{link}</li>')
    hd["SOURCES"] = "".join(sl) or "<li>None yet.</li>"
    upd = content.get("updated") or ""
    hd["UPDATED"] = T(nice_time(upd)) if upd else "not given"
    hd["BUILT"] = T(nice_time(time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())))
    hd["DOMEANS"] = T(next((d["domes"].get("ans") for d in cfg["drones"] if d.get("domes")), ""))
    hd["CFG"] = json.dumps(cfg, separators=(",", ":")).replace("</", "<\\/")
    # Spark 5 Dec: "too much fucking data on that page no data just visuals". Every block keeps its pictures, 3D views, maps and
    # plots with a short label each; the tables, paragraphs and lists stay in content.json and the NOTES, off the page
    for k in ("BUMP", "NODES", "JOINTS", "ELEC", "TOPO", "CONQUEST"):
        hd[k] = visual_only(hd[k])
    cq = hd["CONQUEST"]
    hd["CONQUEST_BAND"] = (f'<section class="band" id="conquest"><div class="wrap"><h2>The Conquest</h2>{cq}</div></section>'
                           if cq.strip() else "")
    folds = [("overnight", "Overnight Scout pass", hd["OVERNIGHT"]), ("weight", "Weight", hd["WEIGHT"]), ("shape", "Scout shape", hd["SHAPE"]),
             ("sensors", "Sensors", hd["SENSORS"]), ("domes", "Old domes", hd["DOMES"]), ("pack", "Battery strap", hd["PACK"]),
             ("fixes", "Battery swap and motor mounts", hd["FIXES"]), ("coupons", "Fit-test coupons", hd["COUPONS"]),
             ("merged", "Short rods merged into printed bodies", hd["MERGED"]), ("materials", "Print materials", hd["MATERIALS"]),
             ("layers", "Print layers", hd["LAYERS"]), ("carbon", "Carbon tubes", hd["CARBON"]),
             ("changes", "What changed", f'<div class="cols">{hd["CHANGES"]}</div>'),
             ("innovations", "What is new", f'<div class="inn-grid">{hd["INNOV"]}</div>'),
             ("decisions", "Calls made along the way", f'<div class="inn-grid">{hd["DECISIONS"]}</div>'),
             ("size", "Could they be smaller?", hd["SIZE"]), ("wiring", "Wiring", f'<div class="cols">{hd["WIRING"]}</div>')]
    more = []
    for fid, title, body in folds:
        b = visual_only(body)
        if b.strip():
            more.append(f'<details class="more" id="{fid}"><summary><span class="mt">{T(title)}</span></summary><div class="mb">{b}</div></details>')
    hd["MORE"] = "".join(more)
    tpl = open(os.path.join(HERE, "template.html")).read()
    for k, v in hd.items():
        tpl = tpl.replace("{{" + k + "}}", v)
    left = re.findall(r"\{\{[A-Z]+\}\}", tpl)
    if left: log("  WARNING unfilled template keys:", left)
    tpl = tpl.replace("—", ", ")
    return tpl



# ---------------------------------------------------------------- visuals only (Spark 5 Dec: "no data just visuals")
VISUAL = ("img", "svg", "canvas", "video", "picture", "figure")
RAW = ("style", "script", "template")
HEADS = ("h2", "h3", "h4", "h5")


def short_label(s, words=8):
    """a short label: the text up to its first full stop, colon, semicolon or bracket, at most `words` words"""
    s = re.sub(r"\s+", " ", str(s or "")).strip()
    s = re.split(r"(?<=\w)[.:;](?:\s|$)|\s\(|\s[-\u2013]\s", s)[0].strip()
    w = s.split()
    return " ".join(w[:words])


def webp_uri(src, quality=82):
    """a PNG or JPEG data URI re-encoded as WebP, or the same URI when WebP is not smaller"""
    import io
    from PIL import Image
    try:
        raw = base64.b64decode(src.split(",", 1)[1])
        im = Image.open(io.BytesIO(raw))
        im = im.convert("RGBA" if im.mode in ("RGBA", "LA", "P") else "RGB")
        o = io.BytesIO(); im.save(o, "WEBP", quality=quality, method=6)
    except Exception:  # noqa: BLE001
        return src
    out = "data:image/webp;base64," + base64.b64encode(o.getvalue()).decode()
    return out if len(out) < len(src) else src


def visual_only(frag):
    """keep a block's pictures (img, svg, canvas, figure, 3D views) and a short label each; drop its paragraphs, tables, lists and
    loose text. A text block that holds a picture is replaced by the pictures it holds; a card left with no picture goes, title
    and all; headings and figure captions are cut to a short label"""
    if not frag or not str(frag).strip():
        return ""
    from bs4 import BeautifulSoup, Comment
    s = BeautifulSoup(str(frag), "html.parser")

    def alive(t):
        r = t
        while r.parent is not None: r = r.parent
        return r is s

    def vis(t):
        return getattr(t, "name", None) in VISUAL or (hasattr(t, "find") and t.find(VISUAL) is not None)

    def guarded(t):
        return t.find_parent(("figure", "svg") + RAW) is not None

    for t in s.find_all(["p", "table", "ul", "ol", "dl", "blockquote", "pre", "details"]):
        if not alive(t) or guarded(t): continue
        if not vis(t): t.decompose(); continue
        pics = []
        for v in t.find_all(VISUAL):
            a, inner = v.parent, False
            while a is not None and a is not t:
                if a.name in VISUAL: inner = True; break
                a = a.parent
            if not inner: pics.append(v)
        w = s.new_tag("div", attrs={"class": "pics"})
        for v in pics: w.append(v.extract())
        t.replace_with(w)
    for st in list(s.find_all(string=True)):
        if isinstance(st, Comment): st.extract(); continue
        if not st.strip(): continue
        if st.find_parent(("figure", "svg", "button", "label", "summary") + HEADS + RAW) is not None: continue
        st.replace_with("")
    for t in reversed(s.find_all(True)):
        if not alive(t) or guarded(t) or t.name in VISUAL + RAW + HEADS or vis(t): continue
        t.decompose()
    for h in s.find_all(HEADS):
        if not alive(h) or guarded(h): continue
        if h.parent is s:
            keep = False
            for sib in h.next_siblings:
                if getattr(sib, "name", None) in HEADS: break
                if vis(sib): keep = True; break
        else:
            keep = vis(h.parent)
        lab = short_label(re.split(r",\s*(?=\d)", h.get_text(" "))[0])
        if keep and lab: h.clear(); h.append(lab)
        else: h.decompose()
    for im in s.find_all("img"):                          # pictures as WebP when that is smaller (the page holds under 10 MB)
        if im.get("src", "").startswith(("data:image/png;base64,", "data:image/jpeg;base64,")): im["src"] = webp_uri(im["src"])
    for fc in s.find_all("figcaption"):
        bold = fc.find(("b", "strong"))                   # a print file's caption leads with its name in bold: that is the label
        txt = bold.get_text(" ") if bold is not None else fc.get_text(" ")
        lab = short_label(re.split(r",\s", txt)[0], 10)
        if lab: fc.clear(); fc.append(lab)
        else: fc.decompose()
    return str(s)


def visible_words(page):
    """the words a reader sees outside the pictures, labels and controls (the page check holds this low)"""
    from bs4 import BeautifulSoup
    s = BeautifulSoup(page, "html.parser")
    hide = {"tcnote", "undrawn", "lg-du-m", "lg-cu-m", "cdl", "dans", "dinfo"}
    for t in s.find_all(list(VISUAL + RAW) + list(HEADS) + ["h1", "button", "label", "summary", "nav", "footer", "title", "head"]): t.decompose()
    for t in s.find_all(True):
        if t.decomposed: continue
        cl = set(t.get("class") or [])
        if t.get("id") in hide or cl & {"lede", "ms", "small"} or t.get("hidden") is not None: t.decompose()
    return s.get_text(" ").split()


# ---------------------------------------------------------------- names (Spark 4 Dec: "lets rename the drones on the artifact page
# not as duet but as v2 and have current be v1"). Display text only: file paths, data keys and CSS classes stay lower case "duet",
# "current", "du", "cur". Electrical "current" (hover current, amps) and "Current orientation" (a dome study row) are left alone.
NAME_RULES = [
    (r"\b[Tt]he Duet version\b", "V2"), (r"\bDuet version\b", "Scout and Overseer V2"), (r"\b[Tt]he current designs\b", "V1"),
    (r"Spark(&#x27;|')s current designs", "V1, Spark\\1s current drones"),
    (r"The current Scout v5 and Overseer were", "Scout V1 and Overseer V1 (your current Scout v5 and Overseer) were"),
    (r"\b(Duet|V2) minus current\b", "V2 minus V1"),
    (r'\|\| "Current"\)', '|| "V1")'), (r'\? "V2" : "Current"\)', '? "V2" : "V1")'), (r'd\.n \+ " current"\)', 'd.n + " V1")'),
 (r"\b[Tt]he Duet(?=(&#x27;|'|\b))", "V2"), (r"\bDuet\b", "V2"),
    (r"\b[Yy]our current (design|drones?|Scout|Overseer)s?\b", "V1"), (r"\b[Tt]he current (design|drones?)\b", "V1"),
    (r"\bCurrent design\b", "V1"), (r"\bcurrent design\b", "V1"),
    (r'data-l="(Current|Yours)"', 'data-l="V1"'), (r">(Current|Yours|yours)<", ">V1<"), (r">Current, grey ghost", ">V1, grey ghost"),
    (r"\bcurrent (against|vs\.?|and|or) V2\b", r"V1 \1 V2"), (r"\bV2 (against|vs\.?|and|or) (the )?current\b", r"V2 \1 V1"),
    (r"\((yours|Yours) ", "(V1 "), (r"\b[Yy]ours: ", "V1: "), (r"\bYours (?=\d)", "V1 "),
    (r"\bgrey for current\b", "grey for V1"), (r"\bthe current one\b", "V1"),
    (r"\b(?<!cart is )(?<!nothing of )yours\b", "V1&#x27;s"),                 # last: the specific "yours" forms go first
]


def drone_names(page):
    """rename the drones for display: the new designs are V2, Spark's current drones V1"""
    import re as _re
    for a, b in NAME_RULES: page = _re.sub(a, b, page)
    return page

# ---------------------------------------------------------------- checks
ALLOWED_HOSTS = {"cdnjs.cloudflare.com", "cdn.jsdelivr.net", "fonts.googleapis.com", "fonts.gstatic.com"}


def check(site=None):
    """Every JSON parses, the inline script passes node --check, only allowed hosts are loaded, no em dash, sizes."""
    import subprocess, shutil, tempfile
    site = site or SITE
    ok = True
    page = open(os.path.join(site, "index.html"), encoding="utf-8").read()
    for fn in sorted(os.listdir(os.path.join(site, "data"))):
        try: dj = json.load(open(os.path.join(site, "data", fn)))
        except Exception as e: ok = False; log(f"  FAIL data/{fn} does not parse: {e}"); continue  # noqa: BLE001
        # a Duet drone that lost meshes is a broken page, not a smaller one (4 Dec: v22 shipped with most parts missing)
        miss = [u["name"] for u in (dj.get("undrawn") or []) if isinstance(dj, dict) and str(u.get("why", "")).startswith("mesh file missing")]
        if fn.endswith("_duet.json") and miss: ok = False; log(f"  FAIL data/{fn}: {len(miss)} parts have no mesh file ({', '.join(miss[:6])})")
        elif miss: log(f"  note data/{fn}: {len(miss)} parts have no mesh file")
    cfgm = re.search(r'<script type="application/json" id="cfg">(.*?)</script>', page, re.S)
    try:
        cfg = json.loads(cfgm.group(1))
        for d in cfg["drones"]:
            for v in (d["v"] or {}).values():
                if v and not os.path.exists(os.path.join(site, v["f"].split("?")[0])): ok = False; log(f"  FAIL cfg points at a missing {v['f']}")
            dm = d.get("domes")
            v2 = bumper_set(d["k"])                       # a drone with V2 print files must show them (no domes_none skip)
            if d["v"].get("duet") and not dm and (v2 or not d.get("domes_none")): ok = False; log(f"  FAIL {d['k']}: no domes viewer data")
            elif not dm: log(f"  ok   {d['k']} domes viewer: none ({d.get('domes_none')})")
            if dm:
                lost, shapes, nb, inside = [], set(), 0, []
                for k in dm["order"]:
                    it = dm["items"].get(k) or {}
                    fp = os.path.join(site, str(it.get("f", "")).split("?")[0])
                    if not it.get("f") or not os.path.isfile(fp): lost.append(f"{k} (no file)"); continue
                    dd = json.load(open(fp))
                    sp = dd.get("sparse") or {}
                    hexd = dd.get("law") == "hex"
                    gone = [p for p in (BUMP_NEED if hexd else DOME_NEED) if p not in dd.get("parts", {})]
                    if hexd and v2 and v2[dd.get("g")]["plate"] and not all(p in dd.get("parts", {}) for p in ("plate", "plate_half", "plate_cut")):
                        gone.append("plate")
                    sl = sp.get("L") or []
                    if len(sl) != dd.get("layers") or not any(sl): gone.append("sparse layers")
                    if any(not sp.get(f) for f in ("lh", "w", "q", "bb") + (("zones",) if hexd else ("s",))): gone.append("sparse fields")
                    if hexd and (len(sp.get("Z") or []) != len(sl) or any(len(a) != len(b) for a, b in zip(sp.get("Z") or [], sl))):
                        gone.append("sparse zones")
                    if hexd and k.startswith("T") != (dd.get("g") == "top"): gone.append("ring")
                    if hexd and not dd.get("hw"): gone.append("hardware")
                    if gone or k not in dd.get("keys", []) or it.get("mx") not in (1, -1): lost.append(f"{k} ({', '.join(gone) or 'keys or mx'})")
                    if fp in shapes: continue
                    shapes.add(fp); nb += os.path.getsize(fp)
                    if hexd and not gone:                 # the hex inside: walls meshed from the page's own loops, lines on the cut
                        try:
                            from . import domecut as DC
                        except ImportError:
                            import domecut as DC
                        loops = [[np.frombuffer(base64.b64decode(b), "<i2").astype(int).tolist() for b in layer] for layer in sl]
                        hv, hf = DC.hex_mesh(dict(sp, loops=loops, zl=sp["Z"]))
                        za = dd.get("zones_mm2") or []
                        cover = [z["infill"] / z["sparse"] for z in za if z.get("sparse", 0) > 1]
                        want = [2 * sp["w"] / zn["D"] for zn, z in zip(sp["zones"], za) if z.get("sparse", 0) > 1]
                        bad = (len(hf) < 300 or not dd["cut_mm2"].get("infill") or not cover
                               or any(abs(c - w) > 0.06 for c, w in zip(cover, want)))
                        inside.append(f"{dd['g']} {len(hf)} wall tris, cut lines " + "/".join(f"{c * 100:.0f} %" for c in cover))
                        if bad: lost.append(f"{k} (hex inside: {inside[-1]})")
                if lost or dm.get("missing") or not dm.get("ans"):
                    ok = False; log(f"  FAIL {d['k']} domes viewer: {lost} not drawn, not exported {dm.get('missing')}, answer line {'set' if dm.get('ans') else 'missing'}")
                else: log(f"  ok   {d['k']} domes viewer: {len(dm['order'])} {'V2 bumpers' if inside else 'domes'} in {len(shapes)} shapes, "
                          f"each whole and cut with its inside{' (' + '; '.join(inside) + ')' if inside else ''}, {nb / 1024:.0f} KB")
                if v2 and not inside: ok = False; log(f"  FAIL {d['k']} domes viewer: V2 print files exist but the viewer shows no hex bumper")
            ld = d.get("load")
            if d["v"].get("duet") and not ld: ok = False; log(f"  FAIL {d['k']}: no load view data")
            if ld:
                bad = [m["n"] for m in ld["m"] if len(m["e"]) != 6 or not (ld["min"] <= m["u"] <= ld["max"])]
                if bad or not ld["min"] < ld["max"]: ok = False; log(f"  FAIL {d['k']} load view: range or rods off ({bad[:5]})")
                else: log(f"  ok   {d['k']} load view: {len(ld['m'])} rods, range {ld['min']} to {ld['max']}")
    except Exception as e: ok = False; log(f"  FAIL inline cfg JSON: {e}")  # noqa: BLE001
    scripts = re.findall(r"<script>(.*?)</script>", page, re.S)
    node = shutil.which("node")
    if node and scripts:
        with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as t: t.write("\n;\n".join(scripts)); tp = t.name
        r = subprocess.run([node, "--check", tp], capture_output=True, text=True); os.unlink(tp)
        if r.returncode: ok = False; log("  FAIL node --check:\n" + r.stderr[-1500:])
        else: log("  ok   inline script passes node --check")
    else:
        log("  skip node --check (node not found)")
    loaded = re.findall(r'<script[^>]+src="([^"]+)"', page) + re.findall(r'<link[^>]+href="([^"]+)"', page) \
        + re.findall(r'<img[^>]+src="([^"]+)"', page) + re.findall(r'url\((?:["\']?)(https?://[^)"\']+)', page) \
        + re.findall(r'fetch\(\s*["\'](https?://[^"\']+)', page)
    hosts = {re.sub(r"^https?://([^/]+).*$", r"\1", u) for u in loaded if re.match(r"^(https?:)?//", u)}
    bad = hosts - ALLOWED_HOSTS
    if bad: ok = False; log(f"  FAIL loads from hosts outside the allow list: {sorted(bad)}")
    else: log(f"  ok   loads only from {sorted(hosts)}")
    if "\u2014" in page: ok = False; log("  FAIL an em dash is in the page")
    if re.search(r"\{\{[A-Z]+\}\}", page): ok = False; log("  FAIL unfilled template key")
    vw = visible_words(page)                              # Spark 5 Dec: no data on the page, just visuals and short labels
    if len(vw) > 250: ok = False; log(f"  FAIL {len(vw)} words of text outside the pictures (visuals only: at most 250): {' '.join(vw[:40])}")
    else: log(f"  ok   {len(vw)} words of text outside the pictures and their labels")
    total = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(site) for f in fs)
    if total >= 10 * 2 ** 20: ok = False
    log(f"  {'ok  ' if total < 10 * 2 ** 20 else 'FAIL'} site total {total / 2 ** 20:.2f} MB (under 10 MB)")
    log("check: " + ("PASS" if ok else "FAIL"))
    return ok


# ---------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--budget", type=int, default=110000, help="triangles per drone version")
    ap.add_argument("--jobs", type=int, default=max(1, min(4, os.cpu_count() or 1)))
    ap.add_argument("--no-cache", action="store_true")
    a = ap.parse_args(argv)
    t0 = time.time()
    os.makedirs(DATA, exist_ok=True)
    metrics, p1 = load_or_placeholder(os.path.join(HERE, "metrics.json"), PLACE_METRICS)
    content, p2 = load_or_placeholder(os.path.join(HERE, "content.json"), PLACE_CONTENT)
    problems = [p for p in (p1, p2) if p]
    mans, cur_mans, loads = {}, {}, {}
    cfg = {"groups": [{"k": k, "n": n} for k, n in GROUPS], "drones": []}
    written = []
    for d in DRONES:
        entry = {"k": d["key"], "n": (content.get("drones") or {}).get(d["key"], {}).get("name") or d["name"], "v": {}}
        versions = [("duet", d["duet"]), ("current", d["current"])] + ([("conquest", d["conquest"])] if d.get("conquest") else [])
        for version, path in versions:
            if version == "conquest" and not CONQUEST_SHOWN:
                log(f"  {d['key']}_conquest: drawn, solid check not passed yet, no tab"); continue
            if version == "conquest" and not os.path.exists(path):
                log(f"  {d['key']}_conquest: not built yet, no tab ({path})"); continue
            if not os.path.exists(path):
                log(f"  {d['key']}_{version}: manifest not found, skipped ({path})")
                entry["v"][version] = None
                if version == "duet": problems.append(f"The Duet {d['name']} is not built yet; the viewer shows its current design only.")
                continue
            try:
                man, data, fn = export_version(d, version, path, a.budget, a.jobs, not a.no_cache)
            except Exception as e:  # noqa: BLE001
                log(f"  {d['key']}_{version}: FAILED {e!r}")
                entry["v"][version] = None; problems.append(f"{d['name']} {version}: mesh export failed.")
                continue
            if version != "conquest": (mans if version == "duet" else cur_mans)[d["key"]] = man
            if version == "duet" and man.get("_grown"): entry["grown"] = man["_grown"]
            if version == "duet":
                L = loads[d["key"]] = loads_file(d["key"])
                lc = load_cfg(L)
                if lc:
                    names = {q["name"] for q in data["parts"]}
                    lost = [n for n in list(lc["p"]) + list(lc["d"]) if n not in names]
                    if lost: log(f"  load view: {len(lost)} loaded parts not in the {d['name']} meshes ({', '.join(lost[:6])})")
                    entry["load"] = lc
                    log(f"  load view: {d['name']} {len(lc['m'])} rods, {len(lc['p'])} printed parts, {len(lc['d'])} domes, "
                        f"range {lc['min']} to {lc['max']}" + (" (STALE)" if lc["stale"] else ""))
                bs = bumper_set(d["key"])                  # the V2 bumpers' print files, when this drone has them
                try:
                    dx = (export_bumpers(d, man, bs, a.jobs, not a.no_cache) if bs
                          else export_domes(d, man, path, a.jobs, not a.no_cache))
                except Exception as e:  # noqa: BLE001
                    dx = None; log(f"  {d['key']}_dome_*: FAILED {e!r}"); problems.append(f"{d['name']} bumpers viewer: export failed.")
                if dx:
                    dfiles, dfns, dmiss = dx
                    if bs:
                        entry["domes"] = dict(bumper_info(d, man, L, dfiles, bs), missing=dmiss)
                    elif not dfiles and dmiss and all(not str(m).endswith(")") for m in dmiss):
                        # every bumper has its mesh but no gyroid-dome data or centre screw: the V2 hex-column bumpers (4 Dec),
                        # which the domes viewer's gyroid cut would misdraw; their own cards show each one cut through
                        entry["domes_none"] = ("This drone's V2 bumpers are hex columns held by two M3 each, not gyroid domes; "
                                               "the V2 bumpers cards show each one cut through.")
                        log(f"  {d['key']}_dome_*: none drawn, {len(dmiss)} bumpers are hex columns (the V2 bumpers cards)")
                    else:
                        entry["domes"] = dict(dome_info(d, man, L, dfiles), missing=dmiss)
                    written += dfns
            sha = hashlib.sha1(open(fn, "rb").read()).hexdigest()[:10]       # cache-buster: a republish never shows stale meshes
            entry["v"][version] = {"f": "data/" + os.path.basename(fn) + "?v=" + sha, "b": os.path.getsize(fn), "mass": data["mass_g"],
                                   "label": (d["current_label"] if version == "current" else (data.get("label") or d["conquest_label"]) if version == "conquest"
                                             else f"{d['name']} V2"),
                                   "nt": data["ntris"]}
            written.append(fn)
        cfg["drones"].append(entry)
    page = drone_names(render(metrics, content, mans, cur_mans, cfg, problems, loads))
    out = os.path.join(SITE, "index.html")
    with open(out, "w") as f: f.write(page)
    written.insert(0, out)
    # stale data files from an earlier build of a drone that is now missing are left alone but listed
    log("\nfiles:")
    total = 0
    for fn in written:
        s = os.path.getsize(fn); total += s
        log(f"  {s / 1024:9.1f} KB  {os.path.relpath(fn, REPO)}")
    for fn in sorted(os.listdir(DATA)):
        p = os.path.join(DATA, fn)
        if p not in written: log(f"  {os.path.getsize(p) / 1024:9.1f} KB  {os.path.relpath(p, REPO)}  (not written by this build)")
    log(f"  {total / 1024 / 1024:9.2f} MB  total written, {time.time() - t0:.0f} s\n")
    return 0 if check() else 1


if __name__ == "__main__":
    sys.exit(main())
