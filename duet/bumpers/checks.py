"""Geometry and print checks for each bumper concept (duet/bumpers/study.py gives the crush, mass and T4 side).

- size: the drone's outline (every cage rod, node and bumper) and how far it grows past the bare cage.
- cage first: how far every prop and sensor point sits inside the convex hull of the cage with these bumpers (>= 3 mm, the
  repo's DEFAULT). The Overseer's L2 sits outside the cage by design (its field), so it is left out. A camera is a field
  sensor: the Hard rules hold it to cage first outside its field (a wall square on its lens, inside the frame it sees, is
  the exception), so it gets both numbers, all round (inside_hull_mm) and outside its field (outside_field_mm).
- first hit: a flat wall from 2000 directions: does it meet a bumper with >= 3 mm of crush before anything hard (a rod, a
  collar, a hub, a boss), a bumper with less (its rim, a boot sleeve), or something hard first.
- print: each representative bumper as printed (foot on the bed, crown up): solid check (nox/solid_check.py), overhang area
  past 45 deg, fits the A1 mini's 180 bed, its walls (the solid check's erosion), and its side section on the node.
"""
import json, os, subprocess, sys
import numpy as np
import trimesh
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.bumpers import drones as DR  # noqa: E402
from duet.lib import bumper as BU, geom as G  # noqa: E402

REPO = DR.ROOT
SKIP_HARD = ("dome", "tip")
# camera fields: (yaw, pitch deg of the optical axis, horizontal and vertical field deg). Overseer: DECXIN 2633V2 frame
# 89 x 73, 10 deg down (duet/overseer/design.py CAM_HF, CAM_VF, cams_v5); Scout: the Arducam's 30 deg half-angle cone
# looking forward (duet/scout/design.py, its field check)
FIELDS = {"camera left": (60.0, -10.0, 89.0, 73.0), "camera right": (-60.0, -10.0, 89.0, 73.0),
          "camera rear": (180.0, -10.0, 89.0, 73.0), "camera Arducam 12MP (metal case)": (0.0, 0.0, 60.0, 60.0)}


def in_field(n, nm):
    """True for each unit normal n (rows) that points into the camera's field (a wall from there meets its lens first)"""
    yaw, pit, hf, vf = FIELDS[nm]
    y, q = np.radians(yaw), np.radians(pit)
    a = np.array([np.cos(q) * np.cos(y), np.cos(q) * np.sin(y), np.sin(q)])
    sd = np.cross([0.0, 0.0, 1.0], a); sd /= np.linalg.norm(sd); up = np.cross(a, sd)
    z = n @ a
    zz = np.where(z > 1e-6, z, 1.0)
    return (z > 1e-6) & (np.abs(n @ sd) / zz <= np.tan(np.radians(hf / 2))) & (np.abs(n @ up) / zz <= np.tan(np.radians(vf / 2)))


def _mesh(p):
    f = p.get("mesh")
    if not f:
        return None
    if not os.path.exists(f) and "/duet/" in f:
        f = REPO + f[f.rindex("/duet/"):]
    if not os.path.exists(f):
        return None
    m = trimesh.load(f, force="mesh")
    if p.get("pose") is not None and not isinstance(p.get("pose"), dict):
        m.apply_transform(np.asarray(p["pose"], float))
    return m


def fib(n=2000):
    k = np.arange(n) + 0.5
    ph = np.arccos(1 - 2 * k / n); th = np.pi * (1 + 5 ** 0.5) * k
    return np.stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)], 1)


def base_points(D):
    """hard cage points that no concept changes: every cage part but the bumpered nodes and the domes (rods, other nodes),
    and the props and sensors to keep inside"""
    bumpered = {f"node {n}" for n in D["nodes"]}
    hard, keep = [], {}
    for p in D["A"]["parts"]:
        nm = p["name"]
        if p.get("role") == "cage":
            if nm.lower().startswith(SKIP_HARD) or nm in bumpered:
                continue
            m = _mesh(p)
            if m is not None:
                hard.append(m.vertices[:: max(1, len(m.vertices) // 4000)])
        lo = nm.lower()
        if lo.startswith("prop ") or lo.startswith("camera"):
            m = _mesh(p)
            if m is not None:
                keep[nm] = m.vertices[:: max(1, len(m.vertices) // 3000)]
    return np.vstack(hard), keep


def concept_points(D, rule, per_node=False):
    soft, hard, own = [], [], []
    for n, nd in D["nodes"].items():
        sp = rule(D, nd)
        soft.append(BU.outer_points(nd, sp, 1500))
        own.append(len(soft[-1]))
        nb = BU.node_body(nd)
        s = BU.seat(nd, sp)
        if s is not None:
            nb = G.union([nb, s])
        v = np.asarray(G.to_trimesh(nb).vertices)
        hard.append(nd["p"] + v @ nd["Rm"].T)
        own[-1] = (own[-1], len(v), nd)
        if sp.get("sleeves"):
            for d, c, s1 in nd["collars"]:
                if s1 > sp["R"] - 1.0:
                    t = np.linspace(sp["R"] - 2.0, s1 - 0.5, 8); a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
                    e1 = np.cross(d, [0.3, 0.5, 0.8]); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
                    P = (t[:, None, None] * d + (c + BU.GAP + 2.0) * (np.cos(a)[None, :, None] * e1 + np.sin(a)[None, :, None] * e2))
                    soft.append(nd["p"] + P.reshape(-1, 3) @ nd["Rm"].T)
    if per_node:
        return soft, hard, own
    return np.vstack(soft), np.vstack(hard)


def geometry(D, rule, base=None):
    hard0, keep = base or base_points(D)
    softs, hards, own = concept_points(D, rule, per_node=True)
    soft, hard = np.vstack(softs), np.vstack(hards)
    allp = np.vstack([hard0, hard, soft])
    hull = ConvexHull(allp)
    Aeq, b = hull.equations[:, :3], hull.equations[:, 3]
    margins, field = {}, {}
    for nm, V in keep.items():
        if "l2" in nm.lower():
            continue
        dV = V @ Aeq.T + b
        margins[nm] = round(float(np.min(-dV.max(axis=1))), 2)
        if nm in FIELDS:
            out = ~in_field(Aeq, nm)
            field[nm] = round(float(np.min(-dV[:, out].max(axis=1))), 2)
    cf = {k: field.get(k, v) for k, v in margins.items()}
    lo, hi = allp.min(0), allp.max(0)
    lo0, hi0 = np.vstack([hard0, hard]).min(0), np.vstack([hard0, hard]).max(0)
    dirs = fib(2000)
    hs = (soft @ dirs.T).max(0)
    hh = (np.vstack([hard0, hard]) @ dirs.T).max(0)
    mg = hs - hh
    # where the wall first touches: which bumper, how far off its axis (crown, cap, rim), and the crush depth it has there
    # before its own node (hub, collars, boss) is reached along the wall's normal
    nb = len(own)
    hsk = np.stack([(softs[k][:own[k][0]] @ dirs.T).max(0) for k in range(nb)])
    hhk = np.stack([(hards[k] @ dirs.T).max(0) for k in range(nb)])
    win = hsk.argmax(0)
    depth = hsk[win, np.arange(len(dirs))] - hhk[win, np.arange(len(dirs))]
    off = np.degrees(np.arccos(np.clip([-(own[k][2]["axis"] @ -dirs[i]) for i, k in enumerate(win)], -1, 1)))
    first = mg > 0
    hit = dict(crown_lt30_pct=round(float(np.mean(first & (off < 30))) * 100, 1),
               cap_30_60_pct=round(float(np.mean(first & (off >= 30) & (off < 60))) * 100, 1),
               rim_ge60_pct=round(float(np.mean(first & (off >= 60))) * 100, 1),
               depth_ge3_pct=round(float(np.mean(first & (depth >= 3.0))) * 100, 1),
               depth_mean_mm=round(float(np.mean(depth[first])), 1), depth_min_mm=round(float(np.min(depth[first])), 1))
    return dict(size_mm=np.round(hi - lo, 1).tolist(), past_bare_cage_mm=np.round((hi - lo) - (hi0 - lo0), 1).tolist(),
                inside_hull_mm=margins, outside_field_mm=field,
                cage_first_min_mm=round(min(cf.values()), 2) if cf else None,
                cage_first_all_round_min_mm=round(min(margins.values()), 2) if margins else None,
                first_hit=dict(bumper_3mm_pct=round(float(np.mean(mg >= 3.0)) * 100, 1),
                               bumper_thin_pct=round(float(np.mean((mg > 0) & (mg < 3.0))) * 100, 1),
                               hard_first_pct=round(float(np.mean(mg <= 0)) * 100, 1),
                               side_band_3mm_pct=round(float(np.mean(mg[np.abs(dirs[:, 2]) < 0.5] >= 3.0)) * 100, 1)),
                lands=hit)


def solid_check(path):
    r = subprocess.run([sys.executable, os.path.join(REPO, "nox", "solid_check.py"), path], capture_output=True, text=True,
                       cwd=REPO, timeout=300)
    txt = (r.stdout + r.stderr).strip()
    verdict = "PASS" if "PASS" in txt and "FAIL" not in txt else "FAIL"
    return verdict, txt.splitlines()[-1][:200] if txt else ""


def printed(nd, sp, path):
    """the bumper as printed: foot on the bed, crown up (local +z), saved; solid check, overhang, bed fit"""
    m = BU.solid(nd, sp)
    tm = G.to_trimesh(m)
    tm.apply_translation([0, 0, -tm.bounds[0][2]])
    tm.export(path)
    n = tm.face_normals; a = tm.area_faces
    zc = tm.triangles_center[:, 2]
    over = (n[:, 2] < -0.74) & (zc > 0.3)          # past 45 deg (47.7: the tessellation of a 45 deg cone)
    v, line = solid_check(path)
    ext = tm.bounds[1] - tm.bounds[0]
    return dict(file=os.path.relpath(path, REPO), solid_check=v, solid_check_line=line,
                overhang_past_45_mm2=round(float(a[over].sum()), 1), supports=bool(a[over].sum() > 20.0),
                extent_mm=np.round(ext, 1).tolist(), fits_bed=bool(ext.max() <= 180.0),
                print_min_E=print_minutes(BU.mass(nd, sp, m), ext[2], sp["mat"]))


def print_minutes(mass_g, height_mm, mat="tpu"):
    """E: extruded volume at about 1.2 mm3/s (TPU at 20 to 30 mm/s; PCTG 4) plus 3 s a 0.2 mm layer and 2 min to start"""
    rate = 1.2 if mat == "tpu" else 4.0
    return round(mass_g / 1.2e-3 / rate / 60.0 + height_mm / 0.2 * 3.0 / 60.0 + 2.0, 0)
