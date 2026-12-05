"""T8 printability of every printed part in a manifest, on the Bambu A1 mini (180 x 180 x 180).

Printed: the part's own "printed" flag; else a printable material (pctg / petg / tpu ...) on a part whose role is not bought
(cage nodes and drawn structure included; carbon, bought boards and the pack are not).
Per distinct mesh file (sha256; a part used twice, or mirrored by its pose, is one file):
  orientation   CLAUDE.md: largest flat face down. Flat faces = coplanar facet clusters >= 20 mm2 (tools/prepare_part.py
                candidates); the largest is put on the bed, then turned about z to the smallest footprint (min-area rectangle of
                the plan hull). Fits = footprint <= 180 x 180 and height <= 180 (also reported against the repo's 176 bed margin,
                prepare_part BED - 4). If the largest face does not fit, the next faces by area are tried and the first that
                fits is reported (largest_face_fits false).
  overhang      down-facing faces with the normal within 45 deg of straight down (steeper than 45 deg from vertical) and not on
                the bed (lowest vertex > 0.05 mm up): their area, mm2 (M); also at the repo's 40 deg (prepare_part).
  support       E: the overhang faces' plan area x their height over the bed x 0.15 (tree support fill) as a volume.
  mass          mesh volume x density (PCTG 1.23, PETG 1.27, TPU 1.21 g/cm3) (M), beside the manifest's mass_g.
  time          E: (part volume + support volume) / 4.0 mm3/s (an average solid-volume rate at Spark's 0.12 mm PCTG profile,
                walls and travel included: about 14.4 cm3/h, 17.7 g/h of PCTG) + 6 min a print for heating and levelling. E.
  solid check   the repo's tools/solid_check.py (from the scratch copy) at its default pitch 0.25 and erosion 0.9, on the file as
                written, in its own process (its memory is ~40 bytes a grid cell: a part whose grid would need more than
                --solid-max-gb is put in its print orientation first, and skipped with the GB it needs if still too big).
                Cached by mesh sha256 in duet/results/solid_cache.json. The repo's stored verdict for the part's print mesh
                (parts/<p>/result.json solid_ok or print.json make.solid.ok) is reported beside it, with a note when the
                manifest's mesh is the decimated viewing copy (not the print file).
Counts: printed instances, distinct files, distinct prints (file x mirror), bought parts. Carbon cuts: from a frame JSON's carbon
members (node to node, C) if given, else every carbon mesh split into its pieces, each piece's length on its principal axis (M).
python3 duet/tests/printability.py <assembly.json> [--overlay o.json] [--frame f.json] [--out res.json] [--no-solid] [--jobs 2]
"""
import argparse, json, math, os, sys, time
import threading
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import trimesh

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mesh_common as mc  # noqa: E402

BED, ZMAX, BED_REPO = 180.0, 180.0, 176.0
RATE_MM3_S, PLATE_MIN, SUPPORT_FILL = 4.0, 6.0, 0.15
CACHE = os.path.join(mc.DUET, "results", "solid_cache.json")
LOCK = threading.Lock()


def rot_to_down(n):
    """rotation taking unit vector n onto -z (tools/prepare_part.py)"""
    n = np.array(n, float); n /= np.linalg.norm(n); t = np.array([0, 0, -1.0])
    v = np.cross(n, t); c = float(np.dot(n, t))
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1, -1, -1.0])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


def flat_faces(m, min_area=20.0):
    """coplanar facet clusters (plus single big triangles) as (normal, area), largest first, one per normal"""
    cands = [(m.face_normals[f[0]], float(m.area_faces[f].sum())) for f in m.facets]
    big = np.nonzero(m.area_faces >= min_area)[0]
    infacet = np.zeros(len(m.faces), bool)
    for f in m.facets:
        infacet[f] = True
    cands += [(m.face_normals[i], float(m.area_faces[i])) for i in big if not infacet[i]]
    cands.sort(key=lambda x: -x[1]); out = []
    for nv, a in cands:
        if a < min_area:
            break
        if any(np.dot(nv, s) > 0.9999 for s, _ in out):
            continue
        out.append((nv, a))
    return out


def min_rect(xy):
    """smallest-area rectangle round 2D points: (angle, w, h) with w >= h"""
    from scipy.spatial import ConvexHull
    try:
        H = xy[ConvexHull(xy).vertices]
    except Exception:
        H = xy
    best = None
    for i in range(len(H)):
        e = H[(i + 1) % len(H)] - H[i]; L = np.linalg.norm(e)
        if L < 1e-9:
            continue
        a = math.atan2(e[1], e[0]); c, s = math.cos(-a), math.sin(-a)
        q = H @ np.array([[c, s], [-s, c]])
        w, h = np.ptp(q[:, 0]), np.ptp(q[:, 1])
        if best is None or w * h < best[1] * best[2]:
            best = (-a, w, h)
    a, w, h = best
    return (a, w, h) if w >= h else (a + math.pi / 2, h, w)


def place(m, nv):
    """the mesh with face normal nv on the bed (z 0), turned to its smallest footprint, centred on the bed"""
    R = rot_to_down(nv); V = m.vertices @ R.T
    a, w, h = min_rect(V[:, :2]); c, s = math.cos(a), math.sin(a)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]); V = V @ Rz.T
    V = V - [V[:, 0].min(), V[:, 1].min(), V[:, 2].min()]
    T = np.eye(4); T[:3, :3] = Rz @ R
    return trimesh.Trimesh(V, m.faces, process=False), T


def overhang(m, angle_deg):
    n = m.face_normals; low = m.triangles[:, :, 2].min(axis=1)
    sel = (n[:, 2] < -math.cos(math.radians(angle_deg))) & (low > 0.05)
    plan = m.area_faces[sel] * np.abs(n[sel, 2]); hgt = m.triangles[sel][:, :, 2].mean(axis=1)
    return float(m.area_faces[sel].sum()), float((plan * hgt).sum())


def orient(m):
    cands = flat_faces(m)
    if not cands:
        cands = [(np.array([0, 0, -1.0]), 0.0)]
    rows = []
    for k, (nv, a) in enumerate(cands[:12]):
        pm, T = place(m, nv); ext = pm.extents
        fits = bool(ext[0] <= BED and ext[1] <= BED and ext[2] <= ZMAX)
        rows.append(dict(k=k, normal=np.round(nv, 4).tolist(), face_mm2=round(a, 1), extents=np.round(ext, 1).tolist(), fits=fits,
                         fits_repo_margin=bool(max(ext[0], ext[1]) <= BED_REPO and ext[2] <= ZMAX), mesh=pm, T=T))
        if k == 0 and fits:
            break
    first = rows[0]; chosen = first if first["fits"] else next((r for r in rows if r["fits"]), first)
    return chosen, first


def mesh_cells(ext, pitch=0.25):
    return float(np.prod(np.ceil((np.asarray(ext) + 4 * pitch) / pitch)))


SOLID_CODE = r"""
import sys, json, numpy as np, trimesh
from solid_check import solid_check
m = trimesh.load(sys.argv[1], force="mesh")
T = json.loads(sys.argv[2])
if T is not None:
    m.apply_transform(np.asarray(T))
ok, info = solid_check(m)
keep = {k: info.get(k) for k in ("bodies_plain", "specks_plain", "bodies_eroded", "sealed_voids", "inner_shells", "necks", "drawn_not_in_main", "thin_walls", "acute_edges")}
print("RESULT " + json.dumps(dict(ok=bool(ok), info=keep), default=float))
"""


def solid(path, sha, T=None, cache=None, timeout=5400):
    key = f"{sha}|0.25|{'raw' if T is None else 'oriented'}"
    if cache is not None and key in cache:
        return dict(cache[key], cached=True)
    t = time.time()
    try:
        r = mc.run_py(["-c", SOLID_CODE, path, json.dumps(None if T is None else np.asarray(T).tolist())], timeout=timeout)
        line = [l for l in r.stdout.splitlines() if l.startswith("RESULT ")]
        res = json.loads(line[-1][7:]) if line else dict(ok=None, error=(r.stderr or r.stdout)[-400:])
    except Exception as e:
        res = dict(ok=None, error=str(e)[-400:])
    res["seconds"] = round(time.time() - t, 1); res["frame"] = "file" if T is None else "print orientation"
    if cache is not None and res.get("ok") is not None:
        cache[key] = res
    return res


def stored_verdict(mesh_path, sha_full):
    """the repo's own solid verdict for this part's print mesh, if the mesh lives in parts/<p>/"""
    d = os.path.dirname(mesh_path); p = os.path.basename(d)
    if os.path.basename(d) == "as_printed":
        d = os.path.dirname(d); p = os.path.basename(d)
    out = dict(part_dir=p)
    rj, pj = os.path.join(d, "result.json"), os.path.join(d, "print.json")
    if os.path.exists(rj):
        r = json.load(open(rj)); ps = r.get("print_stl") or {}
        out.update(source="result.json solid_ok", ok=r.get("solid_ok"), print_sha256=ps.get("sha256", "")[:16],
                   view_sha256=(ps.get("view_sha256") or "")[:16], print_faces=ps.get("faces"))
    elif os.path.exists(pj):
        r = json.load(open(pj)); ps = r.get("print_stl") or {}; s = (r.get("make") or {}).get("solid") or {}
        out.update(source="print.json make.solid.ok", ok=s.get("ok"), print_sha256=ps.get("sha256", "")[:16],
                   view_sha256=(ps.get("view_sha256") or "")[:16], print_faces=ps.get("faces"), checked_file=s.get("file"))
    else:
        return None
    vs = out.get("view_sha256"); pr = out.get("print_sha256")
    out["manifest_mesh_is"] = ("the print mesh" if pr and sha_full.startswith(pr) else "the decimated viewing mesh" if vs and sha_full.startswith(vs) and vs != pr
                               else "unknown")
    return out


def carbon_cuts(M, frame=None):
    if frame:
        F = json.load(open(frame)) if isinstance(frame, str) else frame
        N = np.asarray(F["nodes"], float); L = []
        for m in F["members"]:
            sec = F["sections"][m["section"]]
            if str(sec.get("material", "")).lower().startswith("carbon") or str(sec.get("material", "")).lower() == "cf":
                L.append((round(float(np.linalg.norm(N[m["i"]] - N[m["j"]])), 1), m["section"]))
        return dict(source="frame members node to node (C)", count=len(L), total_m=round(sum(l for l, _ in L) / 1e3, 3),
                    by_section={s: dict(count=sum(1 for _, q in L if q == s), total_m=round(sum(l for l, q in L if q == s) / 1e3, 3)) for s in {q for _, q in L}},
                    longest_mm=max((l for l, _ in L), default=0), shortest_mm=min((l for l, _ in L), default=0))
    L = []; per = {}
    for p in M["parts"]:
        if not mc.is_carbon(p) or ("mesh" not in p):
            continue
        m = mc.load_mesh(p, posed=False); rows = []
        for piece in m.split(only_watertight=False):
            V = piece.vertices; c = V.mean(0); _, U = np.linalg.eigh(np.cov((V - c).T)); s = (V - c) @ U[:, -1]
            d = 2 * float(np.max(np.linalg.norm((V - c) - np.outer(s, U[:, -1]), axis=1)))
            rows.append((round(float(np.ptp(s)), 1), round(d, 1)))
        per[p.get("id") or p["name"]] = dict(count=len(rows), total_m=round(sum(r[0] for r in rows) / 1e3, 3),
                                             diameters_mm=sorted({r[1] for r in rows}))
        L += rows
    return dict(source="carbon meshes split into pieces, length on each piece's axis (M)", count=len(L), total_m=round(sum(l for l, _ in L) / 1e3, 3),
                longest_mm=max((l for l, _ in L), default=0), shortest_mm=min((l for l, _ in L), default=0), per_part=per)


def run(manifest, overlay=None, frame=None, do_solid=True, jobs=2, solid_max_gb=5.0, log=print):
    mc.repo_tools()
    M, info = mc.load_manifest(manifest, overlay) if isinstance(manifest, str) else (manifest, dict(manifest="dict"))
    t0 = time.time()
    parts = M["parts"]
    printed = [p for p in parts if mc.is_printed(p)]
    cache = json.load(open(CACHE)) if os.path.exists(CACHE) else {}
    files = {}                                                         # sha -> analysis
    inst = []
    for p in printed:
        if "mesh" not in p:
            inst.append(dict(part=p.get("id") or p["name"], error="no mesh")); continue
        sha = mc.file_sha(p["mesh"], 64); s16 = sha[:16]
        T = p.get("pose"); mirrored = False
        if T is not None:
            import system_check as sc
            mirrored = bool(np.linalg.det(sc.pose_matrix(T)[:3, :3]) < 0)
        mat = mc.material(p) or "pctg"; dens = mc.DENSITY.get(mat, 1.23)
        inst.append(dict(part=p.get("id") or p["name"], name=p["name"], sha=s16, mirrored=mirrored, material=mat, density=dens,
                         manifest_mass_g=p.get("mass_g"), mesh=p["mesh"]))
        if s16 not in files:
            m = trimesh.load(p["mesh"], force="mesh")
            ch, first = orient(m)
            pm = ch["mesh"]; oh45, plan_h = overhang(pm, 45.0); oh40, _ = overhang(pm, 40.0)
            contact = float(pm.area_faces[(pm.face_normals[:, 2] < -0.9999) & (pm.triangles[:, :, 2].max(axis=1) < 0.05)].sum())
            vol = abs(float(m.volume)); supv = SUPPORT_FILL * plan_h
            files[s16] = dict(mesh=p["mesh"], sha256=sha, faces=len(m.faces), watertight=bool(m.is_watertight), volume_mm3=round(vol, 1),
                              largest_face_mm2=first["face_mm2"], largest_face_fits=first["fits"], fits=ch["fits"], fits_repo_margin=ch["fits_repo_margin"],
                              orientation_face_mm2=ch["face_mm2"], down_normal=ch["normal"], print_extents_mm=ch["extents"],
                              bed_margin_mm=round(min(BED - ch["extents"][0], BED - ch["extents"][1], ZMAX - ch["extents"][2]), 1),
                              bed_contact_mm2=round(contact, 1), overhang_45_mm2=round(oh45, 1), overhang_40_mm2=round(oh40, 1),
                              support_volume_mm3_E=round(supv, 1),
                              print_time_min_E=round((vol + supv) / RATE_MM3_S / 60.0 + PLATE_MIN, 1),
                              cells_raw=mesh_cells(m.extents), cells_oriented=mesh_cells(pm.extents), T=ch["T"],
                              stored=stored_verdict(p["mesh"], sha))
    if log: log(f"  printability: {len(printed)} printed parts, {len(files)} distinct files ({time.time() - t0:.0f} s); solid checks {'on' if do_solid else 'off'}")
    if do_solid:
        todo = []
        for s16, f in files.items():
            gb_raw = f["cells_raw"] * 40 / 1e9; gb_or = f["cells_oriented"] * 40 / 1e9
            if gb_raw <= solid_max_gb:
                todo.append((s16, None, gb_raw))
            elif gb_or <= solid_max_gb:
                todo.append((s16, f["T"], gb_or))
            else:
                f["solid_check"] = dict(ok=None, skipped=f"needs ~{min(gb_raw, gb_or):.1f} GB at pitch 0.25 (> {solid_max_gb} GB)")
        todo.sort(key=lambda x: -x[2])
        def job(x):
            s16, T, gb = x
            f = files[s16]
            r = solid(f["mesh"], s16, T, cache); r["est_gb"] = round(gb, 2)
            f["solid_check"] = r
            with LOCK:
                json.dump(cache, open(CACHE, "w"), indent=0)
            if log: log(f"    solid {'PASS' if r.get('ok') else 'FAIL' if r.get('ok') is False else 'ERR'} {os.path.relpath(f['mesh'], mc.RO_REPO) if f['mesh'].startswith(mc.RO_REPO) else f['mesh']} ({r.get('seconds')} s{', cached' if r.get('cached') else ''})")
            return r
        big = [x for x in todo if x[2] > solid_max_gb / 2]; small = [x for x in todo if x[2] <= solid_max_gb / 2]
        for x in big:                                                  # the big ones one at a time
            job(x)
        with ThreadPoolExecutor(max_workers=max(1, jobs)) as ex:
            list(ex.map(job, small))
        json.dump(cache, open(CACHE, "w"), indent=0)
    for f in files.values():
        f.pop("T", None)
    # per instance
    for r in inst:
        if "sha" not in r:
            continue
        f = files[r["sha"]]
        r["print_mass_g"] = round(f["volume_mm3"] * r["density"] / 1000.0, 2)
        r["fits"] = f["fits"]; r["solid_ok"] = (f.get("solid_check") or {}).get("ok"); r["stored_solid_ok"] = (f.get("stored") or {}).get("ok") if f.get("stored") else None
        r["print_time_min_E"] = f["print_time_min_E"]; r["overhang_45_mm2"] = f["overhang_45_mm2"]
        r.pop("mesh", None)
    ok_inst = [r for r in inst if "sha" in r]
    tot_mass = sum(r["print_mass_g"] for r in ok_inst)
    fails_bed = sorted({r["part"] for r in ok_inst if not r["fits"]})
    solid_fail = sorted({r["part"] for r in ok_inst if r["solid_ok"] is False})
    solid_none = sorted({r["part"] for r in ok_inst if r["solid_ok"] is None})
    stored_fail = sorted({r["part"] for r in ok_inst if r["stored_solid_ok"] is False})
    bought = [p for p in parts if p.get("role") == "bought"]
    out = dict(test="T8 printability", manifest=info,
               printed_rule="the part's printed flag, else a printable material (pctg / petg / tpu) on a part whose role is not bought",
               printed_parts=mc.tagged(len(ok_inst), "C"), distinct_files=mc.tagged(len(files), "M"),
               distinct_prints=mc.tagged(len({(r["sha"], r["mirrored"]) for r in ok_inst}), "M"),
               bought_parts=mc.tagged(len(bought), "C"), all_parts=mc.tagged(len(parts), "C"),
               print_mass_g=mc.tagged(round(tot_mass, 1), "M", note="mesh volume x density, solid"),
               manifest_printed_mass_g=mc.tagged(round(sum(float(r.get("manifest_mass_g") or 0) for r in ok_inst), 1), "C"),
               print_time_h_E=mc.tagged(round(sum(r["print_time_min_E"] for r in ok_inst) / 60.0, 2), "E",
                                        note=f"(volume + support) / {RATE_MM3_S} mm3/s + {PLATE_MIN:g} min a print, every instance printed on its own"),
               overhang_45_mm2=mc.tagged(round(sum(r["overhang_45_mm2"] for r in ok_inst), 0), "M"),
               support_volume_cm3_E=mc.tagged(round(sum(files[r["sha"]]["support_volume_mm3_E"] for r in ok_inst) / 1000.0, 2), "E"),
               all_fit_bed=len(fails_bed) == 0, not_fitting=fails_bed,
               largest_face_down_fits_all=all(files[r["sha"]]["largest_face_fits"] for r in ok_inst),
               solid_check_fail=solid_fail, solid_check_not_run=solid_none, stored_solid_fail=stored_fail,
               solid_pass_count=sum(1 for r in ok_inst if r["solid_ok"] is True),
               carbon_cuts=carbon_cuts(M, frame), instances=inst, files=files, seconds=round(time.time() - t0, 1))
    if log: log(f"  printability: {len(ok_inst)} printed, {tot_mass:.0f} g, bed fails {len(fails_bed)}, solid fails {len(solid_fail)}, not run {len(solid_none)} ({time.time() - t0:.0f} s)")
    return mc.to_jsonable(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("manifest"); ap.add_argument("--overlay"); ap.add_argument("--frame"); ap.add_argument("--out")
    ap.add_argument("--no-solid", action="store_true"); ap.add_argument("--jobs", type=int, default=2); ap.add_argument("--solid-max-gb", type=float, default=5.0)
    a = ap.parse_args(argv)
    mc.repo_tools()
    res = run(a.manifest, a.overlay, a.frame, not a.no_solid, a.jobs, a.solid_max_gb)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
