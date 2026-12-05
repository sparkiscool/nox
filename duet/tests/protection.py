"""T6 protection: the repo's tools/system_check.py (cage first flat walls, edge / post crash probes, geodesic shell closure and
largest cell, balance) on a manifest, plus a SPHERE PROBE.

system_check runs from the scratch copy (mesh_common.repo_tools) on the manifest with absolute mesh paths, unmodified except that
its fit and access sections are skipped by default (they are the assembly check's job, feed none of the numbers here, and the
fit's voxel fallback on the Overseer's non-manifold props ran this 16 GB box out of memory); --fit puts them back with the voxel
fallback chunked (same numbers, bounded memory).

Two runs per manifest:
  declared  the manifest exactly as written (Spark's own protected set): the validation run.
  t6        the manifest + its overlay (baselines) + one protected swept disc per `props` entry (cylinder r_mm, h_mm thick, 1.0
            DEFAULT, on the prop's axis): the comparison run, the same rule for baseline and Duet.

Sphere probe (t6 set): the largest ball that can touch a protected part (a swept disc included) coming in along a straight line
from far away without touching a cage member first. Smaller is better.
  Method (E for the model, M for the geometry): distance fields to the cage's and each protected group's surface samples (KD
  tree, samples <= 1 mm apart: vertices, edges and face interiors) on a grid of pitch `h` (4 mm DEFAULT) reaching `cap` past
  the geometry. A ball of radius r whose centre moves along a ray from far away is clear while every centre so far has
  D_block > r; it touches a target at a centre c where D_target(c) <= r. Along each ray M(c) = min D_block over the ray up to c
  (a cumulative min), so a ball reaches the target at c for every r in [D_target(c), M(c)): the largest ball through any window
  is max M(c) over the centres with D_target(c) < M(c) (any smaller ball gets through the same way: it fits inside the larger
  one's swept path). Searched over n_dirs Fibonacci approach directions, refined round the best ones (rings at 6, 3, 1.5 deg),
  then the best ray re-solved exactly (KD tree on the ray samples, 0.5 mm steps, a +-6 mm lattice of parallel rays).
  Blockers: role "cage" parts only (system_check's rule: a plate or frame that is not cage does not shield) plus any protected
  part exempt in that direction (an opening with skip_probes, or a field sensor: exempt everywhere, as system_check's probes).
  A ball wider than `cap` that still reaches is reported as ">= cap" (a part outside the cage, or a window wider than 2 cap).
  Per part: the largest ball found reaching that part as the nearest target (a lower bound for parts other than the worst).
Run: python3 duet/tests/protection.py <assembly.json> [--overlay o.json] [--out res.json] [--fit] [--no-probes] [--no-sphere]
"""
import argparse, json, os, sys, time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mesh_common as mc  # noqa: E402


# ---------------------------------------------------------------- system_check
def _chunked_voxel_overlap(a, b, lo, hi, pitch=0.5):
    """system_check._voxel_overlap, the same grid and count, the inside tests in chunks (memory)"""
    n = np.maximum(np.ceil((hi - lo) / pitch).astype(int), 1)
    if np.prod(n) > 4e6:
        pitch = float((np.prod(hi - lo) / 4e6) ** (1 / 3)); n = np.maximum(np.ceil((hi - lo) / pitch).astype(int), 1)
    g = [lo[k] + (np.arange(n[k]) + 0.5) * (hi[k] - lo[k]) / n[k] for k in range(3)]
    P = np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3)
    cnt = 0
    for i in range(0, len(P), 200000):
        q = P[i:i + 200000]; ins = a.contains(q)
        if ins.any():
            ins[ins] = b.contains(q[ins]); cnt += int(ins.sum())
    return float(cnt * np.prod((hi - lo) / n))


def system_check(M, include_fit=False, probes=None):
    """system_check.run on manifest dict M (absolute mesh paths). Returns its result dict."""
    mc.repo_tools()
    import system_check as sc
    saved = sc.fit, sc.access, sc._voxel_overlap
    try:
        if include_fit:
            sc._voxel_overlap = _chunked_voxel_overlap
        else:
            sc.fit = lambda parts, meshes, contact, tol, cl: dict(pass_=True, tol_mm3=tol, worst=None, pairs=[], clearance=[], skipped=True)
            sc.access = lambda parts, meshes, paths, tol: dict(applies=False, pass_=True, paths=[], skipped=True)
        return sc.run(M, probes=probes)
    finally:
        sc.fit, sc.access, sc._voxel_overlap = saved


def disc_parts(M):
    """one protected cylinder per props entry (the swept disc)"""
    out = []
    for k, p in enumerate(M.get("props", [])):
        ax = np.asarray(p.get("axis", [0, 0, 1]), float); ax /= np.linalg.norm(ax)
        out.append(dict(name=f"prop {k + 1} swept disc", role="protected", mass_g=0.0, tag=p.get("tag", "C"),
                        cylinder=dict(r=float(p["r_mm"]), p0=(np.asarray(p["centre"], float) - ax * float(p.get("h_mm", 1.0)) / 2).tolist(),
                                      p1=(np.asarray(p["centre"], float) + ax * float(p.get("h_mm", 1.0)) / 2).tolist()),
                        duet_generated=True))
    return out


def t6_manifest(M):
    names = {p["name"] for p in M["parts"]}
    # a design that already carries its swept prop as a part (Duet: "prop k (...)") gets no second disc on top of it
    have = lambda d: d["name"] in names or any(n.startswith(d["name"].replace(" swept disc", " (")) for n in names)
    return dict(M, parts=M["parts"] + [d for d in disc_parts(M) if not have(d)])


def summarize_sc(res):
    """the numbers T6 reports from a system_check result, each tagged"""
    g = res.get("geometry_tag", "M")
    cf, pr, sh, bal, mcg = res["cage_first"], res["probes"], res["shell"], res["balance"], res["mass_cg"]
    out = dict(pass_gates=bool(cf["pass_"] and pr["pass_"] and sh["pass_"] and bal["pass_"]), summary=res["summary"])
    if cf.get("applies") and "error" not in cf:
        out["cage_first"] = dict(pass_=cf["pass_"], margin_mm=mc.tagged(cf["margin_mm"], g), required_mm=cf["required_mm"],
                                 worst_part=cf["worst_part"], worst_dir=cf["worst_dir"],
                                 per_part_min_margin_mm={k: v["min_margin_mm"] for k, v in cf["per_part"].items()},
                                 per_part_min_outside_openings_mm={k: v["min_margin_outside_openings_mm"] for k, v in cf["per_part"].items()})
    else:
        out["cage_first"] = dict(pass_=cf.get("pass_"), applies=cf.get("applies"), error=cf.get("error"))
    if pr.get("applies") and pr.get("worst"):
        rows = pr["per_probe_part"]
        def worst_of(kind):
            r = [x for x in rows if (x["probe"] == "edge") == (kind == "edge")]
            return min(r, key=lambda x: (x["pass_"], not x["unshielded"], x["margin_mm"])) if r else None
        out["probes"] = dict(pass_=pr["pass_"], worst=pr["worst"], margin_mm=mc.tagged(pr["worst"]["margin_mm"], g),
                             edge_worst=worst_of("edge"), post_worst=worst_of("post"),
                             n_fail=sum(not x["pass_"] for x in rows), n_unshielded=sum(bool(x["unshielded"]) for x in rows),
                             orientations=pr["orientations"], res_mm=pr["res_mm"])
    else:
        out["probes"] = dict(pass_=pr.get("pass_"), applies=pr.get("applies"), skipped=pr.get("skipped", False))
    if sh.get("applies") and "error" not in sh:
        out["shell"] = dict(pass_=sh["pass_"], closed=sh["closed"], gap_share=sh["gap_share"], open_share=sh["open_share"],
                            mirror=sh["mirror"], rods=sh["rods"], nodes=sh["nodes"], triangles=sh["triangles"],
                            longest_rod_mm=mc.tagged(sh["longest_rod_mm"], "C"), largest_cell_mm=mc.tagged(sh["largest_cell_mm"], "C"),
                            ratio_hw=sh["ratio"])
    else:
        out["shell"] = dict(pass_=sh.get("pass_"), applies=sh.get("applies"), error=sh.get("error"))
    if bal.get("applies"):
        a = bal["cases"]["all"]; ns = bal["cases"].get("no_swap")
        out["balance"] = dict(pass_=bal["pass_"], tol_mm=bal["tol_mm"], cg_off_axis_mm=mc.tagged(a["horizontal_mm"], mcg["tag"]),
                              cg_offset=a["cg_offset"], no_swap_off_axis_mm=None if ns is None else ns["horizontal_mm"])
    else:
        out["balance"] = dict(applies=False, cg=mcg["cg"])
    out["mass_g"] = mc.tagged(round(mcg["mass_g"], 1), mcg["tag"])
    out["extents_mm"] = mc.tagged(res["compact"]["extents_mm"], g)
    out["bbox_L"] = mc.tagged(res["compact"]["bbox_L"], g)
    out["hull_L"] = mc.tagged(res["compact"]["hull_L"], g)
    return out


# ---------------------------------------------------------------- sphere probe
def surface_samples(m, s):
    """vertices, edge points every <= s, and face-interior points about one per s^2 (a ball first touches a face's interior)"""
    V = np.asarray(m.vertices, float); E = m.edges_unique; a, b = V[E[:, 0]], V[E[:, 1]]
    n = np.ceil(np.linalg.norm(b - a, axis=1) / s).astype(int); lg = np.nonzero(n > 1)[0]
    reps = n[lg] - 1; ix = np.repeat(lg, reps)
    t = (np.arange(reps.sum()) - np.repeat(np.cumsum(reps) - reps, reps) + 1) / np.repeat(n[lg], reps)
    P = [V, a[ix] + (b[ix] - a[ix]) * t[:, None]]
    A = m.area_faces; k = np.floor(A / (s * s)).astype(int); fi = np.repeat(np.arange(len(A)), k)
    if len(fi):
        rng = np.random.default_rng(0); u = rng.random((len(fi), 2)); fl = u.sum(1) > 1; u[fl] = 1 - u[fl]
        T = m.triangles[fi]; P.append(T[:, 0] + (T[:, 1] - T[:, 0]) * u[:, :1] + (T[:, 2] - T[:, 0]) * u[:, 1:])
    P = np.vstack(P)
    _, uq = np.unique(np.floor(P / (0.5 * s)).astype(np.int64), axis=0, return_index=True)
    return P[uq]


def _frame(o):
    o = o / np.linalg.norm(o)
    h = np.array([0, 0, 1.0]) if abs(o[2]) < 0.9 else np.array([1.0, 0, 0])
    a1 = np.cross(o, h); a1 /= np.linalg.norm(a1); a2 = np.cross(o, a1)
    return a1, a2, o


def _ring(o, ang_deg, n=8):
    a1, a2, o = _frame(np.asarray(o, float)); t = np.radians(ang_deg)
    return [np.cos(t) * o + np.sin(t) * (np.cos(p) * a1 + np.sin(p) * a2) for p in np.arange(n) * 2 * np.pi / n]


def _category(p, motor_names):
    n = p["name"].lower()
    if "swept disc" in n or n.startswith("prop") or "blades" in n:
        return "props"
    if p["name"] in motor_names or (p.get("id") or "") in motor_names or n.startswith("motor"):
        return "motors"
    return "body"


def sphere_probe(M, cap_mm=120.0, h=4.0, n_dirs=160, s_mm=1.25, log=None):
    from scipy.spatial import cKDTree
    from scipy import ndimage as ndi
    t0 = time.time()
    parts = M["parts"]
    cage = [i for i, p in enumerate(parts) if p.get("role") == "cage"]
    prot = [i for i, p in enumerate(parts) if p.get("role") == "protected" or p.get("protect")]
    if not cage or not prot:
        return dict(applies=False)
    ops = M.get("openings", [])
    field_parts = {o["part"] for o in ops if o.get("field")}
    motor_names = {pp.get("motor") for pp in M.get("props", [])}
    def cones(nm):
        if nm in field_parts:
            return "all"
        c = [(tuple(np.round(np.asarray(o["axis"], float) / np.linalg.norm(o["axis"]), 6)), float(o["half_angle_deg"]))
             for o in ops if o.get("skip_probes") and o.get("part") in (None, nm)]
        return tuple(sorted(c))
    meshes = {i: mc.load_mesh(parts[i]) for i in cage + prot}
    Pc = np.vstack([surface_samples(meshes[i], s_mm) for i in cage])
    groups = {}                                                       # (exemption signature, category) -> [part idx]
    for i in prot:
        sig = cones(parts[i]["name"])
        groups.setdefault((sig, "exempt" if sig == "all" else _category(parts[i], motor_names)), []).append(i)
    G = []
    for (sig, cat), idx in groups.items():
        pts = [surface_samples(meshes[i], s_mm) for i in idx]
        lab = np.concatenate([np.full(len(p), j) for j, p in zip(idx, pts)])
        G.append(dict(sig=sig, cat=cat, idx=idx, P=np.vstack(pts), lab=lab))
    allP = np.vstack([Pc] + [g["P"] for g in G])
    lo = allP.min(0) - cap_mm - 2 * h; hi = allP.max(0) + cap_mm + 2 * h
    shape = tuple(int(np.ceil((hi[k] - lo[k]) / h)) + 1 for k in range(3))
    BIG = cap_mm + 2 * h
    def field(P, lab=None):
        """distance (and nearest part) on the grid, computed only in P's box + BIG (BIG elsewhere)"""
        a = np.maximum(np.floor((P.min(0) - BIG - lo) / h).astype(int), 0); b = np.minimum(np.ceil((P.max(0) + BIG - lo) / h).astype(int) + 1, shape)
        X = np.stack(np.meshgrid(*[lo[k] + np.arange(a[k], b[k]) * h for k in range(3)], indexing="ij"), -1).reshape(-1, 3)
        d, j = cKDTree(P).query(X, k=1, distance_upper_bound=BIG, workers=-1)
        D = np.full(shape, BIG, np.float32); sl = tuple(slice(a[k], b[k]) for k in range(3))
        D[sl] = np.minimum(d, BIG).astype(np.float32).reshape(tuple(b - a))
        if lab is None:
            return D, None
        L = np.full(shape, -1, np.int32)
        L[sl] = np.where(j < len(P), lab[np.minimum(j, len(P) - 1)], -1).astype(np.int32).reshape(tuple(b - a))
        return D, L
    Dc, _ = field(Pc)
    for g in G:
        g["D"], g["L"] = field(g["P"], g["lab"])
        g["tree"] = cKDTree(g["P"])
    trc = cKDTree(Pc)
    if log: log(f"  sphere probe: grid {shape} at {h} mm, {len(Pc)} cage + {sum(len(g['P']) for g in G)} target samples, {len(G)} groups ({time.time() - t0:.0f} s)")

    def exempt(g, o):
        if g["sig"] == "all":
            return True
        return any(float(np.dot(o, ax)) >= np.cos(np.radians(ha)) for ax, ha in g["sig"])

    cache = {}
    def fields_for(o, cat=None):
        """(blockers, targets, nearest-target label, target points, blocker points) for direction o, targets of category cat (None: all)"""
        ex = tuple(exempt(g, o) for g in G); key = (ex, cat)
        if key not in cache:
            if len(cache) > 12:
                cache.pop(next(iter(cache)))
            B = Dc.copy(); T = np.full(shape, BIG, np.float32); L = np.full(shape, -1, np.int32)
            for g, e in zip(G, ex):
                if e:
                    np.minimum(B, g["D"], out=B)
                elif cat is None or g["cat"] == cat:
                    sel = g["D"] < T; T[sel] = g["D"][sel]; L[sel] = g["L"][sel]
            tgt = [g for g, e in zip(G, ex) if not e and (cat is None or g["cat"] == cat)]
            cache[key] = (B, T, L, np.vstack([g["P"] for g in tgt]) if tgt else None, np.vstack([Pc] + [g["P"] for g, e in zip(G, ex) if e]), tgt)
        return cache[key]

    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])

    def solve_dir(o, cat=None, per_part=None):
        """largest reaching ball along approach-from direction o (unit, outward): (r, ray info)"""
        B, T, L, PT, _, _ = fields_for(o, cat)
        if PT is None:
            return 0.0, None
        a1, a2, o = _frame(o)
        U = PT @ a1; V = PT @ a2; S = PT @ o
        us = np.arange(U.min() - cap_mm, U.max() + cap_mm + h, h); vs = np.arange(V.min() - cap_mm, V.max() + cap_mm + h, h)
        t_hi = float((corners @ o).max()); t_lo = float(S.min()) - cap_mm
        ts = np.arange(t_hi, t_lo - h, -h)
        UU, VV = np.meshgrid(us, vs, indexing="ij"); UU = UU.ravel(); VV = VV.ravel()
        best = (0.0, None); nr = max(1, int(3e6 // len(ts)))
        for c0 in range(0, len(UU), nr):
            u = UU[c0:c0 + nr]; v = VV[c0:c0 + nr]
            P = (u[:, None, None] * a1 + v[:, None, None] * a2 + ts[None, :, None] * o)      # rays x steps x 3
            q = ((P - lo) / h).reshape(-1, 3).T
            b = ndi.map_coordinates(B, q, order=1, mode="constant", cval=BIG).reshape(len(u), len(ts))
            tt = ndi.map_coordinates(T, q, order=1, mode="constant", cval=BIG).reshape(len(u), len(ts))
            Mf = np.minimum.accumulate(b, axis=1)
            reach = tt < Mf
            if not reach.any():
                continue
            val = np.where(reach, Mf, -1.0)
            k = int(np.argmax(val))
            if val.flat[k] > best[0]:
                ri, si = np.unravel_index(k, val.shape)
                best = (float(val.flat[k]), dict(centre=P[ri, si], u=float(u[ri]), v=float(v[ri]), t=float(ts[si])))
            if per_part is not None:
                lab = ndi.map_coordinates(L, q, order=0, mode="constant", cval=-1).reshape(len(u), len(ts))
                m = reach & (lab >= 0)
                if m.any():
                    lm = lab[m]; vm = Mf[m]
                    for j in np.unique(lm):
                        r = float(vm[lm == j].max())
                        if r > per_part.get(int(j), (0.0, None))[0]:
                            per_part[int(j)] = (r, o.copy())
        return best

    def refine(seeds, cat):
        best = max(seeds, key=lambda x: x[0]); n = 0
        for sd in seeds:
            cur = sd
            for ang in (6.0, 3.0, 1.5):
                for o in _ring(cur[1], ang):
                    r, w = solve_dir(o, cat); n += 1
                    if r > cur[0]:
                        cur = (r, o, w)
            if cur[0] > best[0]:
                best = cur
        return best, n

    def exact_solve(r_grid, o_best, w_best, cat):
        """the best ray re-solved: KD distances on the samples, 0.5 mm steps, +-6 mm lattice of parallel rays round it"""
        if w_best is None or r_grid >= cap_mm:
            return None
        _, _, _, PT, PB, _ = fields_for(o_best, cat)
        trb = cKDTree(PB); trt = cKDTree(PT)
        a1, a2, o = _frame(o_best)
        t_hi = float((corners @ o).max()); ts = np.arange(t_hi, w_best["t"] - 2 * h, -0.5)
        best_e = (0.0, None)
        for du in np.arange(-6.0, 6.01, 1.5):
            for dv in np.arange(-6.0, 6.01, 1.5):
                P = (w_best["u"] + du) * a1 + (w_best["v"] + dv) * a2 + ts[:, None] * o
                b, _ = trb.query(P, k=1, workers=-1); tt, _ = trt.query(P, k=1, workers=-1)
                Mf = np.minimum.accumulate(b); reach = tt < Mf
                if reach.any():
                    k = int(np.argmax(np.where(reach, Mf, -1)))
                    if Mf[k] > best_e[0]:
                        best_e = (float(Mf[k]), P[k])
        return None if best_e[1] is None else dict(r_mm=round(best_e[0], 2), centre=np.round(best_e[1], 1).tolist())

    def where_of(c, o_best, cat):
        _, _, _, _, _, tgt = fields_for(o_best, cat)
        bestd = None
        for g in tgt:
            d, j = g["tree"].query(c)
            if bestd is None or d < bestd[0]:
                bestd = (d, g["P"][j], parts[g["lab"][j]]["name"])
        dcage, jc = trc.query(c)
        return dict(part=bestd[2], contact=np.round(bestd[1], 1).tolist(), ball_centre=np.round(c, 1).tolist(),
                    approach_from=np.round(o_best, 3).tolist(), nearest_cage_point=np.round(Pc[jc], 1).tolist(),
                    cage_distance_from_centre_mm=round(float(dcage), 2))

    def result(best, cat):
        r_grid, o_best, w_best = best
        ex = exact_solve(r_grid, o_best, w_best, cat)
        wh = None if w_best is None else where_of(np.asarray(ex["centre"] if ex else w_best["centre"], float), o_best, cat)
        capped = r_grid >= cap_mm - 1e-6
        r = ex["r_mm"] if ex else min(r_grid, cap_mm)
        return dict(r_mm=mc.tagged(round(min(r, cap_mm), 2), "M", note=(f">= cap {cap_mm:g}: unbounded at this cap" if capped else "")),
                    unbounded=bool(capped), r_grid_mm=round(float(min(r_grid, BIG)), 2), exact=ex, where=wh)

    D = mc.fib_dirs(n_dirs); coarse = []; pp = {}
    for o in D:
        r, w = solve_dir(o, None, pp)
        coarse.append((r, o, w))
    coarse.sort(key=lambda x: -x[0])
    if log: log(f"  sphere probe: {n_dirs} directions, coarse best {coarse[0][0]:.1f} mm ({time.time() - t0:.0f} s)")
    def seeds_from(cands, k=3):
        out = []
        for r, o, w in cands:
            if r <= 0 or any(np.dot(o, s[1]) > np.cos(np.radians(15)) for s in out):
                continue
            out.append((r, o, w))
            if len(out) >= k:
                break
        return out
    tried = len(D)
    if coarse[0][0] >= cap_mm:
        best_all = coarse[0]
    else:
        best_all, n = refine(seeds_from(coarse), None); tried += n
    out = dict(applies=True, **result(best_all, None))
    # each category on its own (props = swept discs and blades, motors, body = everything else protected): the largest ball reaching it
    cats = {}
    for cat in sorted({g["cat"] for g in G} - {"exempt"}):
        idx = [i for g in G if g["cat"] == cat for i in g["idx"]]
        lb = [(pp[i][0], pp[i][1]) for i in idx if i in pp]
        if not lb:
            cats[cat] = dict(r_mm=mc.tagged(0.0, "M"), unbounded=False, note="not reached in any direction"); continue
        lb.sort(key=lambda x: -x[0])
        if lb[0][0] >= cap_mm:
            sd = [(lb[0][0], lb[0][1], solve_dir(lb[0][1], cat)[1])]; bc = sd[0]
        else:
            sd = []
            for r0, o0 in lb:
                if not any(np.dot(o0, s[1]) > np.cos(np.radians(15)) for s in sd):
                    r1, w1 = solve_dir(o0, cat); sd.append((r1, o0, w1)); tried += 1
                if len(sd) >= 2:
                    break
            bc, n = refine(sd, cat); tried += n
        cats[cat] = result(bc, cat)
        cats[cat]["parts"] = [parts[i]["name"] for i in idx]
    out.update(per_category=cats, cap_mm=cap_mm, grid_mm=h, directions_tried=tried, n_coarse=n_dirs,
               coarse_top=[dict(r_mm=round(r, 1), approach_from=np.round(o, 3).tolist()) for r, o, _ in coarse[:5]],
               per_part_lower_bound_mm={parts[i]["name"]: round(float(min(pp[i][0], cap_mm)), 1) if i in pp else 0.0 for i in prot},
               groups=[dict(category=g["cat"], parts=[parts[i]["name"] for i in g["idx"]],
                            exempt=("all" if g["sig"] == "all" else [dict(axis=list(a), half_angle_deg=ha) for a, ha in g["sig"]])) for g in G],
               blockers="role cage parts + protected parts exempt in that direction", seconds=round(time.time() - t0, 1))
    return out


# ---------------------------------------------------------------- T6
def run(manifest, overlay=None, include_fit=False, probes=None, sphere=True, log=print, sphere_kw=None):
    M, info = mc.load_manifest(manifest, overlay) if isinstance(manifest, str) else (manifest, dict(manifest="dict"))
    out = dict(test="T6 protection", manifest=info)
    t = time.time()
    dec = {k: v for k, v in M.items() if k not in ("props", "propulsion", "sensors")}
    if overlay is None:
        rd = system_check(dec, include_fit, probes)
        out["declared"] = summarize_sc(rd)
        if log: log(f"  system_check declared ({time.time() - t:.0f} s): {rd['summary']}")
    else:
        Mraw, _ = mc.load_manifest(manifest, None)
        Mraw = {k: v for k, v in Mraw.items() if k not in ("props", "propulsion", "sensors")}
        rd = system_check(Mraw, include_fit, probes)
        out["declared"] = summarize_sc(rd)
        if log: log(f"  system_check declared ({time.time() - t:.0f} s): {rd['summary']}")
    T6 = t6_manifest(M)
    t = time.time()
    rt = system_check({k: v for k, v in T6.items() if k not in ("props", "propulsion", "sensors")}, include_fit, probes)
    out["t6"] = summarize_sc(rt)
    out["t6"]["protected"] = [p["name"] for p in T6["parts"] if p.get("role") == "protected" or p.get("protect")]
    out["t6"]["cage_parts"] = [p["name"] for p in T6["parts"] if p.get("role") == "cage"]
    if log: log(f"  system_check t6 ({time.time() - t:.0f} s): {rt['summary']}")
    if sphere:
        out["t6"]["sphere_probe"] = sphere_probe(T6, log=log, **(sphere_kw or {}))
        sp = out["t6"]["sphere_probe"]
        if log and sp.get("applies"):
            log(f"  sphere probe {sp['r_mm']['value']} mm{' (>= cap)' if sp['unbounded'] else ''} at {sp['where']['part'] if sp['where'] else '-'} ({sp['seconds']} s)")
    return mc.to_jsonable(out)


# ---------------------------------------------------------------- validation
def validate(manifest, overlay=None, log=print):
    """(1) the repo's own CLI, unmodified (fit and access included), on the t6 manifest written out with absolute paths, against this
    wrapper's numbers; (2) the repo's tools/assembly_check.py on the drone against its stored systems/<drone>.assembly_check.json."""
    import tempfile
    root = mc.ensure_copy()
    M, _ = mc.load_manifest(manifest, overlay)
    T6 = {k: v for k, v in t6_manifest(M).items() if k not in ("props", "propulsion", "sensors")}
    out = {}
    with tempfile.TemporaryDirectory(dir=os.path.dirname(mc.COPY)) as td:
        mp = os.path.join(td, "t6.json"); op = os.path.join(td, "t6_out.json")
        json.dump(T6, open(mp, "w"))
        t = time.time()
        r = mc.run_py([os.path.join(root, "tools", "system_check.py"), mp, "--out", op, "--report"], cwd=root)
        cli = json.load(open(op)) if os.path.exists(op) else None
        out["cli_seconds"] = round(time.time() - t, 1)
        if cli is None:
            out["cli_error"] = (r.stderr or r.stdout)[-600:]
            return out
        mine = system_check(T6)
        def nums(x):
            cf, pr, sh, b = x["cage_first"], x["probes"], x["shell"], x["balance"]
            return dict(cage_first_mm=cf.get("margin_mm"), cage_first_part=cf.get("worst_part"), cage_first_pass=cf.get("pass_"),
                        probe_mm=(pr.get("worst") or {}).get("margin_mm"), probe_part=(pr.get("worst") or {}).get("part"), probes_pass=pr.get("pass_"),
                        shell_closed=sh.get("closed"), shell_gap=sh.get("gap_share"), largest_cell_mm=sh.get("largest_cell_mm"), shell_pass=sh.get("pass_"),
                        cg_off_mm=(b.get("cases") or {}).get("all", {}).get("horizontal_mm"), balance_pass=b.get("pass_"), mass_g=x["mass_cg"]["mass_g"])
        a, b = nums(cli), nums(mine)
        out.update(cli=a, wrapper=b, identical=a == b, cli_summary=cli["summary"], cli_pass=cli["pass"], cli_fit_pass=cli["fit"]["pass_"],
                   cli_access_pass=cli["access"]["pass_"])
        if log: log(f"  system_check CLI vs wrapper: {'IDENTICAL' if a == b else 'DIFFER'} ({out['cli_seconds']} s); CLI: {cli['summary'][:300]}")
    drone = M.get("machine") or os.path.basename(manifest).replace(".assembly.json", "")
    stored = os.path.join(mc.RO_REPO, "systems", f"{drone}.assembly_check.json")
    if os.path.exists(stored):
        t = time.time()
        r = mc.run_py([os.path.join(root, "tools", "assembly_check.py"), drone, "--quiet"], cwd=root)
        st = json.load(open(stored))
        txt = (r.stdout + r.stderr)
        out["assembly_check"] = dict(stored_ok=st.get("ok"), stored_parts_checked=st.get("parts_checked"), stored_pairs=len(st.get("pairs", [])),
                                     rerun_exit=r.returncode, rerun_tail=txt[-400:], seconds=round(time.time() - t, 1))
        if log: log(f"  assembly_check {drone}: stored ok {st.get('ok')}, rerun exit {r.returncode} ({out['assembly_check']['seconds']} s)")
    return mc.to_jsonable(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("manifest"); ap.add_argument("--overlay"); ap.add_argument("--out")
    ap.add_argument("--fit", action="store_true"); ap.add_argument("--no-probes", action="store_true"); ap.add_argument("--no-sphere", action="store_true")
    ap.add_argument("--validate", action="store_true", help="the repo CLI vs this wrapper, and assembly_check vs its stored result")
    ap.add_argument("--cap", type=float, default=120.0); ap.add_argument("--grid", type=float, default=4.0); ap.add_argument("--dirs", type=int, default=160)
    a = ap.parse_args(argv)
    if a.validate:
        res = validate(a.manifest, a.overlay)
        if a.out:
            json.dump(res, open(a.out, "w"), indent=1)
        return 0
    res = run(a.manifest, a.overlay, a.fit, False if a.no_probes else None, not a.no_sphere,
              sphere_kw=dict(cap_mm=a.cap, h=a.grid, n_dirs=a.dirs))
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
